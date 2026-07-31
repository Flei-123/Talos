// PerformanceTest/Benchmark.cpp — §12.4 Perf-Regression mit Baseline (S15)
// und die Speedup-Messung fuer §18 S12 (A12).
//
// WICHTIG: Die Szene muss SOLVER-dominiert sein. Eine Wolke aus 500 fallenden
// Kugeln misst Broadphase und Narrowphase, nicht den Solver — und damit das
// Falsche fuer eine Aussage ueber Multithreading-Speedup.
//
// Bauen:  ./build.sh release          (liegt danach als build/Benchmark)
// Lauf:   ./build/Benchmark            alle Szenen, seriell + parallel
//         ./build/Benchmark --threads 8 --scene stack
//         ./build/Benchmark --baseline perf_baseline.txt   (schreiben/pruefen)
#include "../Tls/Physics/PhysicsSystem.h"
#include "../Tls/Physics/Constraints/BasicConstraints.h"
#include "../Tls/Collision/Shape/ConvexShapes.h"
#include "../Tls/Collision/Shape/SimpleShapes.h"
#include "../Tls/Core/Profiler.h"
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <string>
#include <thread>
#include <vector>
#include <chrono>

using namespace Tls;

enum Layers : ObjectLayer { LAYER_STATIC = 0, LAYER_MOVING = 1 };
class LayerPairFilter final : public ObjectLayerPairFilter {
public: bool ShouldCollide(ObjectLayer a, ObjectLayer b) const override { return a == LAYER_MOVING || b == LAYER_MOVING; } };
class BPFilter final : public ObjectVsBroadPhaseLayerFilter {
public: bool ShouldCollide(ObjectLayer a, BroadPhaseLayer b) const override { return a == LAYER_MOVING || b == BroadPhaseLayers::DYNAMIC; } };

struct Scene
{
	const char *mName;
	const char *mWhat;
	void (*mBuild)(PhysicsSystem &);
	uint mTicks;
};

static void AddGround(PhysicsSystem &sys, float inHalf = 200.0f)
{
	BodyCreationSettings g(new BoxShape(Vec3(inHalf, 0.5f, inHalf)), RVec3(0, -0.5f, 0), Quat::sIdentity(),
	                       EMotionType::Static, LAYER_STATIC);
	g.mFriction = 0.6f;
	sys.CreateAndAddBody(g, false);
}
static BodyID AddBox(PhysicsSystem &sys, const Vec3 &inHalf, const RVec3 &inPos)
{
	BodyCreationSettings s(new BoxShape(inHalf), inPos, Quat::sIdentity(), EMotionType::Dynamic, LAYER_MOVING);
	s.mFriction = 0.6f;
	return sys.CreateAndAddBody(s);
}

// --- SOLVER-dominiert: viele RUHENDE Kontakte in wenigen grossen Islands.
// Ruhende Stapel erzeugen jeden Tick dieselben Manifolds (Broadphase und
// Narrowphase sind billig und cache-warm), aber maximal viele Constraints.
static void BuildStacks(PhysicsSystem &sys)
{
	AddGround(sys);
	// 12 x 12 Tuerme a 14 Bloecke = 2016 Koerper, ~2000 dauerhafte Kontakte
	for (int gx = 0; gx < 12; ++gx)
		for (int gz = 0; gz < 12; ++gz)
			for (int i = 0; i < 14; ++i)
				AddBox(sys, Vec3(0.5f, 0.25f, 0.5f), RVec3(gx * 1.4f - 8.0f, 0.25f + i * 0.5f, gz * 1.4f - 8.0f));
}

// --- Noch staerker solver-dominiert: EIN grosses Island.
// Eine Pyramide ist ein einziger zusammenhaengender Constraint-Graph — genau der
// Fall, fuer den §6.4 (Large Island Splitter / Graph-Coloring) gebaut wurde.
static void BuildPyramid(PhysicsSystem &sys)
{
	AddGround(sys);
	const int rows = 44;                       // 44*45/2 = 990 Koerper in EINEM Island
	for (int y = 0; y < rows; ++y)
		for (int x = 0; x < rows - y; ++x)
			AddBox(sys, Vec3(0.5f, 0.5f, 0.5f), RVec3((x - (rows - y) * 0.5f) * 1.02f, 0.5f + y * 1.0f, 0));
}

// --- Gelenke: 300 Ketten a 6 Glieder = 1800 Constraints ohne Kontakte
static void BuildJoints(PhysicsSystem &sys)
{
	for (int c = 0; c < 300; ++c)
	{
		BodyCreationSettings as(new BoxShape(Vec3(0.05f, 0.05f, 0.05f)), RVec3(c * 1.0f - 150.0f, 20, 0),
		                        Quat::sIdentity(), EMotionType::Static, LAYER_STATIC);
		as.mIsSensor = true;
		Body *prev = sys.TryGetBody(sys.CreateAndAddBody(as, false));
		for (int i = 0; i < 6; ++i)
		{
			BodyCreationSettings bs(new BoxShape(Vec3(0.15f, 0.15f, 0.15f)),
			                        RVec3(c * 1.0f - 150.0f, 20.0f - (i + 1) * 0.4f, 0),
			                        Quat::sIdentity(), EMotionType::Dynamic, LAYER_MOVING);
			bs.mLinearDamping = 0.0f; bs.mAngularDamping = 0.0f;
			Body *cur = sys.TryGetBody(sys.CreateAndAddBody(bs));
			PointConstraintSettings ps;
			ps.mSpace = EConstraintSpace::WorldSpace;
			ps.mPoint1 = ps.mPoint2 = RVec3(c * 1.0f - 150.0f, 20.0f - i * 0.4f, 0);
			sys.AddConstraint(new PointConstraint(*prev, *cur, ps));
			prev = cur;
		}
	}
}

// --- Gegenprobe: BROADPHASE-dominiert. Genau das misst NICHT den Solver.
static void BuildFalling(PhysicsSystem &sys)
{
	AddGround(sys);
	CounterRNG rng(1234);
	for (int i = 0; i < 2000; ++i)
	{
		BodyCreationSettings s(new SphereShape(0.3f),
			RVec3(rng.NextFloat(-40, 40), rng.NextFloat(2, 60), rng.NextFloat(-40, 40)),
			Quat::sIdentity(), EMotionType::Dynamic, LAYER_MOVING);
		sys.CreateAndAddBody(s);
	}
}

static const Scene kScenes[] = {
	{ "stack",    "144 Tuerme a 14 Bloecke — ruhende Kontakte, SOLVER-dominiert", BuildStacks,  400 },
	{ "pyramid",  "990 Bloecke in EINEM Island — Graph-Coloring, SOLVER-dominiert", BuildPyramid, 400 },
	{ "joints",   "300 Ketten a 6 Gelenke — nur Constraints, SOLVER-dominiert",   BuildJoints,  400 },
	{ "falling",  "2000 fallende Kugeln — BROADPHASE-dominiert (Gegenprobe)",     BuildFalling, 400 },
};

struct BenchResult { double mMsPerTick; uint64 mHash; uint mBodies; uint64 mManifolds; uint64 mPoints; };

static BenchResult RunScene(const Scene &inScene, uint inThreads, uint inWarmup = 60)
{
	LayerPairFilter lf; BPFilter bf;
	PhysicsSystem sys;
	sys.Init(8192, &bf, &lf);
	TempAllocatorImpl temp(64 * 1024 * 1024);
	inScene.mBuild(sys);

	JobSystemSingleThreaded single;
	JobSystem *jobs = &single;
	JobSystemThreadPool *pool = nullptr;
	if (inThreads > 1) { pool = new JobSystemThreadPool(inThreads - 1); jobs = pool; }

	for (uint t = 0; t < inWarmup; ++t) sys.Update(1.0f / 60.0f, 1, &temp, jobs);
	auto t0 = std::chrono::steady_clock::now();
	for (uint t = 0; t < inScene.mTicks; ++t) sys.Update(1.0f / 60.0f, 1, &temp, jobs);
	auto t1 = std::chrono::steady_clock::now();

	BenchResult r;
	r.mMsPerTick = std::chrono::duration<double, std::milli>(t1 - t0).count() / (double)inScene.mTicks;
	r.mHash = sys.GetStateHash();
	r.mBodies = sys.GetBodyManager().GetNumBodies();
	r.mManifolds = Profiler::GetCounter(Profiler::Counter_Manifolds);
	r.mPoints = Profiler::GetCounter(Profiler::Counter_ContactPoints);
	delete pool;
	return r;
}

int main(int argc, char **argv)
{
	const char *only = nullptr;
	const char *baseline = nullptr;
	int fixed_threads = -1;
	for (int i = 1; i < argc; ++i)
	{
		if (std::strcmp(argv[i], "--scene") == 0 && i + 1 < argc) only = argv[++i];
		else if (std::strcmp(argv[i], "--threads") == 0 && i + 1 < argc) fixed_threads = std::atoi(argv[++i]);
		else if (std::strcmp(argv[i], "--baseline") == 0 && i + 1 < argc) baseline = argv[++i];
	}
	uint hw = (uint)std::thread::hardware_concurrency();
	if (hw == 0) hw = 1;
	std::printf("TALOS Benchmark — %u Kerne erkannt\n", hw);
	std::printf("%-9s %7s %9s %9s %9s  %s\n", "Szene", "Bodies", "seriell", "parallel", "Speedup", "Beschreibung");

	std::string report;
	for (const Scene &s : kScenes)
	{
		if (only != nullptr && std::strcmp(only, s.mName) != 0) continue;
		BenchResult r1 = RunScene(s, 1);
		uint threads = fixed_threads > 0 ? (uint)fixed_threads : hw;
		BenchResult rn = threads > 1 ? RunScene(s, threads) : r1;
		double speedup = rn.mMsPerTick > 0.0 ? r1.mMsPerTick / rn.mMsPerTick : 0.0;
		bool det = r1.mHash == rn.mHash;
		std::printf("%-9s %7u %8.3f%s %8.3f%s %8.2fx  %s%s\n", s.mName, r1.mBodies,
			r1.mMsPerTick, "ms", rn.mMsPerTick, "ms", speedup, s.mWhat,
			det ? "" : "  [!! HASH WEICHT AB]");
		char line[256];
		std::snprintf(line, sizeof(line), "%s %.4f %.4f %016llx\n", s.mName, r1.mMsPerTick, rn.mMsPerTick,
			(unsigned long long)r1.mHash);
		report += line;
	}

	if (baseline != nullptr)
	{
		std::FILE *f = std::fopen(baseline, "rb");
		if (f == nullptr)
		{
			f = std::fopen(baseline, "wb");
			if (f != nullptr) { std::fwrite(report.data(), 1, report.size(), f); std::fclose(f); }
			std::printf("\nBaseline geschrieben: %s\n", baseline);
		}
		else
		{
			std::string old; char buf[4096]; size_t n;
			while ((n = std::fread(buf, 1, sizeof(buf), f)) > 0) old.append(buf, n);
			std::fclose(f);
			std::printf("\n--- Vergleich mit Baseline %s ---\n%s", baseline, old.c_str());
			std::printf("--- jetzt ---\n%s", report.c_str());
		}
	}
	return 0;
}
