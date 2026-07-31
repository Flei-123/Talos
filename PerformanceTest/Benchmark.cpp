// PerformanceTest/Benchmark.cpp — §12.4 Perf-Regression mit Baseline (S15)
// und die Speedup-Messung fuer §18 S12 (A12).
//
// WICHTIG: Die Szene muss SOLVER-dominiert sein. Eine Wolke aus 500 fallenden
// Kugeln misst Broadphase und Narrowphase, nicht den Solver — und damit das
// Falsche fuer eine Aussage ueber Multithreading-Speedup.
//
// Bauen:  ./build.sh release          (liegt danach als build/Benchmark)
// Lauf:   ./build/Benchmark                          alle Szenen, seriell + parallel
//         ./build/Benchmark --threads 8 --scene stack
//
// Perf-REGRESSION (§18 S15, das eigentliche Abnahmekriterium):
//         ./build/Benchmark --write PerformanceTest/baseline_ci.txt --ticks 60 --warmup 10 --reps 2 --threads 1
//         ./build/Benchmark --check PerformanceTest/baseline_ci.txt
// --check uebernimmt Tickzahl/Warmup/Threads AUS der Baseline (sonst waeren weder
// die Zeiten noch die Hashes vergleichbar) und liefert Rueckgabewert 1, wenn
//   (a) ein State-Hash abweicht  -> Verhalten geaendert, harte Regression, oder
//   (b) eine Zeit ueber Baseline * (1 + Toleranz) liegt (--tol, Default 0,25).
#include "../Tal/Physics/PhysicsSystem.h"
#include "../Tal/Physics/Constraints/BasicConstraints.h"
#include "../Tal/Collision/Shape/ConvexShapes.h"
#include "../Tal/Collision/Shape/SimpleShapes.h"
#include "../Tal/Core/Profiler.h"
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <string>
#include <thread>
#include <vector>
#include <map>
#include <chrono>

using namespace Talos;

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

static BenchResult RunScene(const Scene &inScene, uint inThreads, uint inTicks, uint inWarmup)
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
	for (uint t = 0; t < inTicks; ++t) sys.Update(1.0f / 60.0f, 1, &temp, jobs);
	auto t1 = std::chrono::steady_clock::now();

	BenchResult r;
	r.mMsPerTick = std::chrono::duration<double, std::milli>(t1 - t0).count() / (double)inTicks;
	r.mHash = sys.GetStateHash();
	r.mBodies = sys.GetBodyManager().GetNumBodies();
	r.mManifolds = Profiler::GetCounter(Profiler::Counter_Manifolds);
	r.mPoints = Profiler::GetCounter(Profiler::Counter_ContactPoints);
	delete pool;
	return r;
}

// Wiederholte Messung, MINIMUM statt Mittelwert: die schnellste Zeit ist die
// einzige, die nicht durch fremde Last verfaelscht ist. Ein Mittelwert wandert
// mit der Serverauslastung und macht jede Toleranz zur Lotterie.
static BenchResult RunBest(const Scene &inScene, uint inThreads, uint inTicks, uint inWarmup, uint inReps)
{
	BenchResult best = RunScene(inScene, inThreads, inTicks, inWarmup);
	for (uint i = 1; i < inReps; ++i)
	{
		BenchResult r = RunScene(inScene, inThreads, inTicks, inWarmup);
		if (r.mHash != best.mHash)
			std::printf("  [!! %s: Hash schwankt zwischen zwei identischen Laeufen — Z1 verletzt]\n", inScene.mName);
		if (r.mMsPerTick < best.mMsPerTick) best.mMsPerTick = r.mMsPerTick;
	}
	return best;
}

// ------------------------------------------------------------------ Baseline-Datei
// # talos-baseline v2 ticks=60 warmup=10 threads=1 reps=2 cores=4
// <szene> <ms seriell> <ms parallel> <state-hash>
struct BaselineEntry { double mSerial, mParallel; uint64 mHash; };
struct Baseline
{
	uint mTicks = 400, mWarmup = 60, mThreads = 0, mReps = 1, mCores = 0;
	std::map<std::string, BaselineEntry> mEntries;
	bool mValid = false;
};

static Baseline ReadBaseline(const char *inPath)
{
	Baseline b;
	std::FILE *f = std::fopen(inPath, "rb");
	if (f == nullptr) return b;
	char line[512];
	while (std::fgets(line, sizeof(line), f) != nullptr)
	{
		if (line[0] == '#')
		{
			const char *p;
			if ((p = std::strstr(line, "ticks=")) != nullptr)   b.mTicks   = (uint)std::atoi(p + 6);
			if ((p = std::strstr(line, "warmup=")) != nullptr)  b.mWarmup  = (uint)std::atoi(p + 7);
			if ((p = std::strstr(line, "threads=")) != nullptr) b.mThreads = (uint)std::atoi(p + 8);
			if ((p = std::strstr(line, "reps=")) != nullptr)    b.mReps    = (uint)std::atoi(p + 5);
			if ((p = std::strstr(line, "cores=")) != nullptr)   b.mCores   = (uint)std::atoi(p + 6);
			continue;
		}
		char name[64]; double s = 0, par = 0; unsigned long long h = 0;
		if (std::sscanf(line, "%63s %lf %lf %llx", name, &s, &par, &h) == 4)
			b.mEntries[name] = { s, par, (uint64)h };
	}
	std::fclose(f);
	b.mValid = !b.mEntries.empty();
	return b;
}

int main(int argc, char **argv)
{
	const char *only = nullptr;
	const char *write_path = nullptr;
	const char *check_path = nullptr;
	int fixed_threads = -1;
	int cli_ticks = -1, cli_warmup = -1, cli_reps = -1;
	double tol = 0.25;

	for (int i = 1; i < argc; ++i)
	{
		if (std::strcmp(argv[i], "--scene") == 0 && i + 1 < argc) only = argv[++i];
		else if (std::strcmp(argv[i], "--threads") == 0 && i + 1 < argc) fixed_threads = std::atoi(argv[++i]);
		else if (std::strcmp(argv[i], "--ticks") == 0 && i + 1 < argc) cli_ticks = std::atoi(argv[++i]);
		else if (std::strcmp(argv[i], "--warmup") == 0 && i + 1 < argc) cli_warmup = std::atoi(argv[++i]);
		else if (std::strcmp(argv[i], "--reps") == 0 && i + 1 < argc) cli_reps = std::atoi(argv[++i]);
		else if (std::strcmp(argv[i], "--tol") == 0 && i + 1 < argc) tol = std::atof(argv[++i]);
		else if (std::strcmp(argv[i], "--write") == 0 && i + 1 < argc) write_path = argv[++i];
		else if (std::strcmp(argv[i], "--check") == 0 && i + 1 < argc) check_path = argv[++i];
		// Rueckwaertskompatibel: --baseline schreibt, wenn die Datei fehlt, sonst prueft es.
		else if (std::strcmp(argv[i], "--baseline") == 0 && i + 1 < argc)
		{
			const char *p = argv[++i];
			std::FILE *f = std::fopen(p, "rb");
			if (f != nullptr) { std::fclose(f); check_path = p; } else write_path = p;
		}
		else { std::printf("Unbekannte Option: %s\n", argv[i]); return 2; }
	}

	uint hw = (uint)std::thread::hardware_concurrency();
	if (hw == 0) hw = 1;

	Baseline base;
	if (check_path != nullptr)
	{
		base = ReadBaseline(check_path);
		if (!base.mValid) { std::printf("Baseline %s fehlt oder ist leer — erst mit --write anlegen.\n", check_path); return 2; }
	}

	// Reihenfolge: CLI schlaegt Baseline schlaegt Default. Beim --check MUESSEN
	// Tickzahl und Warmup aus der Baseline kommen, sonst sind die Hashes fremd.
	uint ticks  = cli_ticks  > 0 ? (uint)cli_ticks  : (check_path ? base.mTicks  : 0);
	uint warmup = cli_warmup >= 0 ? (uint)cli_warmup : (check_path ? base.mWarmup : 60);
	uint reps   = cli_reps   > 0 ? (uint)cli_reps   : (check_path ? base.mReps   : 1);
	uint threads = fixed_threads > 0 ? (uint)fixed_threads
	             : (check_path && base.mThreads > 0 ? base.mThreads : hw);

	std::printf("TALOS Benchmark — %u Kerne erkannt, %u Threads, Warmup %u, Reps %u\n", hw, threads, warmup, reps);
	if (check_path != nullptr && base.mCores != 0 && base.mCores != hw)
		std::printf("  [Hinweis] Baseline stammt von einer Maschine mit %u Kernen — Zeiten sind nur bedingt vergleichbar.\n", base.mCores);
	std::printf("%-9s %7s %9s %9s %9s  %s\n", "Szene", "Bodies", "seriell", "parallel", "Speedup", "Beschreibung");

	std::string report;
	int failures = 0, missing = 0;
	std::string detail;

	for (const Scene &s : kScenes)
	{
		if (only != nullptr && std::strcmp(only, s.mName) != 0) continue;
		uint t = ticks > 0 ? ticks : s.mTicks;
		BenchResult r1 = RunBest(s, 1, t, warmup, reps);
		BenchResult rn = threads > 1 ? RunBest(s, threads, t, warmup, reps) : r1;
		double speedup = rn.mMsPerTick > 0.0 ? r1.mMsPerTick / rn.mMsPerTick : 0.0;
		bool det = r1.mHash == rn.mHash;
		std::printf("%-9s %7u %8.3fms %8.3fms %8.2fx  %s%s\n", s.mName, r1.mBodies,
			r1.mMsPerTick, rn.mMsPerTick, speedup, s.mWhat,
			det ? "" : "  [!! HASH SERIELL != PARALLEL]");
		if (!det) { ++failures; detail += std::string("  ") + s.mName + ": State-Hash seriell != parallel (Z1)\n"; }

		char line[256];
		std::snprintf(line, sizeof(line), "%s %.4f %.4f %016llx\n", s.mName, r1.mMsPerTick, rn.mMsPerTick,
			(unsigned long long)r1.mHash);
		report += line;

		if (check_path != nullptr)
		{
			auto it = base.mEntries.find(s.mName);
			if (it == base.mEntries.end()) { ++missing; detail += std::string("  ") + s.mName + ": in der Baseline nicht enthalten\n"; continue; }
			const BaselineEntry &e = it->second;
			if (e.mHash != r1.mHash)
			{
				++failures;
				char b2[256];
				std::snprintf(b2, sizeof(b2), "  %s: State-Hash %016llx statt %016llx — VERHALTEN GEAENDERT\n",
					s.mName, (unsigned long long)r1.mHash, (unsigned long long)e.mHash);
				detail += b2;
			}
			double rel = e.mSerial > 0.0 ? (r1.mMsPerTick - e.mSerial) / e.mSerial : 0.0;
			char b3[256];
			if (rel > tol)
			{
				++failures;
				std::snprintf(b3, sizeof(b3), "  %s: %.3f ms statt %.3f ms = %+.1f %% — ueber der Toleranz von %.0f %%\n",
					s.mName, r1.mMsPerTick, e.mSerial, rel * 100.0, tol * 100.0);
				detail += b3;
			}
			else
			{
				std::snprintf(b3, sizeof(b3), "  %s: %.3f ms vs %.3f ms = %+.1f %%%s\n", s.mName, r1.mMsPerTick,
					e.mSerial, rel * 100.0, rel < -0.20 ? "   (deutlich schneller — Baseline erneuern)" : "");
				detail += b3;
			}
		}
	}

	if (write_path != nullptr)
	{
		std::FILE *f = std::fopen(write_path, "wb");
		if (f == nullptr) { std::printf("Baseline %s nicht schreibbar\n", write_path); return 2; }
		char head[256];
		std::snprintf(head, sizeof(head), "# talos-baseline v2 ticks=%u warmup=%u threads=%u reps=%u cores=%u\n",
			ticks > 0 ? ticks : kScenes[0].mTicks, warmup, threads, reps, hw);
		std::fwrite(head, 1, std::strlen(head), f);
		std::fwrite(report.data(), 1, report.size(), f);
		std::fclose(f);
		std::printf("\nBaseline geschrieben: %s\n", write_path);
	}

	if (check_path != nullptr)
	{
		std::printf("\n--- Perf-Regression gegen %s (Toleranz %.0f %%) ---\n%s", check_path, tol * 100.0, detail.c_str());
		if (missing > 0) std::printf("  %d Szene(n) fehlen in der Baseline.\n", missing);
		if (failures == 0) std::printf("ERGEBNIS: keine Regression.\n");
		else std::printf("ERGEBNIS: %d Regression(en).\n", failures);
		return failures == 0 ? 0 : 1;
	}
	return failures == 0 ? 0 : 1;
}
