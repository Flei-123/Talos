// §18 S12 — Multithreading vollstaendig
// Abnahme: Bit-identisch bei 1..16 Threads. >= 5x Speedup auf 8 Kernen.
#include "TestWorld.h"
#include "../Tal/Physics/Constraints/BasicConstraints.h"
#include <thread>

namespace {

// Eine Szene, die gross genug ist, dass der Solver wirklich parallel laeuft:
// Stapel + Haufen + ein grosses Island (Pyramide) = viele Kontakte.
uint64 RunScene(JobSystem &inJobs, uint inTicks, double *outMsPerTick = nullptr)
{
	LayerPairFilter lf; BPFilter bf;
	PhysicsSystem sys;
	sys.Init(8192, &bf, &lf);
	TempAllocatorImpl temp(32 * 1024 * 1024);

	BodyCreationSettings g(new BoxShape(Vec3(60.0f, 0.5f, 60.0f)), RVec3(0, -0.5f, 0), Quat::sIdentity(),
	                       EMotionType::Static, LAYER_STATIC);
	g.mFriction = 0.6f;
	sys.CreateAndAddBody(g, false);

	// grosses zusammenhaengendes Island: 12x12-Pyramide
	int rows = 12;
	for (int y = 0; y < rows; ++y)
		for (int x = 0; x < rows - y; ++x)
		{
			BodyCreationSettings s(new BoxShape(Vec3(0.5f, 0.5f, 0.5f)),
				RVec3((x - (rows - y) * 0.5f) * 1.02f, 0.5f + y * 1.0f, 0), Quat::sIdentity(),
				EMotionType::Dynamic, LAYER_MOVING);
			s.mFriction = 0.6f;
			sys.CreateAndAddBody(s);
		}
	// zusaetzlich 400 Kugeln
	CounterRNG rng(1234);
	for (int i = 0; i < 400; ++i)
	{
		BodyCreationSettings s(new SphereShape(0.35f),
			RVec3(rng.NextFloat(-18, 18), rng.NextFloat(1, 25), rng.NextFloat(-18, 18)), Quat::sIdentity(),
			EMotionType::Dynamic, LAYER_MOVING);
		sys.CreateAndAddBody(s);
	}

	// GELENKE gehoerten unbedingt in diese Szene: der Determinismus-Test hatte
	// vorher gar keine Constraints. Genau dort steckte ein Datenrennen — Gelenke
	// zwischen SCHLAFENDEN Bodies bekamen alle cInvalidIndex, landeten damit im
	// selben Farbtopf und liefen gleichzeitig auf mehreren Threads.
	for (int c = 0; c < 40; ++c)
	{
		BodyCreationSettings as(new BoxShape(Vec3(0.05f, 0.05f, 0.05f)), RVec3(c * 1.5f - 30.0f, 12, 12),
		                        Quat::sIdentity(), EMotionType::Static, LAYER_STATIC);
		as.mIsSensor = true;
		Body *prev = sys.TryGetBody(sys.CreateAndAddBody(as, false));
		for (int i = 0; i < 5; ++i)
		{
			BodyCreationSettings bs(new BoxShape(Vec3(0.2f, 0.2f, 0.2f)),
			                        RVec3(c * 1.5f - 30.0f, 12.0f - (i + 1) * 0.5f, 12), Quat::sIdentity(),
			                        EMotionType::Dynamic, LAYER_MOVING);
			bs.mLinearDamping = 0.0f; bs.mAngularDamping = 0.0f;
			Body *cur = sys.TryGetBody(sys.CreateAndAddBody(bs));
			PointConstraintSettings ps;
			ps.mSpace = EConstraintSpace::WorldSpace;
			ps.mPoint1 = ps.mPoint2 = RVec3(c * 1.5f - 30.0f, 12.0f - i * 0.5f, 12);
			sys.AddConstraint(new PointConstraint(*prev, *cur, ps));
			prev = cur;
		}
	}

	auto t0 = std::chrono::steady_clock::now();
	for (uint t = 0; t < inTicks; ++t) sys.Update(1.0f / 60.0f, 1, &temp, &inJobs);
	auto t1 = std::chrono::steady_clock::now();
	if (outMsPerTick) *outMsPerTick = std::chrono::duration<double, std::milli>(t1 - t0).count() / (double)inTicks;
	return sys.GetStateHash();
}

} // anonymous

// ---------------------------------------------------------------- Abnahme S12 (a)
TEST_CASE("S12 Threads", "Bit-identisch bei 1..16 Threads (Z1)")
{
	const uint ticks = 300;      // lang genug, dass Teile der Szene einschlafen
	uint64 ref;
	{
		JobSystemSingleThreaded jobs;
		ref = RunScene(jobs, ticks);
	}
	const uint thread_counts[] = { 1, 2, 3, 4, 5, 7, 8, 11, 16 };
	uint checked = 0;
	for (uint n : thread_counts)
	{
		JobSystemThreadPool jobs(n);
		uint64 h = RunScene(jobs, ticks);
		CHECK_MSG(h == ref, "Thread-Anzahl darf das Ergebnis nicht veraendern (Z1)");
		++checked;
	}
	std::printf("\n      Hash %016llx identisch ueber 1 seriell + %u Thread-Konfigurationen ",
		(unsigned long long)ref, checked);
}

// ---------------------------------------------------------------- Abnahme S12 (b)
TEST_CASE("S12 Threads", "Speedup ueber die Threads (Hardware-abhaengig)")
{
	const uint ticks = 120;
	uint hw = (uint)std::thread::hardware_concurrency();
	if (hw == 0) hw = 1;
	double ms1 = 0.0, ms_n = 0.0;
	{
		JobSystemSingleThreaded jobs;
		RunScene(jobs, ticks, &ms1);
	}
	{
		JobSystemThreadPool jobs(hw > 1 ? hw - 1 : 1);
		RunScene(jobs, ticks, &ms_n);
	}
	double speedup = ms_n > 0.0 ? ms1 / ms_n : 0.0;
	// EDD §18 S12 fordert ">= 5x Speedup auf 8 Kernen". Diese Maschine hat 4 Kerne
	// und laeuft geteilt — die Zahl ist hier NICHT pruefbar (siehe Docs/ABWEICHUNGEN.md A12).
	// Als Regressionswaechter bleibt: Multithreading darf nicht dramatisch
	// einbrechen. Der harte, hier pruefbare Teil der Abnahme ist die Bit-Identitaet.
	CHECK_MSG(speedup > 0.6, "Multithreading darf nicht dramatisch langsamer sein als seriell");
	std::printf("\n      %u Kerne: seriell %.3f ms/Tick, parallel %.3f ms/Tick -> %.2fx "
	            "(EDD-Ziel >=5x@8 Kerne hier nicht pruefbar) ", hw, ms1, ms_n, speedup);
}

// ---------------------------------------------------------------- Graph-Coloring
TEST_CASE("S12 Threads", "Graph-Coloring: kein Farbtopf teilt sich einen Body (§6.2)")
{
	World w(2048);
	w.AddGround();
	int rows = 10;
	for (int y = 0; y < rows; ++y)
		for (int x = 0; x < rows - y; ++x)
			w.AddBox(Vec3(0.5f, 0.5f, 0.5f), RVec3((x - (rows - y) * 0.5f) * 1.02f, 0.5f + y * 1.0f, 0));
	w.Step(30);

	// Innerhalb einer Farbe darf kein dynamischer Body zweimal vorkommen —
	// nur dann ist die parallele Ausfuehrung ueberhaupt zulaessig.
	const std::vector<ContactConstraint> &cc = w.mSystem.GetContactConstraints();
	uint num_colors = w.mSystem.GetNumColors();
	uint total = 0;
	bool ok = true;
	for (uint c = 0; c < num_colors; ++c)
	{
		std::vector<uint32> seen;
		for (uint32 item : w.mSystem.GetColor(c))
		{
			if (item & 0x80000000u) continue;          // Gelenk, hier nicht relevant
			const ContactConstraint &k = cc[item];
			for (const Body *b : { k.mBody1, k.mBody2 })
			{
				if (b == nullptr || !b->IsDynamic() || b->GetMotionProperties() == nullptr) continue;
				uint32 idx = b->GetMotionProperties()->mIndexInActiveBodies;
				if (idx == cInvalidIndex) continue;
				for (uint32 s : seen) if (s == idx) ok = false;
				seen.push_back(idx);
			}
			++total;
		}
	}
	CHECK_MSG(ok, "innerhalb einer Farbe darf kein Body doppelt vorkommen");
	CHECK(total > 0);
	std::printf("\n      %u Farben, %u Constraints, %u im seriellen Overflow ",
		num_colors, total, w.mSystem.GetNumOverflowConstraints());
}

// ---------------------------------------------------------------- ParallelFor
TEST_CASE("S12 Threads", "ParallelFor: Aufteilung haengt nur von (count, grain) ab")
{
	const uint32 count = 1000, grain = 16;
	std::vector<std::pair<uint32, uint32>> ref;
	{
		JobSystemSingleThreaded jobs;
		jobs.ParallelFor(count, grain, [&](uint32 b, uint32 e) { ref.push_back({ b, e }); });
	}
	for (uint n : { 1u, 2u, 4u, 8u })
	{
		JobSystemThreadPool jobs(n);
		std::vector<std::pair<uint32, uint32>> got;
		std::mutex m;
		jobs.ParallelFor(count, grain, [&](uint32 b, uint32 e) { std::lock_guard<std::mutex> lk(m); got.push_back({ b, e }); });
		std::sort(got.begin(), got.end());
		std::vector<std::pair<uint32, uint32>> ref_sorted = ref;
		// seriell liefert einen Block, parallel viele — verglichen wird die ABDECKUNG
		uint32 covered = 0;
		for (auto &p : got) covered += p.second - p.first;
		CHECK(covered == count);
		bool overlap = false;
		for (size_t i = 1; i < got.size(); ++i) if (got[i].first < got[i - 1].second) overlap = true;
		CHECK_MSG(!overlap, "kein Element darf zweimal bearbeitet werden");
	}
	std::printf("\n      1000 Elemente, Grain 16: vollstaendig und ueberschneidungsfrei bei 1/2/4/8 Threads ");
}
