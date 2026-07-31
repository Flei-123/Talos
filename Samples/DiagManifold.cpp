// A7: Warum kippt ein Turm ohne Sleeping nach 9-13 s aus dem Stand?
//
// These (Justin): Der Turm senkt sich langsam weiter. Irgendwann ueberschreitet
// ein Kontaktpunkt die speculativeDistance und faellt aus dem Manifold. Damit
// geht EINSEITIG der Warm-Start-Impuls verloren -> Kippmoment.
//
// Test: Manifold-Punktzahl und Feature-IDs PRO TICK mitschreiben, den Sprung-Tick
// isolieren, Punktzahl davor/danach vergleichen. Springt sie 4->3, ist es bewiesen.
#include "../Tal/Physics/PhysicsSystem.h"
#include "../Tal/Collision/Shape/ConvexShapes.h"
#include "../Tal/Collision/Shape/SimpleShapes.h"
#include <cstdio>
#include <cstdlib>
#include <vector>
#include <map>

using namespace Talos;
enum Layers : ObjectLayer { LAYER_STATIC = 0, LAYER_MOVING = 1 };
class LayerPairFilter final : public ObjectLayerPairFilter {
public: bool ShouldCollide(ObjectLayer a, ObjectLayer b) const override { return a == LAYER_MOVING || b == LAYER_MOVING; } };
class BPFilter final : public ObjectVsBroadPhaseLayerFilter {
public: bool ShouldCollide(ObjectLayer a, BroadPhaseLayer b) const override { return a == LAYER_MOVING || b == BroadPhaseLayers::DYNAMIC; } };
static float EnvF(const char *k, float d) { const char *v = getenv(k); return v ? (float)atof(v) : d; }
static int   EnvI(const char *k, int d)   { const char *v = getenv(k); return v ? atoi(v) : d; }

struct PairState
{
	uint32 mNumPoints = 0;
	uint32 mFeatureIDs[4] = { 0, 0, 0, 0 };
	float  mMinSeparation = 0.0f;
	float  mMaxSeparation = 0.0f;
	float  mNormalImpulseSum = 0.0f;
	Vec3   mAnchors[4];
	float  mSeparations[4] = { 0, 0, 0, 0 };
	float  mImpulses[4] = { 0, 0, 0, 0 };
};

int main(int argc, char **argv)
{
	int n = argc > 1 ? atoi(argv[1]) : 30;
	int ticks = argc > 2 ? atoi(argv[2]) : 1200;

	LayerPairFilter lf; BPFilter bf;
	PhysicsSystem sys; sys.Init(4096, &bf, &lf);
	JobSystemSingleThreaded jobs; TempAllocatorImpl temp(16 * 1024 * 1024);
	PhysicsSettings &st = sys.GetPhysicsSettings();
	st.mAllowSleeping = EnvI("SLEEP", 0) != 0;         // A7 tritt nur OHNE Sleeping auf
	st.mNumSubSteps   = (uint)EnvI("SUBSTEPS", (int)st.mNumSubSteps);
	st.mContactHertz  = EnvF("HERTZ", st.mContactHertz);
	st.mSpeculativeContactDistance = EnvF("SPECDIST", st.mSpeculativeContactDistance);

	BodyCreationSettings g(new BoxShape(Vec3(50.0f, 0.5f, 50.0f)), RVec3(0, -0.5f, 0), Quat::sIdentity(), EMotionType::Static, LAYER_STATIC);
	g.mFriction = 0.6f;
	sys.CreateAndAddBody(g, false);
	std::vector<BodyID> ids;
	for (int i = 0; i < n; ++i)
	{
		BodyCreationSettings s(new BoxShape(Vec3(0.5f, 0.25f, 0.5f)), RVec3(0, 0.25f + i * 0.5f, 0), Quat::sIdentity(), EMotionType::Dynamic, LAYER_MOVING);
		s.mFriction = 0.6f; s.mLinearDamping = 0.0f; s.mAngularDamping = 0.0f;
		ids.push_back(sys.CreateAndAddBody(s));
	}

	std::map<uint64, PairState> prev;
	float prev_v = 0.0f;
	int reported = 0;

	std::printf("A7-Diagnose: n=%d, Sleeping=%s, Substeps=%u, hertz=%.1f, specDist=%.4f\n",
		n, st.mAllowSleeping ? "an" : "AUS", st.mNumSubSteps, (double)st.mContactHertz, (double)st.mSpeculativeContactDistance);
	std::printf("tick |   max|v|  | Paare | Punkte | WS-Miss | Ereignis\n");

	for (int t = 0; t <= ticks; ++t)
	{
		sys.Update(1.0f / 60.0f, 1, &temp, &jobs);

		// aktuellen Manifold-Zustand pro Body-Paar einsammeln
		std::map<uint64, PairState> cur;
		const std::vector<ContactConstraint> &cc = sys.GetContactConstraints();
		for (const ContactConstraint &c : cc)
		{
			uint64 key = ((uint64)c.mBody1->GetID().GetIndexAndSequenceNumber() << 32)
			           | (uint64)c.mBody2->GetID().GetIndexAndSequenceNumber();
			PairState ps;
			ps.mNumPoints = c.mNumPoints;
			ps.mMinSeparation = 1.0e30f; ps.mMaxSeparation = -1.0e30f;
			for (uint i = 0; i < c.mNumPoints && i < 4; ++i)
			{
				ps.mFeatureIDs[i] = c.mPoints[i].mFeatureID;
				ps.mMinSeparation = Min(ps.mMinSeparation, c.mPoints[i].mSeparation);
				ps.mMaxSeparation = Max(ps.mMaxSeparation, c.mPoints[i].mSeparation);
				ps.mNormalImpulseSum += c.mPoints[i].mNormalImpulse;
				ps.mAnchors[i] = c.mPoints[i].mLocalAnchor1;
				ps.mSeparations[i] = c.mPoints[i].mSeparation;
				ps.mImpulses[i] = c.mPoints[i].mNormalImpulse;
			}
			cur[key] = ps;
		}

		float mv = 0.0f;
		for (BodyID id : ids) mv = Max(mv, sys.TryGetBody(id)->GetLinearVelocity().Length());

		// --- Ereignisse melden
		int warmup = EnvI("WARMUP", 240);          // Einschwingen ueberspringen
		bool jump = t > warmup && mv > 3.0f * Max(prev_v, 1.0e-8f) && mv > 0.004f;
		uint32 total_points = 0;
		for (const auto &e : cur) total_points += e.second.mNumPoints;

		static uint first_miss_tick = 0;
		if (sys.GetNumWarmStartMisses() > 0 && first_miss_tick == 0 && t > 5)
		{
			first_miss_tick = (uint)t;
			std::printf("%4d | %9.6f | %5zu | %6u | %7u | ERSTER WARM-START-FEHLSCHLAG (%u gerettet, groesster Restabstand %.5f m)\n",
				t, (double)mv, cur.size(), total_points, sys.GetNumWarmStartMisses(), sys.GetNumWarmStartRecovered(), (double)sys.GetWorstWarmStartDistance());
		}
		if (jump && reported < 12)
		{
			std::printf("%4d | %9.6f | %5zu | %6u | %7u | GESCHWINDIGKEITSSPRUNG (vorher %.6f), %u/%u Warm-Start-Treffer\n",
				t, (double)mv, cur.size(), total_points, sys.GetNumWarmStartMisses(), (double)prev_v,
				sys.GetNumWarmStartMatches(), sys.GetNumWarmStartMatches() + sys.GetNumWarmStartMisses());
			// genau hier: was hat sich am Manifold geaendert?
			for (const auto &e : cur)
			{
				auto it = prev.find(e.first);
				if (it == prev.end()) { std::printf("        + Paar %llx NEU mit %u Punkten\n", (unsigned long long)e.first, e.second.mNumPoints); continue; }
				if (it->second.mNumPoints != e.second.mNumPoints)
					std::printf("        ! Paar %llx Punktzahl %u -> %u  (sep min %.6f max %.6f, spec %.4f)\n",
						(unsigned long long)e.first, it->second.mNumPoints, e.second.mNumPoints,
						(double)e.second.mMinSeparation, (double)e.second.mMaxSeparation,
						(double)st.mSpeculativeContactDistance);
				else
				{
					bool feat = false;
					for (uint i = 0; i < e.second.mNumPoints && i < 4; ++i)
						if (it->second.mFeatureIDs[i] != e.second.mFeatureIDs[i]) feat = true;
					if (feat)
					{
						std::printf("        ~ Paar %llx Feature-IDs gewechselt (%u Punkte):\n", (unsigned long long)e.first, e.second.mNumPoints);
						std::printf("            vorher ");
						for (uint i = 0; i < it->second.mNumPoints && i < 4; ++i) std::printf("%08x ", it->second.mFeatureIDs[i]);
						std::printf("\n            jetzt  ");
						for (uint i = 0; i < e.second.mNumPoints && i < 4; ++i) std::printf("%08x ", e.second.mFeatureIDs[i]);
						std::printf("\n            Warm-Start-Impuls vorher %.4f, jetzt %.4f\n",
							(double)it->second.mNormalImpulseSum, (double)e.second.mNormalImpulseSum);
						std::printf("            Anker VORHER:\n");
						for (uint i = 0; i < it->second.mNumPoints && i < 4; ++i)
							std::printf("              [%u] id=%08x  r=(%+.5f %+.5f %+.5f)  sep=%+.6f  P=%.3f\n", i,
								it->second.mFeatureIDs[i], (double)it->second.mAnchors[i].x, (double)it->second.mAnchors[i].y,
								(double)it->second.mAnchors[i].z, (double)it->second.mSeparations[i], (double)it->second.mImpulses[i]);
						std::printf("            Anker JETZT:\n");
						for (uint i = 0; i < e.second.mNumPoints && i < 4; ++i)
							std::printf("              [%u] id=%08x  r=(%+.5f %+.5f %+.5f)  sep=%+.6f  P=%.3f\n", i,
								e.second.mFeatureIDs[i], (double)e.second.mAnchors[i].x, (double)e.second.mAnchors[i].y,
								(double)e.second.mAnchors[i].z, (double)e.second.mSeparations[i], (double)e.second.mImpulses[i]);
					}
				}
			}
			for (const auto &e : prev)
				if (cur.find(e.first) == cur.end())
					std::printf("        - Paar %llx WEG (hatte %u Punkte, sep min %.6f)\n",
						(unsigned long long)e.first, e.second.mNumPoints, (double)e.second.mMinSeparation);
			++reported;
		}
		else if (t % 60 == 0)
		{
			// Trend: kleinste und groesste Separation im ganzen Turm
			float smin = 1.0e30f, smax = -1.0e30f;
			for (const auto &e : cur) { smin = Min(smin, e.second.mMinSeparation); smax = Max(smax, e.second.mMaxSeparation); }
			std::printf("%4d | %9.6f | %5zu | %6u | %7u | sep [%.6f .. %.6f]\n", t, (double)mv, cur.size(), total_points,
				sys.GetNumWarmStartMisses(), (double)smin, (double)smax);
		}

		prev = cur;
		prev_v = mv;
		if (t > warmup && mv > 1.0f) { std::printf("ABBRUCH: Turm kippt bei tick %d\n", t); break; }
	}
	return 0;
}
