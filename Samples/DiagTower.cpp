// Diagnose-Sample: wann und wie kippt der 30-Block-Turm?
// Alle Solver-Parameter per Umgebungsvariable, damit sich Hypothesen sweepen lassen.
#include "../Tal/Physics/PhysicsSystem.h"
#include "../Tal/Collision/Shape/ConvexShapes.h"
#include "../Tal/Collision/Shape/SimpleShapes.h"
#include <cstdio>
#include <cstdlib>
#include <vector>

using namespace Talos;

enum Layers : ObjectLayer { LAYER_STATIC = 0, LAYER_MOVING = 1 };
class LayerPairFilter final : public ObjectLayerPairFilter {
public: bool ShouldCollide(ObjectLayer a, ObjectLayer b) const override { return a == LAYER_MOVING || b == LAYER_MOVING; } };
class BPFilter final : public ObjectVsBroadPhaseLayerFilter {
public: bool ShouldCollide(ObjectLayer a, BroadPhaseLayer b) const override { return a == LAYER_MOVING || b == BroadPhaseLayers::DYNAMIC; } };

static float EnvF(const char *k, float d) { const char *v = getenv(k); return v ? (float)atof(v) : d; }
static int   EnvI(const char *k, int d)   { const char *v = getenv(k); return v ? atoi(v) : d; }

int main(int argc, char **argv)
{
	int n = argc > 1 ? atoi(argv[1]) : 30;
	int ticks = argc > 2 ? atoi(argv[2]) : 3600;
	int quiet = EnvI("QUIET", 0);
	LayerPairFilter lf; BPFilter bf;
	PhysicsSystem sys; sys.Init(4096, &bf, &lf);
	JobSystemSingleThreaded jobs; TempAllocatorImpl temp(8 * 1024 * 1024);

	PhysicsSettings &st = sys.GetPhysicsSettings();
	st.mNumSubSteps            = (uint)EnvI("SUBSTEPS", (int)st.mNumSubSteps);
	st.mNumVelocityIterations  = (uint)EnvI("VELIT",    (int)st.mNumVelocityIterations);
	st.mNumRelaxIterations     = (uint)EnvI("RELAXIT",  (int)st.mNumRelaxIterations);
	st.mNumPositionIterations  = (uint)EnvI("POSIT",    (int)st.mNumPositionIterations);
	st.mBaumgarte              = EnvF("BAUMGARTE",      st.mBaumgarte);
	st.mContactHertz           = EnvF("HERTZ",          st.mContactHertz);
	st.mContactDampingRatio    = EnvF("DAMPRATIO",      st.mContactDampingRatio);
	st.mLinearSlop             = EnvF("SLOP",           st.mLinearSlop);
	st.mAllowSleeping          = EnvI("SLEEP", 1) != 0;
	st.mUseWarmStarting        = EnvI("WARM", 1) != 0;
	st.mApplyGyroscopicForce   = EnvI("GYRO", 1) != 0;
	st.mUseRollingFriction     = EnvI("ROLLFRIC", 1) != 0;
	st.mUseSpinFriction        = EnvI("SPINFRIC", 1) != 0;
	st.mUseStaticKineticFriction = EnvI("SKFRIC", 1) != 0;
	st.mUseFrictionAnchors     = EnvI("FANCHOR", 1) != 0;
	st.mJacobiManifold         = EnvI("JACOBI", 1) != 0;
	st.mTangentMassMode        = (uint)EnvI("TMMODE", (int)st.mTangentMassMode);
	st.mStiffStaticContacts    = EnvI("STIFFSTATIC", 1) != 0;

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

	if (!quiet) std::printf("tick |  max|dy| (idx) | max r_xy (idx) | max |v| | aktiv\n");
	int collapse_tick = -1;
	float last_mdy = 0, last_mr = 0, last_mv = 0;
	for (int t = 0; t <= ticks; ++t)
	{
		int ivl = EnvI("IVL", 60); bool report = (t % ivl == 0) || (!quiet && t < 10);
		if (report)
		{
			float mdy = 0, mr = 0, mv = 0; int idy = -1, ir = -1; uint act = 0;
			for (int i = 0; i < n; ++i)
			{
				const Body *b = sys.TryGetBody(ids[i]);
				float dy = Abs((float)b->GetPosition().y - (0.25f + i * 0.5f));
				float r = Vec3((float)b->GetPosition().x, 0, (float)b->GetPosition().z).Length();
				float v = b->GetLinearVelocity().Length();
				if (dy > mdy) { mdy = dy; idy = i; }
				if (r > mr) { mr = r; ir = i; }
				if (v > mv) mv = v;
				if (b->IsActive()) ++act;
			}
			last_mdy = mdy; last_mr = mr; last_mv = mv;
			// Energie- und Impulsbilanz: waechst sie ohne aeussere Anregung, spritzt der Solver Energie ein.
			double ekin = 0, epot = 0; Vec3 psum = Vec3::sZero();
			for (int i = 0; i < n; ++i)
			{
				const Body *b = sys.TryGetBody(ids[i]);
				const MotionProperties *mp = b->GetMotionProperties();
				float m = 1.0f / mp->mInvMass;
				ekin += 0.5 * m * b->GetLinearVelocity().LengthSq();
				Vec3 w = b->GetAngularVelocity();
				ekin += 0.5 * w.Dot(mp->MultiplyWorldSpaceInverseInertiaByVector(b->GetRotation(), w).LengthSq() > 0 ? w : w);
				epot += m * 9.81 * (double)b->GetPosition().y;
				psum += b->GetLinearVelocity() * m;
			}
			if (!quiet) std::printf("      Ekin=%.6f Epot=%.4f |p_xz|=%.6e\n", ekin, epot, (double)Vec3(psum.x,0,psum.z).Length());
			if (!quiet)
				std::printf("%4d | %8.5f (%2d) | %8.5f (%2d) | %7.4f | %u\n", t, (double)mdy, idy, (double)mr, ir, (double)mv, act);
			if (mdy > 1.0f || mr > 1.0f) { collapse_tick = t; break; }
		}
		sys.Update(1.0f / 60.0f, 1, &temp, &jobs);
	}
	if (EnvI("PROFILE",0)) {
		std::printf("idx      x         z        y-dy     gap_zu_unten   |v|\n");
		for (int i = 0; i < n; ++i) {
			const Body *b = sys.TryGetBody(ids[i]);
			double below = (i == 0) ? 0.0 : (double)sys.TryGetBody(ids[i-1])->GetPosition().y;
			double gap = (i == 0) ? ((double)b->GetPosition().y - 0.25) : ((double)b->GetPosition().y - below - 0.5);
			std::printf("%3d %9.5f %9.5f %9.5f %12.6f %8.4f\n", i, (double)b->GetPosition().x, (double)b->GetPosition().z,
				(double)b->GetPosition().y - (0.25 + i*0.5), gap, (double)b->GetLinearVelocity().Length());
		}
	}
	std::printf("ERGEBNIS n=%d ticks=%d kollaps=%d max_dy=%.5f max_r=%.5f max_v=%.5f\n",
		n, ticks, collapse_tick, (double)last_mdy, (double)last_mr, (double)last_mv);
	return collapse_tick >= 0 ? 1 : 0;
}
