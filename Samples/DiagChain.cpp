// Diagnose: starre Kette aus FixedConstraints (S8-Abnahme) und Punkt-Kette (S4).
#include "../Tal/Physics/PhysicsSystem.h"
#include "../Tal/Physics/Constraints/BasicConstraints.h"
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
	int n = argc > 1 ? atoi(argv[1]) : 40;
	int ticks = argc > 2 ? atoi(argv[2]) : 300;
	int use_fixed = EnvI("FIXED", 1);

	LayerPairFilter lf; BPFilter bf;
	PhysicsSystem sys; sys.Init(2048, &bf, &lf);
	JobSystemSingleThreaded jobs; TempAllocatorImpl temp(16 * 1024 * 1024);
	PhysicsSettings &st = sys.GetPhysicsSettings();
	st.mAllowSleeping = EnvI("SLEEP", 0) != 0;
	st.mNumSubSteps           = (uint)EnvI("SUBSTEPS", (int)st.mNumSubSteps);
	st.mNumVelocityIterations = (uint)EnvI("VELIT",  (int)st.mNumVelocityIterations);
	st.mNumRelaxIterations    = (uint)EnvI("RELAXIT",(int)st.mNumRelaxIterations);
	st.mNumPositionIterations = (uint)EnvI("POSIT",  (int)st.mNumPositionIterations);
	st.mJointHertz            = EnvF("JOINTHZ", st.mJointHertz);
	st.mJointDampingRatio     = EnvF("JOINTZETA", st.mJointDampingRatio);

	BodyCreationSettings as(new BoxShape(Vec3(0.05f, 0.05f, 0.05f)), RVec3(0, 8, 0), Quat::sIdentity(), EMotionType::Static, LAYER_STATIC);
	as.mIsSensor = true;
	Body *prev = sys.TryGetBody(sys.CreateAndAddBody(as, false));

	std::vector<BodyID> ids;
	for (int i = 0; i < n; ++i)
	{
		RVec3 pos(0.5f * (i + 1), 8, 0);
		BodyCreationSettings bs(new BoxShape(Vec3(0.24f, 0.1f, 0.1f)), pos, Quat::sIdentity(), EMotionType::Dynamic, LAYER_MOVING);
		bs.mLinearDamping = 0.0f; bs.mAngularDamping = 0.0f;
		BodyID id = sys.CreateAndAddBody(bs);
		ids.push_back(id);
		Body *cur = sys.TryGetBody(id);
		if (use_fixed)
		{
			FixedConstraintSettings fs;
			sys.AddConstraint(new FixedConstraint(*prev, *cur, fs));
		}
		else
		{
			PointConstraintSettings ps;
			ps.mSpace = EConstraintSpace::WorldSpace;
			ps.mPoint1 = ps.mPoint2 = RVec3(0.5f * i + 0.25f, 8, 0);
			sys.AddConstraint(new PointConstraint(*prev, *cur, ps));
		}
		prev = cur;
	}

	std::printf("tick |  max_err  (idx) |  Spitze x,y      | max|v|\n");
	for (int t = 0; t <= ticks; ++t)
	{
		if (t % Max(1, EnvI("IVL", 30)) == 0)
		{
			float worst = 0; int iw = -1; float mv = 0;
			for (int i = 0; i < n; ++i)
			{
				const Body *b = sys.TryGetBody(ids[i]);
				Vec3 expect(0.5f * (i + 1), 8.0f, 0.0f);
				float e = (ToVec3(b->GetPosition()) - expect).Length();
				if (e > worst) { worst = e; iw = i; }
				mv = Max(mv, b->GetLinearVelocity().Length());
			}
			const Body *tip = sys.TryGetBody(ids[n - 1]);
			std::printf("%4d | %8.5f (%2d) | %7.3f %7.3f | %8.4f\n", t, (double)worst, iw,
				(double)tip->GetPosition().x, (double)tip->GetPosition().y, (double)mv);
			if (worst > 50.0f) { std::printf("EXPLODIERT bei tick %d\n", t); break; }
		}
		sys.Update(1.0f / 60.0f, 1, &temp, &jobs);
	}
	float worst = 0;
	for (int i = 0; i < n; ++i)
	{
		const Body *b = sys.TryGetBody(ids[i]);
		worst = Max(worst, (ToVec3(b->GetPosition()) - Vec3(0.5f * (i + 1), 8.0f, 0.0f)).Length());
	}
	std::printf("ERGEBNIS n=%d fixed=%d max_err=%.5f\n", n, use_fixed, (double)worst);
	return 0;
}
