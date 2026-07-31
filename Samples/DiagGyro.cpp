// A6: Gyroskopische Kraefte (§11.1, Dzhanibekov-Effekt).
//
// Freier Koerper, Traegheitsmomente 1 / 2 / 3, Anfangsdrall KNAPP NEBEN der
// mittleren Achse. Erwartung: periodisches Umklappen (Satz vom Tennisschlaeger).
// Passiert nichts, ist der implizite Pfad tot.
#include "../Tal/Physics/PhysicsSystem.h"
#include "../Tal/Collision/Shape/ConvexShapes.h"
#include "../Tal/Collision/Shape/SimpleShapes.h"
#include <cstdio>
#include <cstdlib>

using namespace Talos;
enum Layers : ObjectLayer { LAYER_STATIC = 0, LAYER_MOVING = 1 };
class LayerPairFilter final : public ObjectLayerPairFilter {
public: bool ShouldCollide(ObjectLayer, ObjectLayer) const override { return false; } };
class BPFilter final : public ObjectVsBroadPhaseLayerFilter {
public: bool ShouldCollide(ObjectLayer, BroadPhaseLayer) const override { return false; } };
static float EnvF(const char *k, float d) { const char *v = getenv(k); return v ? (float)atof(v) : d; }
static int   EnvI(const char *k, int d)   { const char *v = getenv(k); return v ? atoi(v) : d; }

int main(int argc, char **argv)
{
	int ticks = argc > 1 ? atoi(argv[1]) : 1800;
	LayerPairFilter lf; BPFilter bf;
	PhysicsSystem sys; sys.Init(16, &bf, &lf);
	JobSystemSingleThreaded jobs; TempAllocatorImpl temp(1 * 1024 * 1024);
	sys.SetGravity(Vec3::sZero());                       // freier Koerper
	PhysicsSettings &st = sys.GetPhysicsSettings();
	st.mAllowSleeping = false;
	st.mApplyGyroscopicForce = EnvI("GYRO", 1) != 0;
	st.mNumSubSteps = (uint)EnvI("SUBSTEPS", (int)st.mNumSubSteps);
	st.mNumGyroscopicIterations = (uint)EnvI("GYROIT", (int)st.mNumGyroscopicIterations);
	st.mConserveAngularMomentum = EnvI("CONSERVE", 1) != 0;

	BodyCreationSettings s(new BoxShape(Vec3(0.5f, 0.5f, 0.5f)), RVec3(0, 0, 0), Quat::sIdentity(),
	                       EMotionType::Dynamic, LAYER_MOVING);
	s.mLinearDamping = 0.0f; s.mAngularDamping = 0.0f;
	s.mAllowSleeping = false;
	s.mApplyGyroscopicForce = EnvI("GYRO", 1) != 0;
	s.mMaxAngularVelocity = 1000.0f;
	BodyID id = sys.CreateAndAddBody(s);
	Body *b = sys.TryGetBody(id);

	// Traegheitsmomente exakt 1 / 2 / 3 setzen -> mittlere Achse ist Y
	MotionProperties *mp = b->GetMotionProperties();
	mp->mInvMass = 1.0f;
	mp->mInvInertiaDiagonal = Vec3(1.0f / EnvF("IX", 1.0f), 1.0f / EnvF("IY", 2.0f), 1.0f / EnvF("IZ", 3.0f));
	mp->mInertiaRotation = Quat::sIdentity();

	// Drall knapp neben der mittleren Achse
	float eps = EnvF("EPS", 0.02f);
	b->SetAngularVelocity(Vec3(eps, EnvF("W", 5.0f), eps));

	std::printf("Dzhanibekov: I = (%.1f, %.1f, %.1f), w0 = (%.3f, %.3f, %.3f), Gyro=%s, Substeps=%u\n",
		(double)EnvF("IX", 1.0f), (double)EnvF("IY", 2.0f), (double)EnvF("IZ", 3.0f),
		(double)eps, (double)EnvF("W", 5.0f), (double)eps,
		st.mApplyGyroscopicForce ? "an" : "AUS", st.mNumSubSteps);
	std::printf("tick |    wx     |    wy     |    wz     |   |w|   |   E_rot   |   |L|\n");

	int flips = 0;
	float prev_wy = 0.0f;
	float E0 = 0.0f, L0 = 0.0f;
	for (int t = 0; t <= ticks; ++t)
	{
		Vec3 w = b->GetAngularVelocity();
		Vec3 wl = (b->GetRotation() * mp->mInertiaRotation).InverseRotate(w);
		Vec3 I(1.0f / mp->mInvInertiaDiagonal.x, 1.0f / mp->mInvInertiaDiagonal.y, 1.0f / mp->mInvInertiaDiagonal.z);
		Vec3 Ll = wl * I;
		float E = 0.5f * wl.Dot(Ll);
		float L = Ll.Length();
		if (t == 0) { E0 = E; L0 = L; }

		// Vorzeichenwechsel von wy im KOERPERSYSTEM = Umklappen
		// Umklappen = Vorzeichenwechsel des DAUERHAFTEN Vorzeichens, nicht der
		// Nulldurchgang selbst (dort ist |wy| naturgemaess klein).
		if (Abs(wl.y) > 0.5f * Abs(EnvF("W", 5.0f)))
		{
			float sgn = wl.y > 0.0f ? 1.0f : -1.0f;
			if (prev_wy != 0.0f && sgn != prev_wy) ++flips;
			prev_wy = sgn;
		}

		if (t % Max(1, EnvI("IVL", 60)) == 0)
			std::printf("%4d | %9.5f | %9.5f | %9.5f | %7.4f | %9.5f | %8.5f\n",
				t, (double)wl.x, (double)wl.y, (double)wl.z, (double)w.Length(), (double)E, (double)L);

		sys.Update(1.0f / 60.0f, 1, &temp, &jobs);
		b = sys.TryGetBody(id); mp = b->GetMotionProperties();
	}
	Vec3 wl = (b->GetRotation() * mp->mInertiaRotation).InverseRotate(b->GetAngularVelocity());
	Vec3 I(1.0f / mp->mInvInertiaDiagonal.x, 1.0f / mp->mInvInertiaDiagonal.y, 1.0f / mp->mInvInertiaDiagonal.z);
	Vec3 Ll = wl * I;
	float E = 0.5f * wl.Dot(Ll), L = Ll.Length();
	std::printf("ERGEBNIS flips=%d  E %.6f -> %.6f (%+.3f %%)  |L| %.6f -> %.6f (%+.3f %%)\n",
		flips, (double)E0, (double)E, 100.0 * (E / Max(E0, 1e-9f) - 1.0),
		(double)L0, (double)L, 100.0 * (L / Max(L0, 1e-9f) - 1.0));
	return 0;
}
