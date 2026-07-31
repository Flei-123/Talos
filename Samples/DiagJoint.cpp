// Samples/DiagJoint.cpp — Minimalfall zu dem, was das Fuzzing (S15) gefunden hat:
// zwei dynamische Koerper, EIN Gelenk, sonst nichts. Kein Boden, keine Kontakte.
//
// Der Fuzzer meldete Explosionen (|v| > 10 * Clamp) schon in Tick 0, sobald
// Point-, Hinge- oder Fixed-Gelenke zwischen zufaelligen Koerperpaaren gesetzt
// werden — mit Standard-Solvereinstellungen und ohne extreme Massen. Hier wird
// der Fall isoliert und der ENTSCHEIDENDE Parameter durchgefahren: der Abstand
// der beiden Koerper (= Hebelarm vom Massenschwerpunkt zum Gelenkanker).
//
//   DIST=4 TICKS=120 ./build/DiagJoint            ein Abstand, Verlauf
//   ./build/DiagJoint --sweep                     Abstands-Sweep, eine Zeile je Abstand
//
// Umgebungsvariablen: JOINT=point|hinge|fixed|distance, DIST, TICKS, SUBSTEPS,
// VELIT, POSIT, WARM (0/1), SOFT (0/1), GRAVITY (0/1), MASS2 (Masse von Koerper 2).
#include "../Tal/Physics/PhysicsSystem.h"
#include "../Tal/Physics/Constraints/BasicConstraints.h"
#include "../Tal/Collision/Shape/ConvexShapes.h"
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <string>

using namespace Talos;

namespace {
enum Layers : ObjectLayer { LAYER_STATIC = 0, LAYER_MOVING = 1 };
class LayerPairFilter final : public ObjectLayerPairFilter {
public: bool ShouldCollide(ObjectLayer, ObjectLayer) const override { return false; } };   // keine Kontakte
class BPFilter final : public ObjectVsBroadPhaseLayerFilter {
public: bool ShouldCollide(ObjectLayer, BroadPhaseLayer) const override { return false; } };

float EnvF(const char *k, float d) { const char *v = std::getenv(k); return v ? (float)std::atof(v) : d; }
int   EnvI(const char *k, int d)   { const char *v = std::getenv(k); return v ? std::atoi(v) : d; }
std::string EnvS(const char *k, const char *d) { const char *v = std::getenv(k); return v ? v : d; }

struct Result2 { float mMaxV; float mMaxW; float mEndDist; bool mFinite; uint mFirstBadTick; };

Result2 Run(float inDist, uint inTicks, bool inVerbose)
{
	LayerPairFilter lf; BPFilter bf;
	PhysicsSystem sys; sys.Init(16, &bf, &lf);
	JobSystemSingleThreaded jobs; TempAllocatorImpl temp(1 * 1024 * 1024);

	PhysicsSettings &st = sys.GetPhysicsSettings();
	st.mAllowSleeping = false;
	st.mNumSubSteps           = (uint)EnvI("SUBSTEPS", (int)st.mNumSubSteps);
	st.mNumVelocityIterations = (uint)EnvI("VELIT", (int)st.mNumVelocityIterations);
	st.mNumPositionIterations = (uint)EnvI("POSIT", (int)st.mNumPositionIterations);
	st.mUseWarmStarting       = EnvI("WARM", 1) != 0;
	st.mUseSoftConstraints    = EnvI("SOFT", 1) != 0;
	if (EnvI("GRAVITY", 1) == 0) sys.SetGravity(Vec3::sZero());

	// HALF1 = Halbmass der Box (Koerper 1), RAD2 = Radius der Kapsel (Koerper 2).
	// Damit laesst sich das Massenverhaeltnis ueber die GEOMETRIE einstellen —
	// genau so, wie es der Fuzzer erzeugt (Dichte ist konstant 1000).
	float half1 = EnvF("HALF1", 0.5f), rad2 = EnvF("RAD2", 0.5f);
	BodyCreationSettings a(new BoxShape(Vec3(half1, half1, half1)), RVec3(-inDist * 0.5f, 10, 0), Quat::sIdentity(),
	                       EMotionType::Dynamic, LAYER_MOVING);
	a.mLinearDamping = 0.0f; a.mAngularDamping = 0.0f; a.mAllowSleeping = false;
	// MAXW/MAXV: die Clamps aus §11.1. Der Verdacht ist, dass der Winkel-Clamp
	// INNERHALB der Substep-Schleife gegen den Constraint-Solver arbeitet.
	a.mMaxAngularVelocity = EnvF("MAXW", a.mMaxAngularVelocity);
	a.mMaxLinearVelocity  = EnvF("MAXV", a.mMaxLinearVelocity);
	// VEL1 = laengs der Verbindungslinie (zentral, kein Drehmoment),
	// VEL1T = QUER dazu (erzeugt am Hebelarm inDist/2 das eigentliche Drehmoment).
	a.mLinearVelocity = Vec3(EnvF("VEL1", 0.0f), EnvF("VEL1T", 0.0f), 0.0f);
	BodyCreationSettings b2 = a;
	b2.mShape = EnvI("CAP2", 0) ? (Shape *)new CapsuleShape(rad2, rad2) : (Shape *)new BoxShape(Vec3(rad2, rad2, rad2));
	b2.mPosition = RVec3(inDist * 0.5f, 10, 0);
	b2.mLinearVelocity = Vec3::sZero();
	if (EnvF("MASS2", 0.0f) > 0.0f) b2.mOverrideMass = EnvF("MASS2", 0.0f);

	Body *ba = sys.TryGetBody(sys.CreateAndAddBody(a));
	Body *bb = sys.TryGetBody(sys.CreateAndAddBody(b2));
	RVec3 mid = (ba->GetPosition() + bb->GetPosition()) * 0.5f;

	std::string kind = EnvS("JOINT", "point");
	if (kind == "point")
	{
		PointConstraintSettings s; s.mSpace = EConstraintSpace::WorldSpace;
		s.mPoint1 = s.mPoint2 = mid;
		sys.AddConstraint(new PointConstraint(*ba, *bb, s));
	}
	else if (kind == "hinge")
	{
		HingeConstraintSettings s; s.mSpace = EConstraintSpace::WorldSpace;
		s.mPoint1 = s.mPoint2 = mid;
		s.mHingeAxis1 = s.mHingeAxis2 = Vec3::sAxisZ();
		s.mNormalAxis1 = s.mNormalAxis2 = Vec3::sAxisX();
		sys.AddConstraint(new HingeConstraint(*ba, *bb, s));
	}
	else if (kind == "fixed")
	{
		FixedConstraintSettings s; s.mSpace = EConstraintSpace::WorldSpace;
		s.mAutoDetectPoint = true;
		sys.AddConstraint(new FixedConstraint(*ba, *bb, s));
	}
	else
	{
		DistanceConstraintSettings s; s.mSpace = EConstraintSpace::WorldSpace;
		s.mPoint1 = ba->GetPosition(); s.mPoint2 = bb->GetPosition();
		sys.AddConstraint(new DistanceConstraint(*ba, *bb, s));
	}

	Result2 res { 0, 0, 0, true, 0 };
	for (uint t = 0; t < inTicks; ++t)
	{
		sys.Update(1.0f / 60.0f, 1, &temp, &jobs);
		float v = Max(ba->GetLinearVelocity().Length(), bb->GetLinearVelocity().Length());
		float w = Max(ba->GetAngularVelocity().Length(), bb->GetAngularVelocity().Length());
		if (v > res.mMaxV) res.mMaxV = v;
		if (w > res.mMaxW) res.mMaxW = w;
		bool finite = ba->GetPosition().IsFiniteV() && bb->GetPosition().IsFiniteV()
		            && ba->GetLinearVelocity().IsFiniteV() && bb->GetLinearVelocity().IsFiniteV();
		if (!finite && res.mFinite) { res.mFinite = false; res.mFirstBadTick = t; }
		if (res.mFirstBadTick == 0 && v > 500.0f) res.mFirstBadTick = t;
		if (inVerbose && (t < 8 || (t % 10) == 9))
			std::printf("  t=%4u  |v|=%12.4g  |w|=%12.4g  d=%9.4f\n", t, (double)v, (double)w,
				(double)(ba->GetPosition() - bb->GetPosition()).Length());
	}
	res.mEndDist = (ba->GetPosition() - bb->GetPosition()).Length();
	return res;
}

} // namespace

int main(int argc, char **argv)
{
	bool sweep = false;
	for (int i = 1; i < argc; ++i) if (std::strcmp(argv[i], "--sweep") == 0) sweep = true;
	uint ticks = (uint)EnvI("TICKS", 120);

	std::printf("DiagJoint: Gelenk=%s Substeps=%d VelIt=%d PosIt=%d Warm=%d Soft=%d Gravity=%d\n",
		EnvS("JOINT", "point").c_str(), EnvI("SUBSTEPS", 4), EnvI("VELIT", 1), EnvI("POSIT", 3),
		EnvI("WARM", 1), EnvI("SOFT", 1), EnvI("GRAVITY", 1));

	if (!sweep)
	{
		float d = EnvF("DIST", 4.0f);
		std::printf("Abstand %.3f m, %u Ticks\n", (double)d, ticks);
		Result2 r = Run(d, ticks, true);
		std::printf("max|v| = %.6g   max|w| = %.6g   Endabstand = %.4f   endlich = %s\n",
			(double)r.mMaxV, (double)r.mMaxW, (double)r.mEndDist, r.mFinite ? "ja" : "NEIN");
		return 0;
	}

	std::printf("%8s %14s %14s %12s %8s\n", "Abstand", "max|v|", "max|w|", "Endabstand", "endlich");
	const float dists[] = { 0.5f, 1.0f, 1.5f, 2.0f, 3.0f, 4.0f, 6.0f, 8.0f, 12.0f, 20.0f };
	for (float d : dists)
	{
		Result2 r = Run(d, ticks, false);
		std::printf("%8.2f %14.5g %14.5g %12.4f %8s\n", (double)d, (double)r.mMaxV, (double)r.mMaxW,
			(double)r.mEndDist, r.mFinite ? "ja" : "NEIN");
	}
	return 0;
}
