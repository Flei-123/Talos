// Diagnose: Kiste auf der schiefen Ebene — Kriechweg gegen Winkel.
#include "../Tal/Physics/PhysicsSystem.h"
#include "../Tal/Collision/Shape/ConvexShapes.h"
#include "../Tal/Collision/Shape/SimpleShapes.h"
#include <cstdio>
#include <cstdlib>

using namespace Talos;
enum Layers : ObjectLayer { LAYER_STATIC = 0, LAYER_MOVING = 1 };
class LayerPairFilter final : public ObjectLayerPairFilter {
public: bool ShouldCollide(ObjectLayer a, ObjectLayer b) const override { return a == LAYER_MOVING || b == LAYER_MOVING; } };
class BPFilter final : public ObjectVsBroadPhaseLayerFilter {
public: bool ShouldCollide(ObjectLayer a, BroadPhaseLayer b) const override { return a == LAYER_MOVING || b == BroadPhaseLayers::DYNAMIC; } };
static float EnvF(const char *k, float d) { const char *v = getenv(k); return v ? (float)atof(v) : d; }
static int   EnvI(const char *k, int d)   { const char *v = getenv(k); return v ? atoi(v) : d; }

// exakt wie BoxSlidesOnSlope im Test
static float Slope(float inAngleDeg, float st_f, float kin_f, int ticks, float *out_v)
{
	LayerPairFilter lf; BPFilter bf;
	PhysicsSystem sys; sys.Init(4096, &bf, &lf);
	JobSystemSingleThreaded jobs; TempAllocatorImpl temp(8 * 1024 * 1024);
	PhysicsSettings &st = sys.GetPhysicsSettings();
	st.mNumSubSteps           = (uint)EnvI("SUBSTEPS", (int)st.mNumSubSteps);
	st.mNumVelocityIterations = (uint)EnvI("VELIT",  (int)st.mNumVelocityIterations);
	st.mNumPositionIterations = (uint)EnvI("POSIT",  (int)st.mNumPositionIterations);
	st.mContactHertz          = EnvF("HERTZ",  st.mContactHertz);
	st.mUseFrictionAnchors    = EnvI("FANCHOR", 1) != 0;
	st.mJacobiFriction        = EnvI("JACFRIC", 0) != 0;
	st.mSharedFrictionDirection = EnvI("SHAREDFRIC", 0) != 0;
	st.mSlipAlignedFriction   = EnvI("SLIPFRIC", 1) != 0;
	st.mSlipAlignedThreshold  = EnvF("SLIPTHR", st.mSlipAlignedThreshold);
	st.mTangentMassMode       = (uint)EnvI("TMMODE", (int)st.mTangentMassMode);
	st.mUseSpinFriction       = EnvI("SPINFRIC", 1) != 0;
	st.mUseRollingFriction    = EnvI("ROLLFRIC", 1) != 0;
	st.mUseStaticKineticFriction = EnvI("SKFRIC", 1) != 0;
	st.mAllowSleeping = false;

	float ang = DegToRad(inAngleDeg);
	Quat rot = Quat::sRotation(Vec3::sAxisZ(), ang);
	BodyCreationSettings ground(new BoxShape(Vec3(50.0f, 0.5f, 50.0f)), RVec3(0, -0.5f, 0), rot, EMotionType::Static, LAYER_STATIC);
	Ref<PhysicsMaterial> mat = new PhysicsMaterial("ramp");
	mat->mMaterialID = 1;
	mat->mFriction.mStaticFriction = st_f;
	mat->mFriction.mKineticFriction = kin_f;
	((BoxShape *)ground.mShape.GetPtr())->SetMaterial(mat);
	sys.CreateAndAddBody(ground, false);

	float hy = EnvF("BOXH", 0.5f);
	Vec3 up = rot * Vec3::sAxisY();
	// Die Rampe steht bei (0,-0.5,0) mit Halbdicke 0.5 und ist um den URSPRUNG gedreht;
	// ihre Oberflaeche liegt damit bei (0,-0.5,0) + 0.5*up. Die Kiste (Halbmass 0.5)
	// gehoert auf (0,-0.5,0) + 1.0*up. Vorher stand sie auf 0.5*up und damit je nach
	// Winkel bis zu 0.107 m TIEF IN der Rampe — der gemessene "Rutschweg" war in
	// Wahrheit das Herausdruecken entlang der Normalen.
	BodyCreationSettings box(new BoxShape(Vec3(0.5f, hy, 0.5f)), RVec3(Vec3(0, -0.5f, 0) + up * (0.5f + hy)), rot, EMotionType::Dynamic, LAYER_MOVING);
	Ref<PhysicsMaterial> mat2 = new PhysicsMaterial("box");
	mat2->mMaterialID = 1;
	mat2->mFriction = mat->mFriction;
	((BoxShape *)box.mShape.GetPtr())->SetMaterial(mat2);
	box.mLinearDamping = 0.0f; box.mAngularDamping = 0.0f; box.mAllowSleeping = false;
	BodyID id = sys.CreateAndAddBody(box);

	RVec3 start = sys.TryGetBody(id)->GetPosition();
	int trace = EnvI("TRACE", 0);
	for (int t = 0; t < ticks; ++t)
	{
		if (trace && (t < 30 || t % 30 == 0))
		{
			const Body *bb = sys.TryGetBody(id);
			float m = 1.0f / bb->GetMotionProperties()->mInvMass;
			float hsub = (1.0f / 60.0f) / (float)st.mNumSubSteps;
			float pn_soll = m * 9.81f * Cos(DegToRad(inAngleDeg)) * hsub;
			float pt_soll = m * 9.81f * Sin(DegToRad(inAngleDeg)) * hsub;
			std::printf("  t=%3d Pn=%9.4f (soll %9.4f, %+6.2f%%)  Pt_netto=%9.4f (soll %9.4f, %+6.2f%%)  Pt/Pn=%.5f (mu=%.3f)\n",
				t, (double)sys.mDiagNormalImpulse, (double)pn_soll, 100.0*(sys.mDiagNormalImpulse/pn_soll-1.0),
				(double)sys.mDiagFrictionVector.Length(), (double)pt_soll, 100.0*(sys.mDiagFrictionVector.Length()/pt_soll-1.0),
				(double)(sys.mDiagFrictionVector.Length()/sys.mDiagNormalImpulse), (double)st_f);
			for (uint q = 0; q < sys.mDiagNumPoints; ++q)
				std::printf("        P%u: Pn=%9.4f  Pt1=%+9.4f  Pt2=%+9.4f  |Pt|/(mu*Pn)=%.4f\n", q,
					(double)sys.mDiagPoints[q].mPn, (double)sys.mDiagPoints[q].mPt1, (double)sys.mDiagPoints[q].mPt2,
					(double)(Sqrt(sys.mDiagPoints[q].mPt1*sys.mDiagPoints[q].mPt1 + sys.mDiagPoints[q].mPt2*sys.mDiagPoints[q].mPt2) / Max(1e-9f, st_f * sys.mDiagPoints[q].mPn)));
			Vec3 d = ToVec3(bb->GetPosition()) - ToVec3(start);
			// tangential = entlang der Rampe, normal = senkrecht dazu
			Vec3 nrm = rot * Vec3::sAxisY();
			float dn = d.Dot(nrm), dt_ = (d - nrm * dn).Length();
			Vec3 w = bb->GetAngularVelocity();
			Vec3 nn = rot * Vec3::sAxisY();
			std::printf("  t=%3d  tang=%9.6f  norm=%9.6f  |v|=%8.5f  w=(%+.5f,%+.5f,%+.5f) w_n=%+.5f\n",
				t, (double)dt_, (double)dn, (double)bb->GetLinearVelocity().Length(),
				(double)w.x, (double)w.y, (double)w.z, (double)w.Dot(nn));
		}
		sys.Update(1.0f / 60.0f, 1, &temp, &jobs);
	}
	const Body *b = sys.TryGetBody(id);
	if (out_v) *out_v = b->GetLinearVelocity().Length();
	return (ToVec3(b->GetPosition()) - ToVec3(start)).Length();
}

int main(int argc, char **argv)
{
	int ticks = EnvI("TICKS", 180);
	if (EnvF("ANGLE", -1.0f) >= 0.0f)
	{
		float v = 0;
		float d = Slope(EnvF("ANGLE", 0.0f), EnvF("MU", 0.8f), EnvF("MUK", EnvF("MU", 0.8f)), ticks, &v);
		std::printf("Winkel %.4f mu %.3f -> Weg %.6f  |v| %.6f\n", (double)EnvF("ANGLE",0.0f), (double)EnvF("MU",0.8f), (double)d, (double)v);
		return 0;
	}
	if (EnvI("BISECT", 0))
	{
		std::printf("mu     atan(mu)   gemessen   Fehler[Grad]  mu_eff\n");
		for (float mu : { 0.1f, 0.2f, 0.3f, 0.5f, 0.8f, 1.0f, 1.5f })
		{
			float lo = 0.0f, hi = 80.0f;
			for (int it = 0; it < 22; ++it)
			{
				float mid = 0.5f * (lo + hi);
				float v = 0;
				if (Slope(mid, mu, mu, ticks, &v) > 0.05f) hi = mid; else lo = mid;
			}
			float crit = RadToDeg(ATan(mu));
			float meas = 0.5f * (lo + hi);
			std::printf("%.2f   %8.4f   %8.4f   %+9.4f   %7.4f\n", (double)mu, (double)crit, (double)meas,
				(double)(meas - crit), (double)Tan(DegToRad(meas)));
		}
		return 0;
	}
	const float mus[] = { 0.2f, 0.5f, 0.8f };
	std::printf("mu   krit    Winkel   Weg(3s)   |v|Ende   Urteil (>0.05 = rutscht)\n");
	for (float mu : mus)
	{
		float crit = RadToDeg(ATan(mu));
		for (float d : { -0.5f, 0.5f })
		{
			float v = 0;
			float dist = Slope(crit + d, mu, mu, ticks, &v);
			std::printf("%.1f  %6.3f  %7.3f  %8.5f  %8.5f  %s\n", (double)mu, (double)crit, (double)(crit + d),
				(double)dist, (double)v, dist > 0.05f ? "RUTSCHT" : "haelt");
		}
	}
	std::printf("--- getrennte Haft-/Gleitreibung mu_s=0.8 mu_k=0.35 ---\n");
	float cs = RadToDeg(ATan(0.8f)), ck = RadToDeg(ATan(0.35f));
	for (float a : { ck + 2.0f, cs - 0.5f, cs + 0.5f })
	{
		float v = 0; float dist = Slope(a, 0.8f, 0.35f, ticks, &v);
		std::printf("Winkel %7.3f  Weg %8.5f  |v| %8.5f  %s\n", (double)a, (double)dist, (double)v, dist > 0.05f ? "RUTSCHT" : "haelt");
	}
	return 0;
}
