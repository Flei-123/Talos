// Samples/Fuzz.cpp — §18 S15 "Fuzzing" samt Repro-MINIMIERUNG.
//
// Aus einem Seed entsteht eine vollstaendig reproduzierbare Zufallsszene
// (Shape-Typen, Dekoratoren, Compounds, Gelenke, Solver-Einstellungen, extreme
// Groessen und Geschwindigkeiten). Waehrend der Simulation werden harte
// Invarianten geprueft — kein Vergleich gegen eine Referenz, nur Eigenschaften,
// die IMMER gelten muessen:
//
//   I1  Alle Transformationen und Geschwindigkeiten sind endlich (kein NaN/Inf).
//   I2  Rotationen bleiben normalisiert (|q|^2 = 1 +- 1e-3).
//   I3  Keine Explosion: |v| < 10 * Clamp. Der Clamp selbst ist KEINE gueltige
//       Schranke fuer das Tick-Ende — ClampVelocities() laeuft in Schritt (a)
//       jedes Substeps, also vor dem Solver (gemessen, siehe ABWEICHUNGEN A21).
//   I4  Kein Koerper verlaesst die Sandbox (|p| < 1e5 m).
//   I5  Determinismus (Z1): derselbe Seed zweimal -> derselbe State-Hash.
//   I6  Rollback (Z2): SaveState -> weiter -> RestoreState -> weiter ergibt
//       bit-identisch denselben Hash.
//   I7  Masseneigenschaften sind endlich und nicht negativ.
//
// Ein Fuzzer ist nur so gut wie seine Repro-Minimierung. --minimize baut die
// Szene eines Seeds als DESKRIPTOR (Koerper- und Gelenkliste) und wirft danach
// gierig alles weg, was den Fehler nicht braucht; --dump druckt die Restszene.
//
//   ./build/Fuzz                       Seeds 0..99, je 240 Ticks
//   ./build/Fuzz 500 1234              500 Seeds ab 1234
//   ./build/Fuzz --seed 4711           genau ein Seed, ausfuehrlich
//   ./build/Fuzz --seed 4711 --minimize --dump
//   TICKS=600 ./build/Fuzz 50
//
// Rueckgabewert 0 = alles sauber, 1 = mindestens eine Invariante verletzt.
#include "../Tal/Physics/PhysicsSystem.h"
#include "../Tal/Physics/Constraints/BasicConstraints.h"
#include "../Tal/Collision/Shape/ConvexShapes.h"
#include "../Tal/Collision/Shape/ConvexHullShape.h"
#include "../Tal/Collision/Shape/CompoundShape.h"
#include "../Tal/Collision/Shape/DecoratedShape.h"
#include "../Tal/Collision/Shape/SimpleShapes.h"
#include "../Tal/Core/Stream.h"
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <string>
#include <vector>

using namespace Talos;

namespace {

enum Layers : ObjectLayer { LAYER_STATIC = 0, LAYER_MOVING = 1 };
class LayerPairFilter final : public ObjectLayerPairFilter {
public: bool ShouldCollide(ObjectLayer a, ObjectLayer b) const override { return a == LAYER_MOVING || b == LAYER_MOVING; } };
class BPFilter final : public ObjectVsBroadPhaseLayerFilter {
public: bool ShouldCollide(ObjectLayer a, BroadPhaseLayer b) const override { return a == LAYER_MOVING || b == BroadPhaseLayers::DYNAMIC; } };

// ------------------------------------------------------------------ Zufallshilfen
// CounterRNG (Hash.h) ist deterministisch und plattformunabhaengig — Voraussetzung
// dafuer, dass ein gemeldeter Seed ueberall dieselbe Szene erzeugt.
struct Rng
{
	CounterRNG mRng;
	explicit Rng(uint64 inSeed) : mRng(0x9e3779b97f4a7c15ull ^ (inSeed * 0xff51afd7ed558ccdull)) {}
	uint32 U32()                 { return mRng.NextU32(); }
	uint   Index(uint inCount)   { return U32() % inCount; }
	float  F(float lo, float hi) { return mRng.NextFloat(lo, hi); }
	bool   Chance(float p)       { return mRng.NextFloat() < p; }
	Vec3   Dir()
	{
		float z = F(-1.0f, 1.0f), a = F(0.0f, 2.0f * cPi);
		float r = Sqrt(Max(0.0f, 1.0f - z * z));
		return Vec3(r * Cos(a), r * Sin(a), z);
	}
	Quat Rot() { return Quat::sRotation(Dir(), F(-cPi, cPi)); }
};

// Diagnose-Schalter. Sie schalten NUR die Wirkung ab, nie die Ziehung — sonst
// verschiebt sich der RNG-Strom und ein A/B-Lauf vergliche verschiedene Szenen.
static bool EnvOn(const char *k, bool d) { const char *v = std::getenv(k); return v ? std::atoi(v) != 0 : d; }
static const bool kJoints    = EnvOn("FUZZ_JOINTS", true);
static const bool kNearOnly  = EnvOn("FUZZ_NEAR", true);
static const bool kGrid      = EnvOn("FUZZ_GRID", true);
static const bool kMassRange = EnvOn("FUZZ_MASS", true);
static const bool kFuzzSolver= EnvOn("FUZZ_SOLVER", true);
static const bool kOverride  = EnvOn("FUZZ_OVERRIDEMASS", true);
static const bool kInertia   = EnvOn("FUZZ_INERTIA", true);
static const bool kDOF       = EnvOn("FUZZ_DOF", true);
static const bool kFast      = EnvOn("FUZZ_FAST", true);
static const bool kKinematic = EnvOn("FUZZ_KINEMATIC", true);
static const bool kSpin      = EnvOn("FUZZ_SPIN", true);
static const bool kRot       = EnvOn("FUZZ_ROT", true);
static const bool kValidLimit= EnvOn("FUZZ_VALIDLIMIT", true);
static const bool kNoDupPair = EnvOn("FUZZ_NODUP", true);
static const int  kOnlyJoint = std::getenv("FUZZ_JTYPE") ? std::atoi(std::getenv("FUZZ_JTYPE")) : -1;
static const int  kMaxJoints = std::getenv("FUZZ_MAXJ") ? std::atoi(std::getenv("FUZZ_MAXJ")) : -1;

// ------------------------------------------------------------------ Shape-Generator
const char *ShapeName(EShapeSubType t)
{
	switch (t)
	{
	case EShapeSubType::Sphere: return "Sphere";
	case EShapeSubType::Box: return "Box";
	case EShapeSubType::Capsule: return "Capsule";
	case EShapeSubType::TaperedCapsule: return "TaperedCapsule";
	case EShapeSubType::Cylinder: return "Cylinder";
	case EShapeSubType::TaperedCylinder: return "TaperedCylinder";
	case EShapeSubType::Triangle: return "Triangle";
	case EShapeSubType::ConvexHull: return "ConvexHull";
	case EShapeSubType::StaticCompound: return "StaticCompound";
	case EShapeSubType::MutableCompound: return "MutableCompound";
	case EShapeSubType::RotatedTranslated: return "RotatedTranslated";
	case EShapeSubType::Scaled: return "Scaled";
	case EShapeSubType::OffsetCenterOfMass: return "OffsetCOM";
	case EShapeSubType::Mesh: return "Mesh";
	case EShapeSubType::HeightField: return "HeightField";
	case EShapeSubType::Plane: return "Plane";
	default: return "?";
	}
}

Ref<Shape> MakeShape(Rng &r, uint inDepth)
{
	// Groessenordnungen bewusst breit: 5 cm bis 2 m Halbmass. §15.6 sagt "getunt
	// auf 0,1-10 m" — genau die Raender sind interessant.
	const float s = r.F(0.05f, 2.0f);

	uint kind = r.Index(inDepth == 0 ? 10 : 7);
	switch (kind)
	{
	case 0: return new SphereShape(s);
	case 1: return new BoxShape(Vec3(s, r.F(0.05f, 2.0f), r.F(0.05f, 2.0f)));
	case 2: return new CapsuleShape(s, r.F(0.05f, s));
	case 3: return new CylinderShape(s, r.F(0.05f, 2.0f));
	case 4: return new TaperedCapsuleShape(s, r.F(0.05f, 1.0f), r.F(0.05f, 1.0f));
	case 5:
	{
		// Degenerierte Punktwolken sind ausdruecklich erwuenscht: sCreate MUSS
		// dann ein Result mit Fehler liefern statt zu crashen (§9.4).
		std::vector<Vec3> pts;
		uint n = 4 + r.Index(40);
		uint degenerate = r.Index(4);
		for (uint i = 0; i < n; ++i)
		{
			Vec3 p = r.Dir() * r.F(0.05f, s);
			if (degenerate == 1) p.y = 0.0f;
			if (degenerate == 2) { p.y = 0.0f; p.z = 0.0f; }
			if (degenerate == 3) p = Vec3::sZero();
			pts.push_back(p);
		}
		Result<Ref<ConvexHullShape>> res = ConvexHullShape::sCreate(pts);
		if (res.IsValid()) return Ref<Shape>(res.Get().GetPtr());
		return new SphereShape(Max(0.05f, s));
	}
	case 6:
	{
		Ref<Shape> inner = MakeShape(r, inDepth - 1);
		Vec3 want(r.F(-2.0f, 2.0f), r.F(-2.0f, 2.0f), r.F(-2.0f, 2.0f));
		for (uint i = 0; i < 3; ++i) if (Abs(want[i]) < 0.1f) want[i] = want[i] < 0.0f ? -0.1f : 0.1f;
		return new ScaledShape(inner, inner->MakeScaleValid(want));
	}
	case 7:
	{
		Ref<Shape> inner = MakeShape(r, inDepth - 1);
		return new RotatedTranslatedShape(r.Dir() * r.F(0.0f, 1.0f), r.Rot(), inner);
	}
	case 8:
	{
		Ref<Shape> inner = MakeShape(r, inDepth - 1);
		return new OffsetCenterOfMassShape(r.Dir() * r.F(0.0f, 0.5f), inner);
	}
	default:
	{
		std::vector<CompoundShape::SubShape> subs;
		uint n = r.Index(4) + 1;
		for (uint i = 0; i < n; ++i)
		{
			CompoundShape::SubShape sub;
			sub.mShape = MakeShape(r, inDepth - 1);
			sub.mPosition = r.Dir() * r.F(0.0f, 2.0f);
			sub.mRotation = r.Rot();
			subs.push_back(sub);
		}
		Result<Ref<StaticCompoundShape>> res = StaticCompoundShape::sCreate(subs);
		if (res.IsValid()) return Ref<Shape>(res.Get().GetPtr());
		return new BoxShape(Vec3(s, s, s));
	}
	}
}

// ------------------------------------------------------------------ Szenen-Deskriptor
// Erst beschreiben, dann instanziieren. Nur so laesst sich eine Szene minimieren
// (Koerper/Gelenke weglassen), ohne den RNG-Strom zu veraendern.
enum class EJoint : uint8 { Point, Hinge, Distance, Fixed };

struct JointDesc
{
	uint   mA = 0, mB = 0;            // Indizes in SceneDesc::mBodies
	EJoint mType = EJoint::Point;
	Vec3   mAxis = Vec3::sAxisY();
	float  mLimitsMin = 0.0f, mLimitsMax = 0.0f;
};

struct SceneDesc
{
	PhysicsSettings mSettings;
	Vec3 mGravity = Vec3(0, -9.81f, 0);
	bool mGround = true;
	float mGroundFriction = 0.6f, mGroundRestitution = 0.0f;
	std::vector<BodyCreationSettings> mBodies;
	std::vector<JointDesc> mJoints;
};

SceneDesc DescribeScene(uint64 inSeed)
{
	Rng r(inSeed);
	SceneDesc d;

	// --- Solver-Einstellungen mitfuzzen: der Solver muss fuer JEDE gueltige
	//     Parameterwahl endlich bleiben, nicht nur fuer die Defaults.
	{
		uint  sub = 1 + r.Index(8), vit = 1 + r.Index(3), pit = r.Index(4), rit = r.Index(2);
		bool  slp = r.Chance(0.5f), warm = r.Chance(0.9f), soft = r.Chance(0.9f), spec = r.Chance(0.9f);
		float hz = r.F(15.0f, 90.0f), damp = r.F(0.5f, 20.0f);
		if (kFuzzSolver)
		{
			d.mSettings.mNumSubSteps = sub; d.mSettings.mNumVelocityIterations = vit;
			d.mSettings.mNumPositionIterations = pit; d.mSettings.mNumRelaxIterations = rit;
			d.mSettings.mAllowSleeping = slp; d.mSettings.mUseWarmStarting = warm;
			d.mSettings.mUseSoftConstraints = soft; d.mSettings.mUseSpeculativeContacts = spec;
			d.mSettings.mContactHertz = hz; d.mSettings.mContactDampingRatio = damp;
		}
	}
	d.mSettings.mDeterministicSimulation = true;
	d.mGravity = Vec3(r.F(-2.0f, 2.0f), r.F(-30.0f, 5.0f), r.F(-2.0f, 2.0f));

	d.mGround = r.Chance(0.85f);
	d.mGroundFriction = r.F(0.0f, 1.2f);
	d.mGroundRestitution = r.F(0.0f, 0.95f);

	uint num = 6 + r.Index(40);
	// Startplatzierung auf einem Gitter mit 6 m Zellen. Ohne das starten grosse
	// Shapes (Compounds bis ~4 m) tief INEINANDER; der Push-out ist dann kein
	// Engine-Fehler, sondern eine ungueltige Eingabe.
	uint grid_side = 1; while (grid_side * grid_side * 3 < num) ++grid_side;
	for (uint i = 0; i < num; ++i)
	{
		Vec3 pos;
		if (kGrid)
		{
			uint gx = i % grid_side, gz = (i / grid_side) % grid_side, gy = i / (grid_side * grid_side);
			pos = Vec3(((float)gx - 0.5f * (float)grid_side) * 6.0f + r.F(-0.5f, 0.5f),
			           3.0f + (float)gy * 6.0f + r.F(0.0f, 1.0f),
			           ((float)gz - 0.5f * (float)grid_side) * 6.0f + r.F(-0.5f, 0.5f));
		}
		else
			pos = Vec3(r.F(-8.0f, 8.0f), r.F(0.5f, 20.0f), r.F(-8.0f, 8.0f));

		Quat rot = r.Rot();
		BodyCreationSettings b(MakeShape(r, 2), RVec3(pos.x, pos.y, pos.z),
		                       kRot ? rot : Quat::sIdentity(), EMotionType::Dynamic, LAYER_MOVING);
		uint mt = r.Index(10);
		if (mt == 0) { b.mMotionType = EMotionType::Static; b.mObjectLayer = LAYER_STATIC; }
		else if (mt == 1 && kKinematic) b.mMotionType = EMotionType::Kinematic;

		b.mFriction = r.F(0.0f, 1.5f);
		b.mRestitution = r.F(0.0f, 0.99f);
		b.mLinearDamping = r.F(0.0f, 0.4f);
		b.mAngularDamping = r.F(0.0f, 0.4f);
		b.mGravityFactor = r.F(-0.5f, 2.0f);
		b.mAllowSleeping = r.Chance(0.7f);
		b.mApplyGyroscopicForce = r.Chance(0.3f);
		b.mIsSensor = r.Chance(0.06f) && b.mMotionType != EMotionType::Dynamic;
		float speed = r.Chance(0.2f) ? r.F(20.0f, 300.0f) : r.F(0.0f, 8.0f);
		if (!kFast) speed = Min(speed, 8.0f);
		b.mLinearVelocity = r.Dir() * speed;
		{ Vec3 w = r.Dir() * r.F(0.0f, 20.0f); b.mAngularVelocity = kSpin ? w : Vec3::sZero(); }
		if (speed > 20.0f && r.Chance(0.5f)) b.mMotionQuality = EMotionQuality::LinearCast;
		// Massenverhaeltnisse: 1:5.000.000 kann ein iterativer Solver prinzipiell
		// nicht (§17.1). 1:1000 ist der Bereich, in dem eine Aussage Sinn hat.
		{ bool set = r.Chance(0.15f); float m = kMassRange ? r.F(0.5f, 500.0f) : r.F(0.001f, 5000.0f);
		  if (set && kOverride) b.mOverrideMass = m; }
		{ bool set = r.Chance(0.1f); float v2 = r.F(0.1f, 10.0f); if (set && kInertia) b.mInertiaScale = v2; }
		{ bool set = r.Chance(0.1f); uint dof = 1 + r.Index(63); if (set && kDOF) b.mAllowedDOFs = (uint8)dof; }
		d.mBodies.push_back(b);
	}

	// --- Gelenke zwischen zufaelligen Paaren dynamischer Koerper
	std::vector<uint> dyn;
	for (uint i = 0; i < d.mBodies.size(); ++i)
		if (d.mBodies[i].mMotionType == EMotionType::Dynamic) dyn.push_back(i);

	if (kJoints && dyn.size() >= 2)
	{
		std::vector<uint64> used_pairs;
		uint nj = r.Index((uint)dyn.size());
		if (kMaxJoints >= 0) nj = Min(nj, (uint)kMaxJoints);
		for (uint i = 0; i < nj; ++i)
		{
			uint a = dyn[r.Index((uint)dyn.size())], b = dyn[r.Index((uint)dyn.size())];
			uint jt = r.Index(4);
			Vec3 axis = r.Dir();
			float lo = r.F(-cPi, 0.0f), span = r.F(0.0f, cPi);
			if (a == b) continue;
			// Zwei weit entfernte Koerper starr zu koppeln ist keine gueltige Szene:
			// Positionsfehler / dt IST die Geschwindigkeit, die dabei herauskommt.
			Vec3 pa((float)d.mBodies[a].mPosition.x, (float)d.mBodies[a].mPosition.y, (float)d.mBodies[a].mPosition.z);
			Vec3 pb((float)d.mBodies[b].mPosition.x, (float)d.mBodies[b].mPosition.y, (float)d.mBodies[b].mPosition.z);
			if (kNearOnly && (pa - pb).Length() > 8.0f) continue;
			if (kNoDupPair)
			{
				uint64 key = ((uint64)Min(a, b) << 32) | (uint64)Max(a, b);
				bool dup = false;
				for (uint64 k : used_pairs) if (k == key) { dup = true; break; }
				if (dup) continue;
				used_pairs.push_back(key);
			}
			JointDesc j;
			j.mA = a; j.mB = b;
			j.mType = (EJoint)(kOnlyJoint >= 0 ? (uint)kOnlyJoint : jt);
			j.mAxis = axis;
			// Der Startwinkel eines frisch gebauten Hinges ist 0. Liegt 0 ausserhalb
			// [min,max], startet die Szene bereits VERLETZT — eigene Fehlerklasse.
			j.mLimitsMin = kValidLimit ? -Max(0.05f, Abs(lo)) : lo;
			j.mLimitsMax = kValidLimit ?  Max(0.05f, span)    : lo + span;
			d.mJoints.push_back(j);
		}
	}
	return d;
}

// Instanziiert den Deskriptor. keep_body/keep_joint steuern die Minimierung.
void Instantiate(PhysicsSystem &sys, const SceneDesc &d,
                 const std::vector<bool> &keep_body, const std::vector<bool> &keep_joint, bool inGround)
{
	sys.GetPhysicsSettings() = d.mSettings;
	sys.SetGravity(d.mGravity);
	if (d.mGround && inGround)
	{
		BodyCreationSettings g(new BoxShape(Vec3(60.0f, 0.5f, 60.0f)), RVec3(0, -0.5f, 0), Quat::sIdentity(),
		                       EMotionType::Static, LAYER_STATIC);
		g.mFriction = d.mGroundFriction;
		g.mRestitution = d.mGroundRestitution;
		sys.CreateAndAddBody(g, false);
	}
	std::vector<BodyID> ids(d.mBodies.size());
	for (uint i = 0; i < d.mBodies.size(); ++i)
	{
		if (!keep_body[i]) continue;
		ids[i] = sys.CreateAndAddBody(d.mBodies[i], d.mBodies[i].mMotionType != EMotionType::Static);
	}
	for (uint i = 0; i < d.mJoints.size(); ++i)
	{
		if (!keep_joint[i]) continue;
		const JointDesc &j = d.mJoints[i];
		if (!keep_body[j.mA] || !keep_body[j.mB]) continue;
		Body *ba = sys.TryGetBody(ids[j.mA]);
		Body *bb = sys.TryGetBody(ids[j.mB]);
		if (ba == nullptr || bb == nullptr) continue;
		RVec3 mid = (ba->GetPosition() + bb->GetPosition()) * 0.5f;
		switch (j.mType)
		{
		case EJoint::Point:
		{
			PointConstraintSettings s; s.mSpace = EConstraintSpace::WorldSpace;
			s.mPoint1 = s.mPoint2 = mid;
			sys.AddConstraint(new PointConstraint(*ba, *bb, s));
			break;
		}
		case EJoint::Hinge:
		{
			HingeConstraintSettings s; s.mSpace = EConstraintSpace::WorldSpace;
			s.mPoint1 = s.mPoint2 = mid;
			s.mHingeAxis1 = s.mHingeAxis2 = j.mAxis;
			s.mNormalAxis1 = s.mNormalAxis2 = j.mAxis.GetNormalizedPerpendicular();
			s.mLimitsMin = j.mLimitsMin; s.mLimitsMax = j.mLimitsMax;
			sys.AddConstraint(new HingeConstraint(*ba, *bb, s));
			break;
		}
		case EJoint::Distance:
		{
			DistanceConstraintSettings s; s.mSpace = EConstraintSpace::WorldSpace;
			s.mPoint1 = ba->GetPosition(); s.mPoint2 = bb->GetPosition();
			sys.AddConstraint(new DistanceConstraint(*ba, *bb, s));
			break;
		}
		default:
		{
			FixedConstraintSettings s; s.mSpace = EConstraintSpace::WorldSpace;
			s.mAutoDetectPoint = true;
			// Mit den DEFAULT-Achsen (Weltachsen fuer BEIDE Koerper) erzwingt ein
			// Fixed-Gelenk die relative Rotation IDENTITAET — bei zufaellig
			// rotierten Koerpern also sofort eine Zwangsverdrehung um bis zu 180
			// Grad. Das ist eine ungueltige Eingabe, kein Solver-Fehler.
			s.mAxisX1 = ba->GetRotation() * Vec3::sAxisX();
			s.mAxisY1 = ba->GetRotation() * Vec3::sAxisY();
			s.mAxisX2 = bb->GetRotation() * Vec3::sAxisX();
			s.mAxisY2 = bb->GetRotation() * Vec3::sAxisY();
			sys.AddConstraint(new FixedConstraint(*ba, *bb, s));
			break;
		}
		}
	}
}

// ------------------------------------------------------------------ Invarianten
struct Violation
{
	bool  mHit = false;
	uint  mTick = 0;
	std::string mWhat;
	std::string mDetail;
	uint32 mBody = 0;
	int   mClass = 0;     // 1..7 = I1..I7, fuer den Minimierer
};

void CheckInvariants(PhysicsSystem &sys, uint inTick, Violation &ioV)
{
	if (ioV.mHit) return;
	std::vector<BodyID> ids;
	sys.GetBodyManager().GetBodyIDs(ids);
	for (const BodyID &id : ids)
	{
		const Body *b = sys.TryGetBody(id);
		if (b == nullptr) continue;
		const RVec3 &p = b->GetPosition();
		const Quat &q = b->GetRotation();
		const MotionProperties *mp = b->GetMotionProperties();
		auto fail = [&](const char *inWhat, int inClass) {
			ioV.mHit = true; ioV.mTick = inTick; ioV.mWhat = inWhat; ioV.mBody = id.GetIndex(); ioV.mClass = inClass;
			char buf[512];
			std::snprintf(buf, sizeof(buf),
				"shape=%s motion=%d p=(%.4g,%.4g,%.4g) v=%.4g w=%.4g invM=%.6g invI=(%.4g,%.4g,%.4g) vol=%.6g",
				ShapeName(b->GetShape()->GetSubType()), (int)b->GetMotionType(),
				(double)p.x, (double)p.y, (double)p.z,
				(double)b->GetLinearVelocity().Length(), (double)b->GetAngularVelocity().Length(),
				mp ? (double)mp->mInvMass : 0.0,
				mp ? (double)mp->mInvInertiaDiagonal.x : 0.0, mp ? (double)mp->mInvInertiaDiagonal.y : 0.0,
				mp ? (double)mp->mInvInertiaDiagonal.z : 0.0,
				(double)b->GetShape()->GetVolume());
			ioV.mDetail = buf;
		};
		if (!IsFinite((float)p.x) || !IsFinite((float)p.y) || !IsFinite((float)p.z)) { fail("I1 Position nicht endlich", 1); return; }
		if (!q.IsFiniteQ()) { fail("I1 Rotation nicht endlich", 1); return; }
		if (Abs(q.LengthSq() - 1.0f) > 1.0e-3f) { fail("I2 Rotation nicht normalisiert", 2); return; }
		if (Abs((float)p.x) > 1.0e5f || Abs((float)p.y) > 1.0e5f || Abs((float)p.z) > 1.0e5f) { fail("I4 Koerper aus der Sandbox geflogen", 4); return; }
		if (mp != nullptr)
		{
			Vec3 v = b->GetLinearVelocity(), w = b->GetAngularVelocity();
			if (!v.IsFiniteV() || !w.IsFiniteV()) { fail("I1 Geschwindigkeit nicht endlich", 1); return; }
			// Seit A23 gilt der Clamp am ENDE jedes Substeps (vor der Positions-
			// integration UND nach dem Relax-Pass). Damit ist "<= Clamp" am
			// Tick-Ende eine gueltige, scharfe Invariante — 1 % Toleranz nur fuer
			// die Rundung in der Skalierung.
			if (v.Length() > mp->mMaxLinearVelocity * 1.01f) { fail("I3 lineare Geschwindigkeit ueber dem Clamp", 3); return; }
			if (w.Length() > mp->mMaxAngularVelocity * 1.01f) { fail("I3 Winkelgeschwindigkeit ueber dem Clamp", 3); return; }
			if (!IsFinite(mp->mInvMass) || mp->mInvMass < 0.0f) { fail("I7 inverse Masse negativ oder nicht endlich", 7); return; }
			if (!mp->mInvInertiaDiagonal.IsFiniteV() || mp->mInvInertiaDiagonal.ReduceMin() < 0.0f) { fail("I7 inverser Traegheitstensor negativ/nicht endlich", 7); return; }
		}
	}
}

struct RunResult { uint64 mHash = 0; Violation mV; bool mRollbackOk = true; };

RunResult RunDesc(const SceneDesc &d, const std::vector<bool> &keep_body, const std::vector<bool> &keep_joint,
                  bool inGround, uint inTicks, bool inRollback)
{
	RunResult res;
	LayerPairFilter lf; BPFilter bf;
	PhysicsSystem sys;
	sys.Init(4096, &bf, &lf);
	TempAllocatorImpl temp(32 * 1024 * 1024);
	JobSystemSingleThreaded jobs;
	Instantiate(sys, d, keep_body, keep_joint, inGround);

	// I7 schon VOR dem ersten Tick: taugen die Masseneigenschaften ueberhaupt?
	CheckInvariants(sys, 0, res.mV);
	if (res.mV.mHit) { res.mV.mWhat = "(vor Tick 0) " + res.mV.mWhat; return res; }

	const uint save_at = inTicks / 2;
	StreamOutBuffer snap;
	for (uint t = 0; t < inTicks; ++t)
	{
		sys.Update(1.0f / 60.0f, 1, &temp, &jobs);
		CheckInvariants(sys, t, res.mV);
		if (res.mV.mHit) return res;
		if (inRollback && t + 1 == save_at) sys.SaveState(snap);
	}
	res.mHash = sys.GetStateHash();
	if (inRollback)
	{
		StreamInBuffer in(snap.mData);
		if (!sys.RestoreState(in)) { res.mRollbackOk = false; return res; }
		for (uint t = save_at; t < inTicks; ++t) sys.Update(1.0f / 60.0f, 1, &temp, &jobs);
		res.mRollbackOk = sys.GetStateHash() == res.mHash;
	}
	return res;
}

// ------------------------------------------------------------------ Minimierung
// Gierig: was weggelassen werden kann, ohne die Fehlerklasse zu verlieren, fliegt
// raus. Erst Gelenke, dann Koerper, dann der Boden. Ergebnis ist ein Repro, das
// man von Hand nachbauen kann.
void Minimize(const SceneDesc &d, uint inTicks, std::vector<bool> &keep_body, std::vector<bool> &keep_joint,
              bool &ioGround, int inClass)
{
	auto still_fails = [&](const std::vector<bool> &kb, const std::vector<bool> &kj, bool g) {
		RunResult r = RunDesc(d, kb, kj, g, inTicks, false);
		return r.mV.mHit && r.mV.mClass == inClass;
	};
	for (uint i = 0; i < keep_joint.size(); ++i)
	{
		if (!keep_joint[i]) continue;
		std::vector<bool> kj = keep_joint; kj[i] = false;
		if (still_fails(keep_body, kj, ioGround)) keep_joint = kj;
	}
	for (uint i = 0; i < keep_body.size(); ++i)
	{
		if (!keep_body[i]) continue;
		std::vector<bool> kb = keep_body; kb[i] = false;
		if (still_fails(kb, keep_joint, ioGround)) keep_body = kb;
	}
	if (ioGround && still_fails(keep_body, keep_joint, false)) ioGround = false;
}

void Dump(const SceneDesc &d, const std::vector<bool> &keep_body, const std::vector<bool> &keep_joint, bool inGround)
{
	const PhysicsSettings &st = d.mSettings;
	std::printf("\n--- minimierte Szene ---\n");
	std::printf("Settings: substeps=%u velit=%u posit=%u relax=%u warm=%d soft=%d spec=%d hertz=%.2f damp=%.2f sleep=%d\n",
		st.mNumSubSteps, st.mNumVelocityIterations, st.mNumPositionIterations, st.mNumRelaxIterations,
		(int)st.mUseWarmStarting, (int)st.mUseSoftConstraints, (int)st.mUseSpeculativeContacts,
		(double)st.mContactHertz, (double)st.mContactDampingRatio, (int)st.mAllowSleeping);
	std::printf("Gravity: (%.3f, %.3f, %.3f)   Boden: %s\n",
		(double)d.mGravity.x, (double)d.mGravity.y, (double)d.mGravity.z, inGround && d.mGround ? "ja" : "nein");
	for (uint i = 0; i < d.mBodies.size(); ++i)
	{
		if (!keep_body[i]) continue;
		const BodyCreationSettings &b = d.mBodies[i];
		std::printf("Body %2u: %-16s motion=%d pos=(%.3f,%.3f,%.3f) rot=(%.3f,%.3f,%.3f,%.3f)\n"
		            "         v=(%.3f,%.3f,%.3f) w=(%.3f,%.3f,%.3f) fric=%.2f rest=%.2f dampL=%.2f dampA=%.2f\n"
		            "         gravF=%.2f dof=%u massOverride=%.4g inertiaScale=%.3f sensor=%d gyro=%d ccd=%d vol=%.6g\n",
			i, ShapeName(b.mShape->GetSubType()), (int)b.mMotionType,
			(double)b.mPosition.x, (double)b.mPosition.y, (double)b.mPosition.z,
			(double)b.mRotation.x, (double)b.mRotation.y, (double)b.mRotation.z, (double)b.mRotation.w,
			(double)b.mLinearVelocity.x, (double)b.mLinearVelocity.y, (double)b.mLinearVelocity.z,
			(double)b.mAngularVelocity.x, (double)b.mAngularVelocity.y, (double)b.mAngularVelocity.z,
			(double)b.mFriction, (double)b.mRestitution, (double)b.mLinearDamping, (double)b.mAngularDamping,
			(double)b.mGravityFactor, (unsigned)b.mAllowedDOFs, (double)b.mOverrideMass, (double)b.mInertiaScale,
			(int)b.mIsSensor, (int)b.mApplyGyroscopicForce, (int)b.mMotionQuality, (double)b.mShape->GetVolume());
	}
	static const char *kJointName[] = { "Point", "Hinge", "Distance", "Fixed" };
	for (uint i = 0; i < d.mJoints.size(); ++i)
	{
		if (!keep_joint[i] || !keep_body[d.mJoints[i].mA] || !keep_body[d.mJoints[i].mB]) continue;
		const JointDesc &j = d.mJoints[i];
		std::printf("Joint %2u: %-9s %u <-> %u  achse=(%.3f,%.3f,%.3f) limits=[%.3f, %.3f]\n",
			i, kJointName[(uint)j.mType], j.mA, j.mB,
			(double)j.mAxis.x, (double)j.mAxis.y, (double)j.mAxis.z, (double)j.mLimitsMin, (double)j.mLimitsMax);
	}
	std::printf("--- Ende ---\n");
}

} // anonymous namespace

int main(int argc, char **argv)
{
	uint count = 100;
	uint64 first = 0;
	long only = -1;
	uint ticks = 240;
	bool minimize = false, dump = false;
	if (const char *e = std::getenv("TICKS")) ticks = (uint)std::atoi(e);

	for (int i = 1; i < argc; ++i)
	{
		if (std::strcmp(argv[i], "--seed") == 0 && i + 1 < argc) only = std::atol(argv[++i]);
		else if (std::strcmp(argv[i], "--ticks") == 0 && i + 1 < argc) ticks = (uint)std::atoi(argv[++i]);
		else if (std::strcmp(argv[i], "--minimize") == 0) minimize = true;
		else if (std::strcmp(argv[i], "--dump") == 0) dump = true;
		else if (i == 1) count = (uint)std::atoi(argv[i]);
		else if (i == 2) first = (uint64)std::atoll(argv[i]);
	}
	if (only >= 0) { first = (uint64)only; count = 1; }

	std::printf("TALOS Fuzz — Seeds %llu..%llu, je %u Ticks\n",
		(unsigned long long)first, (unsigned long long)(first + count - 1), ticks);

	uint failed = 0;
	for (uint i = 0; i < count; ++i)
	{
		uint64 seed = first + i;
		SceneDesc d = DescribeScene(seed);
		std::vector<bool> keep_body(d.mBodies.size(), true), keep_joint(d.mJoints.size(), true);
		bool ground = true;

		// Determinismus und Rollback kosten je einen zweiten Lauf — nicht bei jedem
		// Seed, sonst dreifache Laufzeit fuer eine Eigenschaft, die schon bei jedem
		// vierten Seed zuverlaessig auffaellt.
		const bool deep = (seed % 4) == 0 || count == 1;
		RunResult r = RunDesc(d, keep_body, keep_joint, ground, ticks, deep);
		bool det_ok = true;
		if (!r.mV.mHit && deep)
		{
			RunResult r2 = RunDesc(d, keep_body, keep_joint, ground, ticks, false);
			det_ok = r.mHash == r2.mHash;
		}

		if (r.mV.mHit || !r.mRollbackOk || !det_ok)
		{
			++failed;
			std::printf("  Seed %-8llu FEHLER  %s%s%s  (Tick %u, Body %u, %u Koerper, %u Gelenke)\n",
				(unsigned long long)seed,
				r.mV.mHit ? r.mV.mWhat.c_str() : "",
				r.mRollbackOk ? "" : "  I6 Rollback-Hash weicht ab",
				det_ok ? "" : "  I5 Determinismus verletzt",
				r.mV.mTick, r.mV.mBody, (uint)d.mBodies.size(), (uint)d.mJoints.size());
			if (!r.mV.mDetail.empty()) std::printf("            %s\n", r.mV.mDetail.c_str());
			if (minimize && r.mV.mHit)
			{
				Minimize(d, ticks, keep_body, keep_joint, ground, r.mV.mClass);
				uint nb = 0, nj = 0;
				for (bool k : keep_body) nb += k ? 1 : 0;
				for (uint k = 0; k < keep_joint.size(); ++k)
					if (keep_joint[k] && keep_body[d.mJoints[k].mA] && keep_body[d.mJoints[k].mB]) ++nj;
				std::printf("            minimiert auf %u Koerper, %u Gelenke, Boden=%s\n",
					nb, nj, ground && d.mGround ? "ja" : "nein");
				if (dump) Dump(d, keep_body, keep_joint, ground);
			}
		}
		else if (count == 1 || (i % 25) == 24)
			std::printf("  Seed %-8llu ok   Hash %016llx%s\n", (unsigned long long)seed,
				(unsigned long long)r.mHash, deep ? "  [+Determinismus +Rollback]" : "");
		std::fflush(stdout);
	}

	std::printf("\nFuzz: %u Seeds, %u Fehler\n", count, failed);
	return failed == 0 ? 0 : 1;
}
