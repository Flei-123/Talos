#include "PhysicsSystem.h"
#include "Constraints/ConstraintParts.h"
#include "Constraints/Constraint.h"
#include "../Collision/CollisionDispatch.h"
#include "../Core/Profiler.h"
#include "../Core/DetLog.h"
#include "../Core/Hash.h"
#include <algorithm>

namespace Talos {

static float sLengthScale = 1.0f;
void  SetLengthScale(float inScale) { sLengthScale = inScale > 0.0f ? inScale : 1.0f; }
float GetLengthScale() { return sLengthScale; }

// ---------------------------------------------------------------- Soft-Constraint-Parameter §2.4

// ---------------------------------------------------------------- Init / Bodies
void PhysicsSystem::Init(uint inMaxBodies, ObjectVsBroadPhaseLayerFilter *inObjectVsBroadPhase, ObjectLayerPairFilter *inObjectLayerPair)
{
	mBodyManager.Init(inMaxBodies);
	mBroadPhase.Init(&mBodyManager, &mSettings);
	mObjectVsBroadPhaseFilter = inObjectVsBroadPhase;
	mObjectLayerPairFilter = inObjectLayerPair;
	mTick = 0;
}

Body *PhysicsSystem::CreateBody(const BodyCreationSettings &inSettings) { return mBodyManager.AllocateBody(inSettings); }

void PhysicsSystem::AddBody(Body *inBody, bool inActivate)
{
	if (inBody == nullptr) return;
	mBodyManager.AddBody(inBody);
	if (inBody->GetBroadPhaseLayer() == BroadPhaseLayers::STATIC) mBroadPhase.MarkStaticDirty();
	if (!inActivate && inBody->GetMotionProperties() != nullptr) mBodyManager.DeactivateBody(inBody);
}
void PhysicsSystem::OptimizeBroadPhase()
{
	mBroadPhase.UpdateStaticTree();
	mBroadPhase.UpdateDynamicTree(0.0f);
	mBroadPhaseValid = true;
}
void PhysicsSystem::EnsureBroadPhase() const
{
	if (mBroadPhaseValid) return;
	const_cast<PhysicsSystem *>(this)->OptimizeBroadPhase();
}

BodyID PhysicsSystem::CreateAndAddBody(const BodyCreationSettings &inSettings, bool inActivate)
{
	Body *b = CreateBody(inSettings);
	if (b == nullptr) return BodyID();
	AddBody(b, inActivate);
	mBroadPhaseValid = false;
	return b->GetID();
}
void PhysicsSystem::RemoveBody(const BodyID &inID)
{
	Body *b = mBodyManager.TryGetBody(inID);
	if (b != nullptr && b->GetBroadPhaseLayer() == BroadPhaseLayers::STATIC) mBroadPhase.MarkStaticDirty();
	mBroadPhaseValid = false;
	mBodyManager.RemoveBody(inID);
}
void PhysicsSystem::DestroyBody(const BodyID &inID)
{
	Body *b = mBodyManager.TryGetBody(inID);
	if (b != nullptr && b->GetBroadPhaseLayer() == BroadPhaseLayers::STATIC) mBroadPhase.MarkStaticDirty();
	mBroadPhaseValid = false;
	mBodyManager.DestroyBody(inID);
}
void PhysicsSystem::ActivateBody(const BodyID &inID)
{
	Body *b = mBodyManager.TryGetBody(inID);
	if (b != nullptr) mBodyManager.ActivateBody(b);
}
void PhysicsSystem::DeactivateBody(const BodyID &inID)
{
	Body *b = mBodyManager.TryGetBody(inID);
	if (b != nullptr) mBodyManager.DeactivateBody(b);
}
void PhysicsSystem::SetPosition(const BodyID &inID, const RVec3 &inPosition, const Quat &inRotation, bool inActivate)
{
	Body *b = mBodyManager.TryGetBody(inID);
	if (b == nullptr) return;
	b->mRotation = inRotation.Normalized();
	b->mPosition = inPosition + b->mRotation * (b->GetShape()->GetCenterOfMass() * b->GetScale());
	b->CalculateWorldSpaceBounds();
	if (b->GetBroadPhaseLayer() == BroadPhaseLayers::STATIC) mBroadPhase.MarkStaticDirty();
	if (inActivate) mBodyManager.ActivateBody(b);
}
void PhysicsSystem::AddConstraint(Constraint *inConstraint) { if (inConstraint) mConstraints.push_back(Ref<Constraint>(inConstraint)); }
void PhysicsSystem::RemoveConstraint(Constraint *inConstraint)
{
	for (size_t i = 0; i < mConstraints.size(); ++i)
		if (mConstraints[i].GetPtr() == inConstraint) { mConstraints.erase(mConstraints.begin() + i); return; }
}

// ---------------------------------------------------------------- Narrowphase
void PhysicsSystem::FindCollisions(float inDeltaTime, JobSystem *inJobSystem)
{
	TAL_PROFILE_FUNCTION();
	mBroadPhase.FindCollidingPairs(mBodyPairs);
	mManifolds.clear();

	float speculative = mSettings.mUseSpeculativeContacts ? mSettings.mSpeculativeContactDistance * sLengthScale : 0.0f;

	// Pro Paar in fester Reihenfolge sammeln -> deterministisch, auch parallel.
	// §6.6: Der Puffer ist ein Member und behaelt seine Kapazitaet — vorher wurde
	// hier PRO TICK ein vector<vector<>> mit einer Allokation je Body-Paar gebaut
	// (bei 500 Koerpern ueber 2000 malloc/free pro Tick, dazu Allokator-Contention
	// zwischen den Worker-Threads).
	if (mPerPairManifolds.size() < mBodyPairs.size()) mPerPairManifolds.resize(mBodyPairs.size());
	for (size_t i = 0; i < mBodyPairs.size(); ++i) mPerPairManifolds[i].clear();
	std::vector<std::vector<ContactManifold>> &per_pair = mPerPairManifolds;
	auto Process = [&](uint32 begin, uint32 end)
	{
		for (uint32 i = begin; i < end; ++i)
		{
			const BroadPhase::BodyPair &p = mBodyPairs[i];
			Body *b1 = mBodyManager.TryGetBody(p.mBodyA);
			Body *b2 = mBodyManager.TryGetBody(p.mBodyB);
			if (b1 == nullptr || b2 == nullptr) continue;
			if (!b1->IsDynamic() && !b2->IsDynamic() && !b1->IsKinematic() && !b2->IsKinematic()) continue;
			if (!b1->IsActive() && !b2->IsActive()) continue;
			if (mObjectLayerPairFilter != nullptr && !mObjectLayerPairFilter->ShouldCollide(b1->GetObjectLayer(), b2->GetObjectLayer())) continue;
			if (!b1->GetCollisionGroup().CanCollide(b2->GetCollisionGroup())) continue;
			if (!b1->GetWorldSpaceBounds().Overlaps(b2->GetWorldSpaceBounds())) continue;

			CollisionDispatch::sCollideShapeVsShape(b1->GetShape(), b1->GetWorldTransform(), b1->GetScale(),
			                                        b2->GetShape(), b2->GetWorldTransform(), b2->GetScale(),
			                                        SubShapeIDCreator(), SubShapeIDCreator(), speculative, per_pair[i]);
		}
	};
	if (inJobSystem != nullptr && mBodyPairs.size() > 64)
		inJobSystem->ParallelFor((uint32)mBodyPairs.size(), 32, Process);
	else if (!mBodyPairs.empty())
		Process(0, (uint32)mBodyPairs.size());

	mManifoldKeys.clear();
	for (size_t i = 0; i < mBodyPairs.size(); ++i)
		for (ContactManifold &m : per_pair[i])
		{
			SubShapeIDPair key { mBodyPairs[i].mBodyA, mBodyPairs[i].mBodyB, m.mSubShapeID1, m.mSubShapeID2 };
			mManifolds.push_back(m);
			mManifoldKeys.push_back(key);
		}
}

// ---------------------------------------------------------------- Constraint-Vorbereitung
void PhysicsSystem::PrepareContactConstraint(ContactConstraint &c, const ContactManifold &m, float inDeltaTime)
{
	Body *b1 = c.mBody1, *b2 = c.mBody2;
	c.mNormal = m.mWorldSpaceNormal;
	c.mNormal.GetNormalizedPerpendiculars(c.mTangent1, c.mTangent2);

	// §4.5 Material-Paar-Tabelle mit Fallback auf sqrt
	const PhysicsMaterial *mat1 = b1->GetShape()->GetMaterial(m.mSubShapeID1);
	const PhysicsMaterial *mat2 = b2->GetShape()->GetMaterial(m.mSubShapeID2);
	FrictionPair fp;
	if (mMaterialPairs != nullptr) fp = mMaterialPairs->Combine(mat1, mat2);
	else
	{
		MaterialPairTable empty;
		fp = empty.Combine(mat1, mat2);
	}
	// Body-Reibung als Standard, wenn beide Materialien Default sind
	if (mat1 == PhysicsMaterial::sDefault() && mat2 == PhysicsMaterial::sDefault())
	{
		fp.mStaticFriction = Sqrt(b1->GetFriction() * b2->GetFriction());
		fp.mKineticFriction = Sqrt(b1->GetKineticFriction() * b2->GetKineticFriction());
		// Max, not the geometric mean: a ball that loses energy rolling must do so
		// on a floor that was never given a rolling coefficient, and vice versa.
		fp.mRollingFriction = Max(b1->GetRollingFriction(), b2->GetRollingFriction());
	}
	// A29: Beim ZWEITEN Aufruf (nach dem Listener) duerfen die vom Spiel
	// gesetzten Werte nicht wieder ueberschrieben werden.
	if (!c.mSettingsFromListener)
	{
		c.mFriction = fp;
		c.mRestitution = Max(b1->GetRestitution(), b2->GetRestitution());
		c.mIsSensor = b1->IsSensor() || b2->IsSensor();
	}
	c.mNumPoints = m.mNumPoints;
	c.mContactRadius = Min(b1->GetShape()->GetInnerRadius(), b2->GetShape()->GetInnerRadius());

		// §13.2 Regel N1: die Manifold-Punkte sind RELATIV zu m.mBaseOffset. Also
	// muessen die Schwerpunkte in denselben Bezugsrahmen — sonst rechnet der
	// Solver mit Hebelarmen in Kilometergroesse. Im float-Modus ist die Basis
	// null und dieser Ausdruck bit-identisch zu ToVec3(b->GetPosition()).
	Vec3 com1 = ToVec3(b1->GetPosition() - m.mBaseOffset), com2 = ToVec3(b2->GetPosition() - m.mBaseOffset);
	const MotionProperties *mp1 = b1->GetMotionProperties();
	const MotionProperties *mp2 = b2->GetMotionProperties();
	float inv_m1 = mp1 ? mp1->mInvMass * c.mInvMassScale1 : 0.0f;
	float inv_m2 = mp2 ? mp2->mInvMass * c.mInvMassScale2 : 0.0f;

	for (uint i = 0; i < m.mNumPoints; ++i)
	{
		const ManifoldPoint &p = m.mPoints[i];
		ContactConstraint::Point &cp = c.mPoints[i];
		// WICHTIG: BEIDE Anker zeigen auf DENSELBEN Weltpunkt (Mittelpunkt der beiden
		// Manifold-Punkte). Nur dann sind die beiden Impulse exakt entgegengesetzt und
		// erzeugen kein Netto-Drehmoment auf das System — sonst pumpt der Solver
		// ueber tausende Ticks Energie in einen Stapel (Kippen, Buckling).
		Vec3 mid = (p.mPosition1 + p.mPosition2) * 0.5f;
		Vec3 r1 = mid - com1;
		Vec3 r2 = mid - com2;
		cp.mLocalAnchor1 = b1->GetRotation().InverseRotate(r1);
		cp.mLocalAnchor2 = b2->GetRotation().InverseRotate(r2);
		cp.mArm1 = r1;
		cp.mArm2 = r2;
		cp.mSeparation = p.mSeparation;      // Basis-Separation (Box2D: adjustedSeparation)
		cp.mFrictionAnchor1 = cp.mLocalAnchor1;
		cp.mFrictionAnchor2 = cp.mLocalAnchor2;
		cp.mHasFrictionAnchor = false;
		cp.mFeatureID = p.mFeatureID;

		auto EffectiveMass = [&](const Vec3 &inDir) -> float
		{
			float k = inv_m1 + inv_m2;
			if (mp1) { Vec3 a = mp1->MultiplyWorldSpaceInverseInertiaByVector(b1->GetRotation(), r1.Cross(inDir)) * c.mInvInertiaScale1; k += a.Cross(r1).Dot(inDir); }
			if (mp2) { Vec3 a = mp2->MultiplyWorldSpaceInverseInertiaByVector(b2->GetRotation(), r2.Cross(inDir)) * c.mInvInertiaScale2; k += a.Cross(r2).Dot(inDir); }
			return k > 0.0f ? 1.0f / k : 0.0f;
		};
		cp.mNormalMass = EffectiveMass(c.mNormal);
		cp.mTangentMass1 = EffectiveMass(c.mTangent1);
		cp.mTangentMass2 = EffectiveMass(c.mTangent2);
		// Coulomb-Reibung ist ISOTROP in der Kontaktebene. Sind die effektiven Massen
		// entlang t1 und t2 verschieden, zeigt das Impuls-Inkrement nicht mehr
		// entgegen dem Schlupf und die Punkte eines Manifolds reiben in leicht
		// verschiedene Richtungen (gemessener Netto-Verlust bis 5.6 %).
		if (mSettings.mTangentMassMode == 1) cp.mTangentMass1 = cp.mTangentMass2 = Min(cp.mTangentMass1, cp.mTangentMass2);
		else if (mSettings.mTangentMassMode == 2) cp.mTangentMass1 = cp.mTangentMass2 = 0.5f * (cp.mTangentMass1 + cp.mTangentMass2);

		Vec3 v1 = mp1 ? mp1->GetPointVelocityCOM(r1) : Vec3::sZero();
		Vec3 v2 = mp2 ? mp2->GetPointVelocityCOM(r2) : Vec3::sZero();
		cp.mRelativeVelocity = (v2 - v1).Dot(c.mNormal);

		// Rolling resistance acts at the lever arm of whatever rolls: the distance
		// from the centre of mass down to the contact. The inner radius of the pair
		// would be the thickness of a thin floor slab instead.
		float lever = c.mRollingRadius;
		if (b1->IsDynamic()) lever = i == 0 ? Abs(r1.Dot(c.mNormal)) : Min(lever, Abs(r1.Dot(c.mNormal)));
		if (b2->IsDynamic()) lever = i == 0 && !b1->IsDynamic() ? Abs(r2.Dot(c.mNormal)) : Min(lever, Abs(r2.Dot(c.mNormal)));
		c.mRollingRadius = lever;
	}

	// Roll- und Bohrreibung (§4.4)
	auto AngularMass = [&](const Vec3 &inAxis) -> float
	{
		float k = 0.0f;
		if (mp1) k += mp1->MultiplyWorldSpaceInverseInertiaByVector(b1->GetRotation(), inAxis).Dot(inAxis);
		if (mp2) k += mp2->MultiplyWorldSpaceInverseInertiaByVector(b2->GetRotation(), inAxis).Dot(inAxis);
		return k > 0.0f ? 1.0f / k : 0.0f;
	};
	c.mSpinMass = AngularMass(c.mNormal);
	c.mRollingMass = 0.5f * (AngularMass(c.mTangent1) + AngularMass(c.mTangent2));
}

// ---------------------------------------------------------------- Solver
void PhysicsSystem::WarmStartContact(ContactConstraint &c)
{
	Body *b1 = c.mBody1, *b2 = c.mBody2;
	MotionProperties *mp1 = b1->GetMotionProperties();
	MotionProperties *mp2 = b2->GetMotionProperties();
	for (uint i = 0; i < c.mNumPoints; ++i)
	{
		ContactConstraint::Point &cp = c.mPoints[i];
		Vec3 r1 = cp.mArm1, r2 = cp.mArm2;
		Vec3 impulse = c.mNormal * cp.mNormalImpulse + c.mTangent1 * cp.mTangentImpulse1 + c.mTangent2 * cp.mTangentImpulse2;
		if (mp1 && b1->IsDynamic())
		{
			mp1->mLinearVelocity -= mp1->MultiplyInvMassByVector(impulse) * c.mInvMassScale1;
			mp1->mAngularVelocity -= mp1->MultiplyWorldSpaceInverseInertiaByVector(b1->GetRotation(), r1.Cross(impulse)) * c.mInvInertiaScale1;
		}
		if (mp2 && b2->IsDynamic())
		{
			mp2->mLinearVelocity += mp2->MultiplyInvMassByVector(impulse) * c.mInvMassScale2;
			mp2->mAngularVelocity += mp2->MultiplyWorldSpaceInverseInertiaByVector(b2->GetRotation(), r2.Cross(impulse)) * c.mInvInertiaScale2;
		}
	}
}

void PhysicsSystem::SolveContact(ContactConstraint &c, float h, bool inUseBias)
{
	if (c.mIsSensor) return;
	Body *b1 = c.mBody1, *b2 = c.mBody2;
	MotionProperties *mp1 = b1->GetMotionProperties();
	MotionProperties *mp2 = b2->GetMotionProperties();
	bool dyn1 = mp1 && b1->IsDynamic();
	bool dyn2 = mp2 && b2->IsDynamic();
	if (!dyn1 && !dyn2) return;

	float inv_m1 = dyn1 ? mp1->mInvMass * c.mInvMassScale1 : 0.0f;
	float inv_m2 = dyn2 ? mp2->mInvMass * c.mInvMassScale2 : 0.0f;
	// §13.2 Regel N1: die Manifold-Punkte sind RELATIV zu m.mBaseOffset. Also
	// muessen die Schwerpunkte in denselben Bezugsrahmen — sonst rechnet der
	// Solver mit Hebelarmen in Kilometergroesse. Im float-Modus ist die Basis
	// null und dieser Ausdruck bit-identisch zu ToVec3(b->GetPosition()).
#ifdef TAL_DOUBLE_PRECISION
	// §13.2 Regel N1: hier zaehlen NUR Differenzen ((com2+r2)-(com1+r1)). Also
	// Body 1 als Bezugspunkt nehmen und die Differenz in DOUBLE bilden — sonst
	// haette der Ausdruck bei 100 km Weltkoordinaten 8 mm Rauschen, mehr als
	// der Kontakt-Slop selbst.
	Vec3 com1 = Vec3::sZero(), com2 = ToVec3(b2->GetPosition() - b1->GetPosition());
#else
	Vec3 com1 = ToVec3(b1->GetPosition()), com2 = ToVec3(b2->GetPosition());
#endif

	// §2.4 hertz = min(30, 0.25/h). Kontakte gegen STATISCHE Bodies duerfen steifer
	// sein (doppelte Frequenz) — sonst sackt ein hoher Stapel auf dem Boden durch.
	// §2.4: Die Kontaktfeder darf hoechstens 1/4 der Substep-Rate schwingen, sonst
	// wird das implizite Euler-Schema instabil. Kontakte gegen STATISCHE Bodies
	// duerfen doppelt steif sein — aber die Verdopplung MUSS ebenfalls unter der
	// Kappe bleiben. Vorher wurde erst gekappt und DANN verdoppelt; mit
	// mContactHertz >= 0.25/h flog der Stapel dadurch reproduzierbar auseinander.
	float hertz_cap = 0.25f / Max(h, 1.0e-6f);
	float hertz = mSettings.mContactHertz;
	if ((!dyn1 || !dyn2) && mSettings.mStiffStaticContacts) hertz *= 2.0f;
	hertz = Min(hertz, hertz_cap);
	SoftParams soft = SoftParams::sCreate(hertz, mSettings.mContactDampingRatio, h);
	float inv_h = h > 0.0f ? 1.0f / h : 0.0f;
	float slop = mSettings.mLinearSlop * sLengthScale;

	// Rotations do not change during the velocity solve.
	const Quat frame1 = dyn1 ? mp1->GetWorldSpaceInertiaFrame(b1->GetRotation()) : Quat::sIdentity();
	const Quat frame2 = dyn2 ? mp2->GetWorldSpaceInertiaFrame(b2->GetRotation()) : Quat::sIdentity();

	auto ApplyImpulse = [&](const Vec3 &inImpulse, const Vec3 &r1, const Vec3 &r2)
	{
		if (dyn1)
		{
			mp1->mLinearVelocity -= mp1->MultiplyInvMassByVector(inImpulse) * c.mInvMassScale1;
			mp1->mAngularVelocity -= mp1->MultiplyInverseInertiaInFrame(frame1, r1.Cross(inImpulse)) * c.mInvInertiaScale1;
		}
		if (dyn2)
		{
			mp2->mLinearVelocity += mp2->MultiplyInvMassByVector(inImpulse) * c.mInvMassScale2;
			mp2->mAngularVelocity += mp2->MultiplyInverseInertiaInFrame(frame2, r2.Cross(inImpulse)) * c.mInvInertiaScale2;
		}
	};

	// --- Normalrichtung
	// Die vier Punkte eines Manifolds werden gegen DENSELBEN Geschwindigkeitszustand
	// geloest und ihre Impulse gemeinsam angewendet (Jacobi innerhalb des Manifolds).
	// Sequentielles Anwenden erzeugt sonst ein systematisches Restdrehmoment, das
	// hohe Stapel ueber Tausende Ticks aufschaukelt.
	float total_normal_impulse = 0.0f;
	{
		// Jacobi: alle Punkte gegen DENSELBEN Geschwindigkeitszustand.
		// Gauss-Seidel: Punkt i sieht bereits die Impulse von 0..i-1.
		// Jacobi ueber die 4 Punkte einer Boxflaeche ueberschaetzt den Gesamtimpuls um
		// bis zu Faktor 4 (jeder Punkt rechnet, als muesse er den Koerper allein
		// stoppen) — dadurch wird der Kontakt effektiv weicher/instabiler.
		// Die Rotationen aendern sich waehrend des Geschwindigkeits-Solves NICHT,
		// deshalb sind r1/r2 in beiden Varianten identisch.
		const bool jacobi = mSettings.mJacobiManifold && c.mUseJacobi;
		// Gedaempftes Jacobi (omega = 1/npts): ungedaempftes Jacobi ueberschaetzt den
		// Gesamtimpuls um bis zu Faktor npts (jeder Punkt rechnet gegen denselben
		// Zustand, als muesse er allein stoppen) -> der Kontakt bouncte mit e~1.44
		// (gemessen: Zylinder aus 4 m, -7.7 -> +11.1 m/s, Limit-Cycle weil der
		// akkumulierte Impuls im naechsten Schritt auf 0 kollabierte).
		// Reines Gauss-Seidel vermeidet den Overshoot, erzeugt aber bei (nahezu)
		// symmetrischen Manifolds systematisch UNGLEICHE Punktimpulse -> Netto-
		// Drehmoment pro Tick (gemessen: Kapsel landet senkrecht auf Zylinder,
		// Zylinder bekommt w=(-1.0,-0.1,-2.2) rad/s aus dem Nichts).
		// omega = 1/npts ist der klassisch stabile Dämpfungsfaktor: die Kopplung
		// ueber ein Manifold ist <= npts, also bleibt die Iteration kontrahierend,
		// und der Fixpunkt ist derselbe wie bei Gauss-Seidel (LCP).
		const float omega = jacobi ? 1.0f / (float)c.mNumPoints : 1.0f;
		Vec3 v1_0 = mp1 ? mp1->mLinearVelocity : Vec3::sZero();
		Vec3 w1_0 = mp1 ? mp1->mAngularVelocity : Vec3::sZero();
		Vec3 v2_0 = mp2 ? mp2->mLinearVelocity : Vec3::sZero();
		Vec3 w2_0 = mp2 ? mp2->mAngularVelocity : Vec3::sZero();
		Vec3 r1s[cMaxContactPoints], r2s[cMaxContactPoints];
		float applied[cMaxContactPoints] = { 0, 0, 0, 0 };
		for (uint i = 0; i < c.mNumPoints; ++i)
		{
			ContactConstraint::Point &cp = c.mPoints[i];
			Vec3 r1 = cp.mArm1, r2 = cp.mArm2;
			r1s[i] = r1; r2s[i] = r2;
			Vec3 a1 = b1->GetRotation() * cp.mLocalAnchor1;
			Vec3 a2 = b2->GetRotation() * cp.mLocalAnchor2;
			float s = cp.mSeparation + ((com2 + a2) - (com1 + a1)).Dot(c.mNormal);

			float bias = 0.0f, mass_scale = 1.0f, impulse_scale = 0.0f;
			if (s > 0.0f)
			{
				// §3.4 Speculative Contact
				bias = s * inv_h;
			}
			else if (inUseBias)
			{
				bias = Max(soft.mBiasRate * s, -mSettings.mMaxBiasVelocity * GetLengthScale());
				mass_scale = soft.mMassScale;
				impulse_scale = soft.mImpulseScale;
			}
			float vn;
			if (jacobi)
				vn = ((v2_0 + w2_0.Cross(r2)) - (v1_0 + w1_0.Cross(r1))).Dot(c.mNormal);
			else
			{
				Vec3 pv1 = mp1 ? mp1->GetPointVelocityCOM(r1) : Vec3::sZero();
				Vec3 pv2 = mp2 ? mp2->GetPointVelocityCOM(r2) : Vec3::sZero();
				vn = (pv2 - pv1).Dot(c.mNormal);
			}
			float impulse = -cp.mNormalMass * mass_scale * (vn + bias) - impulse_scale * cp.mNormalImpulse;
			float new_impulse = Max(cp.mNormalImpulse + impulse, 0.0f);
			if (jacobi) new_impulse = cp.mNormalImpulse + omega * (new_impulse - cp.mNormalImpulse);
			applied[i] = new_impulse - cp.mNormalImpulse;
			cp.mNormalImpulse = new_impulse;
			total_normal_impulse += new_impulse;
			if (!jacobi && applied[i] != 0.0f) ApplyImpulse(c.mNormal * applied[i], r1, r2);
		}
		if (jacobi)
			for (uint i = 0; i < c.mNumPoints; ++i)
				if (applied[i] != 0.0f) ApplyImpulse(c.mNormal * applied[i], r1s[i], r2s[i]);
	}

	// --- Reibung (§4): Haft- oder Gleitkoeffizient je nach sliding-Bit.
	// Hier bewusst sequentiell (Gauss-Seidel): gemessen deutlich stabiler als Jacobi.
	float mu = c.mSliding ? c.mFriction.mKineticFriction : c.mFriction.mStaticFriction;
	// Wie in Normalenrichtung: die Punkte EINES Manifolds gegen DENSELBEN
	// Geschwindigkeitszustand loesen. Sequentiell (Gauss-Seidel) dreht der Impuls
	// von Punkt 0 den Koerper leicht, Punkt 1 kompensiert teilweise dagegen usw. —
	// gemessen war dann JEDER Punkt am Kegelrand (|Pt_i| = mu*Pn_i), die VEKTORIELLE
	// Summe aber nur 0.757*mu*Pn. Dadurch hielt eine Kiste erst ~0.8 Grad unterhalb
	// von atan(mu) statt genau dort (§18 Z6).
	const bool jac_f = mSettings.mJacobiFriction;
	// §4.1: Schlupfrichtung EINMAL pro Manifold aus dem Manifold-Schwerpunkt bestimmen.
	// Sonst bekommt jeder der 4 Punkte einer Boxflaeche eine leicht andere Richtung
	// (die Normalimpuls-Verteilung auf 4 Punkte ist statisch unbestimmt, dadurch
	// entsteht eine kleine Scheindrehung). Gemessen war dann jeder Punkt am
	// Kegelrand |Pt_i| = mu*Pn_i, die VEKTORIELLE Summe aber nur 0.944*mu*Pn —
	// eine Kiste hielt deshalb erst 0.8 Grad unterhalb von atan(mu).
	// Die Drehung um die Normale deckt die separate Bohrreibung ab (§4.4).
	Vec3 shared_vrel = Vec3::sZero();
	if (mSettings.mSharedFrictionDirection && c.mNumPoints > 0)
	{
		Vec3 rc1 = Vec3::sZero(), rc2 = Vec3::sZero();
		for (uint i = 0; i < c.mNumPoints; ++i)
		{
			rc1 += c.mPoints[i].mArm1;
			rc2 += c.mPoints[i].mArm2;
		}
		float inv_n = 1.0f / (float)c.mNumPoints;
		rc1 *= inv_n; rc2 *= inv_n;
		Vec3 cv1 = mp1 ? mp1->GetPointVelocityCOM(rc1) : Vec3::sZero();
		Vec3 cv2 = mp2 ? mp2->GetPointVelocityCOM(rc2) : Vec3::sZero();
		shared_vrel = cv2 - cv1 - c.mSurfaceVelocity;
	}
	Vec3 fv1_0 = mp1 ? mp1->mLinearVelocity : Vec3::sZero();
	Vec3 fw1_0 = mp1 ? mp1->mAngularVelocity : Vec3::sZero();
	Vec3 fv2_0 = mp2 ? mp2->mLinearVelocity : Vec3::sZero();
	Vec3 fw2_0 = mp2 ? mp2->mAngularVelocity : Vec3::sZero();
	Vec3 fr1s[cMaxContactPoints], fr2s[cMaxContactPoints];
	Vec3 fimp[cMaxContactPoints] = { Vec3::sZero(), Vec3::sZero(), Vec3::sZero(), Vec3::sZero() };
	for (uint i = 0; i < c.mNumPoints; ++i)
	{
		ContactConstraint::Point &cp = c.mPoints[i];
		Vec3 r1 = cp.mArm1, r2 = cp.mArm2;
		fr1s[i] = r1; fr2s[i] = r2;
		Vec3 v1, v2;
		if (jac_f) { v1 = fv1_0 + fw1_0.Cross(r1); v2 = fv2_0 + fw2_0.Cross(r2); }
		else { v1 = mp1 ? mp1->GetPointVelocityCOM(r1) : Vec3::sZero(); v2 = mp2 ? mp2->GetPointVelocityCOM(r2) : Vec3::sZero(); }
		if (mp1 == nullptr) v1 = Vec3::sZero();
		if (mp2 == nullptr) v2 = Vec3::sZero();
		Vec3 vrel = v2 - v1 - c.mSurfaceVelocity;      // §11.3 Surface Velocity (Foerderbaender)
		if (mSettings.mSharedFrictionDirection) vrel = shared_vrel;
		float max_friction = mu * cp.mNormalImpulse;

		// §13.8: Positionsfehler zwischen den Reibungsankern als Bias. Das haelt einen
		// Stapel wirklich fest, statt nur die Geschwindigkeit auf 0 zu regeln.
		float bias_t1 = 0.0f, bias_t2 = 0.0f;
		if (inUseBias && cp.mHasFrictionAnchor && mSettings.mUseFrictionAnchors)
		{
			Vec3 fa1 = com1 + b1->GetRotation() * cp.mFrictionAnchor1;
			Vec3 fa2 = com2 + b2->GetRotation() * cp.mFrictionAnchor2;
			Vec3 drift = fa2 - fa1;
			drift = drift - c.mNormal * drift.Dot(c.mNormal);
			bias_t1 = soft.mBiasRate * drift.Dot(c.mTangent1);
			bias_t2 = soft.mBiasRate * drift.Dot(c.mTangent2);
		}

		float vt1 = vrel.Dot(c.mTangent1) + bias_t1;
		float vt2 = vrel.Dot(c.mTangent2) + bias_t2;
		float new1 = cp.mTangentImpulse1 - cp.mTangentMass1 * vt1;
		float new2 = cp.mTangentImpulse2 - cp.mTangentMass2 * vt2;

		// §4.1 Coulomb-Kegel ist ein KREIS: |(t1,t2)| <= mu*Pn.
		// Vorher wurde jede Tangentialachse EINZELN geklammert (Box statt Kreis);
		// in diagonaler Richtung erlaubte das bis zu sqrt(2)*mu*Pn und eine Kiste
		// blieb dadurch noch deutlich OBERHALB von atan(mu) auf der Rampe kleben.
		float len = Sqrt(new1 * new1 + new2 * new2);
		bool saturated = len > max_friction;
		if (saturated && len > 1.0e-12f)
		{
			// §4.1: Beim GLEITEN zeigt die Coulomb-Reibung exakt entgegen dem Schlupf.
			// Der inkrementelle Ansatz new = alt - m_t * v_t skaliert t1 und t2 mit
			// UNTERSCHIEDLICHEN effektiven Massen; blosses Herunterskalieren auf den
			// Kegelrand behaelt diese Schieflage bei. Gemessen war dadurch jeder
			// Punkt zwar am Kegelrand, die Richtungen aber bis zu 39 Grad
			// auseinander -> netto nur 0.944*mu*Pn (Kiste rutschte zu frueh).
			float vlen = Sqrt(vt1 * vt1 + vt2 * vt2);
			if (mSettings.mSlipAlignedFriction && c.mSliding && vlen > mSettings.mSlipAlignedThreshold * sLengthScale)
			{
				new1 = -max_friction * (vt1 / vlen);
				new2 = -max_friction * (vt2 / vlen);
			}
			else
			{
				float scale = max_friction / len;
				new1 *= scale;
				new2 *= scale;
			}
		}
		float imp1 = new1 - cp.mTangentImpulse1;
		float imp2 = new2 - cp.mTangentImpulse2;
		cp.mTangentImpulse1 = new1;
		cp.mTangentImpulse2 = new2;

		// Gleitet der Kontakt (Kegelgrenze erreicht), duerfen die Anker nicht
		// weiter "gedehnt" werden -> auf den aktuellen Punkt zuruecksetzen.
		if (mSettings.mUseFrictionAnchors && (!cp.mHasFrictionAnchor || saturated))
		{
			Vec3 mid = (com1 + b1->GetRotation() * cp.mLocalAnchor1
			            + com2 + b2->GetRotation() * cp.mLocalAnchor2) * 0.5f;
			cp.mFrictionAnchor1 = b1->GetRotation().InverseRotate(mid - com1);
			cp.mFrictionAnchor2 = b2->GetRotation().InverseRotate(mid - com2);
			cp.mHasFrictionAnchor = true;
		}

		fimp[i] = c.mTangent1 * imp1 + c.mTangent2 * imp2;
		if (!jac_f) ApplyImpulse(fimp[i], r1, r2);
	}
	if (jac_f)
		for (uint i = 0; i < c.mNumPoints; ++i)
			if (fimp[i] != Vec3::sZero()) ApplyImpulse(fimp[i], fr1s[i], fr2s[i]);

	// --- Bohrreibung um die Kontaktnormale (§4.4)
	// Both torques also run without a normal force: the clamp then takes back
	// what an earlier pass of this substep applied.
	if (mSettings.mUseSpinFriction && c.mFriction.mSpinFriction > 0.0f)
	{
		Vec3 w1 = mp1 ? mp1->mAngularVelocity : Vec3::sZero();
		Vec3 w2 = mp2 ? mp2->mAngularVelocity : Vec3::sZero();
		float wn = (w2 - w1).Dot(c.mNormal);
		float imp = -c.mSpinMass * wn;
		float max_spin = c.mFriction.mSpinFriction * total_normal_impulse * Max(c.mContactRadius, slop);
		float new_imp = Clamp(c.mSpinImpulse + imp, -max_spin, max_spin);
		imp = new_imp - c.mSpinImpulse;
		c.mSpinImpulse = new_imp;
		Vec3 ang = c.mNormal * imp;
		if (dyn1) mp1->mAngularVelocity -= mp1->MultiplyInverseInertiaInFrame(frame1, ang) * c.mInvInertiaScale1;
		if (dyn2) mp2->mAngularVelocity += mp2->MultiplyInverseInertiaInFrame(frame2, ang) * c.mInvInertiaScale2;
	}
	// --- Rollreibung: Widerstandsmoment, NICHT globales Damping (§4.4)
	if (mSettings.mUseRollingFriction && c.mFriction.mRollingFriction > 0.0f)
	{
		Vec3 w1 = mp1 ? mp1->mAngularVelocity : Vec3::sZero();
		Vec3 w2 = mp2 ? mp2->mAngularVelocity : Vec3::sZero();
		Vec3 wrel = w2 - w1;
		Vec3 wperp = wrel - c.mNormal * wrel.Dot(c.mNormal);
		float len = wperp.Length();
		if (len > 1.0e-8f)
		{
			float imp = -c.mRollingMass * len;
			float max_roll = c.mFriction.mRollingFriction * total_normal_impulse * Max(c.mRollingRadius, slop);
			float new_imp = Clamp(c.mRollingImpulse + imp, -max_roll, max_roll);
			imp = new_imp - c.mRollingImpulse;
			c.mRollingImpulse = new_imp;
			Vec3 ang = (wperp / len) * imp;
			if (dyn1) mp1->mAngularVelocity -= mp1->MultiplyInverseInertiaInFrame(frame1, ang) * c.mInvInertiaScale1;
			if (dyn2) mp2->mAngularVelocity += mp2->MultiplyInverseInertiaInFrame(frame2, ang) * c.mInvInertiaScale2;
		}
	}
}


// ---------------------------------------------------------------- Positions-Pass (NGS)
// Korrigiert Durchdringung durch direkte Lageaenderung. Beruehrt die
// Geschwindigkeiten NICHT und traegt damit keine Energie ein.
void PhysicsSystem::SolveContactPosition(ContactConstraint &c, float inBaumgarte)
{
	if (c.mIsSensor) return;
	Body *b1 = c.mBody1, *b2 = c.mBody2;
	MotionProperties *mp1 = b1->GetMotionProperties();
	MotionProperties *mp2 = b2->GetMotionProperties();
	bool dyn1 = mp1 && b1->IsDynamic();
	bool dyn2 = mp2 && b2->IsDynamic();
	if (!dyn1 && !dyn2) return;
	float inv_m1 = dyn1 ? mp1->mInvMass * c.mInvMassScale1 : 0.0f;
	float inv_m2 = dyn2 ? mp2->mInvMass * c.mInvMassScale2 : 0.0f;
	float slop = mSettings.mLinearSlop * GetLengthScale();
	float max_correction = mSettings.mMaxPenetrationDistance * GetLengthScale();

	// WICHTIG (gleiche Regel wie im Geschwindigkeits-Solver): die Punkte EINES
	// Manifolds werden gegen DENSELBEN Lagezustand geloest und ihre Korrekturen
	// danach gemeinsam angewendet (Jacobi innerhalb des Manifolds).
	// Vorher lief dieser Pass sequentiell (Gauss-Seidel): Punkt 2 sah bereits die
	// von Punkt 1 erzeugte Drehung, wodurch pro Iteration ein systematisches
	// Restdrehmoment uebrig blieb. Bei einem Turm summierte sich das ueber die
	// Stockwerke auf und der Stapel knickte reproduzierbar seitlich weg
	// (ab ~15 Bloecken; mit abgeschaltetem Positions-Pass war er stabil).
	Vec3 r1s[cMaxContactPoints], r2s[cMaxContactPoints];
	float applied[cMaxContactPoints] = { 0, 0, 0, 0 };
	Quat rot1 = b1->GetRotation(), rot2 = b2->GetRotation();
	// §13.2 Regel N1: die Manifold-Punkte sind RELATIV zu m.mBaseOffset. Also
	// muessen die Schwerpunkte in denselben Bezugsrahmen — sonst rechnet der
	// Solver mit Hebelarmen in Kilometergroesse. Im float-Modus ist die Basis
	// null und dieser Ausdruck bit-identisch zu ToVec3(b->GetPosition()).
#ifdef TAL_DOUBLE_PRECISION
	// §13.2 Regel N1: hier zaehlen NUR Differenzen ((com2+r2)-(com1+r1)). Also
	// Body 1 als Bezugspunkt nehmen und die Differenz in DOUBLE bilden — sonst
	// haette der Ausdruck bei 100 km Weltkoordinaten 8 mm Rauschen, mehr als
	// der Kontakt-Slop selbst.
	Vec3 com1 = Vec3::sZero(), com2 = ToVec3(b2->GetPosition() - b1->GetPosition());
#else
	Vec3 com1 = ToVec3(b1->GetPosition()), com2 = ToVec3(b2->GetPosition());
#endif
	for (uint i = 0; i < c.mNumPoints; ++i)
	{
		ContactConstraint::Point &cp = c.mPoints[i];
		Vec3 r1 = rot1 * cp.mLocalAnchor1;
		Vec3 r2 = rot2 * cp.mLocalAnchor2;
		r1s[i] = r1; r2s[i] = r2;
		float s = cp.mSeparation + ((com2 + r2) - (com1 + r1)).Dot(c.mNormal);
		if (s > -slop) continue;

		float cerr = Clamp(inBaumgarte * (s + slop), -max_correction, 0.0f);
		float lambda = -cp.mNormalMass * cerr;
		float old_impulse = cp.mPositionImpulse;
		cp.mPositionImpulse = Max(old_impulse + lambda, 0.0f);
		applied[i] = cp.mPositionImpulse - old_impulse;
	}
	Vec3 dx1 = Vec3::sZero(), dx2 = Vec3::sZero(), dw1 = Vec3::sZero(), dw2 = Vec3::sZero();
	for (uint i = 0; i < c.mNumPoints; ++i)
	{
		if (applied[i] <= 0.0f) continue;
		Vec3 p = c.mNormal * applied[i];
		if (dyn1)
		{
			dx1 -= p * inv_m1;
			dw1 -= mp1->MultiplyWorldSpaceInverseInertiaByVector(rot1, r1s[i].Cross(p)) * c.mInvInertiaScale1;
		}
		if (dyn2)
		{
			dx2 += p * inv_m2;
			dw2 += mp2->MultiplyWorldSpaceInverseInertiaByVector(rot2, r2s[i].Cross(p)) * c.mInvInertiaScale2;
		}
	}
	if (dyn1) { b1->mPosition += RVec3(dx1); b1->mRotation = rot1.IntegrateAngularVelocity(dw1, 1.0f); }
	if (dyn2) { b2->mPosition += RVec3(dx2); b2->mRotation = rot2.IntegrateAngularVelocity(dw2, 1.0f); }
}

} // namespace Talos
