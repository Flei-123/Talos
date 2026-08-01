// Tal/Physics/Ragdoll/Ragdoll.cpp — §18 S22
#include "Ragdoll.h"
#include <algorithm>

namespace Talos {

// ================================================================ Skeleton
uint Skeleton::AddJoint(const std::string &inName, int inParent, const Vec3 &inPosition)
{
	Joint j;
	j.mName = inName;
	j.mParent = inParent;
	j.mPosition = inPosition;
	mJoints.push_back(j);
	return (uint)mJoints.size() - 1;
}

int Skeleton::FindJoint(const std::string &inName) const
{
	for (uint i = 0; i < mJoints.size(); ++i)
		if (mJoints[i].mName == inName) return (int)i;
	return -1;
}

bool Skeleton::AreParentsBeforeChildren() const
{
	// Jede Vorwärtskinematik setzt das voraus. Lieber einmal prüfen als in einer
	// halb aktualisierten Haltung nach dem Fehler suchen.
	for (uint i = 0; i < mJoints.size(); ++i)
		if (mJoints[i].mParent >= (int)i) return false;
	return true;
}

SkeletonPose SkeletonPose::sLerp(const SkeletonPose &inA, const SkeletonPose &inB, float inT)
{
	SkeletonPose out;
	uint n = Min(inA.Size(), inB.Size());
	out.Resize(n);
	for (uint i = 0; i < n; ++i)
	{
		out.mPositions[i] = inA.mPositions[i] + (inB.mPositions[i] - inA.mPositions[i]) * inT;
		out.mRotations[i] = Quat::sSlerp(inA.mRotations[i], inB.mRotations[i], inT);
	}
	return out;
}

// ================================================================ Stabilize
bool RagdollSettings::Stabilize()
{
	// §18 S22: Das eigentliche Problem eines Ragdolls sind nicht die Gelenke,
	// sondern die MASSENVERHÄLTNISSE. Ein iterativer Solver bekommt ein Gelenk
	// zwischen 40 kg und 0,3 kg nicht ruhig — der leichte Körper wird bei jeder
	// Korrektur weggeschleudert und zieht das Gelenk wieder auf.
	if (mParts.size() < 2) return false;
	bool changed = false;

	// Erst die absurd leichten Glieder anheben: kein Glied unter 2 % des schwersten.
	float heaviest = 0.0f;
	for (const RagdollPart &p : mParts) heaviest = Max(heaviest, p.mMass);
	float floor_mass = heaviest * 0.02f;
	for (RagdollPart &p : mParts)
		if (p.mMass < floor_mass) { p.mMass = floor_mass; changed = true; }

	// Dann paarweise entlang der Kette: Kind zu Elternteil höchstens 1:ratio.
	for (uint i = 0; i < mParts.size(); ++i)
	{
		RagdollPart &child = mParts[i];
		if (child.mParent < 0 || child.mParent >= (int)mParts.size()) continue;
		RagdollPart &parent = mParts[child.mParent];
		float ratio = parent.mMass / Max(1.0e-6f, child.mMass);
		if (ratio > mMaxInertiaRatio)
		{
			child.mMass = parent.mMass / mMaxInertiaRatio;
			changed = true;
		}
	}
	return changed;
}

// ================================================================ Ragdoll
Ragdoll::Ragdoll(const RagdollSettings &inSettings, PhysicsSystem &inSystem)
	: mSettings(inSettings), mSystem(&inSystem)
{
	mBodies.resize(mSettings.mParts.size());
	mConstraints.resize(mSettings.mParts.size());
}

Ragdoll::~Ragdoll()
{
	RemoveFromPhysicsSystem();
}

void Ragdoll::AddToPhysicsSystem(bool inActivate)
{
	if (mAdded || mSystem == nullptr) return;
	// 1. Körper
	for (uint i = 0; i < mSettings.mParts.size(); ++i)
	{
		const RagdollPart &p = mSettings.mParts[i];
		BodyCreationSettings s(p.mShape.GetPtr(), p.mPosition, p.mRotation, EMotionType::Dynamic, mSettings.mLayer);
		s.mOverrideMass = p.mMass;
		s.mLinearDamping = 0.05f;
		s.mAngularDamping = 0.1f;
		mBodies[i] = mSystem->CreateAndAddBody(s, inActivate);
	}
	// 2. Gelenke — erst jetzt, wenn alle Körper existieren.
	for (uint i = 0; i < mSettings.mParts.size(); ++i)
	{
		const RagdollPart &p = mSettings.mParts[i];
		if (p.mParent < 0 || p.mParent >= (int)mBodies.size()) continue;
		Body *parent = mSystem->TryGetBody(mBodies[p.mParent]);
		Body *child = mSystem->TryGetBody(mBodies[i]);
		if (parent == nullptr || child == nullptr) continue;

		SwingTwistConstraintSettings st;
		st.mSpace = EConstraintSpace::WorldSpace;
		st.mPoint1 = st.mPoint2 = p.mJointPosition;
		st.mTwistAxis1 = st.mTwistAxis2 = p.mTwistAxis;
		st.mPlaneAxis1 = st.mPlaneAxis2 = p.mPlaneAxis;
		st.mNormalHalfConeAngle = p.mNormalHalfConeAngle;
		st.mPlaneHalfConeAngle = p.mPlaneHalfConeAngle;
		st.mTwistMinAngle = p.mTwistMinAngle;
		st.mTwistMaxAngle = p.mTwistMaxAngle;
		st.mMaxFrictionTorque = p.mMaxFrictionTorque;
		SwingTwistConstraint *c = new SwingTwistConstraint(*parent, *child, st);
		mConstraints[i] = Ref<Constraint>(c);
		mSystem->AddConstraint(c);
	}
	mAdded = true;
}

void Ragdoll::RemoveFromPhysicsSystem()
{
	if (!mAdded || mSystem == nullptr) return;
	for (Ref<Constraint> &c : mConstraints)
		if (c.GetPtr() != nullptr) mSystem->RemoveConstraint(c.GetPtr());
	for (BodyID id : mBodies)
		if (!id.IsInvalid()) { mSystem->RemoveBody(id); mSystem->DestroyBody(id); }
	mAdded = false;
}

void Ragdoll::GetPose(SkeletonPose &outPose) const
{
	outPose.Resize((uint)mBodies.size());
	for (uint i = 0; i < mBodies.size(); ++i)
	{
		const Body *b = mSystem->TryGetBody(mBodies[i]);
		if (b == nullptr) continue;
		outPose.mPositions[i] = b->GetPosition();
		outPose.mRotations[i] = b->GetRotation();
	}
}

void Ragdoll::SetPose(const SkeletonPose &inPose, bool inResetVelocities)
{
	for (uint i = 0; i < mBodies.size() && i < inPose.Size(); ++i)
	{
		Body *b = mSystem->TryGetBody(mBodies[i]);
		if (b == nullptr) continue;
		// Ueber das System setzen, nicht direkt: nur so werden Bounds und
		// Broadphase mitgezogen (bei einem Teleport sonst die haeufigste Ursache
		// fuer "der Koerper kollidiert erst beim naechsten Tick").
		mSystem->SetPosition(mBodies[i], inPose.mPositions[i], inPose.mRotations[i], true);
		if (inResetVelocities)
		{
			b->SetLinearVelocity(Vec3::sZero());
			b->SetAngularVelocity(Vec3::sZero());
		}
	}
	// Nach einem Teleport sind alle Warm-Start-Impulse Unsinn.
	for (Ref<Constraint> &c : mConstraints)
		if (c.GetPtr() != nullptr) c->ResetWarmStart();
}

void Ragdoll::DriveToPose(const SkeletonPose &inPose, float inStiffness, float inDamping)
{
	// §18 S22 DriveToPose per Motoren. Umgesetzt als PD-Regler auf Kraft und
	// Drehmoment: Das ist genau das, was ein Motor tut — nur ohne die Umwege
	// über sechs einzelne Achsmotoren, und es funktioniert mit JEDEM Gelenktyp.
	// Die Gelenke begrenzen weiterhin, was der Regler erreichen darf: eine
	// Zielhaltung außerhalb der Anschläge wird nicht erzwungen.
	if (mSystem == nullptr) return;
	float omega = 2.0f * cPi * Max(0.01f, inStiffness);
	for (uint i = 0; i < mBodies.size() && i < inPose.Size(); ++i)
	{
		Body *b = mSystem->TryGetBody(mBodies[i]);
		if (b == nullptr || !b->IsDynamic()) continue;
		// Eine liegende Puppe schlaeft nach kurzer Zeit ein. AddForce weckt sie
		// NICHT — ohne das hier bleibt DriveToPose wirkungslos (gemessen: der
		// Haltungsfehler blieb bei 8,62 m stehen).
		if (!b->IsActive()) mSystem->GetBodyManager().ActivateBody(b);
		MotionProperties *mp = b->GetMotionProperties();
		float mass = mp->mInvMass > 0.0f ? 1.0f / mp->mInvMass : 1.0f;

		// Position: F = k*(ziel - ist) - c*v
		Vec3 error = ToVec3(inPose.mPositions[i] - b->GetPosition());
		float k = mass * omega * omega;
		float c_damp = 2.0f * inDamping * Sqrt(k * mass);
		b->AddForce(error * k - b->GetLinearVelocity() * c_damp);

		// Rotation: der Fehler als Achse-Winkel, dann dasselbe in Drehmoment.
		Quat delta = inPose.mRotations[i] * b->GetRotation().Conjugated();
		if (delta.w < 0.0f) delta = Quat(-delta.x, -delta.y, -delta.z, -delta.w);
		Vec3 axis(delta.x, delta.y, delta.z);
		float length = axis.Length();
		if (length > 1.0e-6f)
		{
			float angle = 2.0f * ATan2(length, delta.w);
			Vec3 rotation_error = axis * (angle / length);
			// Trägheit grob über die größte Hauptachse — genau genug für einen Regler.
			float inertia = mp->mInvInertiaDiagonal.ReduceMax() > 0.0f ? 1.0f / mp->mInvInertiaDiagonal.ReduceMax() : 1.0f;
			float kr = inertia * omega * omega;
			float cr = 2.0f * inDamping * Sqrt(kr * inertia);
			b->AddTorque(rotation_error * kr - b->GetAngularVelocity() * cr);
		}
	}
}

void Ragdoll::SetLinearVelocity(const Vec3 &inVelocity)
{
	for (BodyID id : mBodies)
	{
		Body *b = mSystem->TryGetBody(id);
		if (b != nullptr) b->SetLinearVelocity(inVelocity);
	}
}

Vec3 Ragdoll::GetCenterOfMass() const
{
	Vec3 sum = Vec3::sZero();
	float total = 0.0f;
	for (BodyID id : mBodies)
	{
		const Body *b = mSystem->TryGetBody(id);
		if (b == nullptr || b->GetMotionProperties() == nullptr) continue;
		float mass = b->GetMotionProperties()->mInvMass > 0.0f ? 1.0f / b->GetMotionProperties()->mInvMass : 0.0f;
		sum += ToVec3(b->GetPosition()) * mass;
		total += mass;
	}
	return total > 0.0f ? sum / total : Vec3::sZero();
}

float Ragdoll::GetTotalMass() const
{
	float total = 0.0f;
	for (BodyID id : mBodies)
	{
		const Body *b = mSystem->TryGetBody(id);
		if (b == nullptr || b->GetMotionProperties() == nullptr) continue;
		if (b->GetMotionProperties()->mInvMass > 0.0f) total += 1.0f / b->GetMotionProperties()->mInvMass;
	}
	return total;
}

// ================================================================ SkeletonMapper
void SkeletonMapper::Initialize(const Skeleton &inFrom, const Skeleton &inTo)
{
	mMap.clear();
	for (uint i = 0; i < inFrom.GetJointCount(); ++i)
	{
		int target = inTo.FindJoint(inFrom.GetJoint(i).mName);
		if (target >= 0) mMap.push_back({ i, (uint)target });
	}
}

void SkeletonMapper::Map(const SkeletonPose &inFrom, SkeletonPose &ioTo) const
{
	for (const Pair &p : mMap)
	{
		if (p.mFrom >= inFrom.Size() || p.mTo >= ioTo.Size()) continue;
		ioTo.mPositions[p.mTo] = inFrom.mPositions[p.mFrom];
		ioTo.mRotations[p.mTo] = inFrom.mRotations[p.mFrom];
	}
}

} // namespace Talos
