// Tal/Physics/Body.h — §11.1
#pragma once
#include "MotionProperties.h"
#include "BodyID.h"
#include "../Collision/Shape/Shape.h"
#include "../Collision/CollisionGroup.h"

namespace Talos {

class BodyCreationSettings
{
public:
	BodyCreationSettings() = default;
	BodyCreationSettings(const Shape *inShape, const RVec3 &inPosition, const Quat &inRotation,
	                     EMotionType inMotionType, ObjectLayer inObjectLayer)
		: mShape(const_cast<Shape *>(inShape)), mPosition(inPosition), mRotation(inRotation),
		  mMotionType(inMotionType), mObjectLayer(inObjectLayer) {}

	Ref<Shape>   mShape;
	RVec3        mPosition = RVec3(0, 0, 0);
	Quat         mRotation = Quat::sIdentity();
	Vec3         mLinearVelocity = Vec3::sZero();
	Vec3         mAngularVelocity = Vec3::sZero();
	EMotionType  mMotionType = EMotionType::Dynamic;
	EMotionQuality mMotionQuality = EMotionQuality::Discrete;
	ObjectLayer  mObjectLayer = 0;
	uint8        mAllowedDOFs = DOF_All;
	bool         mIsSensor = false;                    // §11.1 Sensor-Bodies
	bool         mAllowSleeping = true;
	bool         mApplyGyroscopicForce = false;
	float        mFriction = 0.6f;
	float        mRestitution = 0.0f;
	float        mLinearDamping = 0.05f;
	float        mAngularDamping = 0.05f;
	float        mGravityFactor = 1.0f;
	float        mMaxLinearVelocity = 500.0f;
	float        mMaxAngularVelocity = 0.25f * cPi * 60.0f;
	float        mOverrideMass = 0.0f;                  // > 0 = Masse erzwingen
	float        mInertiaScale = 1.0f;                  // §11.1
	CollisionGroup mCollisionGroup;
	uint64       mUserData = 0;
	Vec3         mScale = Vec3::sOne();
};

class Body
{
public:
	// --- Identitaet
	BodyID GetID() const { return mID; }

	// --- Transform
	const RVec3 &GetPosition() const { return mPosition; }        // Position des MASSENSCHWERPUNKTS
	const Quat  &GetRotation() const { return mRotation; }
	RVec3 GetShapeOrigin() const { return mPosition - mRotation * (mShape->GetCenterOfMass() * mScale); }
	RMat44 GetCenterOfMassTransform() const { return RMat44::sRotationTranslation(mRotation, mPosition); }
	// Shape-lokal -> Welt (inkl. COM-Versatz)
	RMat44 GetWorldTransform() const
	{
		return RMat44::sRotationTranslation(mRotation, GetShapeOrigin());
	}
	const Vec3 &GetScale() const { return mScale; }

	// --- Motion
	EMotionType GetMotionType() const { return mMotionType; }
	bool IsStatic() const    { return mMotionType == EMotionType::Static; }
	bool IsKinematic() const { return mMotionType == EMotionType::Kinematic; }
	bool IsDynamic() const   { return mMotionType == EMotionType::Dynamic; }
	bool IsRigidBody() const { return true; }
	MotionProperties *GetMotionProperties() { return mMotionProperties; }
	const MotionProperties *GetMotionProperties() const { return mMotionProperties; }
	MotionProperties *GetMotionPropertiesUnchecked() { return mMotionProperties; }

	bool IsActive() const { return mMotionProperties != nullptr && mMotionProperties->mIndexInActiveBodies != cInvalidIndex; }
	bool CanBeKinematicOrDynamic() const { return mMotionProperties != nullptr; }

	// --- Kollision
	const Shape *GetShape() const { return mShape.GetPtr(); }
	ObjectLayer GetObjectLayer() const { return mObjectLayer; }
	BroadPhaseLayer GetBroadPhaseLayer() const { return mBroadPhaseLayer; }
	const AABox &GetWorldSpaceBounds() const { return mBounds; }
	const CollisionGroup &GetCollisionGroup() const { return mCollisionGroup; }
	CollisionGroup &GetCollisionGroup() { return mCollisionGroup; }
	bool IsSensor() const { return (mFlags & cIsSensor) != 0; }
	void SetIsSensor(bool inV) { if (inV) mFlags |= cIsSensor; else mFlags &= (uint8)~cIsSensor; }
	bool GetAllowSleeping() const { return (mFlags & cAllowSleeping) != 0; }
	void SetAllowSleeping(bool inV) { if (inV) mFlags |= cAllowSleeping; else mFlags &= (uint8)~cAllowSleeping; }

	// Coefficients for contacts between bodies that carry no PhysicsMaterial.
	// GetFriction() is the static one; a negative kinetic value means "same".
	float GetFriction() const { return mFriction; }
	void  SetFriction(float inV) { mFriction = inV; }
	float GetKineticFriction() const { return mKineticFriction < 0.0f ? mFriction : mKineticFriction; }
	void  SetKineticFriction(float inV) { mKineticFriction = inV; }
	float GetRollingFriction() const { return mRollingFriction; }
	void  SetRollingFriction(float inV) { mRollingFriction = inV; }
	// Factor on the force a vehicle tyre can transmit on this body (1 = dry asphalt).
	float GetTireGrip() const { return mTireGrip; }
	void  SetTireGrip(float inV) { mTireGrip = inV; }
	float GetRestitution() const { return mRestitution; }
	void  SetRestitution(float inV) { mRestitution = inV; }
	uint64 GetUserData() const { return mUserData; }
	void   SetUserData(uint64 inV) { mUserData = inV; }

	// --- Kraefte
	void AddForce(const Vec3 &inForce)   { if (IsDynamic()) mMotionProperties->mForce += inForce; }
	void AddForce(const Vec3 &inForce, const RVec3 &inPosition)
	{
		if (!IsDynamic()) return;
		mMotionProperties->mForce += inForce;
		mMotionProperties->mTorque += Vec3(ToVec3(inPosition) - ToVec3(mPosition)).Cross(inForce);
	}
	void AddTorque(const Vec3 &inTorque) { if (IsDynamic()) mMotionProperties->mTorque += inTorque; }
	void AddImpulse(const Vec3 &inImpulse)
	{
		if (!IsDynamic()) return;
		mMotionProperties->mLinearVelocity += inImpulse * mMotionProperties->mInvMass;
	}
	void AddImpulse(const Vec3 &inImpulse, const RVec3 &inPosition)
	{
		if (!IsDynamic()) return;
		mMotionProperties->mLinearVelocity += inImpulse * mMotionProperties->mInvMass;
		Vec3 r = ToVec3(inPosition) - ToVec3(mPosition);
		mMotionProperties->mAngularVelocity += mMotionProperties->MultiplyWorldSpaceInverseInertiaByVector(mRotation, r.Cross(inImpulse));
	}
	void AddAngularImpulse(const Vec3 &inAngularImpulse)
	{
		if (!IsDynamic()) return;
		mMotionProperties->mAngularVelocity += mMotionProperties->MultiplyWorldSpaceInverseInertiaByVector(mRotation, inAngularImpulse);
	}
	Vec3 GetLinearVelocity() const  { return mMotionProperties ? mMotionProperties->mLinearVelocity : Vec3::sZero(); }
	Vec3 GetAngularVelocity() const { return mMotionProperties ? mMotionProperties->mAngularVelocity : Vec3::sZero(); }
	void SetLinearVelocity(const Vec3 &inV)  { if (mMotionProperties) mMotionProperties->mLinearVelocity = inV; }
	void SetAngularVelocity(const Vec3 &inV) { if (mMotionProperties) mMotionProperties->mAngularVelocity = inV; }
	Vec3 GetPointVelocity(const RVec3 &inPoint) const
	{
		if (!mMotionProperties) return Vec3::sZero();
		return mMotionProperties->GetPointVelocityCOM(ToVec3(inPoint) - ToVec3(mPosition));
	}

	// --- intern
	void CalculateWorldSpaceBounds()
	{
		mBounds = mShape->GetWorldSpaceBoundsSafe(GetWorldTransform(), mScale);
	}
	Vec3 GetSleepTestPoint(uint inIndex) const
	{
		return ToVec3(mPosition) + mRotation * mMotionProperties->mSleepTestOffsets[inIndex];
	}

	static constexpr uint8 cIsSensor = 1;
	static constexpr uint8 cAllowSleeping = 2;
	static constexpr uint8 cInBroadPhase = 4;
	static constexpr uint8 cUseManifoldReduction = 8;

	// Datenfelder (Layout §7.4: hot data zuerst)
	RVec3            mPosition = RVec3(0, 0, 0);
	Quat             mRotation = Quat::sIdentity();
	AABox            mBounds;
	Ref<Shape>       mShape;
	MotionProperties *mMotionProperties = nullptr;
	CollisionGroup   mCollisionGroup;
	Vec3             mScale = Vec3::sOne();
	uint64           mUserData = 0;
	float            mFriction = 0.6f;
	float            mKineticFriction = -1.0f;
	float            mRollingFriction = 0.0f;
	float            mTireGrip = 1.0f;
	float            mRestitution = 0.0f;
	BodyID           mID;
	ObjectLayer      mObjectLayer = 0;
	BroadPhaseLayer  mBroadPhaseLayer;
	EMotionType      mMotionType = EMotionType::Static;
	uint8            mFlags = cAllowSleeping;
};

} // namespace Talos
