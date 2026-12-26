#include "BodyManager.h"
#include "../Collision/Shape/ConvexShape.h"
#include <algorithm>

namespace Talos {

void MotionProperties::SetMassProperties(uint8 inAllowedDOFs, const MassProperties &inMassProperties)
{
	mAllowedDOFs = inAllowedDOFs;
	if (inMassProperties.mMass > 0.0f) mInvMass = 1.0f / inMassProperties.mMass;
	else mInvMass = 0.0f;

	Mat44 rotation; Vec3 diagonal;
	inMassProperties.DecomposePrincipalMomentsOfInertia(rotation, diagonal);
	mInertiaRotation = rotation.GetQuaternion().Normalized();
	mInvInertiaDiagonal = Vec3(diagonal.x > 0.0f ? 1.0f / diagonal.x : 0.0f,
	                           diagonal.y > 0.0f ? 1.0f / diagonal.y : 0.0f,
	                           diagonal.z > 0.0f ? 1.0f / diagonal.z : 0.0f);
	// DOF-Maske auf die inversen Groessen anwenden (§11.1)
	if (!(inAllowedDOFs & DOF_TranslationX) && !(inAllowedDOFs & DOF_TranslationY) && !(inAllowedDOFs & DOF_TranslationZ)) mInvMass = 0.0f;
	if (!(inAllowedDOFs & DOF_RotationX)) mInvInertiaDiagonal.x = mInvInertiaDiagonal.x;
}

void MotionProperties::SaveState(StreamOut &inStream) const
{
	inStream.Write(mLinearVelocity); inStream.Write(mAngularVelocity);
	inStream.Write(mForce); inStream.Write(mTorque);
	inStream.Write(mPrevLinearVelocity); inStream.Write(mPrevAngularVelocity);   // §4.2 Regel F1
	inStream.Write(mSleepTestTimer);
	for (uint i = 0; i < 3; ++i) { inStream.Write(mSleepTestSpheres[i].mCenter); inStream.Write(mSleepTestSpheres[i].mRadius); }
	inStream.Write(mIndexInActiveBodies);   // §5.5 Nr.2: Position in der Active-Liste
	inStream.Write(mIslandIndex);
}
void MotionProperties::RestoreState(StreamIn &inStream)
{
	inStream.Read(mLinearVelocity); inStream.Read(mAngularVelocity);
	inStream.Read(mForce); inStream.Read(mTorque);
	inStream.Read(mPrevLinearVelocity); inStream.Read(mPrevAngularVelocity);
	inStream.Read(mSleepTestTimer);
	for (uint i = 0; i < 3; ++i) { inStream.Read(mSleepTestSpheres[i].mCenter); inStream.Read(mSleepTestSpheres[i].mRadius); }
	inStream.Read(mIndexInActiveBodies);
	inStream.Read(mIslandIndex);
}

// ---------------------------------------------------------------- BodyManager
void BodyManager::Init(uint inMaxBodies)
{
	mMaxBodies = inMaxBodies;
	mBodies.assign(inMaxBodies, nullptr);
	mSequenceNumbers.assign(inMaxBodies, 0);
	mBodyIDFreeList.clear();
	mBodyIDFreeList.reserve(inMaxBodies);
	// LIFO -> kleinster Index zuerst vergeben, deterministisch
	for (uint32 i = inMaxBodies; i > 0; --i) mBodyIDFreeList.push_back(i - 1);
	mNumBodies = 0;
	mActiveBodies.clear();
}
BodyManager::~BodyManager()
{
	for (Body *b : mBodies) if (b != nullptr) { delete b->mMotionProperties; delete b; }
}

Body *BodyManager::AllocateBody(const BodyCreationSettings &inSettings)
{
	if (mBodyIDFreeList.empty() || inSettings.mShape.GetPtr() == nullptr) return nullptr;
	uint32 index = mBodyIDFreeList.back();
	mBodyIDFreeList.pop_back();

	Body *b = new Body();
	b->mID = BodyID(index, mSequenceNumbers[index]);
	b->mShape = inSettings.mShape;
	b->mScale = inSettings.mShape->IsValidScale(inSettings.mScale) ? inSettings.mScale : inSettings.mShape->MakeScaleValid(inSettings.mScale);
	b->mRotation = inSettings.mRotation.Normalized();
	b->mMotionType = inSettings.mMotionType;
	b->mObjectLayer = inSettings.mObjectLayer;
	b->mBroadPhaseLayer = inSettings.mMotionType == EMotionType::Static ? BroadPhaseLayers::STATIC : BroadPhaseLayers::DYNAMIC;
	b->mFriction = inSettings.mFriction;
	b->mRestitution = inSettings.mRestitution;
	b->mUserData = inSettings.mUserData;
	b->mCollisionGroup = inSettings.mCollisionGroup;
	b->SetIsSensor(inSettings.mIsSensor);
	b->SetAllowSleeping(inSettings.mAllowSleeping);

	// mPosition ist die Position des MASSENSCHWERPUNKTS
	Vec3 com = inSettings.mShape->GetCenterOfMass() * b->mScale;
	b->mPosition = inSettings.mPosition + b->mRotation * com;

	if (inSettings.mMotionType != EMotionType::Static)
	{
		MotionProperties *mp = new MotionProperties();
		mp->mMotionType = inSettings.mMotionType;
		mp->mMotionQuality = inSettings.mMotionQuality;
		mp->mLinearVelocity = inSettings.mLinearVelocity;
		mp->mAngularVelocity = inSettings.mAngularVelocity;
		mp->mLinearDamping = inSettings.mLinearDamping;
		mp->mAngularDamping = inSettings.mAngularDamping;
		mp->mGravityFactor = inSettings.mGravityFactor;
		mp->mMaxLinearVelocity = inSettings.mMaxLinearVelocity;
		mp->mMaxAngularVelocity = inSettings.mMaxAngularVelocity;
		mp->mApplyGyroscopicForce = inSettings.mApplyGyroscopicForce;
		if (inSettings.mMotionType == EMotionType::Dynamic)
		{
			MassProperties props = inSettings.mShape->GetMassProperties();
			if (b->mScale != Vec3::sOne()) props.Scale(b->mScale);
			if (inSettings.mOverrideMass > 0.0f) props.ScaleToMass(inSettings.mOverrideMass);
			if (inSettings.mInertiaScale != 1.0f)
				for (uint c = 0; c < 3; ++c) for (uint r = 0; r < 3; ++r) props.mInertia(r, c) *= inSettings.mInertiaScale;
			mp->SetMassProperties(inSettings.mAllowedDOFs, props);
		}
		else
		{
			mp->mInvMass = 0.0f;
			mp->mInvInertiaDiagonal = Vec3::sZero();
			mp->mAllowedDOFs = inSettings.mAllowedDOFs;
		}
		// Sleep-Testpunkte an den Shape-Extrempunkten (§11.3)
		AABox local = inSettings.mShape->GetLocalBounds().Scaled(b->mScale);
		Vec3 ext = local.GetExtent();
		Vec3 c = local.GetCenter() - com;
		mp->mSleepTestOffsets[0] = c + Vec3(ext.x, 0, 0);
		mp->mSleepTestOffsets[1] = c + Vec3(0, ext.y, 0);
		mp->mSleepTestOffsets[2] = c + Vec3(0, 0, ext.z);
		b->mMotionProperties = mp;
	}
	b->CalculateWorldSpaceBounds();
	return b;
}

bool BodyManager::AddBody(Body *inBody)
{
	if (inBody == nullptr) return false;
	uint32 idx = inBody->GetID().GetIndex();
	if (idx >= mBodies.size() || mBodies[idx] != nullptr) return false;
	mBodies[idx] = inBody;
	inBody->mFlags |= Body::cInBroadPhase;
	++mNumBodies;
	if (inBody->mMotionProperties != nullptr && inBody->mMotionType == EMotionType::Dynamic) ActivateBody(inBody);
	else if (inBody->mMotionProperties != nullptr) ActivateBody(inBody);
	return true;
}

void BodyManager::RemoveBody(const BodyID &inBodyID)
{
	Body *b = TryGetBody(inBodyID);
	if (b == nullptr) return;
	DeactivateBody(b);
	mBodies[inBodyID.GetIndex()] = nullptr;
	b->mFlags &= (uint8)~Body::cInBroadPhase;
	--mNumBodies;
}

void BodyManager::FreeBody(Body *inBody)
{
	if (inBody == nullptr) return;
	uint32 idx = inBody->GetID().GetIndex();
	mSequenceNumbers[idx] = (uint8)((mSequenceNumbers[idx] + 1) & 0xff);
	mBodyIDFreeList.push_back(idx);
	delete inBody->mMotionProperties;
	delete inBody;
}
void BodyManager::DestroyBody(const BodyID &inBodyID)
{
	Body *b = TryGetBody(inBodyID);
	if (b == nullptr) return;
	RemoveBody(inBodyID);
	FreeBody(b);
}

void BodyManager::GetBodyIDs(std::vector<BodyID> &outIDs) const
{
	outIDs.clear();
	outIDs.reserve(mNumBodies);
	// Usually only the first few of max_bodies slots are taken: stop after the last one.
	for (uint32 i = 0; i < mBodies.size() && outIDs.size() < mNumBodies; ++i)
		if (mBodies[i] != nullptr) outIDs.push_back(mBodies[i]->GetID());
	// bereits aufsteigend nach Index (Regel D1)
}

void BodyManager::ActivateBody(Body *inBody)
{
	MotionProperties *mp = inBody->mMotionProperties;
	if (mp == nullptr || mp->mIndexInActiveBodies != cInvalidIndex) return;
	mp->mIndexInActiveBodies = (uint32)mActiveBodies.size();
	mp->ResetSleepTimer();
	mActiveBodies.push_back(inBody->GetID());
	if (mActivationListener) mActivationListener->OnBodyActivated(inBody->GetID(), inBody->GetUserData());
}

void BodyManager::DeactivateBody(Body *inBody)
{
	MotionProperties *mp = inBody->mMotionProperties;
	if (mp == nullptr || mp->mIndexInActiveBodies == cInvalidIndex) return;
	uint32 idx = mp->mIndexInActiveBodies;
	// Swap-Remove wuerde die Reihenfolge zerstoeren -> stattdessen echtes Erase.
	// §5.5 Nr.2: "Die Reihenfolge beeinflusst die Solver-Reihenfolge."
	mActiveBodies.erase(mActiveBodies.begin() + idx);
	for (uint32 i = idx; i < mActiveBodies.size(); ++i)
	{
		Body *b = TryGetBody(mActiveBodies[i]);
		if (b && b->mMotionProperties) b->mMotionProperties->mIndexInActiveBodies = i;
	}
	mp->mIndexInActiveBodies = cInvalidIndex;
	mp->mLinearVelocity = Vec3::sZero();
	mp->mAngularVelocity = Vec3::sZero();
	if (mActivationListener) mActivationListener->OnBodyDeactivated(inBody->GetID(), inBody->GetUserData());
}

void BodyManager::ActivateBodies(const BodyID *inIDs, uint inNumber)
{
	for (uint i = 0; i < inNumber; ++i)
	{
		Body *b = TryGetBody(inIDs[i]);
		if (b != nullptr) ActivateBody(b);
	}
}

void BodyManager::SaveIDState(std::vector<uint32> &outState) const
{
	outState.clear();
	outState.reserve(1 + mBodyIDFreeList.size() + mSequenceNumbers.size());
	outState.push_back((uint32)mBodyIDFreeList.size());
	outState.insert(outState.end(), mBodyIDFreeList.begin(), mBodyIDFreeList.end());
	outState.insert(outState.end(), mSequenceNumbers.begin(), mSequenceNumbers.end());
}
void BodyManager::RestoreIDState(const std::vector<uint32> &inState)
{
	if (inState.empty()) return;
	uint32 n = inState[0];
	if (n + 1 > inState.size()) return;
	mBodyIDFreeList.assign(inState.begin() + 1, inState.begin() + 1 + n);
	size_t seq_start = 1 + n;
	for (size_t i = 0; i + seq_start < inState.size() && i < mSequenceNumbers.size(); ++i)
		mSequenceNumbers[i] = (uint8)inState[seq_start + i];
}

} // namespace Talos
