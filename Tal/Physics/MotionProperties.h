// Tal/Physics/MotionProperties.h — §11.1. Ausgelagert, weil statische Bodies sie nie brauchen.
#pragma once
#include "../Math/Math.h"
#include "../Core/Stream.h"
#include "PhysicsSettings.h"
#include "../Collision/MassProperties.h"

namespace Talos {

enum class EMotionType : uint8 { Static, Kinematic, Dynamic };
enum class EMotionQuality : uint8 { Discrete, LinearCast };

// §11.1 DOF-Maske: einzelne Freiheitsgrade sperren -> 2D-Physik ohne eigene Engine
enum EAllowedDOFs : uint8
{
	DOF_TranslationX = 1, DOF_TranslationY = 2, DOF_TranslationZ = 4,
	DOF_RotationX = 8, DOF_RotationY = 16, DOF_RotationZ = 32,
	DOF_All = 63,
	DOF_Plane2D = DOF_TranslationX | DOF_TranslationY | DOF_RotationZ
};

class MotionProperties
{
public:
	// --- Zustand
	Vec3  mLinearVelocity = Vec3::sZero();
	Vec3  mAngularVelocity = Vec3::sZero();
	Vec3  mForce = Vec3::sZero();
	Vec3  mTorque = Vec3::sZero();

	// §4.2 Regel F1: Geschwindigkeit vom ENDE des vorherigen Ticks.
	// Die im Kontakt sichtbare Geschwindigkeit ist POST-Gravitation/PRE-Solver und
	// enthaelt immer schon g*dt (0,164 m/s bei 60 Hz).
	Vec3  mPrevLinearVelocity = Vec3::sZero();
	Vec3  mPrevAngularVelocity = Vec3::sZero();

	// --- Masse
	float mInvMass = 0.0f;
	Vec3  mInvInertiaDiagonal = Vec3::sZero();
	Quat  mInertiaRotation = Quat::sIdentity();

	// --- Parameter
	float mLinearDamping = 0.05f;
	float mAngularDamping = 0.05f;
	float mGravityFactor = 1.0f;
	float mMaxLinearVelocity = 500.0f;
	float mMaxAngularVelocity = 0.25f * cPi * 60.0f;
	uint8 mAllowedDOFs = DOF_All;
	EMotionType    mMotionType = EMotionType::Dynamic;
	EMotionQuality mMotionQuality = EMotionQuality::Discrete;
	bool  mApplyGyroscopicForce = false;       // §11.1 Dzhanibekov

	// --- Verwaltung
	uint32 mIndexInActiveBodies = cInvalidIndex;
	uint32 mIslandIndex = cInvalidIndex;

	// --- Sleeping §11.3: Punktgeschwindigkeit an Shape-Extrempunkten
	struct SleepSphere { Vec3 mCenter; float mRadius; };
	SleepSphere mSleepTestSpheres[3];
	float       mSleepTestTimer = 0.0f;
	Vec3        mSleepTestOffsets[3] = { Vec3::sZero(), Vec3::sZero(), Vec3::sZero() };

	// --- API
	float GetInverseMass() const { return mInvMass; }
	void  SetInverseMass(float inInvMass) { mInvMass = inInvMass; }
	void  SetMassProperties(uint8 inAllowedDOFs, const MassProperties &inMassProperties);
	Mat44 GetLocalSpaceInverseInertia() const
	{
		Mat44 r = Mat44::sRotation(mInertiaRotation);
		Mat44 d = Mat44::sScale(mInvInertiaDiagonal);
		return r * d * r.Transposed3x3();
	}
	Mat44 GetInverseInertiaForRotation(const Mat44 &inRotation) const
	{
		Mat44 r = inRotation.GetRotation() * Mat44::sRotation(mInertiaRotation);
		Mat44 d = Mat44::sScale(mInvInertiaDiagonal);
		return r * d * r.Transposed3x3();
	}
	Vec3 MultiplyWorldSpaceInverseInertiaByVector(const Quat &inBodyRotation, const Vec3 &inV) const
	{
		return MultiplyInverseInertiaInFrame(GetWorldSpaceInertiaFrame(inBodyRotation), inV);
	}
	// The same in two steps: whoever maps many vectors at a fixed rotation (the
	// contact solver) builds the principal axes only once.
	Quat GetWorldSpaceInertiaFrame(const Quat &inBodyRotation) const { return inBodyRotation * mInertiaRotation; }
	TAL_INLINE Vec3 MultiplyInverseInertiaInFrame(const Quat &inFrame, const Vec3 &inV) const
	{
		Vec3 local = inFrame.InverseRotate(inV);
		Vec3 r = inFrame * (local * mInvInertiaDiagonal);
		// §11.1 DOF-Maske: gesperrte Rotationsachsen bekommen keine inverse Traegheit.
		// Nur so wirkt die Maske auch fuer Constraint-Impulse, nicht bloss bei der Integration.
		if (mAllowedDOFs != DOF_All)
		{
			if (!(mAllowedDOFs & DOF_RotationX)) r.x = 0.0f;
			if (!(mAllowedDOFs & DOF_RotationY)) r.y = 0.0f;
			if (!(mAllowedDOFs & DOF_RotationZ)) r.z = 0.0f;
		}
		return r;
	}
	// Inverse Masse mit DOF-Maske (fuer lineare Impulse)
	Vec3 MultiplyInvMassByVector(const Vec3 &inV) const
	{
		Vec3 r = inV * mInvMass;
		if (mAllowedDOFs != DOF_All)
		{
			if (!(mAllowedDOFs & DOF_TranslationX)) r.x = 0.0f;
			if (!(mAllowedDOFs & DOF_TranslationY)) r.y = 0.0f;
			if (!(mAllowedDOFs & DOF_TranslationZ)) r.z = 0.0f;
		}
		return r;
	}
	Vec3 GetPointVelocityCOM(const Vec3 &inPointRelativeToCOM) const
	{
		return mLinearVelocity + mAngularVelocity.Cross(inPointRelativeToCOM);
	}
	void ClampVelocities()
	{
		float l = mLinearVelocity.LengthSq();
		if (l > mMaxLinearVelocity * mMaxLinearVelocity) mLinearVelocity = mLinearVelocity * (mMaxLinearVelocity / Sqrt(l));
		float a = mAngularVelocity.LengthSq();
		if (a > mMaxAngularVelocity * mMaxAngularVelocity) mAngularVelocity = mAngularVelocity * (mMaxAngularVelocity / Sqrt(a));
	}
	void ApplyDOFMask()
	{
		if (mAllowedDOFs == DOF_All) return;
		if (!(mAllowedDOFs & DOF_TranslationX)) mLinearVelocity.x = 0.0f;
		if (!(mAllowedDOFs & DOF_TranslationY)) mLinearVelocity.y = 0.0f;
		if (!(mAllowedDOFs & DOF_TranslationZ)) mLinearVelocity.z = 0.0f;
		if (!(mAllowedDOFs & DOF_RotationX)) mAngularVelocity.x = 0.0f;
		if (!(mAllowedDOFs & DOF_RotationY)) mAngularVelocity.y = 0.0f;
		if (!(mAllowedDOFs & DOF_RotationZ)) mAngularVelocity.z = 0.0f;
	}
	void ResetSleepTimer() { mSleepTestTimer = 0.0f; for (uint i = 0; i < 3; ++i) mSleepTestSpheres[i].mRadius = 0.0f; }

	void SaveState(StreamOut &inStream) const;
	void RestoreState(StreamIn &inStream);
};

} // namespace Talos
