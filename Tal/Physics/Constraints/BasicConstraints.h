// Tal/Physics/Constraints/BasicConstraints.h — §10.2 Fixed, Point, Hinge, Slider, Distance
//
// Alle Typen sind duenne Kompositionen ueber der Part-Bibliothek (§10.1).
// Gemeinsame Bausteine: Local/World-Space-Settings, Motoren (Off/Velocity/Position,
// inkl. Servo §10.4), Limits mit Limit-Feder, Gelenkreibung, Breakable (§10.3),
// Joint-Feedback ueber GetTotalLambdaPosition/Rotation (§10.3).
#pragma once
#include "ConstraintParts.h"

namespace Talos {

// ---------------------------------------------------------------- gemeinsame Settings-Basis
struct TwoBodyConstraintSettings
{
	EConstraintSpace mSpace = EConstraintSpace::WorldSpace;
	float  mBreakImpulseThreshold = 1.0e30f;   // §10.3
	int    mPriority = 0;
	uint   mNumVelocityStepsOverride = 0;
	uint   mNumPositionStepsOverride = 0;
	uint64 mUserData = 0;
};

// ---------------------------------------------------------------- Fixed §10.2 (1,5 MT)
// 6 DOF gesperrt. Auto-Detect des Ankerpunkts: ohne gesetzte Punkte wird der
// Mittelpunkt zwischen beiden Massenschwerpunkten genommen.
struct FixedConstraintSettings : public TwoBodyConstraintSettings
{
	bool  mAutoDetectPoint = true;
	RVec3 mPoint1 = RVec3(0, 0, 0), mPoint2 = RVec3(0, 0, 0);
	Vec3  mAxisX1 = Vec3::sAxisX(), mAxisY1 = Vec3::sAxisY();
	Vec3  mAxisX2 = Vec3::sAxisX(), mAxisY2 = Vec3::sAxisY();
};

class FixedConstraint final : public TwoBodyConstraint
{
public:
	FixedConstraint(Body &inBody1, Body &inBody2, const FixedConstraintSettings &inSettings);

	void SetupVelocityConstraint(float inDeltaTime) override;
	void WarmStartVelocityConstraint(float inWarmStartImpulseRatio) override;
	bool SolveVelocityConstraint(float inDeltaTime, bool inUseBias) override;
	bool SolvePositionConstraint(float inDeltaTime, float inBaumgarte) override;
	void ResetWarmStart() override { mPointPart = PointConstraintPart(); mRotationPart = RotationEulerConstraintPart(); }
	void DrawConstraint(DebugRenderer *inRenderer) const override;
	void SaveState(StreamOut &inStream) const override;
	void RestoreState(StreamIn &inStream) override;

	Vec3 GetTotalLambdaPosition() const override { return mPointPart.GetTotalLambda(); }
	Vec3 GetTotalLambdaRotation() const override { return mRotationPart.GetTotalLambda(); }

private:
	Vec3 mLocalAnchor1, mLocalAnchor2;
	Quat mInvInitialOrientation;               // q1^-1 * q2 zum Zeitpunkt der Erzeugung
	Vec3 mR1, mR2;
	PointConstraintPart         mPointPart;
	RotationEulerConstraintPart mRotationPart;
};

// ---------------------------------------------------------------- Point §10.2 (1 MT)
struct PointConstraintSettings : public TwoBodyConstraintSettings
{
	RVec3 mPoint1 = RVec3(0, 0, 0), mPoint2 = RVec3(0, 0, 0);
};

class PointConstraint final : public TwoBodyConstraint
{
public:
	PointConstraint(Body &inBody1, Body &inBody2, const PointConstraintSettings &inSettings);

	void SetupVelocityConstraint(float inDeltaTime) override;
	void WarmStartVelocityConstraint(float inWarmStartImpulseRatio) override;
	bool SolveVelocityConstraint(float inDeltaTime, bool inUseBias) override;
	bool SolvePositionConstraint(float inDeltaTime, float inBaumgarte) override;
	void ResetWarmStart() override { mPointPart = PointConstraintPart(); }
	void DrawConstraint(DebugRenderer *inRenderer) const override;
	void SaveState(StreamOut &inStream) const override;
	void RestoreState(StreamIn &inStream) override;

	Vec3 GetTotalLambdaPosition() const override { return mPointPart.GetTotalLambda(); }

	void  SetPoint1(EConstraintSpace inSpace, const RVec3 &inPoint);
	void  SetPoint2(EConstraintSpace inSpace, const RVec3 &inPoint);

private:
	Vec3 mLocalAnchor1, mLocalAnchor2;
	Vec3 mR1, mR2;
	PointConstraintPart mPointPart;
};

// ---------------------------------------------------------------- Hinge §10.2 (3 MT)
struct HingeConstraintSettings : public TwoBodyConstraintSettings
{
	RVec3 mPoint1 = RVec3(0, 0, 0), mPoint2 = RVec3(0, 0, 0);
	Vec3  mHingeAxis1 = Vec3::sAxisY(), mHingeAxis2 = Vec3::sAxisY();
	Vec3  mNormalAxis1 = Vec3::sAxisX(), mNormalAxis2 = Vec3::sAxisX();
	float mLimitsMin = -cPi, mLimitsMax = cPi;
	SpringSettings mLimitsSpring;              // Limit-Feder
	float mMaxFrictionTorque = 0.0f;           // max. Gelenkreibung [N*m]
	MotorSettings mMotorSettings;
};

class HingeConstraint final : public TwoBodyConstraint
{
public:
	HingeConstraint(Body &inBody1, Body &inBody2, const HingeConstraintSettings &inSettings);

	void SetupVelocityConstraint(float inDeltaTime) override;
	void WarmStartVelocityConstraint(float inWarmStartImpulseRatio) override;
	bool SolveVelocityConstraint(float inDeltaTime, bool inUseBias) override;
	bool SolvePositionConstraint(float inDeltaTime, float inBaumgarte) override;
	void ResetWarmStart() override;
	void DrawConstraint(DebugRenderer *inRenderer) const override;
	void DrawConstraintLimits(DebugRenderer *inRenderer) const override;
	void SaveState(StreamOut &inStream) const override;
	void RestoreState(StreamIn &inStream) override;

	Vec3 GetTotalLambdaPosition() const override { return mPointPart.GetTotalLambda(); }
	Vec3 GetTotalLambdaRotation() const override { return mRotationPart.GetTotalLambda(); }

	float GetCurrentAngle() const { return mCurrentAngle; }
	void  SetMotorState(EMotorState inState) { mMotorSettings.mState = inState; }
	EMotorState GetMotorState() const { return mMotorSettings.mState; }
	void  SetTargetAngularVelocity(float inV) { mMotorSettings.mTargetVelocity = inV; }
	void  SetTargetAngle(float inV) { mMotorSettings.mTargetPosition = inV; }
	void  SetLimits(float inMin, float inMax) { mLimitsMin = inMin; mLimitsMax = inMax; }
	void  SetMaxFrictionTorque(float inV) { mMaxFrictionTorque = inV; }
	MotorSettings &GetMotorSettings() { return mMotorSettings; }

private:
	float ComputeCurrentAngle() const;

	Vec3 mLocalAnchor1, mLocalAnchor2;
	Vec3 mLocalHingeAxis1, mLocalHingeAxis2;
	Vec3 mLocalNormalAxis1, mLocalNormalAxis2;
	float mLimitsMin, mLimitsMax;
	SpringSettings mLimitsSpring;
	float mMaxFrictionTorque;
	MotorSettings mMotorSettings;

	Vec3 mR1, mR2, mWorldHingeAxis1, mWorldHingeAxis2;
	float mCurrentAngle = 0.0f;
	bool  mLimitActive = false;
	float mLimitError = 0.0f;
	float mMotorLambdaMin = 0.0f, mMotorLambdaMax = 0.0f;
	float mMotorTargetVelocity = 0.0f;
	bool  mMotorIsPosition = false;
	float mFrictionLambdaLimit = 0.0f;

	PointConstraintPart         mPointPart;
	HingeRotationConstraintPart mRotationPart;
	AngleConstraintPart         mLimitPart;
	AngleConstraintPart         mMotorPart;
	AngleConstraintPart         mFrictionPart;
};

// ---------------------------------------------------------------- Slider §10.2 (3 MT)
struct SliderConstraintSettings : public TwoBodyConstraintSettings
{
	bool  mAutoDetectPoint = true;
	RVec3 mPoint1 = RVec3(0, 0, 0), mPoint2 = RVec3(0, 0, 0);
	Vec3  mSliderAxis1 = Vec3::sAxisX(), mSliderAxis2 = Vec3::sAxisX();
	Vec3  mNormalAxis1 = Vec3::sAxisY(), mNormalAxis2 = Vec3::sAxisY();
	float mLimitsMin = -cFloatMax, mLimitsMax = cFloatMax;
	SpringSettings mLimitsSpring;
	float mMaxFrictionForce = 0.0f;
	MotorSettings mMotorSettings;
};

class SliderConstraint final : public TwoBodyConstraint
{
public:
	SliderConstraint(Body &inBody1, Body &inBody2, const SliderConstraintSettings &inSettings);

	void SetupVelocityConstraint(float inDeltaTime) override;
	void WarmStartVelocityConstraint(float inWarmStartImpulseRatio) override;
	bool SolveVelocityConstraint(float inDeltaTime, bool inUseBias) override;
	bool SolvePositionConstraint(float inDeltaTime, float inBaumgarte) override;
	void ResetWarmStart() override;
	void DrawConstraint(DebugRenderer *inRenderer) const override;
	void SaveState(StreamOut &inStream) const override;
	void RestoreState(StreamIn &inStream) override;

	Vec3 GetTotalLambdaRotation() const override { return mRotationPart.GetTotalLambda(); }

	float GetCurrentPosition() const { return mCurrentPosition; }
	void  SetMotorState(EMotorState inState) { mMotorSettings.mState = inState; }
	void  SetTargetVelocity(float inV) { mMotorSettings.mTargetVelocity = inV; }
	void  SetTargetPosition(float inV) { mMotorSettings.mTargetPosition = inV; }
	void  SetLimits(float inMin, float inMax) { mLimitsMin = inMin; mLimitsMax = inMax; }
	void  SetMaxFrictionForce(float inV) { mMaxFrictionForce = inV; }
	MotorSettings &GetMotorSettings() { return mMotorSettings; }

private:
	Vec3 mLocalAnchor1, mLocalAnchor2;
	Vec3 mLocalSliderAxis1, mLocalNormalAxis1;
	Quat mInvInitialOrientation;
	float mLimitsMin, mLimitsMax;
	SpringSettings mLimitsSpring;
	float mMaxFrictionForce;
	MotorSettings mMotorSettings;

	Vec3 mR1, mR2, mWorldSliderAxis, mWorldNormal1, mWorldNormal2, mU;
	float mCurrentPosition = 0.0f;
	bool  mLimitActive = false;
	float mLimitError = 0.0f;
	float mMotorLambdaMin = 0.0f, mMotorLambdaMax = 0.0f;
	float mMotorTargetVelocity = 0.0f;
	bool  mMotorIsPosition = false;
	float mFrictionLambdaLimit = 0.0f;

	DualAxisConstraintPart      mPositionPart;   // 2 DOF quer zur Achse
	RotationEulerConstraintPart mRotationPart;   // alle Rotationen gesperrt
	AxisConstraintPart          mLimitPart;
	AxisConstraintPart          mMotorPart;
	AxisConstraintPart          mFrictionPart;
};

// ---------------------------------------------------------------- Distance §10.2 (2 MT)
struct DistanceConstraintSettings : public TwoBodyConstraintSettings
{
	RVec3 mPoint1 = RVec3(0, 0, 0), mPoint2 = RVec3(0, 0, 0);
	float mMinDistance = -1.0f, mMaxDistance = -1.0f;   // < 0 = aus dem Startabstand ableiten
	SpringSettings mLimitsSpring;                        // Frequenz/Daempfung ODER Steifigkeit/Daempfung
};

class DistanceConstraint final : public TwoBodyConstraint
{
public:
	DistanceConstraint(Body &inBody1, Body &inBody2, const DistanceConstraintSettings &inSettings);

	void SetupVelocityConstraint(float inDeltaTime) override;
	void WarmStartVelocityConstraint(float inWarmStartImpulseRatio) override;
	bool SolveVelocityConstraint(float inDeltaTime, bool inUseBias) override;
	bool SolvePositionConstraint(float inDeltaTime, float inBaumgarte) override;
	void ResetWarmStart() override { mAxisPart = AxisConstraintPart(); }
	void DrawConstraint(DebugRenderer *inRenderer) const override;
	void SaveState(StreamOut &inStream) const override;
	void RestoreState(StreamIn &inStream) override;

	Vec3 GetTotalLambdaPosition() const override { return mWorldAxis * mAxisPart.GetTotalLambda(); }

	float GetCurrentDistance() const { return mCurrentDistance; }
	void  SetDistance(float inMin, float inMax) { mMinDistance = inMin; mMaxDistance = inMax; }
	SpringSettings &GetLimitsSpringSettings() { return mLimitsSpring; }

private:
	Vec3 mLocalAnchor1, mLocalAnchor2;
	float mMinDistance, mMaxDistance;
	SpringSettings mLimitsSpring;

	Vec3 mR1, mR2, mWorldAxis;
	float mCurrentDistance = 0.0f;
	float mError = 0.0f;
	float mLambdaMin = 0.0f, mLambdaMax = 0.0f;
	AxisConstraintPart mAxisPart;
};

} // namespace Talos
