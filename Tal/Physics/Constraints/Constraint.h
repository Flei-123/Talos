// Tal/Physics/Constraints/Constraint.h — §10.3 Constraint-Basis
#pragma once
#include "../Body.h"
#include "../../Core/Stream.h"

namespace Talos {

class DebugRenderer;

enum class EConstraintSubType : uint8
{
	Fixed, Point, Hinge, Slider, Distance, Cone, SwingTwist, SixDOF, Path, RackAndPinion, Gear, Pulley, Vehicle, Num
};
enum class EConstraintSpace : uint8 { LocalToBodyCOM, WorldSpace };
enum class EMotorState : uint8 { Off, Velocity, Position };

const char *ConstraintSubTypeName(EConstraintSubType inType);

// §10.1 SpringPart: Soft-Constraint-Formulierung (§2.4)
struct SpringSettings
{
	float mFrequency = 0.0f;     // hertz; 0 = harter Constraint
	float mDamping = 1.0f;       // zeta
	float mStiffness = 0.0f;     // Alternative zu Frequenz (§10.2 Distance)
	bool  HasStiffness() const { return mStiffness > 0.0f; }
	bool  IsActive() const { return mFrequency > 0.0f || mStiffness > 0.0f; }
};

struct MotorSettings
{
	EMotorState    mState = EMotorState::Off;
	SpringSettings mSpring;
	float mMinForceLimit = -1.0e30f, mMaxForceLimit = 1.0e30f;
	float mMinTorqueLimit = -1.0e30f, mMaxTorqueLimit = 1.0e30f;
	float mTargetVelocity = 0.0f;
	float mTargetPosition = 0.0f;
	// §10.4 Servo-Motoren (btGeneric6DofSpring2-Semantik)
	bool  mIsServo = false;
	void  SetForceLimit(float inLimit)  { mMinForceLimit = -inLimit; mMaxForceLimit = inLimit; }
	void  SetTorqueLimit(float inLimit) { mMinTorqueLimit = -inLimit; mMaxTorqueLimit = inLimit; }
};

class Constraint : public RefTarget
{
public:
	explicit Constraint(EConstraintSubType inSubType) : mSubType(inSubType) {}

	EConstraintSubType GetSubType() const { return mSubType; }

	// --- Solver-Interface. Regel A1 (§8.3): Kontakte UND Gelenke im selben Substep.
	virtual void SetupVelocityConstraint(float inDeltaTime) = 0;
	// Runs exactly once per substep, before the velocity iterations. Forces that
	// must not depend on the iteration count (springs, drive torque) belong here.
	virtual void BeginSubstep() {}
	virtual void WarmStartVelocityConstraint(float inWarmStartImpulseRatio) = 0;
	virtual bool SolveVelocityConstraint(float inDeltaTime, bool inUseBias) = 0;
	virtual bool SolvePositionConstraint(float inDeltaTime, float inBaumgarte) { return false; }
	virtual void ResetWarmStart() {}
	virtual void GetBodies(Body *&outBody1, Body *&outBody2) const = 0;
	virtual void DrawConstraint(DebugRenderer *inRenderer) const {}
	virtual void DrawConstraintLimits(DebugRenderer *inRenderer) const {}
	virtual void SaveState(StreamOut &inStream) const;
	virtual void RestoreState(StreamIn &inStream);

	bool IsActive() const { return mEnabled && !mBroken; }
	void SetEnabled(bool inEnabled) { mEnabled = inEnabled; }
	bool GetEnabled() const { return mEnabled; }
	bool IsBroken() const { return mBroken; }
	void SetBroken(bool inBroken) { mBroken = inBroken; }
	void Reset() { mBroken = false; ResetWarmStart(); }

	// §10.3 Breakable Joints
	float  mBreakImpulseThreshold = 1.0e30f;
	// §10.3 Joint Feedback: "wie stark zieht das Seil?"
	virtual Vec3 GetTotalLambdaPosition() const { return Vec3::sZero(); }
	virtual Vec3 GetTotalLambdaRotation() const { return Vec3::sZero(); }
	float GetAppliedImpulseMagnitude() const { return mAppliedImpulse; }

	// §2.4: Gelenke laufen wie Kontakte als WEICHE Constraints. PhysicsSystem setzt
	// diese Werte vor SetupVelocityConstraint aus mJointHertz/mJointDampingRatio.
	void SetSolverSoftness(float inHertz, float inZeta) { mSolverHertz = inHertz; mSolverZeta = inZeta; }

	// §2.3: effektive Masse zwischen den Substeps mitziehen (siehe A22). Wird vom
	// PhysicsSystem aus mRecalcJointEffectiveMass gesetzt.
	void SetRecalcEffectiveMass(bool inValue) { mRecalcEffectiveMass = inValue; }
	bool GetRecalcEffectiveMass() const { return mRecalcEffectiveMass; }

	bool   mRecalcEffectiveMass = true;
	int    mPriority = 0;
	uint   mNumVelocityStepsOverride = 0;
	uint   mNumPositionStepsOverride = 0;
	uint64 mUserData = 0;

protected:
	// Prueft den Bruch-Schwellwert; setzt mBroken (§10.3)
	void CheckBreak(float inImpulseMagnitude, float inDeltaTime)
	{
		mAppliedImpulse = inImpulseMagnitude;
		if (inDeltaTime > 0.0f && inImpulseMagnitude / inDeltaTime > mBreakImpulseThreshold) mBroken = true;
	}
	EConstraintSubType mSubType;
	bool  mEnabled = true;
	bool  mBroken = false;
	float mAppliedImpulse = 0.0f;
	float mSolverHertz = 60.0f;
	float mSolverZeta = 2.0f;
};

class TwoBodyConstraint : public Constraint
{
public:
	TwoBodyConstraint(EConstraintSubType inSubType, Body &inBody1, Body &inBody2)
		: Constraint(inSubType), mBody1(&inBody1), mBody2(&inBody2) {}
	void GetBodies(Body *&outBody1, Body *&outBody2) const override { outBody1 = mBody1; outBody2 = mBody2; }
	Body *GetBody1() const { return mBody1; }
	Body *GetBody2() const { return mBody2; }
protected:
	Body *mBody1;
	Body *mBody2;
};

} // namespace Talos
