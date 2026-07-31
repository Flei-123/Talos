// Tal/Physics/Constraints/AdvancedConstraints.h — §10.2 zweite Haelfte
// Cone, SwingTwist, SixDOF, Path, RackAndPinion, Gear, Pulley
#pragma once
#include "BasicConstraints.h"
#include <vector>

namespace Talos {

// ---------------------------------------------------------------- Cone §10.2 (2 MT)
// Kegel-Halbwinkel-Limit, kein Motor.
struct ConeConstraintSettings : public TwoBodyConstraintSettings
{
	RVec3 mPoint1 = RVec3(0, 0, 0), mPoint2 = RVec3(0, 0, 0);
	Vec3  mTwistAxis1 = Vec3::sAxisX(), mTwistAxis2 = Vec3::sAxisX();
	float mHalfConeAngle = 0.0f;
};

class ConeConstraint final : public TwoBodyConstraint
{
public:
	ConeConstraint(Body &inBody1, Body &inBody2, const ConeConstraintSettings &inSettings);

	void SetupVelocityConstraint(float inDeltaTime) override;
	void WarmStartVelocityConstraint(float inRatio) override;
	bool SolveVelocityConstraint(float inDeltaTime, bool inUseBias) override;
	bool SolvePositionConstraint(float inDeltaTime, float inBaumgarte) override;
	void ResetWarmStart() override { mPointPart = PointConstraintPart(); mAnglePart = AngleConstraintPart(); }
	void DrawConstraint(DebugRenderer *inRenderer) const override;
	void DrawConstraintLimits(DebugRenderer *inRenderer) const override;
	void SaveState(StreamOut &s) const override;
	void RestoreState(StreamIn &s) override;
	Vec3 GetTotalLambdaPosition() const override { return mPointPart.GetTotalLambda(); }

	void  SetHalfConeAngle(float inV) { mHalfConeAngle = inV; }
	float GetCurrentAngle() const { return mCurrentAngle; }

private:
	Vec3 mLocalAnchor1, mLocalAnchor2, mLocalTwist1, mLocalTwist2;
	float mHalfConeAngle;
	Vec3 mR1, mR2, mLimitAxis;
	float mCurrentAngle = 0.0f, mError = 0.0f;
	bool mLimitActive = false;
	PointConstraintPart mPointPart;
	AngleConstraintPart mAnglePart;
};

// ---------------------------------------------------------------- SwingTwist §10.2 (5 MT)
// Getrennte Swing-Y/Z-Limits (Pyramide oder Kegel), Twist-Min/Max, beide Motoren,
// Reibung. Ragdoll-Kernstueck.
struct SwingTwistConstraintSettings : public TwoBodyConstraintSettings
{
	RVec3 mPoint1 = RVec3(0, 0, 0), mPoint2 = RVec3(0, 0, 0);
	Vec3  mTwistAxis1 = Vec3::sAxisX(), mTwistAxis2 = Vec3::sAxisX();
	Vec3  mPlaneAxis1 = Vec3::sAxisY(), mPlaneAxis2 = Vec3::sAxisY();
	ESwingType mSwingType = ESwingType::Cone;
	float mNormalHalfConeAngle = 0.0f;    // Swing um Z
	float mPlaneHalfConeAngle = 0.0f;     // Swing um Y
	float mTwistMinAngle = 0.0f, mTwistMaxAngle = 0.0f;
	float mMaxFrictionTorque = 0.0f;
	MotorSettings mSwingMotorSettings;
	MotorSettings mTwistMotorSettings;
};

class SwingTwistConstraint final : public TwoBodyConstraint
{
public:
	SwingTwistConstraint(Body &inBody1, Body &inBody2, const SwingTwistConstraintSettings &inSettings);

	void SetupVelocityConstraint(float inDeltaTime) override;
	void WarmStartVelocityConstraint(float inRatio) override;
	bool SolveVelocityConstraint(float inDeltaTime, bool inUseBias) override;
	bool SolvePositionConstraint(float inDeltaTime, float inBaumgarte) override;
	void ResetWarmStart() override { mPointPart = PointConstraintPart(); mSwingTwistPart = SwingTwistConstraintPart(); }
	void DrawConstraint(DebugRenderer *inRenderer) const override;
	void DrawConstraintLimits(DebugRenderer *inRenderer) const override;
	void SaveState(StreamOut &s) const override;
	void RestoreState(StreamIn &s) override;
	Vec3 GetTotalLambdaPosition() const override { return mPointPart.GetTotalLambda(); }
	Vec3 GetTotalLambdaRotation() const override { return mSwingTwistPart.GetTotalLambda(); }

	float GetTwistAngle() const { return mSwingTwistPart.GetTwistAngle(); }
	float GetSwingYAngle() const { return mSwingTwistPart.GetSwingYAngle(); }
	float GetSwingZAngle() const { return mSwingTwistPart.GetSwingZAngle(); }
	// §8.6/§22 DriveToPose: Zielorientierung im Constraint-Raum
	void  SetTargetOrientationCS(const Quat &inQ) { mTargetOrientation = inQ; }
	MotorSettings &GetSwingMotorSettings() { return mSwingMotorSettings; }
	MotorSettings &GetTwistMotorSettings() { return mTwistMotorSettings; }
	void  SetSwingMotorState(EMotorState inState) { mSwingMotorSettings.mState = inState; }
	void  SetTwistMotorState(EMotorState inState) { mTwistMotorSettings.mState = inState; }
	void  SetTargetAngularVelocityCS(const Vec3 &inV) { mTargetAngularVelocity = inV; }

private:
	Vec3 mLocalAnchor1, mLocalAnchor2;
	Quat mConstraintToBody1, mConstraintToBody2;
	float mMaxFrictionTorque;
	MotorSettings mSwingMotorSettings, mTwistMotorSettings;
	Quat mTargetOrientation = Quat::sIdentity();
	Vec3 mTargetAngularVelocity = Vec3::sZero();

	Vec3 mR1, mR2;
	Quat mWorldToConstraint = Quat::sIdentity();
	float mFrictionLimit = 0.0f;
	float mMotorLambdaMin = 0.0f, mMotorLambdaMax = 0.0f;
	Vec3  mMotorError = Vec3::sZero();
	bool  mMotorActive = false, mMotorIsPosition = false;

	PointConstraintPart      mPointPart;
	SwingTwistConstraintPart mSwingTwistPart;
	AngleConstraintPart      mMotorParts[3];
	AngleConstraintPart      mFrictionParts[3];
};

// ---------------------------------------------------------------- SixDOF §10.2 (6 MT)
// Pro Achse Free/Limited/Fixed, Limits, Federn, Motoren, Reibung. Der Generalist.
enum class ESixDOFAxis : uint8 { TranslationX, TranslationY, TranslationZ, RotationX, RotationY, RotationZ, Num };
enum class ESixDOFMode : uint8 { Free, Limited, Fixed };

struct SixDOFConstraintSettings : public TwoBodyConstraintSettings
{
	RVec3 mPosition1 = RVec3(0, 0, 0), mPosition2 = RVec3(0, 0, 0);
	Vec3  mAxisX1 = Vec3::sAxisX(), mAxisY1 = Vec3::sAxisY();
	Vec3  mAxisX2 = Vec3::sAxisX(), mAxisY2 = Vec3::sAxisY();
	ESixDOFMode    mMode[(uint)ESixDOFAxis::Num]  = { ESixDOFMode::Free, ESixDOFMode::Free, ESixDOFMode::Free,
	                                                  ESixDOFMode::Free, ESixDOFMode::Free, ESixDOFMode::Free };
	float          mLimitMin[(uint)ESixDOFAxis::Num] = { 0, 0, 0, 0, 0, 0 };
	float          mLimitMax[(uint)ESixDOFAxis::Num] = { 0, 0, 0, 0, 0, 0 };
	SpringSettings mLimitsSpring[(uint)ESixDOFAxis::Num];    // §10.4 hertz/zeta pro Achse
	MotorSettings  mMotorSettings[(uint)ESixDOFAxis::Num];
	float          mMaxFriction[(uint)ESixDOFAxis::Num] = { 0, 0, 0, 0, 0, 0 };

	void MakeFixedAxis(ESixDOFAxis inAxis) { mMode[(uint)inAxis] = ESixDOFMode::Fixed; }
	void MakeFreeAxis(ESixDOFAxis inAxis)  { mMode[(uint)inAxis] = ESixDOFMode::Free; }
	void SetLimitedAxis(ESixDOFAxis inAxis, float inMin, float inMax)
	{ mMode[(uint)inAxis] = ESixDOFMode::Limited; mLimitMin[(uint)inAxis] = inMin; mLimitMax[(uint)inAxis] = inMax; }
};

class SixDOFConstraint final : public TwoBodyConstraint
{
public:
	SixDOFConstraint(Body &inBody1, Body &inBody2, const SixDOFConstraintSettings &inSettings);

	void SetupVelocityConstraint(float inDeltaTime) override;
	void WarmStartVelocityConstraint(float inRatio) override;
	bool SolveVelocityConstraint(float inDeltaTime, bool inUseBias) override;
	bool SolvePositionConstraint(float inDeltaTime, float inBaumgarte) override;
	void ResetWarmStart() override;
	void DrawConstraint(DebugRenderer *inRenderer) const override;
	void SaveState(StreamOut &s) const override;
	void RestoreState(StreamIn &s) override;

	float GetPosition(ESixDOFAxis inAxis) const { return mCurrent[(uint)inAxis]; }
	MotorSettings &GetMotorSettings(ESixDOFAxis inAxis) { return mMotorSettings[(uint)inAxis]; }
	void SetMotorState(ESixDOFAxis inAxis, EMotorState inState) { mMotorSettings[(uint)inAxis].mState = inState; }
	void SetTargetPosition(ESixDOFAxis inAxis, float inV) { mMotorSettings[(uint)inAxis].mTargetPosition = inV; }
	void SetTargetVelocity(ESixDOFAxis inAxis, float inV) { mMotorSettings[(uint)inAxis].mTargetVelocity = inV; }

private:
	static constexpr uint cNumAxes = (uint)ESixDOFAxis::Num;
	Vec3 mLocalAnchor1, mLocalAnchor2;
	Quat mConstraintToBody1, mConstraintToBody2;
	ESixDOFMode    mMode[cNumAxes];
	float          mLimitMin[cNumAxes], mLimitMax[cNumAxes];
	SpringSettings mLimitsSpring[cNumAxes];
	MotorSettings  mMotorSettings[cNumAxes];
	float          mMaxFriction[cNumAxes];

	Vec3  mR1, mR2;
	Vec3  mWorldAxis[3];                 // Translationsachsen im Weltraum (aus Koerper 1)
	float mCurrent[cNumAxes] = { 0, 0, 0, 0, 0, 0 };
	float mError[cNumAxes] = { 0, 0, 0, 0, 0, 0 };
	bool  mConstrained[cNumAxes] = { false, false, false, false, false, false };
	AxisConstraintPart  mTranslationParts[3];
	AngleConstraintPart mRotationParts[3];
	AxisConstraintPart  mTransMotorParts[3];
	AngleConstraintPart mRotMotorParts[3];
	float mMotorMin[cNumAxes] = { 0, 0, 0, 0, 0, 0 }, mMotorMax[cNumAxes] = { 0, 0, 0, 0, 0, 0 };
	bool  mMotorIsPosition[cNumAxes] = { false, false, false, false, false, false };
};

// ---------------------------------------------------------------- Path §10.2 (5 MT)
// Beliebige Kurve (Hermite-Spline), Rotationsmodi, Motor + Reibung.
enum class EPathRotationConstraintType : uint8 { Free, ConstrainAroundTangent, ConstrainAroundNormal,
                                                 ConstrainAroundBinormal, ConstrainToPath, FullyConstrained };

// Hermite-Spline durch Stuetzpunkte mit Tangenten. Geschlossen oder offen.
class PathSpline : public RefTarget
{
public:
	struct Point { Vec3 mPosition; Vec3 mTangent; Vec3 mNormal; };

	void AddPoint(const Vec3 &inPos, const Vec3 &inTangent, const Vec3 &inNormal = Vec3::sAxisY())
	{ mPoints.push_back({ inPos, inTangent, inNormal }); }
	void SetClosed(bool inClosed) { mClosed = inClosed; }
	bool IsClosed() const { return mClosed; }
	uint GetNumPoints() const { return (uint)mPoints.size(); }
	float GetPathMaxFraction() const { return mClosed ? (float)mPoints.size() : (float)(mPoints.size() - 1); }

	// t in [0, GetPathMaxFraction()]
	void GetPointOnPath(float inT, Vec3 &outPos, Vec3 &outTangent, Vec3 &outNormal, Vec3 &outBinormal) const;
	// Naechster Punkt auf dem Pfad (grobe Abtastung + lokale Verfeinerung)
	float GetClosestPoint(const Vec3 &inPoint, uint inSamples = 64) const;

private:
	std::vector<Point> mPoints;
	bool mClosed = false;
};

struct PathConstraintSettings : public TwoBodyConstraintSettings
{
	Ref<PathSpline> mPath;                 // Pfad liegt im Raum von Koerper 1 (RefTarget)
	Vec3  mPathPosition = Vec3::sZero();
	Quat  mPathRotation = Quat::sIdentity();
	float mPathFraction = 0.0f;
	float mMaxFrictionForce = 0.0f;
	EPathRotationConstraintType mRotationConstraintType = EPathRotationConstraintType::Free;
	MotorSettings mPositionMotorSettings;
};

class PathConstraint final : public TwoBodyConstraint
{
public:
	PathConstraint(Body &inBody1, Body &inBody2, const PathConstraintSettings &inSettings);

	void SetupVelocityConstraint(float inDeltaTime) override;
	void WarmStartVelocityConstraint(float inRatio) override;
	bool SolveVelocityConstraint(float inDeltaTime, bool inUseBias) override;
	bool SolvePositionConstraint(float inDeltaTime, float inBaumgarte) override;
	void ResetWarmStart() override;
	void DrawConstraint(DebugRenderer *inRenderer) const override;
	void SaveState(StreamOut &s) const override;
	void RestoreState(StreamIn &s) override;

	float GetPathFraction() const { return mPathFraction; }
	MotorSettings &GetPositionMotorSettings() { return mPositionMotorSettings; }
	void SetMotorState(EMotorState inState) { mPositionMotorSettings.mState = inState; }
	void SetTargetVelocity(float inV) { mPositionMotorSettings.mTargetVelocity = inV; }
	void SetTargetPathFraction(float inV) { mPositionMotorSettings.mTargetPosition = inV; }

private:
	Ref<PathSpline> mPath;
	Vec3 mPathPosition; Quat mPathRotation;
	Vec3 mLocalAnchor2;
	float mPathFraction;
	float mMaxFrictionForce;
	EPathRotationConstraintType mRotationType;
	MotorSettings mPositionMotorSettings;
	Quat mInvInitialOrientation;

	Vec3 mR1, mR2, mWorldTangent, mWorldNormal, mWorldBinormal, mPathPointWorld;
	float mMotorLambdaMin = 0.0f, mMotorLambdaMax = 0.0f, mFrictionLimit = 0.0f;
	bool  mMotorIsPosition = false;
	DualAxisConstraintPart mPositionPart;      // 2 DOF quer zur Tangente
	AxisConstraintPart     mMotorPart, mFrictionPart;
	AxisConstraintPart     mEndStopPart;       // offener Pfad: Anschlag an t=0 und t=max
	int                    mEndStop = 0;       // -1 = Anfang, +1 = Ende, 0 = frei
	RotationEulerConstraintPart mRotationPart;
};

// ---------------------------------------------------------------- RackAndPinion §10.2 (1,5 MT)
// Koppelt Hinge (Koerper 1) + Slider (Koerper 2) ueber ein Verhaeltnis.
struct RackAndPinionConstraintSettings : public TwoBodyConstraintSettings
{
	Vec3  mHingeAxis = Vec3::sAxisX();
	Vec3  mSliderAxis = Vec3::sAxisX();
	float mRatio = 1.0f;                    // Zaehne pro Umdrehung / Zahnabstand
	void SetRatio(int inNumTeethRack, float inRackLength, int inNumTeethPinion)
	{ mRatio = 2.0f * cPi * inNumTeethRack / (inRackLength * inNumTeethPinion); }
};

class RackAndPinionConstraint final : public TwoBodyConstraint
{
public:
	RackAndPinionConstraint(Body &inBody1, Body &inBody2, const RackAndPinionConstraintSettings &inSettings);
	void SetupVelocityConstraint(float inDeltaTime) override;
	void WarmStartVelocityConstraint(float inRatio) override;
	bool SolveVelocityConstraint(float inDeltaTime, bool inUseBias) override;
	bool SolvePositionConstraint(float inDeltaTime, float inBaumgarte) override;
	void ResetWarmStart() override { mPart = GenericJacobianPart(); }
	void DrawConstraint(DebugRenderer *inRenderer) const override;
	void SaveState(StreamOut &s) const override;
	void RestoreState(StreamIn &s) override;
	// Referenz-Constraints fuer die Lagekorrektur
	void SetConstraints(const Constraint *inPinion, const Constraint *inRack) { mPinion = inPinion; mRack = inRack; }

private:
	Vec3 mLocalHingeAxis, mLocalSliderAxis;
	float mRatio;
	const Constraint *mPinion = nullptr;
	const Constraint *mRack = nullptr;
	Vec3 mWorldHingeAxis, mWorldSliderAxis;
	GenericJacobianPart mPart;
};

// ---------------------------------------------------------------- Gear §10.2 (1,5 MT)
struct GearConstraintSettings : public TwoBodyConstraintSettings
{
	Vec3  mHingeAxis1 = Vec3::sAxisX(), mHingeAxis2 = Vec3::sAxisX();
	float mRatio = 1.0f;
	void SetRatio(int inNumTeeth1, int inNumTeeth2) { mRatio = (float)inNumTeeth2 / (float)inNumTeeth1; }
};

class GearConstraint final : public TwoBodyConstraint
{
public:
	GearConstraint(Body &inBody1, Body &inBody2, const GearConstraintSettings &inSettings);
	void SetupVelocityConstraint(float inDeltaTime) override;
	void WarmStartVelocityConstraint(float inRatio) override;
	bool SolveVelocityConstraint(float inDeltaTime, bool inUseBias) override;
	bool SolvePositionConstraint(float inDeltaTime, float inBaumgarte) override;
	void ResetWarmStart() override { mPart = GearConstraintPart(); }
	void DrawConstraint(DebugRenderer *inRenderer) const override;
	void SaveState(StreamOut &s) const override;
	void RestoreState(StreamIn &s) override;

private:
	Vec3 mLocalHingeAxis1, mLocalHingeAxis2;
	float mRatio;
	Vec3 mWorldHingeAxis1, mWorldHingeAxis2;
	GearConstraintPart mPart;
};

// ---------------------------------------------------------------- Pulley §10.2 (2 MT)
// Seil ueber zwei Fixpunkte, Verhaeltnis, Min/Max-Laenge.
struct PulleyConstraintSettings : public TwoBodyConstraintSettings
{
	RVec3 mBodyPoint1 = RVec3(0, 0, 0), mBodyPoint2 = RVec3(0, 0, 0);
	RVec3 mFixedPoint1 = RVec3(0, 0, 0), mFixedPoint2 = RVec3(0, 0, 0);
	float mRatio = 1.0f;
	float mMinLength = 0.0f, mMaxLength = -1.0f;   // < 0 = aus dem Startzustand
};

class PulleyConstraint final : public TwoBodyConstraint
{
public:
	PulleyConstraint(Body &inBody1, Body &inBody2, const PulleyConstraintSettings &inSettings);
	void SetupVelocityConstraint(float inDeltaTime) override;
	void WarmStartVelocityConstraint(float inRatio) override;
	bool SolveVelocityConstraint(float inDeltaTime, bool inUseBias) override;
	bool SolvePositionConstraint(float inDeltaTime, float inBaumgarte) override;
	void ResetWarmStart() override { mPart = IndependentAxisConstraintPart(); }
	void DrawConstraint(DebugRenderer *inRenderer) const override;
	void SaveState(StreamOut &s) const override;
	void RestoreState(StreamIn &s) override;

	float GetCurrentLength() const { return mCurrentLength; }

private:
	Vec3 mLocalAnchor1, mLocalAnchor2;
	Vec3 mFixedPoint1, mFixedPoint2;
	float mRatio, mMinLength, mMaxLength;
	Vec3 mR1, mR2, mDir1, mDir2;
	float mCurrentLength = 0.0f, mError = 0.0f;
	float mLambdaMin = 0.0f, mLambdaMax = 0.0f;
	IndependentAxisConstraintPart mPart;
};

} // namespace Talos
