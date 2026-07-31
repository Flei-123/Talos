// §10.2 Fixed, Point, Hinge, Slider, Distance
#include "BasicConstraints.h"
#include "../../Renderer/DebugRenderer.h"

namespace Talos {

// ---------------------------------------------------------------- Helfer
static Vec3 PointToLocal(const Body &inBody, EConstraintSpace inSpace, const RVec3 &inPoint)
{
	if (inSpace == EConstraintSpace::WorldSpace)
		return inBody.GetRotation().InverseRotate(ToVec3(inPoint) - ToVec3(inBody.GetPosition()));
	return ToVec3(inPoint);          // bereits relativ zum Massenschwerpunkt
}
static Vec3 AxisToLocal(const Body &inBody, EConstraintSpace inSpace, const Vec3 &inAxis)
{
	Vec3 a = inSpace == EConstraintSpace::WorldSpace ? inBody.GetRotation().InverseRotate(inAxis) : inAxis;
	return a.NormalizedOr(Vec3::sAxisX());
}
// Fehlerwinkel-Vektor zwischen Ist- und Soll-Orientierung (klein-Winkel-Naeherung 2*imag).
static Vec3 OrientationError(const Quat &inQ1, const Quat &inQ2, const Quat &inInvInitial)
{
	Quat target = inQ1 * inInvInitial;
	Quat diff = inQ2 * target.Conjugated();
	if (diff.w < 0.0f) diff = diff * -1.0f;
	return Vec3(diff.x, diff.y, diff.z) * 2.0f;
}
static void ApplyCommon(Constraint &ioC, const TwoBodyConstraintSettings &inS)
{
	ioC.mBreakImpulseThreshold = inS.mBreakImpulseThreshold;
	ioC.mPriority = inS.mPriority;
	ioC.mNumVelocityStepsOverride = inS.mNumVelocityStepsOverride;
	ioC.mNumPositionStepsOverride = inS.mNumPositionStepsOverride;
	ioC.mUserData = inS.mUserData;
}

// ================================================================ FixedConstraint
FixedConstraint::FixedConstraint(Body &inBody1, Body &inBody2, const FixedConstraintSettings &inSettings)
	: TwoBodyConstraint(EConstraintSubType::Fixed, inBody1, inBody2)
{
	ApplyCommon(*this, inSettings);
	if (inSettings.mAutoDetectPoint)
	{
		// §10.2: Ankerpunkt automatisch = Mitte zwischen beiden Massenschwerpunkten
		Vec3 mid = (ToVec3(inBody1.GetPosition()) + ToVec3(inBody2.GetPosition())) * 0.5f;
		mLocalAnchor1 = inBody1.GetRotation().InverseRotate(mid - ToVec3(inBody1.GetPosition()));
		mLocalAnchor2 = inBody2.GetRotation().InverseRotate(mid - ToVec3(inBody2.GetPosition()));
	}
	else
	{
		mLocalAnchor1 = PointToLocal(inBody1, inSettings.mSpace, inSettings.mPoint1);
		mLocalAnchor2 = PointToLocal(inBody2, inSettings.mSpace, inSettings.mPoint2);
	}
	mInvInitialOrientation = inBody1.GetRotation().Conjugated() * inBody2.GetRotation();
	mR1 = Vec3::sZero(); mR2 = Vec3::sZero();
}

void FixedConstraint::SetupVelocityConstraint(float inDeltaTime)
{
	mR1 = mBody1->GetRotation() * mLocalAnchor1;
	mR2 = mBody2->GetRotation() * mLocalAnchor2;
	mPointPart.CalculateConstraintProperties(mBody1, mR1, mBody2, mR2);
	mRotationPart.CalculateConstraintProperties(mBody1, mBody2);
}
void FixedConstraint::WarmStartVelocityConstraint(float inRatio)
{
	mPointPart.WarmStart(mBody1, mBody2, inRatio);
	mRotationPart.WarmStart(mBody1, mBody2, inRatio);
}
bool FixedConstraint::SolveVelocityConstraint(float inDeltaTime, bool inUseBias)
{
	// Anker und Lagefehler aus der AKTUELLEN Lage — zwischen den Substeps hat sich
	// der Koerper bewegt. Ohne das konvergiert eine lange Kette nicht.
	Vec3 r1 = mBody1->GetRotation() * mLocalAnchor1;
	Vec3 r2 = mBody2->GetRotation() * mLocalAnchor2;
	mPointPart.UpdateAnchors(mBody1, r1, mBody2, r2, mRecalcEffectiveMass);
	SoftParams soft = SoftParams::sCreate(mSolverHertz, mSolverZeta, inDeltaTime);
	Vec3 c_rot = OrientationError(mBody1->GetRotation(), mBody2->GetRotation(), mInvInitialOrientation);
	Vec3 c_pos = (ToVec3(mBody2->GetPosition()) + r2) - (ToVec3(mBody1->GetPosition()) + r1);
	bool a = mRotationPart.SolveVelocityConstraint(mBody1, mBody2, c_rot, soft, inUseBias);
	bool b = mPointPart.SolveVelocityConstraint(mBody1, mBody2, c_pos, soft, inUseBias);
	CheckBreak(mPointPart.GetTotalLambda().Length(), inDeltaTime);
	return a || b;
}
bool FixedConstraint::SolvePositionConstraint(float inDeltaTime, float inBaumgarte)
{
	Vec3 r1 = mBody1->GetRotation() * mLocalAnchor1;
	Vec3 r2 = mBody2->GetRotation() * mLocalAnchor2;
	Vec3 c_rot = OrientationError(mBody1->GetRotation(), mBody2->GetRotation(), mInvInitialOrientation);
	mRotationPart.CalculateConstraintProperties(mBody1, mBody2);
	bool a = mRotationPart.SolvePositionConstraint(mBody1, mBody2, c_rot, inBaumgarte);
	r1 = mBody1->GetRotation() * mLocalAnchor1;
	r2 = mBody2->GetRotation() * mLocalAnchor2;
	Vec3 c_pos = (ToVec3(mBody2->GetPosition()) + r2) - (ToVec3(mBody1->GetPosition()) + r1);
	mPointPart.CalculateConstraintProperties(mBody1, r1, mBody2, r2);
	bool b = mPointPart.SolvePositionConstraint(mBody1, mBody2, c_pos, inBaumgarte);
	return a || b;
}
void FixedConstraint::DrawConstraint(DebugRenderer *r) const
{
	if (r == nullptr) return;
	RVec3 p1 = mBody1->GetPosition() + RVec3(mBody1->GetRotation() * mLocalAnchor1);
	RVec3 p2 = mBody2->GetPosition() + RVec3(mBody2->GetRotation() * mLocalAnchor2);
	r->DrawMarker(p1, Color::sRed(), 0.1f);
	r->DrawMarker(p2, Color::sGreen(), 0.1f);
	r->DrawLine(p1, p2, Color::sWhite());
	r->DrawCoordinateSystem(RMat44::sRotationTranslation(mBody1->GetRotation(), p1), 0.2f);
	r->DrawCoordinateSystem(RMat44::sRotationTranslation(mBody2->GetRotation(), p2), 0.2f);
}
void FixedConstraint::SaveState(StreamOut &s) const { Constraint::SaveState(s); mPointPart.SaveState(s); mRotationPart.SaveState(s); }
void FixedConstraint::RestoreState(StreamIn &s) { Constraint::RestoreState(s); mPointPart.RestoreState(s); mRotationPart.RestoreState(s); }

// ================================================================ PointConstraint
PointConstraint::PointConstraint(Body &inBody1, Body &inBody2, const PointConstraintSettings &inSettings)
	: TwoBodyConstraint(EConstraintSubType::Point, inBody1, inBody2)
{
	ApplyCommon(*this, inSettings);
	mLocalAnchor1 = PointToLocal(inBody1, inSettings.mSpace, inSettings.mPoint1);
	mLocalAnchor2 = PointToLocal(inBody2, inSettings.mSpace, inSettings.mPoint2);
	mR1 = Vec3::sZero(); mR2 = Vec3::sZero();
}
void PointConstraint::SetPoint1(EConstraintSpace inSpace, const RVec3 &inPoint) { mLocalAnchor1 = PointToLocal(*mBody1, inSpace, inPoint); }
void PointConstraint::SetPoint2(EConstraintSpace inSpace, const RVec3 &inPoint) { mLocalAnchor2 = PointToLocal(*mBody2, inSpace, inPoint); }

void PointConstraint::SetupVelocityConstraint(float inDeltaTime)
{
	mR1 = mBody1->GetRotation() * mLocalAnchor1;
	mR2 = mBody2->GetRotation() * mLocalAnchor2;
	mPointPart.CalculateConstraintProperties(mBody1, mR1, mBody2, mR2);
}
void PointConstraint::WarmStartVelocityConstraint(float inRatio) { mPointPart.WarmStart(mBody1, mBody2, inRatio); }
bool PointConstraint::SolveVelocityConstraint(float inDeltaTime, bool inUseBias)
{
	Vec3 r1 = mBody1->GetRotation() * mLocalAnchor1;
	Vec3 r2 = mBody2->GetRotation() * mLocalAnchor2;
	mPointPart.UpdateAnchors(mBody1, r1, mBody2, r2, mRecalcEffectiveMass);
	Vec3 c = (ToVec3(mBody2->GetPosition()) + r2) - (ToVec3(mBody1->GetPosition()) + r1);
	SoftParams soft = SoftParams::sCreate(mSolverHertz, mSolverZeta, inDeltaTime);
	bool r = mPointPart.SolveVelocityConstraint(mBody1, mBody2, c, soft, inUseBias);
	CheckBreak(mPointPart.GetTotalLambda().Length(), inDeltaTime);
	return r;
}
bool PointConstraint::SolvePositionConstraint(float inDeltaTime, float inBaumgarte)
{
	Vec3 r1 = mBody1->GetRotation() * mLocalAnchor1;
	Vec3 r2 = mBody2->GetRotation() * mLocalAnchor2;
	Vec3 c = (ToVec3(mBody2->GetPosition()) + r2) - (ToVec3(mBody1->GetPosition()) + r1);
	mPointPart.CalculateConstraintProperties(mBody1, r1, mBody2, r2);
	return mPointPart.SolvePositionConstraint(mBody1, mBody2, c, inBaumgarte);
}
void PointConstraint::DrawConstraint(DebugRenderer *r) const
{
	if (r == nullptr) return;
	RVec3 p1 = mBody1->GetPosition() + RVec3(mBody1->GetRotation() * mLocalAnchor1);
	RVec3 p2 = mBody2->GetPosition() + RVec3(mBody2->GetRotation() * mLocalAnchor2);
	r->DrawMarker(p1, Color::sRed(), 0.1f);
	r->DrawMarker(p2, Color::sGreen(), 0.1f);
	r->DrawLine(p1, p2, Color::sWhite());
}
void PointConstraint::SaveState(StreamOut &s) const { Constraint::SaveState(s); mPointPart.SaveState(s); }
void PointConstraint::RestoreState(StreamIn &s) { Constraint::RestoreState(s); mPointPart.RestoreState(s); }

// ================================================================ HingeConstraint
HingeConstraint::HingeConstraint(Body &inBody1, Body &inBody2, const HingeConstraintSettings &inSettings)
	: TwoBodyConstraint(EConstraintSubType::Hinge, inBody1, inBody2),
	  mLimitsMin(inSettings.mLimitsMin), mLimitsMax(inSettings.mLimitsMax),
	  mLimitsSpring(inSettings.mLimitsSpring), mMaxFrictionTorque(inSettings.mMaxFrictionTorque),
	  mMotorSettings(inSettings.mMotorSettings)
{
	ApplyCommon(*this, inSettings);
	mLocalAnchor1 = PointToLocal(inBody1, inSettings.mSpace, inSettings.mPoint1);
	mLocalAnchor2 = PointToLocal(inBody2, inSettings.mSpace, inSettings.mPoint2);
	mLocalHingeAxis1 = AxisToLocal(inBody1, inSettings.mSpace, inSettings.mHingeAxis1);
	mLocalHingeAxis2 = AxisToLocal(inBody2, inSettings.mSpace, inSettings.mHingeAxis2);
	mLocalNormalAxis1 = AxisToLocal(inBody1, inSettings.mSpace, inSettings.mNormalAxis1);
	mLocalNormalAxis2 = AxisToLocal(inBody2, inSettings.mSpace, inSettings.mNormalAxis2);
	// Normalen orthogonalisieren, sonst driftet der Winkel
	mLocalNormalAxis1 = (mLocalNormalAxis1 - mLocalHingeAxis1 * mLocalNormalAxis1.Dot(mLocalHingeAxis1)).NormalizedOr(Vec3::sAxisX());
	mLocalNormalAxis2 = (mLocalNormalAxis2 - mLocalHingeAxis2 * mLocalNormalAxis2.Dot(mLocalHingeAxis2)).NormalizedOr(Vec3::sAxisX());
	mR1 = Vec3::sZero(); mR2 = Vec3::sZero();
	mWorldHingeAxis1 = mWorldHingeAxis2 = Vec3::sAxisY();
}

float HingeConstraint::ComputeCurrentAngle() const
{
	Vec3 axis = mBody1->GetRotation() * mLocalHingeAxis1;
	Vec3 n1 = mBody1->GetRotation() * mLocalNormalAxis1;
	Vec3 n2 = mBody2->GetRotation() * mLocalNormalAxis2;
	return ATan2(n1.Cross(n2).Dot(axis), n1.Dot(n2));
}

void HingeConstraint::ResetWarmStart()
{
	mPointPart = PointConstraintPart(); mRotationPart = HingeRotationConstraintPart();
	mLimitPart = AngleConstraintPart(); mMotorPart = AngleConstraintPart(); mFrictionPart = AngleConstraintPart();
}

void HingeConstraint::SetupVelocityConstraint(float inDeltaTime)
{
	mR1 = mBody1->GetRotation() * mLocalAnchor1;
	mR2 = mBody2->GetRotation() * mLocalAnchor2;
	mWorldHingeAxis1 = mBody1->GetRotation() * mLocalHingeAxis1;
	mWorldHingeAxis2 = mBody2->GetRotation() * mLocalHingeAxis2;

	mPointPart.CalculateConstraintProperties(mBody1, mR1, mBody2, mR2);
	mRotationPart.CalculateConstraintProperties(mBody1, mWorldHingeAxis1, mBody2, mWorldHingeAxis2);

	mCurrentAngle = ComputeCurrentAngle();

	// --- Limits (mit optionaler Limit-Feder)
	mLimitActive = false; mLimitError = 0.0f;
	if (mLimitsMin > -cPi || mLimitsMax < cPi)
	{
		if (mCurrentAngle < mLimitsMin) { mLimitError = mCurrentAngle - mLimitsMin; mLimitActive = true; }
		else if (mCurrentAngle > mLimitsMax) { mLimitError = mCurrentAngle - mLimitsMax; mLimitActive = true; }
	}
	if (mLimitActive)
	{
		SoftParams soft = mLimitsSpring.IsActive()
			? SoftParams::sFromSettings(mLimitsSpring, mLimitPart.GetEffectiveMass(), inDeltaTime)
			: SoftParams::sHard();
		mLimitPart.CalculateConstraintProperties(mBody1, mBody2, mWorldHingeAxis1, soft, mLimitError);
	}
	else mLimitPart.Deactivate();

	// --- Motor
	if (mMotorSettings.mState != EMotorState::Off)
	{
		float bias = 0.0f;
		SoftParams soft = SoftParams::sHard();
		if (mMotorSettings.mState == EMotorState::Velocity)
		{
			bias = -mMotorSettings.mTargetVelocity;
			mMotorPart.CalculateConstraintProperties(mBody1, mBody2, mWorldHingeAxis1);
			// Ziel-Geschwindigkeit ueber den Bias einbringen (harter Constraint auf w = v_target)
			mMotorPart.CalculateConstraintProperties(mBody1, mBody2, mWorldHingeAxis1, SoftParams::sHard(), 0.0f);
			mMotorTargetVelocity = mMotorSettings.mTargetVelocity;
			mMotorIsPosition = false;
		}
		else
		{
			// §10.4 Servo: Zielposition mit Kraftbegrenzung
			float err = mCurrentAngle - mMotorSettings.mTargetPosition;
			soft = mMotorSettings.mSpring.IsActive()
				? SoftParams::sFromSettings(mMotorSettings.mSpring, mMotorPart.GetEffectiveMass(), inDeltaTime)
				: SoftParams::sCreate(20.0f, 1.0f, inDeltaTime);
			mMotorPart.CalculateConstraintProperties(mBody1, mBody2, mWorldHingeAxis1, soft, err);
			mMotorTargetVelocity = 0.0f;
			mMotorIsPosition = true;
			TAL_UNUSED(bias);
		}
		mMotorLambdaMin = mMotorSettings.mMinTorqueLimit * inDeltaTime;
		mMotorLambdaMax = mMotorSettings.mMaxTorqueLimit * inDeltaTime;
	}
	else mMotorPart.Deactivate();

	// --- Gelenkreibung
	if (mMaxFrictionTorque > 0.0f)
	{
		mFrictionPart.CalculateConstraintProperties(mBody1, mBody2, mWorldHingeAxis1);
		mFrictionLambdaLimit = mMaxFrictionTorque * inDeltaTime;
	}
	else mFrictionPart.Deactivate();
}

void HingeConstraint::WarmStartVelocityConstraint(float inRatio)
{
	mPointPart.WarmStart(mBody1, mBody2, inRatio);
	mRotationPart.WarmStart(mBody1, mBody2, inRatio);
	mLimitPart.WarmStart(mBody1, mBody2, inRatio);
	mMotorPart.WarmStart(mBody1, mBody2, inRatio);
	mFrictionPart.WarmStart(mBody1, mBody2, inRatio);
}

bool HingeConstraint::SolveVelocityConstraint(float inDeltaTime, bool inUseBias)
{
	bool r = false;
	// Motor zuerst — er darf gegen Limits nicht gewinnen
	if (mMotorPart.IsActive())
	{
		if (!mMotorIsPosition)
		{
			// Geschwindigkeits-Motor: Ziel ueber einen konstanten Bias
			r |= mMotorPart.SolveVelocityConstraintWithTargetVelocity(mBody1, mBody2, mMotorTargetVelocity,
			                                                          mMotorLambdaMin, mMotorLambdaMax);
		}
		else r |= mMotorPart.SolveVelocityConstraint(mBody1, mBody2, mMotorLambdaMin, mMotorLambdaMax, inUseBias);
	}
	if (mFrictionPart.IsActive())
		r |= mFrictionPart.SolveVelocityConstraint(mBody1, mBody2, -mFrictionLambdaLimit, mFrictionLambdaLimit, false);
	Vec3 r1 = mBody1->GetRotation() * mLocalAnchor1;
	Vec3 r2 = mBody2->GetRotation() * mLocalAnchor2;
	mPointPart.UpdateAnchors(mBody1, r1, mBody2, r2, mRecalcEffectiveMass);
	mRotationPart.UpdateAxes(mBody1->GetRotation() * mLocalHingeAxis1, mBody2->GetRotation() * mLocalHingeAxis2);
	SoftParams soft = SoftParams::sCreate(mSolverHertz, mSolverZeta, inDeltaTime);
	Vec3 c_pos = (ToVec3(mBody2->GetPosition()) + r2) - (ToVec3(mBody1->GetPosition()) + r1);
	r |= mRotationPart.SolveVelocityConstraint(mBody1, mBody2, soft, inUseBias);
	r |= mPointPart.SolveVelocityConstraint(mBody1, mBody2, c_pos, soft, inUseBias);
	if (mLimitActive)
	{
		float ang = ComputeCurrentAngle();
		float err = ang < mLimitsMin ? ang - mLimitsMin : (ang > mLimitsMax ? ang - mLimitsMax : 0.0f);
		mLimitPart.UpdateC(err);
		if (mLimitError < 0.0f) r |= mLimitPart.SolveVelocityConstraint(mBody1, mBody2, 0.0f, cFloatMax, inUseBias);
		else r |= mLimitPart.SolveVelocityConstraint(mBody1, mBody2, -cFloatMax, 0.0f, inUseBias);
	}
	CheckBreak(mPointPart.GetTotalLambda().Length(), inDeltaTime);
	return r;
}

bool HingeConstraint::SolvePositionConstraint(float inDeltaTime, float inBaumgarte)
{
	Vec3 axis1 = mBody1->GetRotation() * mLocalHingeAxis1;
	Vec3 axis2 = mBody2->GetRotation() * mLocalHingeAxis2;
	mRotationPart.CalculateConstraintProperties(mBody1, axis1, mBody2, axis2);
	bool a = mRotationPart.SolvePositionConstraint(mBody1, mBody2, inBaumgarte);

	Vec3 r1 = mBody1->GetRotation() * mLocalAnchor1;
	Vec3 r2 = mBody2->GetRotation() * mLocalAnchor2;
	Vec3 c = (ToVec3(mBody2->GetPosition()) + r2) - (ToVec3(mBody1->GetPosition()) + r1);
	mPointPart.CalculateConstraintProperties(mBody1, r1, mBody2, r2);
	bool b = mPointPart.SolvePositionConstraint(mBody1, mBody2, c, inBaumgarte);

	bool c2 = false;
	if (!mLimitsSpring.IsActive() && (mLimitsMin > -cPi || mLimitsMax < cPi))
	{
		float angle = ComputeCurrentAngle();
		float err = angle < mLimitsMin ? angle - mLimitsMin : (angle > mLimitsMax ? angle - mLimitsMax : 0.0f);
		if (err != 0.0f)
		{
			AngleConstraintPart p;
			p.CalculateConstraintProperties(mBody1, mBody2, mBody1->GetRotation() * mLocalHingeAxis1);
			c2 = p.SolvePositionConstraint(mBody1, mBody2, err, inBaumgarte);
		}
	}
	return a || b || c2;
}

void HingeConstraint::DrawConstraint(DebugRenderer *r) const
{
	if (r == nullptr) return;
	RVec3 p1 = mBody1->GetPosition() + RVec3(mBody1->GetRotation() * mLocalAnchor1);
	RVec3 p2 = mBody2->GetPosition() + RVec3(mBody2->GetRotation() * mLocalAnchor2);
	r->DrawMarker(p1, Color::sRed(), 0.1f);
	r->DrawMarker(p2, Color::sGreen(), 0.1f);
	Vec3 axis = mBody1->GetRotation() * mLocalHingeAxis1;
	r->DrawArrow(p1, p1 + RVec3(axis * 0.5f), Color::sBlue(), 0.05f);
	r->DrawLine(p1, p2, Color::sWhite());
}
void HingeConstraint::DrawConstraintLimits(DebugRenderer *r) const
{
	if (r == nullptr || (mLimitsMin <= -cPi && mLimitsMax >= cPi)) return;
	RVec3 p1 = mBody1->GetPosition() + RVec3(mBody1->GetRotation() * mLocalAnchor1);
	Vec3 axis = mBody1->GetRotation() * mLocalHingeAxis1;
	Vec3 normal = mBody1->GetRotation() * mLocalNormalAxis1;
	// Verletzung farbig (§10.3)
	Color col = mLimitActive ? Color::sRed() : Color::sYellow();
	r->DrawPie(p1, 0.4f, axis, normal, mLimitsMin, mLimitsMax, col);
}
void HingeConstraint::SaveState(StreamOut &s) const
{
	Constraint::SaveState(s);
	mPointPart.SaveState(s); mRotationPart.SaveState(s);
	mLimitPart.SaveState(s); mMotorPart.SaveState(s); mFrictionPart.SaveState(s);
}
void HingeConstraint::RestoreState(StreamIn &s)
{
	Constraint::RestoreState(s);
	mPointPart.RestoreState(s); mRotationPart.RestoreState(s);
	mLimitPart.RestoreState(s); mMotorPart.RestoreState(s); mFrictionPart.RestoreState(s);
}

// ================================================================ SliderConstraint
SliderConstraint::SliderConstraint(Body &inBody1, Body &inBody2, const SliderConstraintSettings &inSettings)
	: TwoBodyConstraint(EConstraintSubType::Slider, inBody1, inBody2),
	  mLimitsMin(inSettings.mLimitsMin), mLimitsMax(inSettings.mLimitsMax),
	  mLimitsSpring(inSettings.mLimitsSpring), mMaxFrictionForce(inSettings.mMaxFrictionForce),
	  mMotorSettings(inSettings.mMotorSettings)
{
	ApplyCommon(*this, inSettings);
	if (inSettings.mAutoDetectPoint)
	{
		Vec3 mid = (ToVec3(inBody1.GetPosition()) + ToVec3(inBody2.GetPosition())) * 0.5f;
		mLocalAnchor1 = inBody1.GetRotation().InverseRotate(mid - ToVec3(inBody1.GetPosition()));
		mLocalAnchor2 = inBody2.GetRotation().InverseRotate(mid - ToVec3(inBody2.GetPosition()));
	}
	else
	{
		mLocalAnchor1 = PointToLocal(inBody1, inSettings.mSpace, inSettings.mPoint1);
		mLocalAnchor2 = PointToLocal(inBody2, inSettings.mSpace, inSettings.mPoint2);
	}
	mLocalSliderAxis1 = AxisToLocal(inBody1, inSettings.mSpace, inSettings.mSliderAxis1);
	mLocalNormalAxis1 = AxisToLocal(inBody1, inSettings.mSpace, inSettings.mNormalAxis1);
	mLocalNormalAxis1 = (mLocalNormalAxis1 - mLocalSliderAxis1 * mLocalNormalAxis1.Dot(mLocalSliderAxis1)).NormalizedOr(Vec3::sAxisY());
	mInvInitialOrientation = inBody1.GetRotation().Conjugated() * inBody2.GetRotation();
	mR1 = mR2 = mU = Vec3::sZero();
	mWorldSliderAxis = Vec3::sAxisX(); mWorldNormal1 = Vec3::sAxisY(); mWorldNormal2 = Vec3::sAxisZ();
}
void SliderConstraint::ResetWarmStart()
{
	mPositionPart = DualAxisConstraintPart(); mRotationPart = RotationEulerConstraintPart();
	mLimitPart = AxisConstraintPart(); mMotorPart = AxisConstraintPart(); mFrictionPart = AxisConstraintPart();
}

void SliderConstraint::SetupVelocityConstraint(float inDeltaTime)
{
	mR1 = mBody1->GetRotation() * mLocalAnchor1;
	mR2 = mBody2->GetRotation() * mLocalAnchor2;
	mWorldSliderAxis = mBody1->GetRotation() * mLocalSliderAxis1;
	mWorldNormal1 = mBody1->GetRotation() * mLocalNormalAxis1;
	mWorldNormal2 = mWorldSliderAxis.Cross(mWorldNormal1);
	mU = (ToVec3(mBody2->GetPosition()) + mR2) - (ToVec3(mBody1->GetPosition()) + mR1);
	mCurrentPosition = mU.Dot(mWorldSliderAxis);

	// Querrichtungen sperren (Jacobian mit r1+u, Box2D-Prismatic-Konvention)
	Vec3 r1u = mR1 + mU;
	SoftParams joint_soft = SoftParams::sCreate(mSolverHertz, mSolverZeta, inDeltaTime);
	mPositionPart.CalculateConstraintProperties(mBody1, r1u, mBody2, mR2, mWorldNormal1, mWorldNormal2,
	                                            joint_soft, mU.Dot(mWorldNormal1), mU.Dot(mWorldNormal2));
	mRotationPart.CalculateConstraintProperties(mBody1, mBody2);

	mLimitActive = false; mLimitError = 0.0f;
	if (mLimitsMin > -cFloatMax || mLimitsMax < cFloatMax)
	{
		if (mCurrentPosition < mLimitsMin) { mLimitError = mCurrentPosition - mLimitsMin; mLimitActive = true; }
		else if (mCurrentPosition > mLimitsMax) { mLimitError = mCurrentPosition - mLimitsMax; mLimitActive = true; }
	}
	if (mLimitActive)
	{
		SoftParams soft = mLimitsSpring.IsActive()
			? SoftParams::sFromSettings(mLimitsSpring, mLimitPart.GetEffectiveMass(), inDeltaTime)
			: SoftParams::sHard();
		mLimitPart.CalculateConstraintProperties(mBody1, r1u, mBody2, mR2, mWorldSliderAxis, soft, mLimitError);
	}
	else mLimitPart.Deactivate();

	if (mMotorSettings.mState != EMotorState::Off)
	{
		if (mMotorSettings.mState == EMotorState::Velocity)
		{
			mMotorPart.CalculateConstraintProperties(mBody1, r1u, mBody2, mR2, mWorldSliderAxis);
			mMotorTargetVelocity = mMotorSettings.mTargetVelocity;
			mMotorIsPosition = false;
		}
		else
		{
			float err = mCurrentPosition - mMotorSettings.mTargetPosition;
			SoftParams soft = mMotorSettings.mSpring.IsActive()
				? SoftParams::sFromSettings(mMotorSettings.mSpring, mMotorPart.GetEffectiveMass(), inDeltaTime)
				: SoftParams::sCreate(20.0f, 1.0f, inDeltaTime);
			mMotorPart.CalculateConstraintProperties(mBody1, r1u, mBody2, mR2, mWorldSliderAxis, soft, err);
			mMotorTargetVelocity = 0.0f;
			mMotorIsPosition = true;
		}
		mMotorLambdaMin = mMotorSettings.mMinForceLimit * inDeltaTime;
		mMotorLambdaMax = mMotorSettings.mMaxForceLimit * inDeltaTime;
	}
	else mMotorPart.Deactivate();

	if (mMaxFrictionForce > 0.0f)
	{
		mFrictionPart.CalculateConstraintProperties(mBody1, r1u, mBody2, mR2, mWorldSliderAxis);
		mFrictionLambdaLimit = mMaxFrictionForce * inDeltaTime;
	}
	else mFrictionPart.Deactivate();
}

void SliderConstraint::WarmStartVelocityConstraint(float inRatio)
{
	mPositionPart.WarmStart(mBody1, mBody2, inRatio);
	mRotationPart.WarmStart(mBody1, mBody2, inRatio);
	mLimitPart.WarmStart(mBody1, mBody2, inRatio);
	mMotorPart.WarmStart(mBody1, mBody2, inRatio);
	mFrictionPart.WarmStart(mBody1, mBody2, inRatio);
}

bool SliderConstraint::SolveVelocityConstraint(float inDeltaTime, bool inUseBias)
{
	bool r = false;
	if (mMotorPart.IsActive())
	{
		if (!mMotorIsPosition)
			r |= mMotorPart.SolveVelocityConstraintWithTargetVelocity(mBody1, mBody2, mMotorTargetVelocity, mMotorLambdaMin, mMotorLambdaMax);
		else r |= mMotorPart.SolveVelocityConstraint(mBody1, mBody2, mMotorLambdaMin, mMotorLambdaMax, inUseBias);
	}
	if (mFrictionPart.IsActive())
		r |= mFrictionPart.SolveVelocityConstraint(mBody1, mBody2, -mFrictionLambdaLimit, mFrictionLambdaLimit, false);
	Vec3 c_rot = OrientationError(mBody1->GetRotation(), mBody2->GetRotation(), mInvInitialOrientation);
	SoftParams soft = SoftParams::sCreate(mSolverHertz, mSolverZeta, inDeltaTime);
	r |= mRotationPart.SolveVelocityConstraint(mBody1, mBody2, c_rot, soft, inUseBias);
	r |= mPositionPart.SolveVelocityConstraint(mBody1, mBody2, inUseBias);
	if (mLimitActive)
	{
		if (mLimitError < 0.0f) r |= mLimitPart.SolveVelocityConstraint(mBody1, mBody2, 0.0f, cFloatMax, inUseBias);
		else r |= mLimitPart.SolveVelocityConstraint(mBody1, mBody2, -cFloatMax, 0.0f, inUseBias);
	}
	CheckBreak(Abs(mLimitPart.GetTotalLambda()) + mPositionPart.GetTotalLambda().mX, inDeltaTime);
	return r;
}

bool SliderConstraint::SolvePositionConstraint(float inDeltaTime, float inBaumgarte)
{
	Vec3 c_rot = OrientationError(mBody1->GetRotation(), mBody2->GetRotation(), mInvInitialOrientation);
	mRotationPart.CalculateConstraintProperties(mBody1, mBody2);
	bool a = mRotationPart.SolvePositionConstraint(mBody1, mBody2, c_rot, inBaumgarte);

	Vec3 r1 = mBody1->GetRotation() * mLocalAnchor1;
	Vec3 r2 = mBody2->GetRotation() * mLocalAnchor2;
	Vec3 axis = mBody1->GetRotation() * mLocalSliderAxis1;
	Vec3 n1 = mBody1->GetRotation() * mLocalNormalAxis1;
	Vec3 n2 = axis.Cross(n1);
	Vec3 u = (ToVec3(mBody2->GetPosition()) + r2) - (ToVec3(mBody1->GetPosition()) + r1);
	mPositionPart.CalculateConstraintProperties(mBody1, r1 + u, mBody2, r2, n1, n2);
	bool b = mPositionPart.SolvePositionConstraint(mBody1, mBody2, u.Dot(n1), u.Dot(n2), inBaumgarte);
	return a || b;
}

void SliderConstraint::DrawConstraint(DebugRenderer *r) const
{
	if (r == nullptr) return;
	RVec3 p1 = mBody1->GetPosition() + RVec3(mBody1->GetRotation() * mLocalAnchor1);
	RVec3 p2 = mBody2->GetPosition() + RVec3(mBody2->GetRotation() * mLocalAnchor2);
	Vec3 axis = mBody1->GetRotation() * mLocalSliderAxis1;
	r->DrawMarker(p1, Color::sRed(), 0.1f);
	r->DrawMarker(p2, Color::sGreen(), 0.1f);
	r->DrawArrow(p1, p1 + RVec3(axis * 0.5f), Color::sCyan(), 0.05f);
	if (mLimitsMin > -cFloatMax && mLimitsMax < cFloatMax)
		r->DrawLine(p1 + RVec3(axis * mLimitsMin), p1 + RVec3(axis * mLimitsMax), Color::sYellow());
}
void SliderConstraint::SaveState(StreamOut &s) const
{
	Constraint::SaveState(s);
	mPositionPart.SaveState(s); mRotationPart.SaveState(s);
	mLimitPart.SaveState(s); mMotorPart.SaveState(s); mFrictionPart.SaveState(s);
}
void SliderConstraint::RestoreState(StreamIn &s)
{
	Constraint::RestoreState(s);
	mPositionPart.RestoreState(s); mRotationPart.RestoreState(s);
	mLimitPart.RestoreState(s); mMotorPart.RestoreState(s); mFrictionPart.RestoreState(s);
}

// ================================================================ DistanceConstraint
DistanceConstraint::DistanceConstraint(Body &inBody1, Body &inBody2, const DistanceConstraintSettings &inSettings)
	: TwoBodyConstraint(EConstraintSubType::Distance, inBody1, inBody2),
	  mMinDistance(inSettings.mMinDistance), mMaxDistance(inSettings.mMaxDistance),
	  mLimitsSpring(inSettings.mLimitsSpring)
{
	ApplyCommon(*this, inSettings);
	mLocalAnchor1 = PointToLocal(inBody1, inSettings.mSpace, inSettings.mPoint1);
	mLocalAnchor2 = PointToLocal(inBody2, inSettings.mSpace, inSettings.mPoint2);
	Vec3 p1 = ToVec3(inBody1.GetPosition()) + inBody1.GetRotation() * mLocalAnchor1;
	Vec3 p2 = ToVec3(inBody2.GetPosition()) + inBody2.GetRotation() * mLocalAnchor2;
	float d = (p2 - p1).Length();
	if (mMinDistance < 0.0f) mMinDistance = d;
	if (mMaxDistance < 0.0f) mMaxDistance = d;
	mCurrentDistance = d;
	mR1 = mR2 = Vec3::sZero();
	mWorldAxis = Vec3::sAxisY();
}

void DistanceConstraint::SetupVelocityConstraint(float inDeltaTime)
{
	mR1 = mBody1->GetRotation() * mLocalAnchor1;
	mR2 = mBody2->GetRotation() * mLocalAnchor2;
	Vec3 p1 = ToVec3(mBody1->GetPosition()) + mR1;
	Vec3 p2 = ToVec3(mBody2->GetPosition()) + mR2;
	Vec3 d = p2 - p1;
	mCurrentDistance = d.Length();
	mWorldAxis = mCurrentDistance > 1.0e-6f ? d / mCurrentDistance : Vec3::sAxisY();

	if (mCurrentDistance < mMinDistance)      { mError = mCurrentDistance - mMinDistance; mLambdaMin = 0.0f; mLambdaMax = cFloatMax; }
	else if (mCurrentDistance > mMaxDistance) { mError = mCurrentDistance - mMaxDistance; mLambdaMin = -cFloatMax; mLambdaMax = 0.0f; }
	else                                      { mError = 0.0f; mAxisPart.Deactivate(); return; }

	SoftParams soft = mLimitsSpring.IsActive()
		? SoftParams::sFromSettings(mLimitsSpring, mAxisPart.GetEffectiveMass(), inDeltaTime)
		: SoftParams::sHard();
	mAxisPart.CalculateConstraintProperties(mBody1, mR1, mBody2, mR2, mWorldAxis, soft, mError);
}
void DistanceConstraint::WarmStartVelocityConstraint(float inRatio) { mAxisPart.WarmStart(mBody1, mBody2, inRatio); }
bool DistanceConstraint::SolveVelocityConstraint(float inDeltaTime, bool inUseBias)
{
	if (!mAxisPart.IsActive()) return false;
	bool r = mAxisPart.SolveVelocityConstraint(mBody1, mBody2, mLambdaMin, mLambdaMax, inUseBias);
	CheckBreak(Abs(mAxisPart.GetTotalLambda()), inDeltaTime);
	return r;
}
bool DistanceConstraint::SolvePositionConstraint(float inDeltaTime, float inBaumgarte)
{
	if (mLimitsSpring.IsActive()) return false;         // Feder korrigiert selbst
	Vec3 r1 = mBody1->GetRotation() * mLocalAnchor1;
	Vec3 r2 = mBody2->GetRotation() * mLocalAnchor2;
	Vec3 d = (ToVec3(mBody2->GetPosition()) + r2) - (ToVec3(mBody1->GetPosition()) + r1);
	float dist = d.Length();
	if (dist < 1.0e-6f) return false;
	Vec3 axis = d / dist;
	float err = dist < mMinDistance ? dist - mMinDistance : (dist > mMaxDistance ? dist - mMaxDistance : 0.0f);
	if (err == 0.0f) return false;
	AxisConstraintPart p;
	p.CalculateConstraintProperties(mBody1, r1, mBody2, r2, axis);
	return p.SolvePositionConstraint(mBody1, mBody2, err, inBaumgarte);
}
void DistanceConstraint::DrawConstraint(DebugRenderer *r) const
{
	if (r == nullptr) return;
	RVec3 p1 = mBody1->GetPosition() + RVec3(mBody1->GetRotation() * mLocalAnchor1);
	RVec3 p2 = mBody2->GetPosition() + RVec3(mBody2->GetRotation() * mLocalAnchor2);
	Color col = (mCurrentDistance < mMinDistance || mCurrentDistance > mMaxDistance) ? Color::sRed() : Color::sGreen();
	r->DrawMarker(p1, Color::sRed(), 0.1f);
	r->DrawMarker(p2, Color::sGreen(), 0.1f);
	r->DrawLine(p1, p2, col);
}
void DistanceConstraint::SaveState(StreamOut &s) const { Constraint::SaveState(s); mAxisPart.SaveState(s); }
void DistanceConstraint::RestoreState(StreamIn &s) { Constraint::RestoreState(s); mAxisPart.RestoreState(s); }

} // namespace Talos
