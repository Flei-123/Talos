// §10.2 Cone, SwingTwist, SixDOF, Path, RackAndPinion, Gear, Pulley
#include "AdvancedConstraints.h"
#include "../../Renderer/DebugRenderer.h"

namespace Talos {

// ---------------------------------------------------------------- Helfer
static Vec3 PointToLocalA(const Body &b, EConstraintSpace sp, const RVec3 &p)
{
	if (sp == EConstraintSpace::WorldSpace) return b.GetRotation().InverseRotate(ToVec3(p) - ToVec3(b.GetPosition()));
	return ToVec3(p);
}
static Vec3 AxisToLocalA(const Body &b, EConstraintSpace sp, const Vec3 &a)
{
	Vec3 v = sp == EConstraintSpace::WorldSpace ? b.GetRotation().InverseRotate(a) : a;
	return v.NormalizedOr(Vec3::sAxisX());
}
// Orthonormale Basis (X, Y, Z=XxY) als Quaternion.
static Quat BasisToQuat(const Vec3 &inX, const Vec3 &inY)
{
	Vec3 x = inX.NormalizedOr(Vec3::sAxisX());
	Vec3 y = (inY - x * inY.Dot(x)).NormalizedOr(x.GetNormalizedPerpendicular());
	Vec3 z = x.Cross(y);
	Mat44 m(Vec4(x, 0), Vec4(y, 0), Vec4(z, 0), Vec4(0, 0, 0, 1));
	return m.GetQuaternion();
}
static void ApplyCommonA(Constraint &c, const TwoBodyConstraintSettings &s)
{
	c.mBreakImpulseThreshold = s.mBreakImpulseThreshold;
	c.mPriority = s.mPriority;
	c.mNumVelocityStepsOverride = s.mNumVelocityStepsOverride;
	c.mNumPositionStepsOverride = s.mNumPositionStepsOverride;
	c.mUserData = s.mUserData;
}
static Vec3 OrientationErrorA(const Quat &q1, const Quat &q2, const Quat &invInitial)
{
	Quat target = q1 * invInitial;
	Quat diff = q2 * target.Conjugated();
	if (diff.w < 0.0f) diff = diff * -1.0f;
	return Vec3(diff.x, diff.y, diff.z) * 2.0f;
}

// ================================================================ ConeConstraint
ConeConstraint::ConeConstraint(Body &b1, Body &b2, const ConeConstraintSettings &s)
	: TwoBodyConstraint(EConstraintSubType::Cone, b1, b2), mHalfConeAngle(s.mHalfConeAngle)
{
	ApplyCommonA(*this, s);
	mLocalAnchor1 = PointToLocalA(b1, s.mSpace, s.mPoint1);
	mLocalAnchor2 = PointToLocalA(b2, s.mSpace, s.mPoint2);
	mLocalTwist1 = AxisToLocalA(b1, s.mSpace, s.mTwistAxis1);
	mLocalTwist2 = AxisToLocalA(b2, s.mSpace, s.mTwistAxis2);
	mR1 = mR2 = Vec3::sZero(); mLimitAxis = Vec3::sAxisY();
}
void ConeConstraint::SetupVelocityConstraint(float inDeltaTime)
{
	mR1 = mBody1->GetRotation() * mLocalAnchor1;
	mR2 = mBody2->GetRotation() * mLocalAnchor2;
	mPointPart.CalculateConstraintProperties(mBody1, mR1, mBody2, mR2);

	Vec3 a1 = mBody1->GetRotation() * mLocalTwist1;
	Vec3 a2 = mBody2->GetRotation() * mLocalTwist2;
	float cos_a = Clamp(a1.Dot(a2), -1.0f, 1.0f);
	mCurrentAngle = ACos(cos_a);
	mLimitActive = mCurrentAngle > mHalfConeAngle;
	if (mLimitActive)
	{
		mError = mCurrentAngle - mHalfConeAngle;
		// Drehachse, die a2 zurueck auf den Kegelrand bringt
		mLimitAxis = a1.Cross(a2).NormalizedOr(a1.GetNormalizedPerpendicular());
		SoftParams soft = SoftParams::sCreate(mSolverHertz, mSolverZeta, inDeltaTime);
		mAnglePart.CalculateConstraintProperties(mBody1, mBody2, mLimitAxis, soft, mError);
	}
	else { mError = 0.0f; mAnglePart.Deactivate(); }
}
void ConeConstraint::WarmStartVelocityConstraint(float r) { mPointPart.WarmStart(mBody1, mBody2, r); mAnglePart.WarmStart(mBody1, mBody2, r); }
bool ConeConstraint::SolveVelocityConstraint(float dt, bool inUseBias)
{
	Vec3 r1 = mBody1->GetRotation() * mLocalAnchor1;
	Vec3 r2 = mBody2->GetRotation() * mLocalAnchor2;
	mPointPart.UpdateAnchors(mBody1, r1, mBody2, r2, mRecalcEffectiveMass);
	SoftParams soft = SoftParams::sCreate(mSolverHertz, mSolverZeta, dt);
	Vec3 c = (ToVec3(mBody2->GetPosition()) + r2) - (ToVec3(mBody1->GetPosition()) + r1);
	bool a = mPointPart.SolveVelocityConstraint(mBody1, mBody2, c, soft, inUseBias);
	bool b = false;
	if (mLimitActive) b = mAnglePart.SolveVelocityConstraint(mBody1, mBody2, -cFloatMax, 0.0f, inUseBias);
	CheckBreak(mPointPart.GetTotalLambda().Length(), dt);
	return a || b;
}
bool ConeConstraint::SolvePositionConstraint(float dt, float inBaumgarte)
{
	Vec3 r1 = mBody1->GetRotation() * mLocalAnchor1;
	Vec3 r2 = mBody2->GetRotation() * mLocalAnchor2;
	Vec3 c = (ToVec3(mBody2->GetPosition()) + r2) - (ToVec3(mBody1->GetPosition()) + r1);
	mPointPart.CalculateConstraintProperties(mBody1, r1, mBody2, r2);
	bool a = mPointPart.SolvePositionConstraint(mBody1, mBody2, c, inBaumgarte);
	bool b = false;
	Vec3 a1 = mBody1->GetRotation() * mLocalTwist1, a2 = mBody2->GetRotation() * mLocalTwist2;
	float ang = ACos(Clamp(a1.Dot(a2), -1.0f, 1.0f));
	if (ang > mHalfConeAngle)
	{
		AngleConstraintPart p;
		p.CalculateConstraintProperties(mBody1, mBody2, a1.Cross(a2).NormalizedOr(a1.GetNormalizedPerpendicular()));
		b = p.SolvePositionConstraint(mBody1, mBody2, ang - mHalfConeAngle, inBaumgarte);
	}
	return a || b;
}
void ConeConstraint::DrawConstraint(DebugRenderer *r) const
{
	if (r == nullptr) return;
	RVec3 p1 = mBody1->GetPosition() + RVec3(mBody1->GetRotation() * mLocalAnchor1);
	r->DrawMarker(p1, Color::sRed(), 0.1f);
	r->DrawArrow(p1, p1 + RVec3((mBody1->GetRotation() * mLocalTwist1) * 0.4f), Color::sBlue(), 0.05f);
	r->DrawArrow(p1, p1 + RVec3((mBody2->GetRotation() * mLocalTwist2) * 0.4f), Color::sGreen(), 0.05f);
}
void ConeConstraint::DrawConstraintLimits(DebugRenderer *r) const
{
	if (r == nullptr) return;
	RVec3 p1 = mBody1->GetPosition() + RVec3(mBody1->GetRotation() * mLocalAnchor1);
	Quat q = BasisToQuat(mBody1->GetRotation() * mLocalTwist1, Vec3::sAxisY());
	r->DrawSwingConeLimits(RMat44::sRotationTranslation(q, p1), mHalfConeAngle, mHalfConeAngle, 0.4f,
	                       mLimitActive ? Color::sRed() : Color::sYellow());
}
void ConeConstraint::SaveState(StreamOut &s) const { Constraint::SaveState(s); mPointPart.SaveState(s); mAnglePart.SaveState(s); }
void ConeConstraint::RestoreState(StreamIn &s) { Constraint::RestoreState(s); mPointPart.RestoreState(s); mAnglePart.RestoreState(s); }

// ================================================================ SwingTwistConstraint
SwingTwistConstraint::SwingTwistConstraint(Body &b1, Body &b2, const SwingTwistConstraintSettings &s)
	: TwoBodyConstraint(EConstraintSubType::SwingTwist, b1, b2),
	  mMaxFrictionTorque(s.mMaxFrictionTorque),
	  mSwingMotorSettings(s.mSwingMotorSettings), mTwistMotorSettings(s.mTwistMotorSettings)
{
	ApplyCommonA(*this, s);
	mLocalAnchor1 = PointToLocalA(b1, s.mSpace, s.mPoint1);
	mLocalAnchor2 = PointToLocalA(b2, s.mSpace, s.mPoint2);
	Vec3 t1 = AxisToLocalA(b1, s.mSpace, s.mTwistAxis1), p1 = AxisToLocalA(b1, s.mSpace, s.mPlaneAxis1);
	Vec3 t2 = AxisToLocalA(b2, s.mSpace, s.mTwistAxis2), p2 = AxisToLocalA(b2, s.mSpace, s.mPlaneAxis2);
	mConstraintToBody1 = BasisToQuat(t1, p1);
	mConstraintToBody2 = BasisToQuat(t2, p2);
	mSwingTwistPart.SetLimits(s.mTwistMinAngle, s.mTwistMaxAngle,
	                          -s.mPlaneHalfConeAngle, s.mPlaneHalfConeAngle,
	                          -s.mNormalHalfConeAngle, s.mNormalHalfConeAngle, s.mSwingType);
	mR1 = mR2 = Vec3::sZero();
}

void SwingTwistConstraint::SetupVelocityConstraint(float inDeltaTime)
{
	mR1 = mBody1->GetRotation() * mLocalAnchor1;
	mR2 = mBody2->GetRotation() * mLocalAnchor2;
	mPointPart.CalculateConstraintProperties(mBody1, mR1, mBody2, mR2);

	Quat q1c = mBody1->GetRotation() * mConstraintToBody1;
	Quat q2c = mBody2->GetRotation() * mConstraintToBody2;
	mWorldToConstraint = q1c;
	Quat rel = q1c.Conjugated() * q2c;
	mSwingTwistPart.CalculateConstraintProperties(mBody1, mBody2, rel, mWorldToConstraint,
	                                              SoftParams::sCreate(mSolverHertz, mSolverZeta, inDeltaTime));

	// Motoren: Achsen X (Twist), Y, Z im Constraint-Raum
	mMotorActive = mSwingMotorSettings.mState != EMotorState::Off || mTwistMotorSettings.mState != EMotorState::Off;
	if (mMotorActive)
	{
		Quat err_q = mTargetOrientation.Conjugated() * rel;
		if (err_q.w < 0.0f) err_q = err_q * -1.0f;
		mMotorError = Vec3(err_q.x, err_q.y, err_q.z) * 2.0f;
		mMotorIsPosition = (mTwistMotorSettings.mState == EMotorState::Position)
		                || (mSwingMotorSettings.mState == EMotorState::Position);
		SoftParams soft = SoftParams::sCreate(20.0f, 1.0f, inDeltaTime);
		for (uint i = 0; i < 3; ++i)
		{
			const MotorSettings &ms = (i == 0) ? mTwistMotorSettings : mSwingMotorSettings;
			if (ms.mState == EMotorState::Off) { mMotorParts[i].Deactivate(); continue; }
			Vec3 axis = mWorldToConstraint * (i == 0 ? Vec3::sAxisX() : (i == 1 ? Vec3::sAxisY() : Vec3::sAxisZ()));
			if (ms.mState == EMotorState::Position)
				mMotorParts[i].CalculateConstraintProperties(mBody1, mBody2, axis, soft, mMotorError[i]);
			else
				mMotorParts[i].CalculateConstraintProperties(mBody1, mBody2, axis);
		}
		mMotorLambdaMin = Min(mTwistMotorSettings.mMinTorqueLimit, mSwingMotorSettings.mMinTorqueLimit) * inDeltaTime;
		mMotorLambdaMax = Max(mTwistMotorSettings.mMaxTorqueLimit, mSwingMotorSettings.mMaxTorqueLimit) * inDeltaTime;
	}
	else for (uint i = 0; i < 3; ++i) mMotorParts[i].Deactivate();

	if (mMaxFrictionTorque > 0.0f)
	{
		for (uint i = 0; i < 3; ++i)
		{
			Vec3 axis = mWorldToConstraint * (i == 0 ? Vec3::sAxisX() : (i == 1 ? Vec3::sAxisY() : Vec3::sAxisZ()));
			mFrictionParts[i].CalculateConstraintProperties(mBody1, mBody2, axis);
		}
		mFrictionLimit = mMaxFrictionTorque * inDeltaTime;
	}
	else for (uint i = 0; i < 3; ++i) mFrictionParts[i].Deactivate();
}

void SwingTwistConstraint::WarmStartVelocityConstraint(float r)
{
	mPointPart.WarmStart(mBody1, mBody2, r);
	mSwingTwistPart.WarmStart(mBody1, mBody2, r);
	for (uint i = 0; i < 3; ++i) { mMotorParts[i].WarmStart(mBody1, mBody2, r); mFrictionParts[i].WarmStart(mBody1, mBody2, r); }
}

bool SwingTwistConstraint::SolveVelocityConstraint(float dt, bool inUseBias)
{
	bool res = false;
	for (uint i = 0; i < 3; ++i)
	{
		if (!mMotorParts[i].IsActive()) continue;
		const MotorSettings &ms = (i == 0) ? mTwistMotorSettings : mSwingMotorSettings;
		float lo = ms.mMinTorqueLimit * dt, hi = ms.mMaxTorqueLimit * dt;
		if (ms.mState == EMotorState::Velocity)
			res |= mMotorParts[i].SolveVelocityConstraintWithTargetVelocity(mBody1, mBody2, mTargetAngularVelocity[i], lo, hi);
		else res |= mMotorParts[i].SolveVelocityConstraint(mBody1, mBody2, lo, hi, inUseBias);
	}
	for (uint i = 0; i < 3; ++i)
		if (mFrictionParts[i].IsActive())
			res |= mFrictionParts[i].SolveVelocityConstraint(mBody1, mBody2, -mFrictionLimit, mFrictionLimit, false);

	res |= mSwingTwistPart.SolveVelocityConstraint(mBody1, mBody2, inUseBias);

	Vec3 r1 = mBody1->GetRotation() * mLocalAnchor1;
	Vec3 r2 = mBody2->GetRotation() * mLocalAnchor2;
	mPointPart.UpdateAnchors(mBody1, r1, mBody2, r2, mRecalcEffectiveMass);
	SoftParams soft = SoftParams::sCreate(mSolverHertz, mSolverZeta, dt);
	Vec3 c = (ToVec3(mBody2->GetPosition()) + r2) - (ToVec3(mBody1->GetPosition()) + r1);
	res |= mPointPart.SolveVelocityConstraint(mBody1, mBody2, c, soft, inUseBias);
	CheckBreak(mPointPart.GetTotalLambda().Length(), dt);
	return res;
}

bool SwingTwistConstraint::SolvePositionConstraint(float dt, float inBaumgarte)
{
	Quat q1c = mBody1->GetRotation() * mConstraintToBody1;
	Quat q2c = mBody2->GetRotation() * mConstraintToBody2;
	mSwingTwistPart.CalculateConstraintProperties(mBody1, mBody2, q1c.Conjugated() * q2c, q1c);
	bool a = mSwingTwistPart.SolvePositionConstraint(mBody1, mBody2, inBaumgarte);

	Vec3 r1 = mBody1->GetRotation() * mLocalAnchor1;
	Vec3 r2 = mBody2->GetRotation() * mLocalAnchor2;
	Vec3 c = (ToVec3(mBody2->GetPosition()) + r2) - (ToVec3(mBody1->GetPosition()) + r1);
	mPointPart.CalculateConstraintProperties(mBody1, r1, mBody2, r2);
	bool b = mPointPart.SolvePositionConstraint(mBody1, mBody2, c, inBaumgarte);
	return a || b;
}
void SwingTwistConstraint::DrawConstraint(DebugRenderer *r) const
{
	if (r == nullptr) return;
	RVec3 p1 = mBody1->GetPosition() + RVec3(mBody1->GetRotation() * mLocalAnchor1);
	RVec3 p2 = mBody2->GetPosition() + RVec3(mBody2->GetRotation() * mLocalAnchor2);
	r->DrawMarker(p1, Color::sRed(), 0.1f);
	r->DrawMarker(p2, Color::sGreen(), 0.1f);
	r->DrawCoordinateSystem(RMat44::sRotationTranslation(mBody1->GetRotation() * mConstraintToBody1, p1), 0.25f);
	r->DrawCoordinateSystem(RMat44::sRotationTranslation(mBody2->GetRotation() * mConstraintToBody2, p2), 0.25f);
}
void SwingTwistConstraint::DrawConstraintLimits(DebugRenderer *r) const
{
	if (r == nullptr) return;
	RVec3 p1 = mBody1->GetPosition() + RVec3(mBody1->GetRotation() * mLocalAnchor1);
	r->DrawSwingConeLimits(RMat44::sRotationTranslation(mBody1->GetRotation() * mConstraintToBody1, p1),
	                       Abs(mSwingTwistPart.GetSwingYAngle()), Abs(mSwingTwistPart.GetSwingZAngle()), 0.4f, Color::sYellow());
}
void SwingTwistConstraint::SaveState(StreamOut &s) const
{
	Constraint::SaveState(s); mPointPart.SaveState(s); mSwingTwistPart.SaveState(s);
	for (uint i = 0; i < 3; ++i) { mMotorParts[i].SaveState(s); mFrictionParts[i].SaveState(s); }
}
void SwingTwistConstraint::RestoreState(StreamIn &s)
{
	Constraint::RestoreState(s); mPointPart.RestoreState(s); mSwingTwistPart.RestoreState(s);
	for (uint i = 0; i < 3; ++i) { mMotorParts[i].RestoreState(s); mFrictionParts[i].RestoreState(s); }
}

// ================================================================ SixDOFConstraint
SixDOFConstraint::SixDOFConstraint(Body &b1, Body &b2, const SixDOFConstraintSettings &s)
	: TwoBodyConstraint(EConstraintSubType::SixDOF, b1, b2)
{
	ApplyCommonA(*this, s);
	mLocalAnchor1 = PointToLocalA(b1, s.mSpace, s.mPosition1);
	mLocalAnchor2 = PointToLocalA(b2, s.mSpace, s.mPosition2);
	mConstraintToBody1 = BasisToQuat(AxisToLocalA(b1, s.mSpace, s.mAxisX1), AxisToLocalA(b1, s.mSpace, s.mAxisY1));
	mConstraintToBody2 = BasisToQuat(AxisToLocalA(b2, s.mSpace, s.mAxisX2), AxisToLocalA(b2, s.mSpace, s.mAxisY2));
	for (uint i = 0; i < cNumAxes; ++i)
	{
		mMode[i] = s.mMode[i]; mLimitMin[i] = s.mLimitMin[i]; mLimitMax[i] = s.mLimitMax[i];
		mLimitsSpring[i] = s.mLimitsSpring[i]; mMotorSettings[i] = s.mMotorSettings[i]; mMaxFriction[i] = s.mMaxFriction[i];
	}
	mR1 = mR2 = Vec3::sZero();
	for (uint i = 0; i < 3; ++i) mWorldAxis[i] = Vec3::sZero();
}
void SixDOFConstraint::ResetWarmStart()
{
	for (uint i = 0; i < 3; ++i)
	{
		mTranslationParts[i] = AxisConstraintPart(); mRotationParts[i] = AngleConstraintPart();
		mTransMotorParts[i] = AxisConstraintPart();  mRotMotorParts[i] = AngleConstraintPart();
	}
}

void SixDOFConstraint::SetupVelocityConstraint(float inDeltaTime)
{
	mR1 = mBody1->GetRotation() * mLocalAnchor1;
	mR2 = mBody2->GetRotation() * mLocalAnchor2;
	Quat q1c = mBody1->GetRotation() * mConstraintToBody1;
	Quat q2c = mBody2->GetRotation() * mConstraintToBody2;
	mWorldAxis[0] = q1c * Vec3::sAxisX(); mWorldAxis[1] = q1c * Vec3::sAxisY(); mWorldAxis[2] = q1c * Vec3::sAxisZ();

	Vec3 u = (ToVec3(mBody2->GetPosition()) + mR2) - (ToVec3(mBody1->GetPosition()) + mR1);
	Quat rel = q1c.Conjugated() * q2c;
	if (rel.w < 0.0f) rel = rel * -1.0f;
	Vec3 euler = Vec3(rel.x, rel.y, rel.z) * 2.0f;      // Klein-Winkel-Naeherung

	Vec3 r1u = mR1 + u;
	for (uint i = 0; i < 3; ++i)
	{
		// --- Translation
		mCurrent[i] = u.Dot(mWorldAxis[i]);
		float err = 0.0f; bool active = false;
		if (mMode[i] == ESixDOFMode::Fixed) { err = mCurrent[i]; active = true; }
		else if (mMode[i] == ESixDOFMode::Limited)
		{
			if (mCurrent[i] < mLimitMin[i]) { err = mCurrent[i] - mLimitMin[i]; active = true; }
			else if (mCurrent[i] > mLimitMax[i]) { err = mCurrent[i] - mLimitMax[i]; active = true; }
		}
		mError[i] = err; mConstrained[i] = active;
		if (active)
		{
			SoftParams soft = mLimitsSpring[i].IsActive()
				? SoftParams::sFromSettings(mLimitsSpring[i], mTranslationParts[i].GetEffectiveMass(), inDeltaTime)
				: SoftParams::sCreate(mSolverHertz, mSolverZeta, inDeltaTime);
			mTranslationParts[i].CalculateConstraintProperties(mBody1, r1u, mBody2, mR2, mWorldAxis[i], soft, err);
		}
		else mTranslationParts[i].Deactivate();

		// --- Rotation
		uint ri = 3 + i;
		mCurrent[ri] = euler[i];
		err = 0.0f; active = false;
		if (mMode[ri] == ESixDOFMode::Fixed) { err = mCurrent[ri]; active = true; }
		else if (mMode[ri] == ESixDOFMode::Limited)
		{
			if (mCurrent[ri] < mLimitMin[ri]) { err = mCurrent[ri] - mLimitMin[ri]; active = true; }
			else if (mCurrent[ri] > mLimitMax[ri]) { err = mCurrent[ri] - mLimitMax[ri]; active = true; }
		}
		mError[ri] = err; mConstrained[ri] = active;
		if (active)
		{
			SoftParams soft = mLimitsSpring[ri].IsActive()
				? SoftParams::sFromSettings(mLimitsSpring[ri], mRotationParts[i].GetEffectiveMass(), inDeltaTime)
				: SoftParams::sCreate(mSolverHertz, mSolverZeta, inDeltaTime);
			mRotationParts[i].CalculateConstraintProperties(mBody1, mBody2, mWorldAxis[i], soft, err);
		}
		else mRotationParts[i].Deactivate();

		// --- Motoren
		const MotorSettings &tm = mMotorSettings[i];
		if (tm.mState != EMotorState::Off)
		{
			mMotorIsPosition[i] = tm.mState == EMotorState::Position;
			SoftParams soft = tm.mSpring.IsActive()
				? SoftParams::sFromSettings(tm.mSpring, mTransMotorParts[i].GetEffectiveMass(), inDeltaTime)
				: SoftParams::sCreate(20.0f, 1.0f, inDeltaTime);
			mTransMotorParts[i].CalculateConstraintProperties(mBody1, r1u, mBody2, mR2, mWorldAxis[i], soft,
				mMotorIsPosition[i] ? mCurrent[i] - tm.mTargetPosition : 0.0f);
			mMotorMin[i] = tm.mMinForceLimit * inDeltaTime; mMotorMax[i] = tm.mMaxForceLimit * inDeltaTime;
		}
		else mTransMotorParts[i].Deactivate();

		const MotorSettings &rm = mMotorSettings[ri];
		if (rm.mState != EMotorState::Off)
		{
			mMotorIsPosition[ri] = rm.mState == EMotorState::Position;
			SoftParams soft = rm.mSpring.IsActive()
				? SoftParams::sFromSettings(rm.mSpring, mRotMotorParts[i].GetEffectiveMass(), inDeltaTime)
				: SoftParams::sCreate(20.0f, 1.0f, inDeltaTime);
			mRotMotorParts[i].CalculateConstraintProperties(mBody1, mBody2, mWorldAxis[i], soft,
				mMotorIsPosition[ri] ? mCurrent[ri] - rm.mTargetPosition : 0.0f);
			mMotorMin[ri] = rm.mMinTorqueLimit * inDeltaTime; mMotorMax[ri] = rm.mMaxTorqueLimit * inDeltaTime;
		}
		else mRotMotorParts[i].Deactivate();
	}
}

void SixDOFConstraint::WarmStartVelocityConstraint(float r)
{
	for (uint i = 0; i < 3; ++i)
	{
		mTranslationParts[i].WarmStart(mBody1, mBody2, r);
		mRotationParts[i].WarmStart(mBody1, mBody2, r);
		mTransMotorParts[i].WarmStart(mBody1, mBody2, r);
		mRotMotorParts[i].WarmStart(mBody1, mBody2, r);
	}
}

bool SixDOFConstraint::SolveVelocityConstraint(float dt, bool inUseBias)
{
	bool res = false;
	for (uint i = 0; i < 3; ++i)
	{
		uint ri = 3 + i;
		if (mTransMotorParts[i].IsActive())
		{
			if (mMotorIsPosition[i]) res |= mTransMotorParts[i].SolveVelocityConstraint(mBody1, mBody2, mMotorMin[i], mMotorMax[i], inUseBias);
			else res |= mTransMotorParts[i].SolveVelocityConstraintWithTargetVelocity(mBody1, mBody2, mMotorSettings[i].mTargetVelocity, mMotorMin[i], mMotorMax[i]);
		}
		if (mRotMotorParts[i].IsActive())
		{
			if (mMotorIsPosition[ri]) res |= mRotMotorParts[i].SolveVelocityConstraint(mBody1, mBody2, mMotorMin[ri], mMotorMax[ri], inUseBias);
			else res |= mRotMotorParts[i].SolveVelocityConstraintWithTargetVelocity(mBody1, mBody2, mMotorSettings[ri].mTargetVelocity, mMotorMin[ri], mMotorMax[ri]);
		}
	}
	for (uint i = 0; i < 3; ++i)
	{
		uint ri = 3 + i;
		if (mConstrained[ri])
		{
			float lo = -cFloatMax, hi = cFloatMax;
			if (mMode[ri] == ESixDOFMode::Limited) { if (mError[ri] < 0.0f) lo = 0.0f; else hi = 0.0f; }
			res |= mRotationParts[i].SolveVelocityConstraint(mBody1, mBody2, lo, hi, inUseBias);
		}
		if (mConstrained[i])
		{
			float lo = -cFloatMax, hi = cFloatMax;
			if (mMode[i] == ESixDOFMode::Limited) { if (mError[i] < 0.0f) lo = 0.0f; else hi = 0.0f; }
			res |= mTranslationParts[i].SolveVelocityConstraint(mBody1, mBody2, lo, hi, inUseBias);
		}
	}
	return res;
}

bool SixDOFConstraint::SolvePositionConstraint(float dt, float inBaumgarte)
{
	bool res = false;
	Quat q1c = mBody1->GetRotation() * mConstraintToBody1;
	Quat q2c = mBody2->GetRotation() * mConstraintToBody2;
	Vec3 r1 = mBody1->GetRotation() * mLocalAnchor1;
	Vec3 r2 = mBody2->GetRotation() * mLocalAnchor2;
	Vec3 u = (ToVec3(mBody2->GetPosition()) + r2) - (ToVec3(mBody1->GetPosition()) + r1);
	Quat rel = q1c.Conjugated() * q2c;
	if (rel.w < 0.0f) rel = rel * -1.0f;
	Vec3 euler = Vec3(rel.x, rel.y, rel.z) * 2.0f;
	for (uint i = 0; i < 3; ++i)
	{
		Vec3 axis = q1c * (i == 0 ? Vec3::sAxisX() : (i == 1 ? Vec3::sAxisY() : Vec3::sAxisZ()));
		uint ri = 3 + i;
		if (mConstrained[ri] && !mLimitsSpring[ri].IsActive())
		{
			float v = euler[i];
			float err = mMode[ri] == ESixDOFMode::Fixed ? v
			          : (v < mLimitMin[ri] ? v - mLimitMin[ri] : (v > mLimitMax[ri] ? v - mLimitMax[ri] : 0.0f));
			if (err != 0.0f)
			{
				AngleConstraintPart p; p.CalculateConstraintProperties(mBody1, mBody2, axis);
				res |= p.SolvePositionConstraint(mBody1, mBody2, err, inBaumgarte);
			}
		}
		if (mConstrained[i] && !mLimitsSpring[i].IsActive())
		{
			float v = u.Dot(axis);
			float err = mMode[i] == ESixDOFMode::Fixed ? v
			          : (v < mLimitMin[i] ? v - mLimitMin[i] : (v > mLimitMax[i] ? v - mLimitMax[i] : 0.0f));
			if (err != 0.0f)
			{
				AxisConstraintPart p; p.CalculateConstraintProperties(mBody1, r1 + u, mBody2, r2, axis);
				res |= p.SolvePositionConstraint(mBody1, mBody2, err, inBaumgarte);
			}
		}
	}
	return res;
}
void SixDOFConstraint::DrawConstraint(DebugRenderer *r) const
{
	if (r == nullptr) return;
	RVec3 p1 = mBody1->GetPosition() + RVec3(mBody1->GetRotation() * mLocalAnchor1);
	RVec3 p2 = mBody2->GetPosition() + RVec3(mBody2->GetRotation() * mLocalAnchor2);
	r->DrawCoordinateSystem(RMat44::sRotationTranslation(mBody1->GetRotation() * mConstraintToBody1, p1), 0.25f);
	r->DrawCoordinateSystem(RMat44::sRotationTranslation(mBody2->GetRotation() * mConstraintToBody2, p2), 0.25f);
	r->DrawLine(p1, p2, Color::sWhite());
}
void SixDOFConstraint::SaveState(StreamOut &s) const
{
	Constraint::SaveState(s);
	for (uint i = 0; i < 3; ++i)
	{
		mTranslationParts[i].SaveState(s); mRotationParts[i].SaveState(s);
		mTransMotorParts[i].SaveState(s);  mRotMotorParts[i].SaveState(s);
	}
}
void SixDOFConstraint::RestoreState(StreamIn &s)
{
	Constraint::RestoreState(s);
	for (uint i = 0; i < 3; ++i)
	{
		mTranslationParts[i].RestoreState(s); mRotationParts[i].RestoreState(s);
		mTransMotorParts[i].RestoreState(s);  mRotMotorParts[i].RestoreState(s);
	}
}

// ================================================================ PathSpline
void PathSpline::GetPointOnPath(float inT, Vec3 &outPos, Vec3 &outTangent, Vec3 &outNormal, Vec3 &outBinormal) const
{
	uint n = (uint)mPoints.size();
	if (n == 0) { outPos = Vec3::sZero(); outTangent = Vec3::sAxisX(); outNormal = Vec3::sAxisY(); outBinormal = Vec3::sAxisZ(); return; }
	if (n == 1) { outPos = mPoints[0].mPosition; outTangent = mPoints[0].mTangent.NormalizedOr(Vec3::sAxisX());
	              outNormal = mPoints[0].mNormal; outBinormal = outTangent.Cross(outNormal); return; }

	float max_t = GetPathMaxFraction();
	float t = mClosed ? inT - Floor(inT / max_t) * max_t : Clamp(inT, 0.0f, max_t);
	uint i0 = (uint)Floor(t);
	if (i0 >= (mClosed ? n : n - 1)) i0 = (mClosed ? n : n - 1) - 1;
	float f = t - (float)i0;
	uint i1 = (i0 + 1) % n;

	const Point &p0 = mPoints[i0], &p1 = mPoints[i1];
	// Kubischer Hermite
	float f2 = f * f, f3 = f2 * f;
	float h00 = 2 * f3 - 3 * f2 + 1, h10 = f3 - 2 * f2 + f, h01 = -2 * f3 + 3 * f2, h11 = f3 - f2;
	outPos = p0.mPosition * h00 + p0.mTangent * h10 + p1.mPosition * h01 + p1.mTangent * h11;
	float d00 = 6 * f2 - 6 * f, d10 = 3 * f2 - 4 * f + 1, d01 = -6 * f2 + 6 * f, d11 = 3 * f2 - 2 * f;
	Vec3 tangent = p0.mPosition * d00 + p0.mTangent * d10 + p1.mPosition * d01 + p1.mTangent * d11;
	outTangent = tangent.NormalizedOr(Vec3::sAxisX());
	Vec3 nrm = (p0.mNormal * (1.0f - f) + p1.mNormal * f).NormalizedOr(Vec3::sAxisY());
	outBinormal = outTangent.Cross(nrm).NormalizedOr(outTangent.GetNormalizedPerpendicular());
	outNormal = outBinormal.Cross(outTangent);
}

float PathSpline::GetClosestPoint(const Vec3 &inPoint, uint inSamples) const
{
	float max_t = GetPathMaxFraction();
	if (max_t <= 0.0f) return 0.0f;
	float best_t = 0.0f, best_d = cFloatMax;
	Vec3 p, tg, nr, bn;
	for (uint i = 0; i <= inSamples; ++i)
	{
		float t = max_t * (float)i / (float)inSamples;
		GetPointOnPath(t, p, tg, nr, bn);
		float d = (p - inPoint).LengthSq();
		if (d < best_d) { best_d = d; best_t = t; }
	}
	// lokale Verfeinerung
	float step = max_t / (float)inSamples;
	for (uint it = 0; it < 12; ++it)
	{
		step *= 0.5f;
		for (int s = -1; s <= 1; s += 2)
		{
			float t = best_t + step * (float)s;
			if (!mClosed) t = Clamp(t, 0.0f, max_t);
			GetPointOnPath(t, p, tg, nr, bn);
			float d = (p - inPoint).LengthSq();
			if (d < best_d) { best_d = d; best_t = t; }
		}
	}
	return best_t;
}

// ================================================================ PathConstraint
PathConstraint::PathConstraint(Body &b1, Body &b2, const PathConstraintSettings &s)
	: TwoBodyConstraint(EConstraintSubType::Path, b1, b2), mPath(s.mPath),
	  mPathPosition(s.mPathPosition), mPathRotation(s.mPathRotation),
	  mPathFraction(s.mPathFraction), mMaxFrictionForce(s.mMaxFrictionForce),
	  mRotationType(s.mRotationConstraintType), mPositionMotorSettings(s.mPositionMotorSettings)
{
	ApplyCommonA(*this, s);
	mLocalAnchor2 = Vec3::sZero();
	mInvInitialOrientation = b1.GetRotation().Conjugated() * b2.GetRotation();
	mR1 = mR2 = Vec3::sZero();
	mWorldTangent = Vec3::sAxisX(); mWorldNormal = Vec3::sAxisY(); mWorldBinormal = Vec3::sAxisZ();
	mPathPointWorld = Vec3::sZero();
}
void PathConstraint::ResetWarmStart()
{
	mPositionPart = DualAxisConstraintPart(); mMotorPart = AxisConstraintPart();
	mFrictionPart = AxisConstraintPart(); mRotationPart = RotationEulerConstraintPart();
	mEndStopPart = AxisConstraintPart();
}
void PathConstraint::SetupVelocityConstraint(float inDeltaTime)
{
	if (mPath.GetPtr() == nullptr) return;
	// Pfad im Raum von Koerper 1
	Quat q1 = mBody1->GetRotation();
	Vec3 com1 = ToVec3(mBody1->GetPosition());
	Vec3 body2_point = ToVec3(mBody2->GetPosition()) + mBody2->GetRotation() * mLocalAnchor2;
	// in den Pfadraum transformieren
	Quat path_to_world = q1 * mPathRotation;
	Vec3 path_origin = com1 + q1 * mPathPosition;
	Vec3 local_pt = path_to_world.InverseRotate(body2_point - path_origin);

	mPathFraction = mPath->GetClosestPoint(local_pt);
	Vec3 p, tg, nr, bn;
	mPath->GetPointOnPath(mPathFraction, p, tg, nr, bn);
	mPathPointWorld = path_origin + path_to_world * p;
	mWorldTangent = path_to_world * tg;
	mWorldNormal = path_to_world * nr;
	mWorldBinormal = path_to_world * bn;

	mR1 = mPathPointWorld - com1;
	mR2 = body2_point - ToVec3(mBody2->GetPosition());

	Vec3 u = body2_point - mPathPointWorld;
	SoftParams soft = SoftParams::sCreate(mSolverHertz, mSolverZeta, inDeltaTime);
	mPositionPart.CalculateConstraintProperties(mBody1, mR1, mBody2, mR2, mWorldNormal, mWorldBinormal,
	                                            soft, u.Dot(mWorldNormal), u.Dot(mWorldBinormal));
	if (mRotationType == EPathRotationConstraintType::FullyConstrained)
		mRotationPart.CalculateConstraintProperties(mBody1, mBody2);
	else mRotationPart.Deactivate();

	if (mPositionMotorSettings.mState != EMotorState::Off)
	{
		mMotorIsPosition = mPositionMotorSettings.mState == EMotorState::Position;
		SoftParams msoft = SoftParams::sCreate(20.0f, 1.0f, inDeltaTime);
		float err = mMotorIsPosition ? (mPathFraction - mPositionMotorSettings.mTargetPosition) : 0.0f;
		mMotorPart.CalculateConstraintProperties(mBody1, mR1, mBody2, mR2, mWorldTangent,
		                                         mMotorIsPosition ? msoft : SoftParams::sHard(), err);
		mMotorLambdaMin = mPositionMotorSettings.mMinForceLimit * inDeltaTime;
		mMotorLambdaMax = mPositionMotorSettings.mMaxForceLimit * inDeltaTime;
	}
	else mMotorPart.Deactivate();

	if (mMaxFrictionForce > 0.0f)
	{
		mFrictionPart.CalculateConstraintProperties(mBody1, mR1, mBody2, mR2, mWorldTangent);
		mFrictionLimit = mMaxFrictionForce * inDeltaTime;
	}
	else mFrictionPart.Deactivate();

	// Ein OFFENER Pfad braucht Endanschlaege, sonst rutscht der Koerper am Ende
	// einfach tangential weiter und faellt vom Pfad (gemessen: 116 m daneben).
	mEndStop = 0;
	if (!mPath->IsClosed())
	{
		float max_t = mPath->GetPathMaxFraction();
		const float eps = 1.0e-4f;
		if (mPathFraction <= eps) mEndStop = -1;
		else if (mPathFraction >= max_t - eps) mEndStop = +1;
	}
	if (mEndStop != 0)
	{
		// Der Abstand entlang der Tangente ist der Fehler; positiv = ueber das Ende hinaus.
		float along = u.Dot(mWorldTangent);
		mEndStopPart.CalculateConstraintProperties(mBody1, mR1, mBody2, mR2, mWorldTangent, soft, along);
	}
	else mEndStopPart.Deactivate();
}
void PathConstraint::WarmStartVelocityConstraint(float r)
{
	mPositionPart.WarmStart(mBody1, mBody2, r);
	mRotationPart.WarmStart(mBody1, mBody2, r);
	mMotorPart.WarmStart(mBody1, mBody2, r);
	mFrictionPart.WarmStart(mBody1, mBody2, r);
	mEndStopPart.WarmStart(mBody1, mBody2, r);
}
bool PathConstraint::SolveVelocityConstraint(float dt, bool inUseBias)
{
	if (mPath.GetPtr() == nullptr) return false;
	bool res = false;
	if (mMotorPart.IsActive())
	{
		if (mMotorIsPosition) res |= mMotorPart.SolveVelocityConstraint(mBody1, mBody2, mMotorLambdaMin, mMotorLambdaMax, inUseBias);
		else res |= mMotorPart.SolveVelocityConstraintWithTargetVelocity(mBody1, mBody2, mPositionMotorSettings.mTargetVelocity, mMotorLambdaMin, mMotorLambdaMax);
	}
	if (mFrictionPart.IsActive()) res |= mFrictionPart.SolveVelocityConstraint(mBody1, mBody2, -mFrictionLimit, mFrictionLimit, false);
	if (mRotationPart.IsActive())
	{
		Vec3 c_rot = OrientationErrorA(mBody1->GetRotation(), mBody2->GetRotation(), mInvInitialOrientation);
		res |= mRotationPart.SolveVelocityConstraint(mBody1, mBody2, c_rot, SoftParams::sCreate(mSolverHertz, mSolverZeta, dt), inUseBias);
	}
	res |= mPositionPart.SolveVelocityConstraint(mBody1, mBody2, inUseBias);
	if (mEndStop != 0)
	{
		// einseitig: am Anfang darf nur nach vorne, am Ende nur nach hinten geschoben werden
		if (mEndStop < 0) res |= mEndStopPart.SolveVelocityConstraint(mBody1, mBody2, 0.0f, cFloatMax, inUseBias);
		else res |= mEndStopPart.SolveVelocityConstraint(mBody1, mBody2, -cFloatMax, 0.0f, inUseBias);
	}
	return res;
}
bool PathConstraint::SolvePositionConstraint(float dt, float inBaumgarte) { TAL_UNUSED(dt); TAL_UNUSED(inBaumgarte); return false; }
void PathConstraint::DrawConstraint(DebugRenderer *r) const
{
	if (r == nullptr || mPath.GetPtr() == nullptr) return;
	Quat q1 = mBody1->GetRotation();
	Quat path_to_world = q1 * mPathRotation;
	Vec3 path_origin = ToVec3(mBody1->GetPosition()) + q1 * mPathPosition;
	float max_t = mPath->GetPathMaxFraction();
	Vec3 prev, tg, nr, bn;
	mPath->GetPointOnPath(0.0f, prev, tg, nr, bn);
	prev = path_origin + path_to_world * prev;
	for (uint i = 1; i <= 64; ++i)
	{
		Vec3 p;
		mPath->GetPointOnPath(max_t * (float)i / 64.0f, p, tg, nr, bn);
		p = path_origin + path_to_world * p;
		r->DrawLine(ToRVec3(prev), ToRVec3(p), Color::sCyan());
		prev = p;
	}
	r->DrawMarker(ToRVec3(mPathPointWorld), Color::sRed(), 0.1f);
}
void PathConstraint::SaveState(StreamOut &s) const
{
	Constraint::SaveState(s); s.Write(mPathFraction);
	mPositionPart.SaveState(s); mRotationPart.SaveState(s); mMotorPart.SaveState(s); mFrictionPart.SaveState(s); mEndStopPart.SaveState(s);
}
void PathConstraint::RestoreState(StreamIn &s)
{
	Constraint::RestoreState(s); s.Read(mPathFraction);
	mPositionPart.RestoreState(s); mRotationPart.RestoreState(s); mMotorPart.RestoreState(s); mFrictionPart.RestoreState(s); mEndStopPart.RestoreState(s);
}

// ================================================================ RackAndPinionConstraint
RackAndPinionConstraint::RackAndPinionConstraint(Body &b1, Body &b2, const RackAndPinionConstraintSettings &s)
	: TwoBodyConstraint(EConstraintSubType::RackAndPinion, b1, b2), mRatio(s.mRatio)
{
	ApplyCommonA(*this, s);
	mLocalHingeAxis = AxisToLocalA(b1, s.mSpace, s.mHingeAxis);
	mLocalSliderAxis = AxisToLocalA(b2, s.mSpace, s.mSliderAxis);
	mWorldHingeAxis = mLocalHingeAxis; mWorldSliderAxis = mLocalSliderAxis;
}
void RackAndPinionConstraint::SetupVelocityConstraint(float inDeltaTime)
{
	TAL_UNUSED(inDeltaTime);
	mWorldHingeAxis = mBody1->GetRotation() * mLocalHingeAxis;
	mWorldSliderAxis = mBody2->GetRotation() * mLocalSliderAxis;
	// Kopplung: w1 . hinge  -  ratio * (v2 . slider) = 0
	// Jacobi-Zeile: l1 = 0, a1 = hinge, l2 = -ratio * slider, a2 = 0
	mPart.CalculateConstraintProperties(mBody1, Vec3::sZero(), mWorldHingeAxis,
	                                    mBody2, mWorldSliderAxis * -mRatio, Vec3::sZero());
}
void RackAndPinionConstraint::WarmStartVelocityConstraint(float r) { mPart.WarmStart(mBody1, mBody2, r); }
bool RackAndPinionConstraint::SolveVelocityConstraint(float dt, bool inUseBias)
{
	TAL_UNUSED(inUseBias);
	bool r = mPart.SolveVelocityConstraint(mBody1, mBody2, -cFloatMax, cFloatMax);
	CheckBreak(Abs(mPart.GetTotalLambda()), dt);
	return r;
}
bool RackAndPinionConstraint::SolvePositionConstraint(float dt, float inBaumgarte) { TAL_UNUSED(dt); TAL_UNUSED(inBaumgarte); return false; }
void RackAndPinionConstraint::DrawConstraint(DebugRenderer *r) const
{
	if (r == nullptr) return;
	r->DrawArrow(mBody1->GetPosition(), mBody1->GetPosition() + RVec3(mWorldHingeAxis * 0.4f), Color::sBlue(), 0.05f);
	r->DrawArrow(mBody2->GetPosition(), mBody2->GetPosition() + RVec3(mWorldSliderAxis * 0.4f), Color::sCyan(), 0.05f);
}
void RackAndPinionConstraint::SaveState(StreamOut &s) const { Constraint::SaveState(s); mPart.SaveState(s); }
void RackAndPinionConstraint::RestoreState(StreamIn &s) { Constraint::RestoreState(s); mPart.RestoreState(s); }

// ================================================================ GearConstraint
GearConstraint::GearConstraint(Body &b1, Body &b2, const GearConstraintSettings &s)
	: TwoBodyConstraint(EConstraintSubType::Gear, b1, b2), mRatio(s.mRatio)
{
	ApplyCommonA(*this, s);
	mLocalHingeAxis1 = AxisToLocalA(b1, s.mSpace, s.mHingeAxis1);
	mLocalHingeAxis2 = AxisToLocalA(b2, s.mSpace, s.mHingeAxis2);
	mWorldHingeAxis1 = mLocalHingeAxis1; mWorldHingeAxis2 = mLocalHingeAxis2;
}
void GearConstraint::SetupVelocityConstraint(float inDeltaTime)
{
	TAL_UNUSED(inDeltaTime);
	mWorldHingeAxis1 = mBody1->GetRotation() * mLocalHingeAxis1;
	mWorldHingeAxis2 = mBody2->GetRotation() * mLocalHingeAxis2;
	mPart.CalculateConstraintProperties(mBody1, mWorldHingeAxis1, mBody2, mWorldHingeAxis2, mRatio);
}
void GearConstraint::WarmStartVelocityConstraint(float r) { mPart.WarmStart(mBody1, mBody2, r); }
bool GearConstraint::SolveVelocityConstraint(float dt, bool inUseBias)
{
	TAL_UNUSED(inUseBias);
	bool r = mPart.SolveVelocityConstraint(mBody1, mBody2);
	CheckBreak(Abs(mPart.GetTotalLambda()), dt);
	return r;
}
bool GearConstraint::SolvePositionConstraint(float dt, float inBaumgarte) { TAL_UNUSED(dt); TAL_UNUSED(inBaumgarte); return false; }
void GearConstraint::DrawConstraint(DebugRenderer *r) const
{
	if (r == nullptr) return;
	r->DrawArrow(mBody1->GetPosition(), mBody1->GetPosition() + RVec3(mWorldHingeAxis1 * 0.4f), Color::sBlue(), 0.05f);
	r->DrawArrow(mBody2->GetPosition(), mBody2->GetPosition() + RVec3(mWorldHingeAxis2 * 0.4f), Color::sGreen(), 0.05f);
}
void GearConstraint::SaveState(StreamOut &s) const { Constraint::SaveState(s); mPart.SaveState(s); }
void GearConstraint::RestoreState(StreamIn &s) { Constraint::RestoreState(s); mPart.RestoreState(s); }

// ================================================================ PulleyConstraint
PulleyConstraint::PulleyConstraint(Body &b1, Body &b2, const PulleyConstraintSettings &s)
	: TwoBodyConstraint(EConstraintSubType::Pulley, b1, b2), mRatio(s.mRatio),
	  mMinLength(s.mMinLength), mMaxLength(s.mMaxLength)
{
	ApplyCommonA(*this, s);
	mLocalAnchor1 = PointToLocalA(b1, s.mSpace, s.mBodyPoint1);
	mLocalAnchor2 = PointToLocalA(b2, s.mSpace, s.mBodyPoint2);
	mFixedPoint1 = ToVec3(s.mFixedPoint1);
	mFixedPoint2 = ToVec3(s.mFixedPoint2);
	Vec3 p1 = ToVec3(b1.GetPosition()) + b1.GetRotation() * mLocalAnchor1;
	Vec3 p2 = ToVec3(b2.GetPosition()) + b2.GetRotation() * mLocalAnchor2;
	mCurrentLength = (p1 - mFixedPoint1).Length() + mRatio * (p2 - mFixedPoint2).Length();
	if (mMaxLength < 0.0f) mMaxLength = mCurrentLength;
	mR1 = mR2 = Vec3::sZero(); mDir1 = mDir2 = Vec3::sAxisY();
}
void PulleyConstraint::SetupVelocityConstraint(float inDeltaTime)
{
	TAL_UNUSED(inDeltaTime);
	mR1 = mBody1->GetRotation() * mLocalAnchor1;
	mR2 = mBody2->GetRotation() * mLocalAnchor2;
	Vec3 p1 = ToVec3(mBody1->GetPosition()) + mR1;
	Vec3 p2 = ToVec3(mBody2->GetPosition()) + mR2;
	Vec3 d1 = p1 - mFixedPoint1, d2 = p2 - mFixedPoint2;
	float l1 = d1.Length(), l2 = d2.Length();
	mDir1 = l1 > 1.0e-6f ? d1 / l1 : Vec3::sAxisY();
	mDir2 = l2 > 1.0e-6f ? d2 / l2 : Vec3::sAxisY();
	mCurrentLength = l1 + mRatio * l2;

	if (mCurrentLength < mMinLength)      { mError = mCurrentLength - mMinLength; mLambdaMin = 0.0f; mLambdaMax = cFloatMax; }
	else if (mCurrentLength > mMaxLength) { mError = mCurrentLength - mMaxLength; mLambdaMin = -cFloatMax; mLambdaMax = 0.0f; }
	else { mError = 0.0f; mPart.Deactivate(); return; }
	// Jv = d/dt (l1 + ratio*l2) = dir1 . v1 + ratio * dir2 . v2
	mPart.CalculateConstraintProperties(mBody1, mR1, mDir1 * -1.0f, mBody2, mR2, mDir2, mRatio);
}
void PulleyConstraint::WarmStartVelocityConstraint(float r) { mPart.WarmStart(mBody1, mBody2, r); }
bool PulleyConstraint::SolveVelocityConstraint(float dt, bool inUseBias)
{
	TAL_UNUSED(inUseBias);
	if (!mPart.IsActive()) return false;
	bool r = mPart.SolveVelocityConstraint(mBody1, mBody2, mLambdaMin, mLambdaMax);
	CheckBreak(Abs(mPart.GetTotalLambda()), dt);
	return r;
}
bool PulleyConstraint::SolvePositionConstraint(float dt, float inBaumgarte)
{
	TAL_UNUSED(dt);
	if (!mPart.IsActive() || mError == 0.0f) return false;
	return mPart.SolvePositionConstraint(mBody1, mBody2, mError, inBaumgarte);
}
void PulleyConstraint::DrawConstraint(DebugRenderer *r) const
{
	if (r == nullptr) return;
	RVec3 p1 = mBody1->GetPosition() + RVec3(mBody1->GetRotation() * mLocalAnchor1);
	RVec3 p2 = mBody2->GetPosition() + RVec3(mBody2->GetRotation() * mLocalAnchor2);
	r->DrawLine(p1, ToRVec3(mFixedPoint1), Color::sYellow());
	r->DrawLine(ToRVec3(mFixedPoint1), ToRVec3(mFixedPoint2), Color::sGrey());
	r->DrawLine(ToRVec3(mFixedPoint2), p2, Color::sYellow());
}
void PulleyConstraint::SaveState(StreamOut &s) const { Constraint::SaveState(s); mPart.SaveState(s); }
void PulleyConstraint::RestoreState(StreamIn &s) { Constraint::RestoreState(s); mPart.RestoreState(s); }

} // namespace Talos
