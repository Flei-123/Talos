// Tal/Physics/Vehicle/VehicleTyres.cpp - brake, wheel spin and chassis as one contact.
#include "VehicleConstraint.h"
#include "../Constraints/ConstraintParts.h"

namespace Talos {

// Of its grip, what an assisted wheel gives to a curve before it brakes or pulls less.
static constexpr float cAssistedSideShare = 0.85f;

void VehicleConstraint::BeginSubstep()
{
	if (mBody == nullptr || mBody->GetMotionProperties() == nullptr) return;
	for (Wheel &w : mWheels)
	{
		w.mLongitudinalImpulse = w.mLateralImpulse = w.mBrakeImpulse = 0.0f;
		w.mSliding = false;
		w.mAngularVelocity += w.mDriveTorque * mSubStepTime / Max(0.01f, w.mSettings.mInertia);
		if (w.mHasContact)
		{
			ApplySpring(w);
			continue;
		}
		// A wheel in the air only has its brake.
		float stop = w.mBrakeTorque * mSubStepTime / Max(0.01f, w.mSettings.mInertia);
		w.mAngularVelocity -= Clamp(w.mAngularVelocity, -stop, stop);
	}
}

// The handbrake is there to lock its wheels, no assist works against it.
bool VehicleConstraint::IsAssisted(const Wheel &inWheel) const
{
	if (mInput.mHandBrake > 0.0f && inWheel.mSettings.mMaxHandBrakeTorque > 0.0f) return false;
	return inWheel.mBrakeTorque > 0.0f ? mAssists.mAntiLock : mAssists.mTraction && inWheel.mDriveTorque != 0.0f;
}

bool VehicleConstraint::SolveTyre(Wheel &ioWheel)
{
	MotionProperties *mp = mBody->GetMotionProperties();
	const WheelSettings &s = ioWheel.mSettings;
	Vec3 r = ioWheel.mContactPosition - ToVec3(mBody->GetPosition());
	Vec3 forward = ioWheel.mContactLongitudinal, side = ioWheel.mContactLateral;
	Vec3 r_forward = r.Cross(forward), r_side = r.Cross(side);
	float inv_mass_forward = mp->mInvMass + r_forward.Dot(mp->MultiplyWorldSpaceInverseInertiaByVector(mBody->GetRotation(), r_forward));
	float inv_mass_side = mp->mInvMass + r_side.Dot(mp->MultiplyWorldSpaceInverseInertiaByVector(mBody->GetRotation(), r_side));
	if (inv_mass_forward <= 0.0f || inv_mass_side <= 0.0f) return false;

	Vec3 point_velocity = mp->mLinearVelocity + mp->mAngularVelocity.Cross(r);
	float v_forward = point_velocity.Dot(forward);
	float inertia = Max(0.01f, s.mInertia);
	float spin = ioWheel.mAngularVelocity;

	// What the brake and the rolling resistance can take from the wheel in one substep.
	float resistance = (s.mRollingResistance + ioWheel.mSurfaceRolling) * ioWheel.mSuspensionForce * s.mRadius;
	float brake_limit = (ioWheel.mBrakeTorque + resistance) * mSubStepTime;

	// First try to stop wheel and contact point; if the brake is too weak for
	// that, solve "the wheel rolls" with the brake at its limit.
	float forward_delta = -v_forward / inv_mass_forward;
	float brake = ioWheel.mBrakeImpulse + forward_delta * s.mRadius - spin * inertia;
	if (Abs(brake) > brake_limit)
	{
		brake = Clamp(brake, -brake_limit, brake_limit);
		float brake_delta = brake - ioWheel.mBrakeImpulse;
		forward_delta = (spin * s.mRadius + s.mRadius * brake_delta / inertia - v_forward)
		              / (inv_mass_forward + s.mRadius * s.mRadius / inertia);
	}

	// One friction circle for both directions.
	float forward_total = ioWheel.mLongitudinalImpulse + forward_delta;
	float side_total = ioWheel.mLateralImpulse - point_velocity.Dot(side) / inv_mass_side;
	float length = Sqrt(forward_total * forward_total + side_total * side_total);
	float budget = ioWheel.mSurfaceGrip * ioWheel.mSuspensionForce * mSubStepTime;
	float hold = s.mPeakFriction * budget;
	bool past_grip = length > hold && length > 0.0f;
	bool kept_rolling = past_grip && IsAssisted(ioWheel);
	if (kept_rolling)
	{
		// The curve takes what it needs, up to its share; the rest goes along the wheel.
		if (Abs(side_total) > hold)
		{
			ioWheel.mSliding = true;
			hold = s.mSlideFriction * budget;
		}
		side_total = Clamp(side_total, -cAssistedSideShare * hold, cAssistedSideShare * hold);
		forward_total = std::copysign(Sqrt(hold * hold - side_total * side_total), forward_total);
	}
	else if (past_grip)
	{
		ioWheel.mSliding = true;
		// A sliding tyre pushes against its slip velocity. Merely shortening the
		// impulse would keep the effective masses in its direction, and a locked
		// wheel could still steer.
		float brake_alone = Clamp(ioWheel.mBrakeImpulse - spin * inertia, -brake_limit, brake_limit);
		float wheel_speed = spin + (brake_alone - ioWheel.mBrakeImpulse) / inertia;
		float slip_forward = v_forward - wheel_speed * s.mRadius, slip_side = point_velocity.Dot(side);
		float slip = Sqrt(slip_forward * slip_forward + slip_side * slip_side);
		float limit = s.mSlideFriction * budget;
		forward_total = slip > 0.0f ? -limit * slip_forward / slip : forward_total * (limit / length);
		side_total = slip > 0.0f ? -limit * slip_side / slip : side_total * (limit / length);
	}
	forward_delta = forward_total - ioWheel.mLongitudinalImpulse;
	float side_delta = side_total - ioWheel.mLateralImpulse;
	ioWheel.mLongitudinalImpulse = forward_total;
	ioWheel.mLateralImpulse = side_total;
	if (kept_rolling)
	{
		// The brake that lets the wheel roll on at the speed of the ground. Against
		// the engine that takes more than the pedal asks for.
		float rolling = (v_forward + inv_mass_forward * forward_delta) / s.mRadius;
		float most = Max(brake_limit, ioWheel.mBrakeTorque > 0.0f ? 0.0f : s.mMaxBrakeTorque * mSubStepTime);
		brake = Clamp(ioWheel.mBrakeImpulse + forward_delta * s.mRadius + (rolling - spin) * inertia, -most, most);
	}
	else if (ioWheel.mSliding)
		brake = Clamp(ioWheel.mBrakeImpulse + forward_delta * s.mRadius - spin * inertia, -brake_limit, brake_limit);

	ioWheel.mAngularVelocity += (brake - ioWheel.mBrakeImpulse - forward_delta * s.mRadius) / inertia;
	ioWheel.mBrakeImpulse = brake;

	Vec3 impulse = forward * forward_delta + side * side_delta;
	mp->mLinearVelocity += impulse * mp->mInvMass;
	mp->mAngularVelocity += mp->MultiplyWorldSpaceInverseInertiaByVector(mBody->GetRotation(), r.Cross(impulse));

	point_velocity = mp->mLinearVelocity + mp->mAngularVelocity.Cross(r);
	ioWheel.mLongitudinalSlip = ioWheel.mAngularVelocity * s.mRadius - point_velocity.Dot(forward);
	return impulse.LengthSq() > 0.0f;
}

bool VehicleConstraint::SolveVelocityConstraint(float, bool)
{
	if (mBody == nullptr || mBody->GetMotionProperties() == nullptr) return false;
	bool applied = false;
	for (Wheel &w : mWheels)
		if (w.mHasContact) applied |= SolveTyre(w);
	return applied;
}

} // namespace Talos
