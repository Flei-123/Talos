// Tal/Physics/Vehicle/VehicleDrivetrain.cpp - engine, gearbox, differential, pedals.
#include "VehicleConstraint.h"

namespace Talos {

namespace {
constexpr float cRadiansPerRevolution = 2.0f * cPi;
// Below this speed pressing "back" selects reverse instead of doing nothing.
constexpr float cReverseSelectKmh = 3.0f;
}

float EngineSettings::TorqueAt(float inRPM) const
{
	float rpm = Clamp(inRPM, 0.0f, mMaxRPM);
	if (rpm <= mPeakRPM)
	{
		float t = mPeakRPM > 1.0f ? rpm / mPeakRPM : 0.0f;
		return mMaxTorque * (0.45f + 0.55f * t);
	}
	float t = (rpm - mPeakRPM) / Max(1.0f, mMaxRPM - mPeakRPM);
	return mMaxTorque * Max(0.0f, 1.0f - 0.55f * t);
}

float VehicleConstraint::GearRatio() const
{
	const TransmissionSettings &t = mSettings.mTransmission;
	if (mCurrentGear < 0) return t.mReverseRatio * t.mDifferentialRatio;
	if (mCurrentGear == 0 || mCurrentGear > (int)t.mGearRatios.size()) return 0.0f;
	return t.mGearRatios[mCurrentGear - 1] * t.mDifferentialRatio;
}

void VehicleConstraint::UpdateGearbox(float inDeltaTime)
{
	const TransmissionSettings &t = mSettings.mTransmission;
	if (mShiftTimer > 0.0f) mShiftTimer = Max(0.0f, mShiftTimer - inDeltaTime);
	if (t.mAutoShift && mShiftTimer <= 0.0f && mCurrentGear > 0)
	{
		if (mEngineRPM > t.mShiftUpRPM && mCurrentGear < (int)t.mGearRatios.size())
		{
			++mCurrentGear;
			mShiftTimer = t.mShiftTime;
		}
		else if (mEngineRPM < t.mShiftDownRPM && mCurrentGear > 1)
		{
			--mCurrentGear;
			mShiftTimer = t.mShiftTime;
		}
	}
	if (mInput.mForward < -0.1f && Abs(GetSpeedKmh()) < cReverseSelectKmh) mCurrentGear = -1;
	else if (mInput.mForward > 0.1f && mCurrentGear < 0) mCurrentGear = 1;
}

void VehicleConstraint::UpdateDrivetrain(float inDeltaTime)
{
	UpdateGearbox(inDeltaTime);
	float ratio = GearRatio();

	float driven_speed = 0.0f;
	uint driven_count = 0;
	for (Wheel &w : mWheels)
	{
		w.mDriveTorque = 0.0f;
		if (w.mSettings.mDriven) { driven_speed += w.mAngularVelocity; ++driven_count; }
	}
	if (driven_count > 0) driven_speed /= (float)driven_count;

	const EngineSettings &engine = mSettings.mEngine;
	// Follow the wheels during a shift too: the next gear decision must not be
	// made on the revs of the gear that was just left.
	if (Abs(ratio) > 1.0e-3f) mEngineAngularVelocity = driven_speed * ratio;
	float raw_rpm = Abs(mEngineAngularVelocity) * 60.0f / cRadiansPerRevolution;
	mEngineRPM = Clamp(raw_rpm, engine.mMinRPM, engine.mMaxRPM);

	// Only the pedal that matches the gear drives: "back" while rolling forward
	// must not accelerate the car.
	float throttle = Clamp(mCurrentGear < 0 ? -mInput.mForward : mInput.mForward, 0.0f, 1.0f);
	Vec3 up = mBody->GetRotation() * mSettings.mUp;
	bool tipped = up.Dot(mSettings.mUp) < Cos(mSettings.mMaxPitchRollAngle);
	if (mShiftTimer > 0.0f || tipped || raw_rpm >= engine.mMaxRPM) return;
	float torque = engine.TorqueAt(mEngineRPM) * throttle * ratio;

	if (mSettings.mDifferentials.empty())
	{
		for (Wheel &w : mWheels)
			if (w.mSettings.mDriven) w.mDriveTorque = torque / (float)driven_count;
		return;
	}
	for (const DifferentialSettings &d : mSettings.mDifferentials)
	{
		if (d.mLeftWheel < 0 || d.mRightWheel < 0) continue;
		if (d.mLeftWheel >= (int)mWheels.size() || d.mRightWheel >= (int)mWheels.size()) continue;
		Wheel &left = mWheels[d.mLeftWheel];
		Wheel &right = mWheels[d.mRightWheel];
		// Limited slip: with one wheel in the air the other one still gets torque.
		float left_share = d.mLeftRightSplit;
		if (left.mHasContact != right.mHasContact)
		{
			float limit = 1.0f / (1.0f + d.mLimitedSlipRatio);
			left_share = left.mHasContact ? 1.0f - limit : limit;
		}
		left.mDriveTorque = torque * d.mEngineTorqueRatio * left_share;
		right.mDriveTorque = torque * d.mEngineTorqueRatio * (1.0f - left_share);
	}
}

void VehicleConstraint::UpdateControls()
{
	for (Wheel &w : mWheels)
	{
		const WheelSettings &s = w.mSettings;
		w.mBrakeTorque = mInput.mBrake * s.mMaxBrakeTorque + mInput.mHandBrake * s.mMaxHandBrakeTorque;
		w.mSteerAngle = mInput.mSteer * s.mMaxSteerAngle;
	}
}

} // namespace Talos
