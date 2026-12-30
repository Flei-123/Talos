// Tal/Physics/Vehicle/VehicleSettings.h - what a vehicle is built from.
#pragma once
#include "../../Math/Math.h"
#include <vector>

namespace Talos {

struct WheelSettings
{
	Vec3  mPosition = Vec3::sZero();          // suspension mount in chassis shape space
	Vec3  mSuspensionDirection = Vec3(0, -1, 0);
	Vec3  mSteeringAxis = Vec3(0, 1, 0);
	Vec3  mWheelForward = Vec3(0, 0, 1);
	Vec3  mWheelRight = Vec3(1, 0, 0);
	float mRadius = 0.35f;
	float mWidth = 0.2f;
	float mSuspensionMinLength = 0.15f;
	float mSuspensionMaxLength = 0.45f;
	float mSuspensionFrequency = 1.5f;        // Hz
	float mSuspensionDamping = 0.5f;          // zeta
	float mMaxSteerAngle = 0.0f;              // 0 = not steered
	float mMaxBrakeTorque = 1500.0f;
	float mMaxHandBrakeTorque = 0.0f;
	bool  mDriven = false;
	float mPeakFriction = 1.3f;               // tyre holds up to this times the load ...
	float mSlideFriction = 0.9f;              // ... and slides with this
	float mRollingResistance = 0.0f;          // of the tyre; the ground adds its own
	float mInertia = 0.9f;                    // spin inertia, kg m^2
};

struct EngineSettings
{
	float mMaxTorque = 500.0f;                // Nm at mPeakRPM
	float mMinRPM = 1000.0f;
	float mMaxRPM = 6000.0f;                  // rev limiter: no torque above
	float mPeakRPM = 3500.0f;
	// Triangular curve around the peak. Enough for game vehicles.
	float TorqueAt(float inRPM) const;
};

struct TransmissionSettings
{
	std::vector<float> mGearRatios { 2.66f, 1.78f, 1.30f, 1.0f, 0.74f };
	float mReverseRatio = -2.90f;
	float mDifferentialRatio = 3.42f;
	float mShiftUpRPM = 5000.0f;
	float mShiftDownRPM = 2000.0f;
	bool  mAutoShift = true;
	float mShiftTime = 0.3f;                  // no drive while shifting
};

struct DifferentialSettings
{
	int   mLeftWheel = -1, mRightWheel = -1;
	float mLeftRightSplit = 0.5f;
	float mEngineTorqueRatio = 1.0f;          // share of the engine torque
	float mLimitedSlipRatio = 1.4f;
};

// Couples the travel of the two wheels of an axle.
struct AntiRollBar
{
	int   mLeftWheel = -1, mRightWheel = -1;
	float mStiffness = 1000.0f;
};

struct VehicleSettings
{
	std::vector<WheelSettings> mWheels;
	std::vector<DifferentialSettings> mDifferentials;
	std::vector<AntiRollBar> mAntiRollBars;
	EngineSettings mEngine;
	TransmissionSettings mTransmission;
	Vec3 mUp = Vec3(0, 1, 0);
	Vec3 mForward = Vec3(0, 0, 1);
	float mMaxPitchRollAngle = cPi;           // beyond this the engine is cut
};

// Driver input. Its own type so the vehicle has no hidden controller state.
struct VehicleInput
{
	float mForward = 0.0f;                    // -1 .. 1
	float mSteer = 0.0f;                      // -1 .. 1
	float mBrake = 0.0f;                      // 0 .. 1
	float mHandBrake = 0.0f;                  // 0 .. 1
};

// What the car does for its driver, wheel by wheel. Settings, not state: they are not saved.
struct VehicleAssists
{
	bool mAntiLock = false;                   // the foot brake never locks a wheel that has grip
	bool mTraction = false;                   // the engine never spins one
};

} // namespace Talos
