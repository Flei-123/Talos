// Tal/Physics/Vehicle/VehicleConstraint.h - wheeled vehicle on one chassis body.
//
//   Suspension  one sphere cast per wheel and step, a spring damper per substep.
//   Tyres       brake, wheel spin and chassis solved together as one Coulomb
//               contact: it holds up to mPeakFriction and slides with
//               mSlideFriction, both times the load and the ground's tyre grip.
//               Longitudinal and lateral force share that one circle, so a fully
//               braking tyre barely steers.
//   Drivetrain  torque curve, automatic gearbox, rev limiter, differential.
#pragma once
#include "../Constraints/Constraint.h"
#include "../PhysicsSystem.h"
#include "VehicleSettings.h"

namespace Talos {

// Runtime state of one wheel. What a later step depends on goes into SaveState.
struct Wheel
{
	WheelSettings mSettings;
	float mSuspensionLength = 0.45f;
	float mSteerAngle = 0.0f;
	float mAngularVelocity = 0.0f;            // rad/s
	float mRotationAngle = 0.0f;              // for drawing only
	float mLongitudinalSlip = 0.0f;           // m/s between tyre and ground
	float mSuspensionForce = 0.0f;            // load on the tyre, N
	float mDriveTorque = 0.0f;
	float mBrakeTorque = 0.0f;
	bool  mSliding = false;
	bool  mHasContact = false;

	// Accumulated over the solver iterations of one substep.
	float mLongitudinalImpulse = 0.0f;
	float mLateralImpulse = 0.0f;
	float mBrakeImpulse = 0.0f;

	// Found again by the cast of every step.
	BodyID mContactBody;
	float  mSurfaceGrip = 1.0f;
	float  mSurfaceRolling = 0.0f;
	Vec3   mContactPosition = Vec3::sZero();
	Vec3   mContactNormal = Vec3::sAxisY();
	Vec3   mContactLongitudinal = Vec3::sAxisZ();
	Vec3   mContactLateral = Vec3::sAxisX();

	bool  HasContact() const { return mHasContact; }
	float GetSuspensionLength() const { return mSuspensionLength; }
	float GetAngularVelocity() const { return mAngularVelocity; }
	float GetRotationAngle() const { return mRotationAngle; }
};

class VehicleConstraint final : public Constraint, public StepListener
{
public:
	VehicleConstraint(Body &inBody, const VehicleSettings &inSettings);

	void SetInput(const VehicleInput &inInput) { mInput = inInput; }
	const VehicleInput &GetInput() const { return mInput; }
	void SetAssists(const VehicleAssists &inAssists) { mAssists = inAssists; }
	const VehicleAssists &GetAssists() const { return mAssists; }

	const Wheel &GetWheel(uint inIndex) const { return mWheels[inIndex]; }
	uint  GetNumWheels() const { return (uint)mWheels.size(); }
	float GetEngineRPM() const { return mEngineRPM; }
	int   GetCurrentGear() const { return mCurrentGear; }
	float GetSpeedKmh() const;
	Body *GetVehicleBody() const { return mBody; }

	// Must run before every PhysicsSystem::Update: casts the wheels and runs the
	// drivetrain. Registering the vehicle as a step listener does it for you.
	void PreSimulate(float inDeltaTime, PhysicsSystem &inSystem);
	void OnStep(float inDeltaTime, PhysicsSystem &inSystem) override { PreSimulate(inDeltaTime, inSystem); }

	// Wheel positions are given in shape space, so lowering the centre of mass
	// (OffsetCenterOfMassShape) does not move the suspension.
	RMat44 GetWheelBaseTransform() const;

	void SetupVelocityConstraint(float inDeltaTime) override { mSubStepTime = inDeltaTime; }
	void BeginSubstep() override;
	void WarmStartVelocityConstraint(float) override {}
	bool SolveVelocityConstraint(float inDeltaTime, bool inUseBias) override;
	void GetBodies(Body *&outBody1, Body *&outBody2) const override { outBody1 = mBody; outBody2 = nullptr; }
	void DrawConstraint(DebugRenderer *inRenderer) const override;
	void SaveState(StreamOut &inStream) const override;
	void RestoreState(StreamIn &inStream) override;

private:
	void UpdateSuspension(float inDeltaTime, PhysicsSystem &inSystem);
	void UpdateGearbox(float inDeltaTime);
	void UpdateDrivetrain(float inDeltaTime);
	void UpdateControls();
	void ApplyAntiRollBars();
	void ApplySpring(Wheel &ioWheel);
	bool SolveTyre(Wheel &ioWheel);
	bool IsAssisted(const Wheel &inWheel) const;
	float GearRatio() const;

	Body *mBody;
	VehicleSettings mSettings;
	std::vector<Wheel> mWheels;
	VehicleInput mInput;
	VehicleAssists mAssists;

	float mEngineRPM = 1000.0f;
	float mEngineAngularVelocity = 0.0f;
	int   mCurrentGear = 1;                   // 0 = neutral, <0 = reverse
	float mShiftTimer = 0.0f;
	float mSubStepTime = 1.0f / 240.0f;
};

} // namespace Talos
