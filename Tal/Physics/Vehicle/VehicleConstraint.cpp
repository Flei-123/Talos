// Tal/Physics/Vehicle/VehicleConstraint.cpp - lifecycle, state and drawing.
#include "VehicleConstraint.h"
#include "../../Core/Hash.h"

namespace Talos {

VehicleConstraint::VehicleConstraint(Body &inBody, const VehicleSettings &inSettings)
	: Constraint(EConstraintSubType::Vehicle), mBody(&inBody), mSettings(inSettings)
{
	mWheels.resize(mSettings.mWheels.size());
	for (size_t i = 0; i < mWheels.size(); ++i)
	{
		mWheels[i].mSettings = mSettings.mWheels[i];
		mWheels[i].mSuspensionLength = mSettings.mWheels[i].mSuspensionMaxLength;
	}
}

RMat44 VehicleConstraint::GetWheelBaseTransform() const
{
	if (mBody == nullptr) return RMat44::sIdentity();
	return mBody->GetWorldTransform();
}

float VehicleConstraint::GetSpeedKmh() const
{
	if (mBody == nullptr) return 0.0f;
	Vec3 forward = mBody->GetRotation() * mSettings.mForward;
	return mBody->GetLinearVelocity().Dot(forward) * 3.6f;
}

void VehicleConstraint::PreSimulate(float inDeltaTime, PhysicsSystem &inSystem)
{
	if (mBody == nullptr || inDeltaTime <= 0.0f) return;
	// Steering first: the cast lays out the tyre directions from it.
	UpdateControls();
	UpdateSuspension(inDeltaTime, inSystem);
	UpdateDrivetrain(inDeltaTime);
	ApplyAntiRollBars();
	if (!mBody->IsActive()) inSystem.GetBodyManager().ActivateBody(mBody);
}

void VehicleConstraint::DrawConstraint(DebugRenderer *inRenderer) const
{
	if (inRenderer == nullptr || mBody == nullptr) return;
	RMat44 transform = GetWheelBaseTransform();
	for (const Wheel &w : mWheels)
	{
		RVec3 origin = transform * w.mSettings.mPosition;
		Vec3 direction = mBody->GetRotation() * w.mSettings.mSuspensionDirection;
		RVec3 wheel_center = origin + RVec3(direction * w.mSuspensionLength);
		inRenderer->DrawLine(origin, wheel_center, w.mHasContact ? Color::sGreen() : Color::sRed());
		inRenderer->DrawWireSphere(wheel_center, w.mSettings.mRadius, Color::sYellow(), 1);
	}
}

void VehicleConstraint::SaveState(StreamOut &inStream) const
{
	Constraint::SaveState(inStream);
	inStream.Write(mEngineRPM);
	inStream.Write(mEngineAngularVelocity);
	inStream.Write(mCurrentGear);
	inStream.Write(mShiftTimer);
	for (const Wheel &w : mWheels)
	{
		inStream.Write(w.mSuspensionLength);
		inStream.Write(w.mSteerAngle);
		inStream.Write(w.mAngularVelocity);
		inStream.Write(w.mRotationAngle);
		inStream.Write(w.mLongitudinalSlip);
		inStream.Write(w.mSuspensionForce);
	}
}

void VehicleConstraint::RestoreState(StreamIn &inStream)
{
	Constraint::RestoreState(inStream);
	inStream.Read(mEngineRPM);
	inStream.Read(mEngineAngularVelocity);
	inStream.Read(mCurrentGear);
	inStream.Read(mShiftTimer);
	for (Wheel &w : mWheels)
	{
		inStream.Read(w.mSuspensionLength);
		inStream.Read(w.mSteerAngle);
		inStream.Read(w.mAngularVelocity);
		inStream.Read(w.mRotationAngle);
		inStream.Read(w.mLongitudinalSlip);
		inStream.Read(w.mSuspensionForce);
	}
}

} // namespace Talos
