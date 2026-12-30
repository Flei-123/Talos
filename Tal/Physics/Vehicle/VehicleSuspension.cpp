// Tal/Physics/Vehicle/VehicleSuspension.cpp - finding the ground and carrying the chassis.
#include "VehicleConstraint.h"
#include "../../Collision/Shape/ConvexShapes.h"
#include "../Constraints/ConstraintParts.h"

namespace Talos {

namespace {

constexpr float cStopShare = 0.25f;       // of the spring's way, its last part, is a rubber stop
constexpr float cStopStiffness = 10.0f;   // times the spring

// Wheels stand on what the chassis could collide with: not on itself, not on triggers.
class WheelGroundFilter final : public BodyFilter
{
public:
	WheelGroundFilter(const PhysicsSystem &inSystem, const BodyID &inChassis) : mSystem(inSystem), mChassis(inChassis) {}
	bool ShouldCollide(const BodyID &inBodyID) const override
	{
		const Body *body = mSystem.TryGetBody(inBodyID);
		return inBodyID != mChassis && body != nullptr && !body->IsSensor();
	}
private:
	const PhysicsSystem &mSystem;
	BodyID mChassis;
};

} // namespace

void VehicleConstraint::UpdateSuspension(float inDeltaTime, PhysicsSystem &inSystem)
{
	RMat44 body_transform = GetWheelBaseTransform();
	WheelGroundFilter filter(inSystem, mBody->GetID());

	for (Wheel &w : mWheels)
	{
		const WheelSettings &s = w.mSettings;
		Vec3 up = mBody->GetRotation() * (-s.mSuspensionDirection);
		Vec3 direction = mBody->GetRotation() * s.mSuspensionDirection;
		RVec3 origin = body_transform * s.mPosition;

		// A sphere cast, not a ray: a ray drops into every gap and misses edges
		// beside the axle, a wheel has a width.
		Ref<Shape> probe = new SphereShape(s.mRadius);
		float max_distance = s.mSuspensionMaxLength;
		ClosestHitCollisionCollector<ShapeCastResult> collector;
		ShapeCastSettings cast_settings;
		cast_settings.mBackFaceMode = EBackFaceMode::IgnoreBackFaces;
		inSystem.CastShape(probe.GetPtr(), Vec3::sOne(), RMat44::sTranslation(origin),
		                   direction * max_distance, cast_settings, collector,
		                   BroadPhaseLayerFilter(), ObjectLayerFilter(), filter);

		float distance = collector.HadHit() ? collector.mHit.mFraction * max_distance : max_distance;
		w.mHasContact = collector.HadHit() && distance <= max_distance;
		w.mRotationAngle += w.mAngularVelocity * inDeltaTime;
		if (!w.mHasContact)
		{
			w.mSuspensionLength = max_distance;
			w.mSuspensionForce = 0.0f;
			w.mLongitudinalSlip = 0.0f;
			w.mSliding = false;
			continue;
		}

		w.mContactBody = collector.mHit.mBodyID2;
		const Body *ground = inSystem.TryGetBody(w.mContactBody);
		w.mSurfaceGrip = ground != nullptr ? ground->GetTireGrip() : 1.0f;
		w.mSurfaceRolling = ground != nullptr ? ground->GetRollingFriction() : 0.0f;
		w.mContactPosition = collector.mHit.mContactPointOn2;
		// The sign of the penetration axis depends on which shape the dispatch
		// put first; a normal along the cast would push the car into the ground.
		Vec3 normal = collector.mHit.mPenetrationAxis.NormalizedOr(up);
		if (normal.Dot(direction) > 0.0f) normal = -normal;
		w.mContactNormal = normal;
		w.mSuspensionLength = Max(s.mSuspensionMinLength, distance);

		Quat steer = Quat::sRotation(mBody->GetRotation() * s.mSteeringAxis, w.mSteerAngle);
		Vec3 forward = steer * (mBody->GetRotation() * s.mWheelForward);
		Vec3 lateral = steer * (mBody->GetRotation() * s.mWheelRight);
		w.mContactLongitudinal = (forward - normal * forward.Dot(normal)).NormalizedOr(forward);
		w.mContactLateral = normal.Cross(w.mContactLongitudinal).NormalizedOr(lateral);
	}
}

void VehicleConstraint::ApplySpring(Wheel &ioWheel)
{
	// k = m_wheel * omega^2, so the static sag is g / omega^2 and can be checked
	// by hand. An explicit spring because a soft constraint never built up its
	// force within a substep.
	MotionProperties *mp = mBody->GetMotionProperties();
	const WheelSettings &s = ioWheel.mSettings;
	Vec3 r = ioWheel.mContactPosition - ToVec3(mBody->GetPosition());

	float chassis_mass = mp->mInvMass > 0.0f ? 1.0f / mp->mInvMass : 1000.0f;
	float wheel_mass = Max(1.0f, chassis_mass / Max<float>(1.0f, (float)mWheels.size()));
	float omega = 2.0f * cPi * s.mSuspensionFrequency;
	float k = wheel_mass * omega * omega;
	float damping = 2.0f * s.mSuspensionDamping * Sqrt(k * wheel_mass);

	Vec3 point_velocity = mp->mLinearVelocity + mp->mAngularVelocity.Cross(r);
	float compression = s.mSuspensionMaxLength - ioWheel.mSuspensionLength;
	// Rubber at the end of the way: a hard landing or the foot of a loop is carried
	// by the wheels and not by the belly of the car.
	float into_stop = Max(0.0f, compression - (1.0f - cStopShare) * (s.mSuspensionMaxLength - s.mSuspensionMinLength));
	float force = k * (compression + cStopStiffness * into_stop) - damping * point_velocity.Dot(ioWheel.mContactNormal);
	// A spring only pushes, and bottoming out must not turn into a catapult.
	force = Clamp(force, 0.0f, k * (s.mSuspensionMaxLength - s.mSuspensionMinLength) * 4.0f);
	ioWheel.mSuspensionForce = force;

	Vec3 impulse = ioWheel.mContactNormal * (force * mSubStepTime);
	mp->mLinearVelocity += impulse * mp->mInvMass;
	mp->mAngularVelocity += mp->MultiplyWorldSpaceInverseInertiaByVector(mBody->GetRotation(), r.Cross(impulse));
}

void VehicleConstraint::ApplyAntiRollBars()
{
	for (const AntiRollBar &bar : mSettings.mAntiRollBars)
	{
		if (bar.mLeftWheel < 0 || bar.mRightWheel < 0) continue;
		if (bar.mLeftWheel >= (int)mWheels.size() || bar.mRightWheel >= (int)mWheels.size()) continue;
		const Wheel &l = mWheels[bar.mLeftWheel];
		const Wheel &r = mWheels[bar.mRightWheel];
		if (!l.mHasContact || !r.mHasContact) continue;
		float force = (l.mSuspensionLength - r.mSuspensionLength) * bar.mStiffness;
		Vec3 up = mBody->GetRotation() * mSettings.mUp;
		RMat44 transform = GetWheelBaseTransform();
		mBody->AddForce(up * -force, transform * l.mSettings.mPosition);
		mBody->AddForce(up * force, transform * r.mSettings.mPosition);
	}
}

} // namespace Talos
