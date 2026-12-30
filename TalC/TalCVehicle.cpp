// TalC/TalCVehicle.cpp - C API of the wheeled vehicle.
#include "TalCInternal.h"
#include "../Tal/Physics/Vehicle/VehicleConstraint.h"

#include <cstring>
#include <new>

using namespace Talos;

static_assert(sizeof(tal_wheel_settings) == 68, "ABI: tal_wheel_settings");
static_assert(sizeof(tal_vehicle_input) == 16, "ABI: tal_vehicle_input");
static_assert(sizeof(tal_vehicle_state) == 16, "ABI: tal_vehicle_state");
static_assert(sizeof(tal_wheel_state) == 48, "ABI: tal_wheel_state");

namespace {

VehicleConstraint *Unwrap(tal_vehicle *v) { return reinterpret_cast<VehicleConstraint *>(v); }
const VehicleConstraint *Unwrap(const tal_vehicle *v) { return reinterpret_cast<const VehicleConstraint *>(v); }
Vec3 ToCore(const tal_vec3 &v) { return Vec3(v.x, v.y, v.z); }

WheelSettings ToWheel(const tal_wheel_settings &in, const Vec3 &inForward, const Vec3 &inUp)
{
	WheelSettings w;
	w.mPosition = ToCore(in.position);
	w.mSuspensionDirection = -inUp;
	w.mSteeringAxis = inUp;
	w.mWheelForward = inForward;
	w.mWheelRight = inUp.Cross(inForward);
	w.mRadius = in.radius;
	w.mWidth = in.width;
	w.mSuspensionMinLength = in.suspension_min_length;
	w.mSuspensionMaxLength = in.suspension_max_length;
	w.mSuspensionFrequency = in.suspension_frequency;
	w.mSuspensionDamping = in.suspension_damping;
	w.mMaxSteerAngle = in.max_steer_angle;
	w.mMaxBrakeTorque = in.max_brake_torque;
	w.mMaxHandBrakeTorque = in.max_handbrake_torque;
	w.mPeakFriction = in.peak_friction;
	w.mSlideFriction = in.slide_friction;
	w.mRollingResistance = in.rolling_resistance;
	w.mInertia = in.inertia;
	w.mDriven = in.driven != 0;
	return w;
}

const char *Invalid(const tal_vehicle_settings *s)
{
	if (s == nullptr) return "tal_vehicle_create: settings are NULL";
	if (s->wheels == nullptr || s->num_wheels == 0 || s->num_wheels > TAL_MAX_WHEELS)
		return "tal_vehicle_create: wheel count outside 1..TAL_MAX_WHEELS";
	if (s->num_anti_roll_bars > 0 && s->anti_roll_bars == nullptr)
		return "tal_vehicle_create: anti roll bars are NULL";
	if (s->num_gears == 0 || s->num_gears > TAL_MAX_GEARS)
		return "tal_vehicle_create: gear count outside 1..TAL_MAX_GEARS";
	for (uint32_t i = 0; i < s->num_wheels; ++i)
	{
		const tal_wheel_settings &w = s->wheels[i];
		if (!(w.radius > 0.0f) || !(w.inertia > 0.0f) || !(w.suspension_max_length > w.suspension_min_length))
			return "tal_vehicle_create: a wheel needs radius > 0, inertia > 0 and max length > min length";
	}
	return nullptr;
}

VehicleSettings ToVehicle(const tal_vehicle_settings &in)
{
	VehicleSettings s;
	s.mForward = ToCore(in.forward);
	s.mUp = ToCore(in.up);
	for (uint32_t i = 0; i < in.num_wheels; ++i) s.mWheels.push_back(ToWheel(in.wheels[i], s.mForward, s.mUp));
	for (uint32_t i = 0; i < in.num_anti_roll_bars; ++i)
	{
		AntiRollBar bar;
		bar.mLeftWheel = (int)in.anti_roll_bars[i].left_wheel;
		bar.mRightWheel = (int)in.anti_roll_bars[i].right_wheel;
		bar.mStiffness = in.anti_roll_bars[i].stiffness;
		s.mAntiRollBars.push_back(bar);
	}
	s.mEngine.mMaxTorque = in.max_engine_torque;
	s.mEngine.mMinRPM = in.min_rpm;
	s.mEngine.mMaxRPM = in.max_rpm;
	s.mEngine.mPeakRPM = in.peak_rpm;
	s.mTransmission.mGearRatios.assign(in.gear_ratios, in.gear_ratios + in.num_gears);
	s.mTransmission.mReverseRatio = in.reverse_ratio;
	s.mTransmission.mDifferentialRatio = in.differential_ratio;
	s.mTransmission.mShiftUpRPM = in.shift_up_rpm;
	s.mTransmission.mShiftDownRPM = in.shift_down_rpm;
	s.mTransmission.mShiftTime = in.shift_time;
	return s;
}

} // namespace

void tal_wheel_settings_init(tal_wheel_settings *out_settings)
{
	if (out_settings == nullptr) return;
	const WheelSettings d;
	std::memset(out_settings, 0, sizeof(*out_settings));
	out_settings->radius = d.mRadius;
	out_settings->width = d.mWidth;
	out_settings->suspension_min_length = d.mSuspensionMinLength;
	out_settings->suspension_max_length = d.mSuspensionMaxLength;
	out_settings->suspension_frequency = d.mSuspensionFrequency;
	out_settings->suspension_damping = d.mSuspensionDamping;
	out_settings->max_brake_torque = d.mMaxBrakeTorque;
	out_settings->peak_friction = d.mPeakFriction;
	out_settings->slide_friction = d.mSlideFriction;
	out_settings->rolling_resistance = d.mRollingResistance;
	out_settings->inertia = d.mInertia;
}

void tal_vehicle_settings_init(tal_vehicle_settings *out_settings)
{
	if (out_settings == nullptr) return;
	const EngineSettings engine;
	const TransmissionSettings box;
	std::memset(out_settings, 0, sizeof(*out_settings));
	out_settings->forward.z = 1.0f;
	out_settings->up.y = 1.0f;
	out_settings->max_engine_torque = engine.mMaxTorque;
	out_settings->min_rpm = engine.mMinRPM;
	out_settings->max_rpm = engine.mMaxRPM;
	out_settings->peak_rpm = engine.mPeakRPM;
	out_settings->num_gears = (uint32_t)box.mGearRatios.size();
	for (uint32_t i = 0; i < out_settings->num_gears; ++i) out_settings->gear_ratios[i] = box.mGearRatios[i];
	out_settings->reverse_ratio = box.mReverseRatio;
	out_settings->differential_ratio = box.mDifferentialRatio;
	out_settings->shift_up_rpm = box.mShiftUpRPM;
	out_settings->shift_down_rpm = box.mShiftDownRPM;
	out_settings->shift_time = box.mShiftTime;
}

tal_vehicle *tal_vehicle_create(tal_world *in_world, tal_body_id in_chassis, const tal_vehicle_settings *in_settings)
{
	if (!talc::CanMutate(in_world, "tal_vehicle_create")) return nullptr;
	if (const char *reason = Invalid(in_settings)) { talc::Report(reason); return nullptr; }
	Body *chassis = talc::FindBody(in_world, in_chassis, "tal_vehicle_create");
	if (chassis == nullptr) return nullptr;
	if (!chassis->IsDynamic()) { talc::Report("tal_vehicle_create: the chassis must be a dynamic body"); return nullptr; }

	VehicleConstraint *vehicle = new (std::nothrow) VehicleConstraint(*chassis, ToVehicle(*in_settings));
	if (vehicle == nullptr) { talc::Report("tal_vehicle_create: out of memory"); return nullptr; }
	talc::OwnedConstraints(in_world).push_back(vehicle);
	talc::System(in_world).AddConstraint(vehicle);
	talc::System(in_world).AddStepListener(vehicle);
	return reinterpret_cast<tal_vehicle *>(vehicle);
}

void tal_vehicle_destroy(tal_world *in_world, tal_vehicle *in_vehicle)
{
	if (!talc::CanMutate(in_world, "tal_vehicle_destroy") || in_vehicle == nullptr) return;
	VehicleConstraint *vehicle = Unwrap(in_vehicle);
	std::vector<Ref<Constraint>> &owned = talc::OwnedConstraints(in_world);
	for (size_t i = 0; i < owned.size(); ++i)
		if (owned[i].GetPtr() == vehicle)
		{
			talc::System(in_world).RemoveStepListener(vehicle);
			talc::System(in_world).RemoveConstraint(vehicle);
			owned.erase(owned.begin() + i);
			return;
		}
	talc::Report("tal_vehicle_destroy: the vehicle does not belong to this world");
}

void tal_vehicle_set_input(tal_vehicle *in_vehicle, const tal_vehicle_input *in_input)
{
	if (in_vehicle == nullptr || in_input == nullptr) return;
	VehicleInput input;
	input.mForward = Clamp(in_input->forward, -1.0f, 1.0f);
	input.mSteer = Clamp(in_input->steer, -1.0f, 1.0f);
	input.mBrake = Clamp(in_input->brake, 0.0f, 1.0f);
	input.mHandBrake = Clamp(in_input->handbrake, 0.0f, 1.0f);
	Unwrap(in_vehicle)->SetInput(input);
}

void tal_vehicle_set_assists(tal_vehicle *in_vehicle, int in_antilock, int in_traction)
{
	if (in_vehicle == nullptr) return;
	VehicleAssists assists;
	assists.mAntiLock = in_antilock != 0;
	assists.mTraction = in_traction != 0;
	Unwrap(in_vehicle)->SetAssists(assists);
}

void tal_vehicle_get_state(const tal_vehicle *in_vehicle, tal_vehicle_state *out_state)
{
	if (out_state == nullptr) return;
	std::memset(out_state, 0, sizeof(*out_state));
	if (in_vehicle == nullptr) return;
	const VehicleConstraint *v = Unwrap(in_vehicle);
	out_state->speed = v->GetSpeedKmh() / 3.6f;
	out_state->engine_rpm = v->GetEngineRPM();
	out_state->gear = v->GetCurrentGear();
	out_state->num_wheels = v->GetNumWheels();
}

int tal_vehicle_get_wheel(const tal_vehicle *in_vehicle, uint32_t in_wheel, tal_wheel_state *out_state)
{
	if (in_vehicle == nullptr || out_state == nullptr) return 0;
	const VehicleConstraint *v = Unwrap(in_vehicle);
	if (in_wheel >= v->GetNumWheels()) return 0;
	const Wheel &w = v->GetWheel(in_wheel);
	const Body *chassis = v->GetVehicleBody();
	RVec3 mount = v->GetWheelBaseTransform() * w.mSettings.mPosition;
	RVec3 center = mount + RVec3(chassis->GetRotation() * w.mSettings.mSuspensionDirection * w.mSuspensionLength);
	Vec3 c = ToVec3(center);
	std::memset(out_state, 0, sizeof(*out_state));
	out_state->contact = w.mHasContact ? 1 : 0;
	out_state->sliding = w.mSliding ? 1 : 0;
	out_state->ground = w.mHasContact ? w.mContactBody.GetIndexAndSequenceNumber() : TAL_INVALID_BODY_ID;
	out_state->center = tal_vec3{ c.x, c.y, c.z };
	out_state->suspension_length = w.mSuspensionLength;
	out_state->steer_angle = w.mSteerAngle;
	out_state->angular_velocity = w.mAngularVelocity;
	out_state->rotation_angle = w.mRotationAngle;
	out_state->load = w.mSuspensionForce;
	out_state->slip = w.mLongitudinalSlip;
	return 1;
}
