// UnitTests/VehiclePhysicsTests.cpp - friction and vehicles against numbers that
// can be worked out by hand, through the C API.
#include "TestFramework.h"
#include "../TalC/talos.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace {

constexpr float cGravity = 9.81f;
constexpr float cStep = 1.0f / 60.0f;
constexpr uint32_t cStaticLayer = 0, cMovingLayer = 1;

struct Scene
{
	tal_world *world = nullptr;

	explicit Scene(int inIterations = 0)
	{
		tal_init(TAL_VERSION);
		tal_world_settings ws;
		tal_world_settings_init(&ws);
		ws.max_bodies = 256;
		if (inIterations > 0) ws.num_velocity_steps = inIterations;
		world = tal_world_create(&ws);
	}
	~Scene() { tal_world_destroy(world); }

	tal_body_id Add(tal_shape *inShape, tal_vec3 inPos, uint32_t inMotion, float inMass = 0.0f,
	                tal_quat inRot = tal_quat_identity())
	{
		tal_body_settings bs;
		tal_body_settings_init(&bs, inShape, inPos, inMotion, inMotion == TAL_MOTION_STATIC ? cStaticLayer : cMovingLayer);
		bs.rotation = inRot;
		bs.linear_damping = 0.0f;
		bs.angular_damping = 0.0f;
		bs.allow_sleeping = 0;
		bs.override_mass = inMass;
		tal_body_id id = tal_body_create(world, &bs, 1);
		tal_shape_release(inShape);
		return id;
	}

	tal_body_id Ground(float inFriction = 0.8f)
	{
		tal_body_id id = Add(tal_shape_box(tal_vec3{ 500, 0.5f, 500 }, 0.0f), tal_vec3{ 0, -0.5f, 0 }, TAL_MOTION_STATIC);
		tal_body_set_friction(world, id, inFriction);
		return id;
	}

	void Step(int inTicks) { for (int i = 0; i < inTicks; ++i) tal_world_step(world, cStep, 1); }
};

// Distance a box travels down a slope of the given angle in two seconds.
float SlideOnSlope(float inDegrees, float inStatic, float inKinetic)
{
	Scene s;
	float angle = inDegrees * 3.14159265f / 180.0f;
	tal_quat tilt = tal_quat_from_axis_angle(tal_vec3{ 0, 0, 1 }, -angle);
	tal_vec3 up = tal_quat_rotate(tilt, tal_vec3{ 0, 1, 0 });
	tal_body_id slope = s.Add(tal_shape_box(tal_vec3{ 50, 0.5f, 5 }, 0.0f), tal_vec3{ 0, 0, 0 }, TAL_MOTION_STATIC, 0.0f, tilt);
	tal_body_id box = s.Add(tal_shape_box(tal_vec3{ 0.5f, 0.1f, 0.5f }, 0.0f),
	                        tal_vec3{ up.x * 0.6f, up.y * 0.6f, 0 }, TAL_MOTION_DYNAMIC, 10.0f, tilt);
	for (tal_body_id id : { slope, box })
	{
		tal_body_set_friction(s.world, id, inStatic);
		tal_body_set_kinetic_friction(s.world, id, inKinetic);
	}
	tal_vec3 from = tal_body_get_position(s.world, box);
	s.Step(120);
	tal_vec3 to = tal_body_get_position(s.world, box);
	return std::sqrt((to.x - from.x) * (to.x - from.x) + (to.y - from.y) * (to.y - from.y));
}

// Speed lost per second by a solid sphere rolling on flat ground.
float RollingDeceleration(float inRollingFriction, bool inOnGround)
{
	Scene s;
	tal_body_id ground = s.Ground();
	const float radius = 0.5f, speed = 5.0f;
	tal_body_id ball = s.Add(tal_shape_sphere(radius), tal_vec3{ 0, radius, 0 }, TAL_MOTION_DYNAMIC, 10.0f);
	tal_body_set_friction(s.world, ball, 0.8f);
	tal_body_set_rolling_friction(s.world, inOnGround ? ground : ball, inRollingFriction);
	tal_body_set_linear_velocity(s.world, ball, tal_vec3{ speed, 0, 0 });
	tal_body_set_angular_velocity(s.world, ball, tal_vec3{ 0, 0, -speed / radius });
	s.Step(30);
	float before = tal_body_get_linear_velocity(s.world, ball).x;
	s.Step(120);
	return (before - tal_body_get_linear_velocity(s.world, ball).x) / 2.0f;
}

struct Car
{
	Scene scene;
	tal_body_id ground, chassis;
	tal_vehicle *vehicle = nullptr;

	explicit Car(int inIterations = 10) : scene(inIterations)
	{
		ground = scene.Ground();
		chassis = scene.Add(tal_shape_box(tal_vec3{ 0.9f, 0.3f, 2.0f }, 0.05f), tal_vec3{ 0, 1.0f, 0 }, TAL_MOTION_DYNAMIC, 1500.0f);
		tal_wheel_settings wheels[4];
		for (int i = 0; i < 4; ++i)
		{
			bool front = i < 2;
			tal_wheel_settings_init(&wheels[i]);
			wheels[i].position = tal_vec3{ (i % 2) ? 0.8f : -0.8f, -0.2f, front ? 1.4f : -1.4f };
			wheels[i].suspension_max_length = 0.5f;
			wheels[i].suspension_frequency = 1.6f;
			wheels[i].suspension_damping = 0.6f;
			wheels[i].max_steer_angle = front ? 0.4f : 0.0f;
			wheels[i].max_brake_torque = 3000.0f;
			wheels[i].driven = front ? 0 : 1;
		}
		tal_vehicle_settings vs;
		tal_vehicle_settings_init(&vs);
		vs.wheels = wheels;
		vs.num_wheels = 4;
		vehicle = tal_vehicle_create(scene.world, chassis, &vs);
		Drive(120, 0, 0, 0);
	}

	void Drive(int inTicks, float inForward, float inSteer, float inBrake)
	{
		tal_vehicle_input in = { inForward, inSteer, inBrake, 0 };
		tal_vehicle_set_input(vehicle, &in);
		scene.Step(inTicks);
	}

	float Speed() const
	{
		tal_vehicle_state st;
		tal_vehicle_get_state(vehicle, &st);
		return st.speed;
	}

	void Launch(float inSpeed)
	{
		tal_body_set_linear_velocity(scene.world, chassis, tal_vec3{ 0, 0, inSpeed });
		Drive(30, 0, 0, 0);
	}

	// Metres until standstill with the pedal fully down.
	float Brake(float inGrip)
	{
		tal_body_set_tire_grip(scene.world, ground, inGrip);
		float z = tal_body_get_position(scene.world, chassis).z;
		for (int i = 0; i < 3000 && Speed() > 0.05f; ++i) Drive(1, 0, 0, 1);
		return tal_body_get_position(scene.world, chassis).z - z;
	}

	// Radians the car turns in one second of full steering.
	float TurnRate(float inBrake)
	{
		Drive(60, 0, 1.0f, inBrake);
		return std::fabs(tal_body_get_angular_velocity(scene.world, chassis).y);
	}
};

} // anonymous

TEST_CASE("Friction", "a box holds below the static angle and slides with the kinetic value")
{
	// atan(0.7) = 34.99 degrees
	CHECK(SlideOnSlope(33.0f, 0.7f, 0.4f) < 0.02f);
	float angle = 40.0f * 3.14159265f / 180.0f;
	float accel = cGravity * (std::sin(angle) - 0.4f * std::cos(angle));
	CHECK_NEAR(SlideOnSlope(40.0f, 0.7f, 0.4f), 0.5f * accel * 4.0f, 0.4f);
}

TEST_CASE("Friction", "rolling friction slows a sphere by 5/7 mu g")
{
	// A sphere resists with torque mu*N*r and has I = 2/5 m r^2.
	float expected = 5.0f / 7.0f * 0.05f * cGravity;
	CHECK_NEAR(RollingDeceleration(0.05f, false), expected, 0.04f);
	CHECK_NEAR(RollingDeceleration(0.05f, true), expected, 0.04f);
	CHECK_NEAR(RollingDeceleration(0.0f, false), 0.0f, 0.02f);
}

TEST_CASE("Vehicle physics", "rests on its springs, independent of the solver iterations")
{
	for (int iterations : { 1, 10 })
	{
		Car car(iterations);
		tal_wheel_state w;
		float load = 0.0f;
		for (uint32_t i = 0; i < 4; ++i)
		{
			CHECK(tal_vehicle_get_wheel(car.vehicle, i, &w) == 1);
			CHECK(w.contact == 1);
			load += w.load;
		}
		CHECK_NEAR(load, 1500.0f * cGravity, 500.0f);
		car.Drive(300, 1.0f, 0, 0);
		CHECK_MSG(car.Speed() > 15.0f, "full throttle for five seconds must reach road speed");
	}
}

TEST_CASE("Vehicle physics", "a hard landing is carried by the wheels, not by the belly")
{
	Car car;
	const float half_height = 0.3f;
	tal_body_set_linear_velocity(car.scene.world, car.chassis, tal_vec3{ 0, -8.0f, 15.0f });
	float lowest = 1.0f;
	for (int i = 0; i < 60; ++i)
	{
		car.Drive(1, 0, 0, 0);
		lowest = std::min(lowest, tal_body_get_position(car.scene.world, car.chassis).y - half_height);
	}
	CHECK(lowest > 0.3f);       // springs alone let it down to 0.25
	CHECK(car.Speed() > 14.0f);
}

TEST_CASE("Vehicle physics", "coasts down by rolling resistance")
{
	Car car;
	tal_body_set_rolling_friction(car.scene.world, car.ground, 0.05f);
	car.Launch(15.0f);
	float before = car.Speed();
	car.Drive(120, 0, 0, 0);
	// Four wheel inertias add 4 I / r^2 = 29 kg of mass that keeps it going.
	float expected = 0.05f * cGravity * 1500.0f / (1500.0f + 4.0f * 0.9f / (0.35f * 0.35f));
	CHECK_NEAR((before - car.Speed()) / 2.0f, expected, 0.05f);
}

TEST_CASE("Vehicle physics", "braking distance follows the grip of the ground")
{
	for (float grip : { 1.0f, 0.65f, 0.15f })
	{
		Car car;
		car.Launch(15.0f);
		float speed = car.Speed();
		float distance = car.Brake(grip);
		// Locked wheels slide with 0.9 * grip; the first instants hold up to 1.3.
		float sliding = speed * speed / (2.0f * 0.9f * grip * cGravity);
		CHECK_NEAR(distance, sliding, 0.08f * sliding + 0.3f);
	}
}

TEST_CASE("Vehicle physics", "full braking takes the steering away")
{
	Car rolling, braking;
	// Loose enough that this tall car slides in the turn and does not roll over.
	for (Car *car : { &rolling, &braking }) tal_body_set_tire_grip(car->scene.world, car->ground, 0.6f);
	rolling.Launch(15.0f);
	braking.Launch(15.0f);
	float free_turn = rolling.TurnRate(0.0f);
	float braked_turn = braking.TurnRate(1.0f);
	CHECK(free_turn > 0.25f);
	CHECK(braked_turn < 0.3f * free_turn);
}

TEST_CASE("Vehicle physics", "antilock stops with the peak friction and leaves the steering")
{
	const float speed = 20.0f;
	for (float grip : { 1.0f, 0.3f })
	{
		Car locked, helped;
		tal_vehicle_set_assists(helped.vehicle, 1, 0);
		float metres[2];
		Car *cars[2] = { &locked, &helped };
		for (int i = 0; i < 2; ++i)
		{
			cars[i]->Launch(speed);
			metres[i] = cars[i]->Brake(grip);
		}
		tal_wheel_settings wheel;
		tal_wheel_settings_init(&wheel);
		CHECK_NEAR(metres[1] / metres[0], wheel.slide_friction / wheel.peak_friction, 0.07f);
	}
	Car locked, helped;
	tal_vehicle_set_assists(helped.vehicle, 1, 0);
	for (Car *car : { &locked, &helped }) car->Launch(speed);
	float locked_turn = locked.TurnRate(1.0f), helped_turn = helped.TurnRate(1.0f);
	CHECK(helped_turn > 3.0f * locked_turn);
}

TEST_CASE("Vehicle physics", "traction control starts faster on ice and spins no wheel")
{
	Car plain, helped;
	tal_vehicle_set_assists(helped.vehicle, 0, 1);
	for (Car *car : { &plain, &helped })
	{
		tal_body_set_tire_grip(car->scene.world, car->ground, 0.12f);
		car->Drive(120, 1.0f, 0, 0);
	}
	tal_wheel_state wheel;
	tal_vehicle_get_wheel(helped.vehicle, 2, &wheel);
	CHECK(helped.Speed() > plain.Speed());
	CHECK(wheel.sliding == 0);
	CHECK(std::fabs(wheel.slip) < 0.3f);
}

TEST_CASE("Vehicle physics", "the same inputs give the same state, also after a restore")
{
	Car a, b;
	for (Car *car : { &a, &b })
	{
		car->Drive(90, 1.0f, 0, 0);
		car->Drive(60, 1.0f, 0.5f, 0);
	}
	CHECK(tal_world_get_state_hash(a.scene.world) == tal_world_get_state_hash(b.scene.world));

	std::vector<uint8_t> snapshot(tal_world_save_state(a.scene.world, nullptr, 0));
	CHECK(tal_world_save_state(a.scene.world, snapshot.data(), snapshot.size()) == snapshot.size());
	a.Drive(60, 1.0f, -0.5f, 0);
	a.Drive(60, 0, 0, 1.0f);
	uint64_t first = tal_world_get_state_hash(a.scene.world);
	float speed = a.Speed();
	CHECK(tal_world_restore_state(a.scene.world, snapshot.data(), snapshot.size()) == 1);
	a.Drive(60, 1.0f, -0.5f, 0);
	a.Drive(60, 0, 0, 1.0f);
	CHECK(tal_world_get_state_hash(a.scene.world) == first);
	CHECK(a.Speed() == speed);
}

TEST_CASE("Vehicle physics", "the automatic gearbox shifts up one gear at a time")
{
	Car car;
	tal_vehicle_state state;
	int gear = 1, skips = 0, drops = 0;
	for (int i = 0; i < 900; ++i)
	{
		car.Drive(1, 1.0f, 0, 0);
		tal_vehicle_get_state(car.vehicle, &state);
		if (state.gear > gear + 1) ++skips;
		if (state.gear < gear) ++drops;
		gear = state.gear;
	}
	CHECK_MSG(drops == 0 && skips == 0, "full throttle on flat ground must never shift back or jump");
	CHECK_MSG(gear >= 3 && car.Speed() > 30.0f, "the car keeps pulling after the first shift");
}
