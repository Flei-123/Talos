// A swept (LinearCast) body that rests on a floor must slide on it like any other,
// and must still not pass through a wall.
#include "TestWorld.h"

namespace {

constexpr float cFriction = 0.5f;
constexpr float cSpeed = 6.0f;

BodyID AddSlidingBox(World &w)
{
	BodyCreationSettings s(new BoxShape(Vec3(0.5f, 0.1f, 0.5f)), RVec3(0, 0.1f, 0), Quat::sIdentity(),
	                       EMotionType::Dynamic, LAYER_MOVING);
	s.mMotionQuality = EMotionQuality::LinearCast;
	s.mFriction = cFriction;
	s.mLinearDamping = 0.0f; s.mAngularDamping = 0.0f;
	s.mAllowSleeping = false;
	return w.mSystem.CreateAndAddBody(s);
}

} // anonymous

TEST_CASE("S11 CCD", "a swept box slides v^2 / (2 mu g) on the floor it rests on")
{
	World w;
	w.AddGround(cFriction);
	BodyID id = AddSlidingBox(w);
	w.Step(10);
	const float from = (float)w.mSystem.TryGetBody(id)->GetPosition().x;
	w.mSystem.TryGetBody(id)->SetLinearVelocity(Vec3(cSpeed, 0, 0));
	w.Step(180);
	const float distance = (float)w.mSystem.TryGetBody(id)->GetPosition().x - from;
	CHECK_NEAR(distance, cSpeed * cSpeed / (2.0f * cFriction * 9.81f), 0.1);
}

TEST_CASE("S11 CCD", "a swept box sliding on the floor still stops at a thin wall")
{
	World w;
	w.AddGround(cFriction);
	BodyCreationSettings wall(new BoxShape(Vec3(0.005f, 1.0f, 2.0f), 0.0f), RVec3(5.0f, 1.0f, 0),
	                          Quat::sIdentity(), EMotionType::Static, LAYER_STATIC);
	w.mSystem.CreateAndAddBody(wall, false);
	BodyID id = AddSlidingBox(w);
	w.Step(10);
	w.mSystem.TryGetBody(id)->SetLinearVelocity(Vec3(200.0f, 0, 0));       // 3.3 m per step, three box lengths
	w.Step(60);
	const Body *box = w.mSystem.TryGetBody(id);
	CHECK_MSG((float)box->GetPosition().x < 5.0f, "the box went through the wall");
	CHECK_MSG(box->GetLinearVelocity().x < 1.0f, "the wall must take the speed, not only hold the box back");
}
