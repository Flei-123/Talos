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

namespace {

struct Landing final : ContactListener
{
	explicit Landing(BodyID inBody) : mBody(inBody) {}
	void OnContactAdded(const Body &b1, const Body &b2, const ContactManifold &m, ContactSettings &) override
	{
		if (mNumAdded++ > 0) return;
		mUp = b1.GetID() == mBody ? -m.mWorldSpaceNormal.y : m.mWorldSpaceNormal.y;
		mHeight = m.mNumPoints > 0 ? (float)(m.mBaseOffset.y) + m.mPoints[0].mPosition1.y : 1.0e9f;
	}
	BodyID mBody;
	int    mNumAdded = 0;
	float  mUp = 0.0f, mHeight = 0.0f;
};

} // anonymous

TEST_CASE("S11 CCD", "the listener hears a fast landing in the step that stops it")
{
	for (float speed : { 5.0f, 20.0f, 60.0f })
	{
		World w;
		w.AddGround(cFriction);
		BodyID id = AddSlidingBox(w);
		w.mSystem.SetPosition(id, RVec3(0, 4.0f, 0), Quat::sIdentity());
		w.mSystem.TryGetBody(id)->SetLinearVelocity(Vec3(0, -speed, 0));
		Landing landing(id);
		w.mSystem.SetContactListener(&landing);
		for (int i = 0; i < 120 && w.mSystem.TryGetBody(id)->GetLinearVelocity().y < -0.7f * speed; ++i) w.Step(1);
		CHECK_MSG(landing.mNumAdded == 1, "one landing is one contact");
		CHECK_NEAR(landing.mUp, 1.0f, 0.01);
		CHECK_NEAR(landing.mHeight, 0.0f, 0.15);
		w.mSystem.SetContactListener(nullptr);
	}
}
