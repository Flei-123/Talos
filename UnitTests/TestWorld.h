// UnitTests/TestWorld.h — gemeinsames Test-Setup (Layer-Filter + World-Helfer)
#pragma once
#include "TestFramework.h"
#include "../Tal/Physics/PhysicsSystem.h"
#include "../Tal/Collision/Shape/ConvexShapes.h"
#include "../Tal/Collision/Shape/SimpleShapes.h"
#include "../Tal/Core/Hash.h"
#include <chrono>

using namespace Talos;

namespace {

enum Layers : ObjectLayer { LAYER_STATIC = 0, LAYER_MOVING = 1 };

class LayerPairFilter final : public ObjectLayerPairFilter
{
public:
	bool ShouldCollide(ObjectLayer a, ObjectLayer b) const override { return a == LAYER_MOVING || b == LAYER_MOVING; }
};
class BPFilter final : public ObjectVsBroadPhaseLayerFilter
{
public:
	bool ShouldCollide(ObjectLayer a, BroadPhaseLayer b) const override
	{ return a == LAYER_MOVING || b == BroadPhaseLayers::DYNAMIC; }
};

struct World
{
	LayerPairFilter mLayerFilter;
	BPFilter mBPFilter;
	PhysicsSystem mSystem;
	JobSystemSingleThreaded mJobs;
	TempAllocatorImpl mTemp { 8 * 1024 * 1024 };
	World(uint inMaxBodies = 4096) { mSystem.Init(inMaxBodies, &mBPFilter, &mLayerFilter); }
	void Step(uint inSteps = 1, float dt = 1.0f / 60.0f)
	{
		for (uint i = 0; i < inSteps; ++i) mSystem.Update(dt, 1, &mTemp, &mJobs);
	}
	BodyID AddGround(float inFriction = 0.6f)
	{
		BodyCreationSettings s(new BoxShape(Vec3(50.0f, 0.5f, 50.0f)), RVec3(0, -0.5f, 0), Quat::sIdentity(), EMotionType::Static, LAYER_STATIC);
		s.mFriction = inFriction;
		return mSystem.CreateAndAddBody(s, false);
	}
	BodyID AddBox(const Vec3 &inHalf, const RVec3 &inPos, float inFriction = 0.6f, const Quat &inRot = Quat::sIdentity())
	{
		BodyCreationSettings s(new BoxShape(inHalf), inPos, inRot, EMotionType::Dynamic, LAYER_MOVING);
		s.mFriction = inFriction;
		s.mLinearDamping = 0.0f; s.mAngularDamping = 0.0f;      // §4.2 Test-Falle
		return mSystem.CreateAndAddBody(s);
	}
	BodyID AddSphere(float inRadius, const RVec3 &inPos)
	{
		BodyCreationSettings s(new SphereShape(inRadius), inPos, Quat::sIdentity(), EMotionType::Dynamic, LAYER_MOVING);
		s.mLinearDamping = 0.0f; s.mAngularDamping = 0.0f;
		return mSystem.CreateAndAddBody(s);
	}
};

} // anonymous
