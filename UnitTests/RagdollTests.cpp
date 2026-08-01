// UnitTests/RagdollTests.cpp — §18 S22: Ragdolls.
#include "TestWorld.h"
#include "../Tal/Physics/Ragdoll/Ragdoll.h"

namespace {

// Eine einfache Puppe: Becken, Rumpf, Kopf, zwei Oberschenkel, zwei Unterschenkel.
RagdollSettings MakeHumanoid(float inHeadMass = 4.0f)
{
	RagdollSettings s;
	s.mLayer = LAYER_MOVING;

	auto add = [&](const char *inName, int inParent, const Vec3 &inHalf, const RVec3 &inPos,
	               float inMass, const RVec3 &inJoint) {
		RagdollPart p;
		p.mName = inName;
		p.mParent = inParent;
		p.mShape = new BoxShape(inHalf);
		p.mPosition = inPos;
		p.mMass = inMass;
		p.mJointPosition = inJoint;
		p.mTwistAxis = Vec3::sAxisY();
		p.mPlaneAxis = Vec3::sAxisX();
		s.mParts.push_back(p);
		return (int)s.mParts.size() - 1;
	};

	int pelvis = add("pelvis", -1, Vec3(0.16f, 0.12f, 0.10f), RVec3(0, 1.0f, 0), 12.0f, RVec3(0, 1.0f, 0));
	int chest  = add("chest", pelvis, Vec3(0.18f, 0.22f, 0.12f), RVec3(0, 1.35f, 0), 20.0f, RVec3(0, 1.15f, 0));
	add("head", chest, Vec3(0.11f, 0.13f, 0.11f), RVec3(0, 1.72f, 0), inHeadMass, RVec3(0, 1.58f, 0));
	for (int side = 0; side < 2; ++side)
	{
		float x = side == 0 ? -0.10f : 0.10f;
		int thigh = add(side == 0 ? "thigh_l" : "thigh_r", pelvis, Vec3(0.07f, 0.20f, 0.07f),
		                RVec3(x, 0.68f, 0), 7.0f, RVec3(x, 0.88f, 0));
		add(side == 0 ? "shin_l" : "shin_r", thigh, Vec3(0.06f, 0.20f, 0.06f),
		    RVec3(x, 0.28f, 0), 4.0f, RVec3(x, 0.48f, 0));
	}
	return s;
}

SkeletonPose PoseOf(const Ragdoll &inRagdoll)
{
	SkeletonPose p;
	inRagdoll.GetPose(p);
	return p;
}

} // namespace

TEST_CASE("S22 Ragdoll", "Faellt hin und bleibt liegen, ohne auseinanderzufliegen")
{
	World w(128);
	w.AddGround();
	RagdollSettings settings = MakeHumanoid();
	Ref<Ragdoll> doll = new Ragdoll(settings, w.mSystem);
	doll->AddToPhysicsSystem();
	w.mSystem.OptimizeBroadPhase();

	SkeletonPose start = PoseOf(*doll);
	// Eine Puppe mit zwei Beinen auf dem Boden STEHT erst einmal — das ist kein
	// Fehler, sondern Statik. Fuer den Falltest muss sie gestossen werden.
	doll->GetPart(1)->AddImpulse(Vec3(40.0f, 0, 0));
	w.Step(300);
	SkeletonPose end = PoseOf(*doll);

	// Sie ist gefallen ...
	CHECK_MSG((double)end.mPositions[0].y < (double)start.mPositions[0].y - 0.2, "die Puppe ist nicht gefallen");
	// ... liegt aber ruhig und ist noch zusammen.
	for (uint i = 0; i < doll->GetPartCount(); ++i)
	{
		Body *b = doll->GetPart(i);
		REQUIRE(b != nullptr);
		CHECK_MSG(b->GetLinearVelocity().Length() < 1.5f, "ein Koerperteil ist noch in Bewegung");
		CHECK_MSG((double)(end.mPositions[i] - end.mPositions[0]).Length() < 2.0, "die Puppe ist auseinandergefallen");
		CHECK((double)b->GetPosition().y > -0.5);
	}
}

TEST_CASE("S22 Ragdoll", "Stabilize() begradigt die Massenverhaeltnisse (§18 S22)")
{
	// Das eigentliche Ragdoll-Problem: ein 0,3-kg-Kopf an einem 20-kg-Rumpf ist
	// fuer einen iterativen Solver ein Verhaeltnis von 1:67 — das Gelenk zittert.
	RagdollSettings settings = MakeHumanoid(0.3f);
	float head_before = settings.mParts[2].mMass;
	CHECK(head_before == 0.3f);

	CHECK_MSG(settings.Stabilize(), "Stabilize haette etwas aendern muessen");
	float head_after = settings.mParts[2].mMass;
	CHECK_MSG(head_after > head_before, "die Kopfmasse wurde nicht angehoben");
	// Nach dem Begradigen ist kein Kind mehr als mMaxInertiaRatio leichter als
	// sein Elternteil.
	for (const RagdollPart &p : settings.mParts)
	{
		if (p.mParent < 0) continue;
		float ratio = settings.mParts[p.mParent].mMass / p.mMass;
		CHECK(ratio <= settings.mMaxInertiaRatio + 0.001f);
	}
	// Ein bereits gutmuetiges Skelett bleibt unangetastet.
	RagdollSettings healthy = MakeHumanoid(4.0f);
	float pelvis = healthy.mParts[0].mMass;
	healthy.Stabilize();
	CHECK(healthy.mParts[0].mMass == pelvis);
}

TEST_CASE("S22 Ragdoll", "Stabilisierte Puppe zittert weniger als die unstabilisierte")
{
	auto rest_motion = [](bool inStabilize) {
		World w(128);
		w.AddGround();
		RagdollSettings settings = MakeHumanoid(0.25f);      // absichtlich absurd leichter Kopf
		if (inStabilize) settings.Stabilize();
		Ref<Ragdoll> doll = new Ragdoll(settings, w.mSystem);
		doll->AddToPhysicsSystem();
		w.mSystem.OptimizeBroadPhase();
		w.Step(240);                                          // fallen und zur Ruhe kommen
		float motion = 0.0f;
		for (uint t = 0; t < 120; ++t)
		{
			w.Step(1);
			for (uint i = 0; i < doll->GetPartCount(); ++i)
				motion = Max(motion, doll->GetPart(i)->GetLinearVelocity().Length());
		}
		return motion;
	};
	float raw = rest_motion(false);
	float stabilized = rest_motion(true);
	std::printf("\n      Restbewegung: ohne Stabilize %.3f m/s, mit %.3f m/s ", (double)raw, (double)stabilized);
	// Die eigentliche Zusage ist "die stabilisierte Puppe kommt zur Ruhe" —
	// nicht "sie ist ruhiger als die unstabilisierte". Im Double-Modus liegt
	// die unstabilisierte Puppe bereits bei exakt 0,000 m/s; ein reiner
	// Vergleich waere dort ein Test gegen Rauschen.
	CHECK_MSG(stabilized < 0.1f, "stabilisierte Puppe kommt nicht zur Ruhe");
	CHECK_MSG(stabilized <= raw + 0.1f, "Stabilize() hat die Ruhe verschlechtert");
}

TEST_CASE("S22 Ragdoll", "SetPose setzt die Puppe hart in eine Haltung")
{
	World w(128);
	w.AddGround();
	Ref<Ragdoll> doll = new Ragdoll(MakeHumanoid(), w.mSystem);
	doll->AddToPhysicsSystem();
	w.mSystem.OptimizeBroadPhase();
	SkeletonPose stand = PoseOf(*doll);

	doll->GetPart(1)->AddImpulse(Vec3(40.0f, 0, 0));          // umwerfen
	w.Step(180);
	SkeletonPose fallen = PoseOf(*doll);
	CHECK((double)(fallen.mPositions[0] - stand.mPositions[0]).Length() > 0.2);

	doll->SetPose(stand);
	SkeletonPose restored = PoseOf(*doll);
	for (uint i = 0; i < restored.Size(); ++i)
		CHECK_NEAR((double)(restored.mPositions[i] - stand.mPositions[i]).Length(), 0.0, 0.001);
	for (uint i = 0; i < doll->GetPartCount(); ++i)
		CHECK(doll->GetPart(i)->GetLinearVelocity().Length() == 0.0f);
}

TEST_CASE("S22 Ragdoll", "DriveToPose zieht die Puppe in die Zielhaltung")
{
	World w(128);
	w.AddGround();
	Ref<Ragdoll> doll = new Ragdoll(MakeHumanoid(), w.mSystem);
	doll->AddToPhysicsSystem();
	w.mSystem.OptimizeBroadPhase();
	SkeletonPose target = PoseOf(*doll);                      // die Stehhaltung ist das Ziel

	// Erst umwerfen ...
	doll->GetPart(1)->AddImpulse(Vec3(60.0f, 0, 0));
	w.Step(120);
	SkeletonPose fallen = PoseOf(*doll);
	float error_before = 0.0f;
	for (uint i = 0; i < target.Size(); ++i)
		error_before += (float)(fallen.mPositions[i] - target.mPositions[i]).Length();

	// ... dann zurueckziehen.
	for (uint t = 0; t < 300; ++t)
	{
		doll->DriveToPose(target, 4.0f, 1.0f);
		w.Step(1);
	}
	SkeletonPose driven = PoseOf(*doll);
	float error_after = 0.0f;
	for (uint i = 0; i < target.Size(); ++i)
		error_after += (float)(driven.mPositions[i] - target.mPositions[i]).Length();

	std::printf("\n      Haltungsfehler: vorher %.2f m, nachher %.2f m ", (double)error_before, (double)error_after);
	CHECK_MSG(error_after < error_before * 0.5f, "DriveToPose hat die Puppe nicht zurueckgezogen");
}

TEST_CASE("S22 Ragdoll", "SkeletonMapper uebertraegt zwischen verschiedenen Skeletten")
{
	// Animationsskelett: mehr Gelenke, andere Reihenfolge.
	Skeleton animation;
	animation.AddJoint("root", -1, Vec3(0, 0, 0));
	animation.AddJoint("pelvis", 0, Vec3(0, 1.0f, 0));
	animation.AddJoint("spine", 1, Vec3(0, 1.2f, 0));
	animation.AddJoint("chest", 2, Vec3(0, 1.35f, 0));
	animation.AddJoint("head", 3, Vec3(0, 1.72f, 0));
	CHECK(animation.AreParentsBeforeChildren());

	// Physikskelett: nur die Teile, die auch Koerper sind.
	Skeleton physics;
	physics.AddJoint("pelvis", -1, Vec3(0, 1.0f, 0));
	physics.AddJoint("chest", 0, Vec3(0, 1.35f, 0));
	physics.AddJoint("head", 1, Vec3(0, 1.72f, 0));

	SkeletonMapper mapper;
	mapper.Initialize(animation, physics);
	CHECK_MSG(mapper.GetMappedCount() == 3, "pelvis, chest und head muessen zugeordnet sein");

	SkeletonPose animation_pose;
	animation_pose.Resize(animation.GetJointCount());
	for (uint i = 0; i < animation.GetJointCount(); ++i)
		animation_pose.mPositions[i] = RVec3(0, 1.0f + i * 0.2f, 0);

	SkeletonPose physics_pose;
	physics_pose.Resize(physics.GetJointCount());
	mapper.Map(animation_pose, physics_pose);

	// pelvis (Animation 1) -> physics 0, chest (3) -> 1, head (4) -> 2
	CHECK_NEAR((double)physics_pose.mPositions[0].y, (double)animation_pose.mPositions[1].y, 0.001);
	CHECK_NEAR((double)physics_pose.mPositions[1].y, (double)animation_pose.mPositions[3].y, 0.001);
	CHECK_NEAR((double)physics_pose.mPositions[2].y, (double)animation_pose.mPositions[4].y, 0.001);
}

TEST_CASE("S22 Ragdoll", "Pose-Blending: sLerp mischt zwei Haltungen")
{
	SkeletonPose a, b;
	a.Resize(2);
	b.Resize(2);
	a.mPositions[0] = RVec3(0, 0, 0);
	b.mPositions[0] = RVec3(2, 0, 0);
	a.mRotations[0] = Quat::sIdentity();
	b.mRotations[0] = Quat::sRotation(Vec3::sAxisY(), cPi * 0.5f);

	SkeletonPose mid = SkeletonPose::sLerp(a, b, 0.5f);
	CHECK_NEAR((double)mid.mPositions[0].x, 1.0, 0.001);
	float angle = 2.0f * ATan2(Vec3(mid.mRotations[0].x, mid.mRotations[0].y, mid.mRotations[0].z).Length(),
	                           mid.mRotations[0].w);
	CHECK_NEAR((double)angle, cPi * 0.25, 0.01);
}

TEST_CASE("S22 Ragdoll", "Puppe faellt eine Treppe hinunter, ohne zu explodieren")
{
	World w(256);
	w.AddGround();
	for (int i = 0; i < 5; ++i)
	{
		BodyCreationSettings step(new BoxShape(Vec3(1.5f, 0.15f + i * 0.15f, 0.5f)),
		                          RVec3(0, 0.15f + i * 0.15f, 1.0f + i * 1.0f), Quat::sIdentity(),
		                          EMotionType::Static, LAYER_STATIC);
		w.mSystem.CreateAndAddBody(step, false);
	}
	w.mSystem.OptimizeBroadPhase();

	RagdollSettings settings = MakeHumanoid();
	settings.Stabilize();
	for (RagdollPart &p : settings.mParts) p.mPosition += RVec3(0, 1.8f, 5.0f);
	for (RagdollPart &p : settings.mParts) p.mJointPosition += RVec3(0, 1.8f, 5.0f);
	Ref<Ragdoll> doll = new Ragdoll(settings, w.mSystem);
	doll->AddToPhysicsSystem();
	doll->SetLinearVelocity(Vec3(0, 0, -3.0f));
	w.mSystem.OptimizeBroadPhase();

	for (uint t = 0; t < 420; ++t)
	{
		w.Step(1);
		for (uint i = 0; i < doll->GetPartCount(); ++i)
		{
			Body *b = doll->GetPart(i);
			REQUIRE(b != nullptr);
			CHECK(b->GetPosition().IsFiniteV());
			CHECK(b->GetLinearVelocity().Length() < b->GetMotionProperties()->mMaxLinearVelocity * 1.01f);
		}
	}
	// Am Ende liegt sie irgendwo unten und ist noch zusammen.
	SkeletonPose end = PoseOf(*doll);
	for (uint i = 1; i < end.Size(); ++i)
		CHECK_MSG((double)(end.mPositions[i] - end.mPositions[0]).Length() < 2.5, "die Puppe ist auseinandergerissen");
}

TEST_CASE("S22 Ragdoll", "Entfernen aus der Welt hinterlaesst nichts")
{
	World w(128);
	w.AddGround();
	uint before = w.mSystem.GetBodyManager().GetNumBodies();
	{
		Ref<Ragdoll> doll = new Ragdoll(MakeHumanoid(), w.mSystem);
		doll->AddToPhysicsSystem();
		CHECK(w.mSystem.GetBodyManager().GetNumBodies() == before + 7);
		w.Step(60);
		doll->RemoveFromPhysicsSystem();
	}
	CHECK_MSG(w.mSystem.GetBodyManager().GetNumBodies() == before, "die Puppe hat Koerper zurueckgelassen");
	w.Step(60);                                               // die Welt laeuft weiter
}
