// §18 S9 — Cone, SwingTwist, SixDOF, Path, RackAndPinion, Gear, Pulley
// Abnahme S9: Ragdoll mit SwingTwist-Gelenken haelt Pose, zappelt nicht.
#include "TestWorld.h"
#include "../Tal/Physics/Constraints/AdvancedConstraints.h"

namespace {

BodyID AddAnchorA(World &w, const RVec3 &inPos)
{
	BodyCreationSettings s(new BoxShape(Vec3(0.05f, 0.05f, 0.05f)), inPos, Quat::sIdentity(), EMotionType::Static, LAYER_STATIC);
	s.mIsSensor = true;
	return w.mSystem.CreateAndAddBody(s, false);
}
// Freier Koerper, der nur ueber Gelenke gehalten wird (kein Kontakt).
BodyID AddFree(World &w, const Vec3 &inHalf, const RVec3 &inPos, bool inSensor = true, float inDamping = 0.0f)
{
	BodyCreationSettings s(new BoxShape(inHalf), inPos, Quat::sIdentity(), EMotionType::Dynamic, LAYER_MOVING);
	s.mLinearDamping = inDamping; s.mAngularDamping = inDamping; s.mIsSensor = inSensor;
	return w.mSystem.CreateAndAddBody(s);
}

} // anonymous

// ---------------------------------------------------------------- Cone
TEST_CASE("S9 Constraints", "ConeConstraint begrenzt den Kegel-Halbwinkel")
{
	World w;
	w.mSystem.GetPhysicsSettings().mAllowSleeping = false;
	BodyID a = AddAnchorA(w, RVec3(0, 5, 0));
	BodyID b = AddFree(w, Vec3(0.1f, 0.1f, 0.5f), RVec3(0, 5, 0.5f));

	ConeConstraintSettings s;
	s.mSpace = EConstraintSpace::WorldSpace;
	s.mPoint1 = s.mPoint2 = RVec3(0, 5, 0);
	s.mTwistAxis1 = s.mTwistAxis2 = Vec3::sAxisZ();
	s.mHalfConeAngle = DegToRad(20.0f);
	ConeConstraint *c = new ConeConstraint(*w.mSystem.TryGetBody(a), *w.mSystem.TryGetBody(b), s);
	w.mSystem.AddConstraint(c);

	w.Step(900);
	float ang = RadToDeg(c->GetCurrentAngle());
	CHECK_MSG(ang < 21.0f, "der Kegel-Halbwinkel muss halten");
	CHECK_MSG(ang > 18.0f, "der Arm muss bis an den Kegelrand fallen");
	std::printf("\n      Kegelwinkel %.3f Grad (Limit 20) ", (double)ang);
}

// ---------------------------------------------------------------- SwingTwist
TEST_CASE("S9 Constraints", "SwingTwistConstraint: Swing- und Twist-Limit halten")
{
	World w;
	w.mSystem.GetPhysicsSettings().mAllowSleeping = false;
	BodyID a = AddAnchorA(w, RVec3(0, 5, 0));
	BodyID b = AddFree(w, Vec3(0.5f, 0.1f, 0.1f), RVec3(0.5f, 5, 0));

	SwingTwistConstraintSettings s;
	s.mSpace = EConstraintSpace::WorldSpace;
	s.mPoint1 = s.mPoint2 = RVec3(0, 5, 0);
	s.mTwistAxis1 = s.mTwistAxis2 = Vec3::sAxisX();
	s.mPlaneAxis1 = s.mPlaneAxis2 = Vec3::sAxisY();
	s.mSwingType = ESwingType::Cone;
	s.mNormalHalfConeAngle = DegToRad(25.0f);
	s.mPlaneHalfConeAngle = DegToRad(25.0f);
	s.mTwistMinAngle = DegToRad(-10.0f);
	s.mTwistMaxAngle = DegToRad(10.0f);
	SwingTwistConstraint *c = new SwingTwistConstraint(*w.mSystem.TryGetBody(a), *w.mSystem.TryGetBody(b), s);
	w.mSystem.AddConstraint(c);

	// kraeftiger Twist-Anstoss: das Twist-Limit muss ihn abfangen
	w.mSystem.TryGetBody(b)->SetAngularVelocity(Vec3(20.0f, 0, 0));
	w.Step(600);
	float twist = RadToDeg(c->GetTwistAngle());
	float sy = RadToDeg(c->GetSwingYAngle()), sz = RadToDeg(c->GetSwingZAngle());
	float swing = Sqrt(sy * sy + sz * sz);
	CHECK_MSG(Abs(twist) < 12.0f, "das Twist-Limit muss halten");
	CHECK_MSG(swing < 28.0f, "das Swing-Limit muss halten");
	std::printf("\n      Twist %.3f Grad (Limit +-10), Swing %.3f Grad (Limit 25) ", (double)twist, (double)swing);
}

// ---------------------------------------------------------------- Abnahme S9
TEST_CASE("S9 Constraints", "Ragdoll mit SwingTwist-Gelenken haelt Pose und zappelt nicht")
{
	// Sehr einfaches Skelett: Becken - Torso - Kopf und zwei Arme.
	World w;
	w.mSystem.GetPhysicsSettings().mAllowSleeping = false;
	struct Part { BodyID mID; RVec3 mStart; };
	std::vector<Part> parts;

	// Ragdoll-Glieder mit realistischer Daempfung — ein voellig ungedaempftes
	// Pendel schwingt sonst ewig weiter und "zappelt" per Definition.
	const float damp = 0.5f;
	BodyID pelvis = AddFree(w, Vec3(0.18f, 0.12f, 0.10f), RVec3(0, 5.00f, 0), true, damp);
	BodyID torso  = AddFree(w, Vec3(0.20f, 0.22f, 0.12f), RVec3(0, 5.36f, 0), true, damp);
	BodyID head   = AddFree(w, Vec3(0.11f, 0.13f, 0.11f), RVec3(0, 5.72f, 0), true, damp);
	BodyID armL   = AddFree(w, Vec3(0.22f, 0.07f, 0.07f), RVec3(-0.44f, 5.52f, 0), true, damp);
	BodyID armR   = AddFree(w, Vec3(0.22f, 0.07f, 0.07f), RVec3(0.44f, 5.52f, 0), true, damp);
	BodyID anchor = AddAnchorA(w, RVec3(0, 5.85f, 0));

	// AM KOPF aufhaengen, nicht am Becken: am Becken aufgehaengt waere der Ragdoll
	// ein inverses Pendel und wuerde sich zwangslaeufig ueberschlagen.
	{
		PointConstraintSettings ps;
		ps.mSpace = EConstraintSpace::WorldSpace;
		ps.mPoint1 = ps.mPoint2 = RVec3(0, 5.85f, 0);
		w.mSystem.AddConstraint(new PointConstraint(*w.mSystem.TryGetBody(anchor), *w.mSystem.TryGetBody(head), ps));
	}
	auto Joint = [&](BodyID p, BodyID c, const RVec3 &pos, const Vec3 &twist, const Vec3 &plane,
	                 float swing_deg, float twist_deg)
	{
		SwingTwistConstraintSettings s;
		s.mSpace = EConstraintSpace::WorldSpace;
		s.mPoint1 = s.mPoint2 = pos;
		s.mTwistAxis1 = s.mTwistAxis2 = twist;
		s.mPlaneAxis1 = s.mPlaneAxis2 = plane;
		s.mSwingType = ESwingType::Cone;
		s.mNormalHalfConeAngle = DegToRad(swing_deg);
		s.mPlaneHalfConeAngle = DegToRad(swing_deg);
		s.mTwistMinAngle = DegToRad(-twist_deg);
		s.mTwistMaxAngle = DegToRad(twist_deg);
		w.mSystem.AddConstraint(new SwingTwistConstraint(*w.mSystem.TryGetBody(p), *w.mSystem.TryGetBody(c), s));
	};
	Joint(pelvis, torso, RVec3(0, 5.16f, 0), Vec3::sAxisY(), Vec3::sAxisX(), 15.0f, 20.0f);
	Joint(torso, head,   RVec3(0, 5.60f, 0), Vec3::sAxisY(), Vec3::sAxisX(), 25.0f, 40.0f);
	Joint(torso, armL,   RVec3(-0.22f, 5.52f, 0), Vec3::sAxisX(), Vec3::sAxisY(), 45.0f, 30.0f);
	Joint(torso, armR,   RVec3(0.22f, 5.52f, 0), Vec3::sAxisX(), Vec3::sAxisY(), 45.0f, 30.0f);

	parts.push_back({ pelvis, RVec3(0, 5.00f, 0) });
	parts.push_back({ torso,  RVec3(0, 5.36f, 0) });
	parts.push_back({ head,   RVec3(0, 5.72f, 0) });
	parts.push_back({ armL,   RVec3(-0.44f, 5.52f, 0) });
	parts.push_back({ armR,   RVec3(0.44f, 5.52f, 0) });

	w.Step(900);                                     // 15 s einschwingen
	// Pose merken, dann weitere 5 s: es darf nichts mehr zappeln.
	std::vector<Vec3> pose;
	for (const Part &p : parts) pose.push_back(ToVec3(w.mSystem.TryGetBody(p.mID)->GetPosition()));

	float max_jitter = 0.0f, max_v = 0.0f;
	for (int t = 0; t < 300; ++t)
	{
		w.Step(1);
		for (size_t i = 0; i < parts.size(); ++i)
		{
			const Body *b = w.mSystem.TryGetBody(parts[i].mID);
			max_jitter = Max(max_jitter, (ToVec3(b->GetPosition()) - pose[i]).Length());
			max_v = Max(max_v, b->GetLinearVelocity().Length());
		}
	}
	// Gelenke duerfen sich nicht aufloesen
	float worst_joint = 0.0f;
	for (size_t i = 0; i < parts.size(); ++i)
	{
		const Body *b = w.mSystem.TryGetBody(parts[i].mID);
		worst_joint = Max(worst_joint, Abs((float)b->GetPosition().y - (float)parts[i].mStart.y));
	}
	CHECK_MSG(max_jitter < 0.01f, "die Pose darf nach dem Einschwingen nicht mehr zappeln");
	CHECK_MSG(max_v < 0.05f, "der Ragdoll muss zur Ruhe kommen");
	CHECK_MSG(worst_joint < 0.30f, "kein Gelenk darf sich aufloesen");
	// Gelenkabstaende muessen erhalten bleiben (Kopf-Torso, Torso-Becken)
	float d_ht = (ToVec3(w.mSystem.TryGetBody(head)->GetPosition()) - ToVec3(w.mSystem.TryGetBody(torso)->GetPosition())).Length();
	float d_tp = (ToVec3(w.mSystem.TryGetBody(torso)->GetPosition()) - ToVec3(w.mSystem.TryGetBody(pelvis)->GetPosition())).Length();
	CHECK_NEAR(d_ht, 0.36f, 0.01);
	CHECK_NEAR(d_tp, 0.36f, 0.01);
	std::printf("\n      5 Teile, 5 Gelenke: Zappeln %.5f m, |v|max %.5f m/s, groesster Versatz %.4f m ",
		(double)max_jitter, (double)max_v, (double)worst_joint);
}

// ---------------------------------------------------------------- SixDOF
TEST_CASE("S9 Constraints", "SixDOFConstraint: Fixed/Limited/Free pro Achse")
{
	World w;
	w.mSystem.GetPhysicsSettings().mAllowSleeping = false;
	BodyID a = AddAnchorA(w, RVec3(0, 5, 0));
	BodyID b = AddFree(w, Vec3(0.2f, 0.2f, 0.2f), RVec3(0, 5, 0));

	SixDOFConstraintSettings s;
	s.mSpace = EConstraintSpace::WorldSpace;
	s.mPosition1 = s.mPosition2 = RVec3(0, 5, 0);
	s.MakeFixedAxis(ESixDOFAxis::TranslationX);
	s.MakeFixedAxis(ESixDOFAxis::TranslationZ);
	s.SetLimitedAxis(ESixDOFAxis::TranslationY, -0.5f, 0.5f);
	s.MakeFixedAxis(ESixDOFAxis::RotationX);
	s.MakeFixedAxis(ESixDOFAxis::RotationY);
	s.MakeFixedAxis(ESixDOFAxis::RotationZ);
	SixDOFConstraint *c = new SixDOFConstraint(*w.mSystem.TryGetBody(a), *w.mSystem.TryGetBody(b), s);
	w.mSystem.AddConstraint(c);

	w.Step(600);
	const Body *bb = w.mSystem.TryGetBody(b);
	CHECK_NEAR((float)bb->GetPosition().x, 0.0f, 0.005);
	CHECK_NEAR((float)bb->GetPosition().z, 0.0f, 0.005);
	CHECK_NEAR((float)bb->GetPosition().y, 4.5f, 0.02);     // faellt bis ans untere Limit
	CHECK_NEAR(bb->GetRotation().GetAxisY().y, 1.0f, 0.01); // Rotation gesperrt
	std::printf("\n      Pos (%.4f, %.4f, %.4f), Limit y=-0.5 ",
		(double)bb->GetPosition().x, (double)bb->GetPosition().y, (double)bb->GetPosition().z);
}

TEST_CASE("S9 Constraints", "SixDOFConstraint: Positions-Motor auf einer Achse")
{
	World w;
	w.mSystem.GetPhysicsSettings().mAllowSleeping = false;
	BodyID a = AddAnchorA(w, RVec3(0, 5, 0));
	BodyID b = AddFree(w, Vec3(0.2f, 0.2f, 0.2f), RVec3(0, 5, 0));

	SixDOFConstraintSettings s;
	s.mSpace = EConstraintSpace::WorldSpace;
	s.mPosition1 = s.mPosition2 = RVec3(0, 5, 0);
	s.MakeFixedAxis(ESixDOFAxis::TranslationY);
	s.MakeFixedAxis(ESixDOFAxis::TranslationZ);
	s.MakeFixedAxis(ESixDOFAxis::RotationX);
	s.MakeFixedAxis(ESixDOFAxis::RotationY);
	s.MakeFixedAxis(ESixDOFAxis::RotationZ);
	s.mMotorSettings[(uint)ESixDOFAxis::TranslationX].mState = EMotorState::Position;
	s.mMotorSettings[(uint)ESixDOFAxis::TranslationX].mTargetPosition = 1.5f;
	s.mMotorSettings[(uint)ESixDOFAxis::TranslationX].SetForceLimit(50000.0f);
	SixDOFConstraint *c = new SixDOFConstraint(*w.mSystem.TryGetBody(a), *w.mSystem.TryGetBody(b), s);
	w.mSystem.AddConstraint(c);

	w.Step(300);
	CHECK_NEAR(c->GetPosition(ESixDOFAxis::TranslationX), 1.5f, 0.05);
	std::printf("\n      Motor X: %.4f m (Ziel 1.5) ", (double)c->GetPosition(ESixDOFAxis::TranslationX));
}

// ---------------------------------------------------------------- Gear
TEST_CASE("S9 Constraints", "GearConstraint koppelt zwei Hinges ueber das Verhaeltnis")
{
	World w;
	w.mSystem.GetPhysicsSettings().mAllowSleeping = false;
	BodyID a1 = AddAnchorA(w, RVec3(-1, 5, 0));
	BodyID a2 = AddAnchorA(w, RVec3(1, 5, 0));
	BodyID g1 = AddFree(w, Vec3(0.1f, 0.4f, 0.4f), RVec3(-1, 5, 0));
	BodyID g2 = AddFree(w, Vec3(0.1f, 0.4f, 0.4f), RVec3(1, 5, 0));

	auto MakeHinge = [&](BodyID anchor, BodyID body, const RVec3 &pos, float motor_vel) {
		HingeConstraintSettings hs;
		hs.mSpace = EConstraintSpace::WorldSpace;
		hs.mPoint1 = hs.mPoint2 = pos;
		hs.mHingeAxis1 = hs.mHingeAxis2 = Vec3::sAxisX();
		hs.mNormalAxis1 = hs.mNormalAxis2 = Vec3::sAxisY();
		if (motor_vel != 0.0f)
		{
			hs.mMotorSettings.mState = EMotorState::Velocity;
			hs.mMotorSettings.mTargetVelocity = motor_vel;
			hs.mMotorSettings.SetTorqueLimit(10000.0f);
		}
		HingeConstraint *h = new HingeConstraint(*w.mSystem.TryGetBody(anchor), *w.mSystem.TryGetBody(body), hs);
		w.mSystem.AddConstraint(h);
		return h;
	};
	MakeHinge(a1, g1, RVec3(-1, 5, 0), 2.0f);
	MakeHinge(a2, g2, RVec3(1, 5, 0), 0.0f);

	GearConstraintSettings gs;
	gs.mSpace = EConstraintSpace::WorldSpace;
	gs.mHingeAxis1 = gs.mHingeAxis2 = Vec3::sAxisX();
	gs.SetRatio(20, 10);                     // Zahnrad 1 hat 20, Zahnrad 2 hat 10 Zaehne -> ratio 0.5
	w.mSystem.AddConstraint(new GearConstraint(*w.mSystem.TryGetBody(g1), *w.mSystem.TryGetBody(g2), gs));

	w.Step(240);
	float w1 = w.mSystem.TryGetBody(g1)->GetAngularVelocity().Dot(Vec3::sAxisX());
	float w2 = w.mSystem.TryGetBody(g2)->GetAngularVelocity().Dot(Vec3::sAxisX());
	// Kopplung: w1 + ratio * w2 = 0  ->  w2 = -w1 / ratio
	CHECK_NEAR(w1, 2.0f, 0.05);
	CHECK_NEAR(w2, -w1 / 0.5f, 0.1);
	std::printf("\n      w1=%.4f, w2=%.4f (erwartet %.4f) ", (double)w1, (double)w2, (double)(-w1 / 0.5f));
}

// ---------------------------------------------------------------- RackAndPinion
TEST_CASE("S9 Constraints", "RackAndPinionConstraint koppelt Drehung und Verschiebung")
{
	World w;
	w.mSystem.GetPhysicsSettings().mAllowSleeping = false;
	BodyID a1 = AddAnchorA(w, RVec3(0, 5, 0));
	BodyID a2 = AddAnchorA(w, RVec3(0, 4, 0));
	BodyID pinion = AddFree(w, Vec3(0.1f, 0.3f, 0.3f), RVec3(0, 5, 0));
	BodyID rack = AddFree(w, Vec3(1.0f, 0.1f, 0.1f), RVec3(0, 4, 0));

	HingeConstraintSettings hs;
	hs.mSpace = EConstraintSpace::WorldSpace;
	hs.mPoint1 = hs.mPoint2 = RVec3(0, 5, 0);
	hs.mHingeAxis1 = hs.mHingeAxis2 = Vec3::sAxisX();
	hs.mNormalAxis1 = hs.mNormalAxis2 = Vec3::sAxisY();
	hs.mMotorSettings.mState = EMotorState::Velocity;
	hs.mMotorSettings.mTargetVelocity = 1.0f;
	hs.mMotorSettings.SetTorqueLimit(10000.0f);
	w.mSystem.AddConstraint(new HingeConstraint(*w.mSystem.TryGetBody(a1), *w.mSystem.TryGetBody(pinion), hs));

	SliderConstraintSettings ss;
	ss.mSpace = EConstraintSpace::WorldSpace;
	ss.mAutoDetectPoint = false;
	ss.mPoint1 = ss.mPoint2 = RVec3(0, 4, 0);
	ss.mSliderAxis1 = ss.mSliderAxis2 = Vec3::sAxisZ();
	ss.mNormalAxis1 = ss.mNormalAxis2 = Vec3::sAxisY();
	w.mSystem.AddConstraint(new SliderConstraint(*w.mSystem.TryGetBody(a2), *w.mSystem.TryGetBody(rack), ss));

	RackAndPinionConstraintSettings rs;
	rs.mSpace = EConstraintSpace::WorldSpace;
	rs.mHingeAxis = Vec3::sAxisX();
	rs.mSliderAxis = Vec3::sAxisZ();
	rs.mRatio = 4.0f;                        // 4 rad Drehung pro Meter Weg
	w.mSystem.AddConstraint(new RackAndPinionConstraint(*w.mSystem.TryGetBody(pinion), *w.mSystem.TryGetBody(rack), rs));

	w.Step(240);
	float wp = w.mSystem.TryGetBody(pinion)->GetAngularVelocity().Dot(Vec3::sAxisX());
	float vr = w.mSystem.TryGetBody(rack)->GetLinearVelocity().Dot(Vec3::sAxisZ());
	CHECK_NEAR(wp, 1.0f, 0.05);
	CHECK_NEAR(vr, wp / 4.0f, 0.02);
	std::printf("\n      w_pinion=%.4f rad/s, v_rack=%.4f m/s (erwartet %.4f) ", (double)wp, (double)vr, (double)(wp / 4.0f));
}

// ---------------------------------------------------------------- Pulley
TEST_CASE("S9 Constraints", "PulleyConstraint: Seil ueber zwei Fixpunkte")
{
	World w;
	w.mSystem.GetPhysicsSettings().mAllowSleeping = false;
	// Zwei gleich schwere Gewichte an einem Seil -> beide bleiben stehen.
	BodyID b1 = AddFree(w, Vec3(0.2f, 0.2f, 0.2f), RVec3(-2, 4, 0));
	BodyID b2 = AddFree(w, Vec3(0.2f, 0.2f, 0.2f), RVec3(2, 4, 0));

	PulleyConstraintSettings s;
	s.mSpace = EConstraintSpace::WorldSpace;
	s.mBodyPoint1 = RVec3(-2, 4, 0); s.mBodyPoint2 = RVec3(2, 4, 0);
	s.mFixedPoint1 = RVec3(-2, 8, 0); s.mFixedPoint2 = RVec3(2, 8, 0);
	s.mRatio = 1.0f;
	PulleyConstraint *p = new PulleyConstraint(*w.mSystem.TryGetBody(b1), *w.mSystem.TryGetBody(b2), s);
	w.mSystem.AddConstraint(p);
	float len0 = p->GetCurrentLength();

	w.Step(600);
	float y1 = (float)w.mSystem.TryGetBody(b1)->GetPosition().y;
	float y2 = (float)w.mSystem.TryGetBody(b2)->GetPosition().y;
	CHECK_NEAR(p->GetCurrentLength(), len0, 0.02);
	CHECK_NEAR(y1, y2, 0.05);                       // Gleichgewicht
	std::printf("\n      Seillaenge %.4f -> %.4f, y1=%.3f y2=%.3f ", (double)len0, (double)p->GetCurrentLength(), (double)y1, (double)y2);
}

// ---------------------------------------------------------------- Path
TEST_CASE("S9 Constraints", "PathConstraint: Perle folgt dem Hermite-Spline")
{
	World w;
	w.mSystem.GetPhysicsSettings().mAllowSleeping = false;
	BodyID a = AddAnchorA(w, RVec3(0, 5, 0));
	BodyID bead = AddFree(w, Vec3(0.1f, 0.1f, 0.1f), RVec3(0, 5, 0));

	Ref<PathSpline> path = new PathSpline();
	// Halbkreis-aehnliche Bahn in der XY-Ebene, relativ zum Anker
	path->AddPoint(Vec3(-2, 0, 0), Vec3(2, 2, 0));
	path->AddPoint(Vec3(0, 1, 0), Vec3(2, 0, 0));
	path->AddPoint(Vec3(2, 0, 0), Vec3(2, -2, 0));

	PathConstraintSettings s;
	s.mSpace = EConstraintSpace::WorldSpace;
	s.mPath = path;
	s.mPathPosition = Vec3::sZero();
	s.mRotationConstraintType = EPathRotationConstraintType::Free;
	PathConstraint *pc = new PathConstraint(*w.mSystem.TryGetBody(a), *w.mSystem.TryGetBody(bead), s);
	w.mSystem.AddConstraint(pc);

	w.Step(600);
	// Die Perle muss auf dem Pfad bleiben: Abstand zum naechsten Pfadpunkt ~ 0.
	Vec3 pos = ToVec3(w.mSystem.TryGetBody(bead)->GetPosition()) - Vec3(0, 5, 0);
	float t = path->GetClosestPoint(pos);
	Vec3 p, tg, nr, bn;
	path->GetPointOnPath(t, p, tg, nr, bn);
	float dist = (p - pos).Length();
	CHECK_MSG(dist < 0.02f, "die Perle muss auf dem Pfad bleiben");
	CHECK_MSG(pos.y < 0.5f, "sie muss nach unten gerutscht sein");
	std::printf("\n      Abstand zum Pfad %.5f m, Pfadanteil %.3f, y=%.3f ", (double)dist, (double)t, (double)pos.y);
}

// ---------------------------------------------------------------- Rollback
TEST_CASE("S9 Constraints", "Rollback erhaelt SwingTwist- und SixDOF-Zustand (Z2)")
{
	World w;
	w.mSystem.GetPhysicsSettings().mAllowSleeping = false;
	BodyID a = AddAnchorA(w, RVec3(0, 5, 0));
	BodyID b = AddFree(w, Vec3(0.5f, 0.1f, 0.1f), RVec3(0.5f, 5, 0));
	BodyID c2 = AddFree(w, Vec3(0.2f, 0.2f, 0.2f), RVec3(0, 5, 0));

	SwingTwistConstraintSettings s;
	s.mSpace = EConstraintSpace::WorldSpace;
	s.mPoint1 = s.mPoint2 = RVec3(0, 5, 0);
	s.mTwistAxis1 = s.mTwistAxis2 = Vec3::sAxisX();
	s.mPlaneAxis1 = s.mPlaneAxis2 = Vec3::sAxisY();
	s.mNormalHalfConeAngle = s.mPlaneHalfConeAngle = DegToRad(30.0f);
	s.mTwistMinAngle = DegToRad(-20.0f); s.mTwistMaxAngle = DegToRad(20.0f);
	w.mSystem.AddConstraint(new SwingTwistConstraint(*w.mSystem.TryGetBody(a), *w.mSystem.TryGetBody(b), s));

	SixDOFConstraintSettings ds;
	ds.mSpace = EConstraintSpace::WorldSpace;
	ds.mPosition1 = ds.mPosition2 = RVec3(0, 5, 0);
	ds.MakeFixedAxis(ESixDOFAxis::TranslationX);
	ds.SetLimitedAxis(ESixDOFAxis::TranslationY, -0.4f, 0.4f);
	w.mSystem.AddConstraint(new SixDOFConstraint(*w.mSystem.TryGetBody(a), *w.mSystem.TryGetBody(c2), ds));

	w.Step(40);
	StreamOutBuffer snap;
	w.mSystem.SaveState(snap);
	uint64 h_at_save = w.mSystem.GetStateHash();
	w.Step(20);
	uint64 h_after = w.mSystem.GetStateHash();
	StreamInBuffer in(snap.mData);
	CHECK(w.mSystem.RestoreState(in));
	CHECK_MSG(w.mSystem.GetStateHash() == h_at_save, "RestoreState muss den Zustand exakt wiederherstellen");
	w.Step(20);
	CHECK_MSG(w.mSystem.GetStateHash() == h_after, "Rollback + Replay muss bit-identisch sein");
	std::printf("\n      SwingTwist + SixDOF, %zu Bytes ", snap.mData.size());
}
