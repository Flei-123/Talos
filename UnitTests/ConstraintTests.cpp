// §18 S8 — Constraint-Part-Bibliothek + Fixed, Point, Hinge, Slider, Distance
// Abnahme S8: 500-Body-Verbund mit 40 Gelenken bleibt bei 60 Hz visuell starr.
// Abnahme S4 (nachgereicht): 20-Glied-Kette haengt nicht durch.
#include "TestWorld.h"
#include <utility>
#include "../Tal/Physics/Constraints/BasicConstraints.h"

namespace {

// Statischer Aufhaengepunkt. WICHTIG: als Sensor, sonst kollidiert er mit dem
// aufgehaengten Koerper (der Layer-Filter laesst STATIC vs MOVING zu) und der
// Kontakt kaempft gegen das Gelenk.
BodyID AddAnchor(World &w, const RVec3 &inPos)
{
	BodyCreationSettings s(new BoxShape(Vec3(0.05f, 0.05f, 0.05f)), inPos, Quat::sIdentity(), EMotionType::Static, LAYER_STATIC);
	s.mIsSensor = true;
	return w.mSystem.CreateAndAddBody(s, false);
}

} // anonymous

// ---------------------------------------------------------------- Point
TEST_CASE("S8 Constraints", "PointConstraint: Pendel bleibt am Ankerpunkt")
{
	World w;
	w.mSystem.GetPhysicsSettings().mAllowSleeping = false;
	BodyID a = AddAnchor(w, RVec3(0, 5, 0));
	BodyID b = w.AddBox(Vec3(0.25f, 0.25f, 0.25f), RVec3(1, 5, 0));

	PointConstraintSettings s;
	s.mSpace = EConstraintSpace::WorldSpace;
	s.mPoint1 = RVec3(0, 5, 0); s.mPoint2 = RVec3(0, 5, 0);
	Ref<Constraint> c = new PointConstraint(*w.mSystem.TryGetBody(a), *w.mSystem.TryGetBody(b), s);
	w.mSystem.AddConstraint(c);

	w.Step(600);
	const Body *bb = w.mSystem.TryGetBody(b);
	// Der Ankerpunkt von Koerper 2 muss auf (0,5,0) bleiben.
	Vec3 anchor2 = ToVec3(bb->GetPosition()) + bb->GetRotation() * bb->GetRotation().InverseRotate(Vec3(0, 5, 0) - ToVec3(bb->GetPosition()));
	TAL_UNUSED(anchor2);
	float dist = (ToVec3(bb->GetPosition()) - Vec3(0, 5, 0)).Length();
	CHECK_NEAR(dist, 1.0f, 0.02);                     // Pendellaenge bleibt erhalten
	CHECK((float)bb->GetPosition().y < 4.5f);          // es haengt nach unten
	std::printf("\n      Pendel: r=%.4f (soll 1.0), y=%.3f ", (double)dist, (double)bb->GetPosition().y);
}

// ---------------------------------------------------------------- Fixed
TEST_CASE("S8 Constraints", "FixedConstraint sperrt alle 6 DOF")
{
	World w;
	w.mSystem.GetPhysicsSettings().mAllowSleeping = false;
	BodyID a = AddAnchor(w, RVec3(0, 5, 0));
	BodyID b = w.AddBox(Vec3(0.5f, 0.5f, 0.5f), RVec3(2, 5, 0));

	FixedConstraintSettings s;                        // Auto-Detect des Ankerpunkts
	Ref<Constraint> c = new FixedConstraint(*w.mSystem.TryGetBody(a), *w.mSystem.TryGetBody(b), s);
	w.mSystem.AddConstraint(c);

	w.Step(600);
	const Body *bb = w.mSystem.TryGetBody(b);
	CHECK_NEAR((float)bb->GetPosition().x, 2.0f, 0.02);
	CHECK_NEAR((float)bb->GetPosition().y, 5.0f, 0.02);
	CHECK_NEAR((float)bb->GetPosition().z, 0.0f, 0.02);
	CHECK_NEAR(bb->GetRotation().GetAxisY().y, 1.0f, 0.01);
	std::printf("\n      Position (%.4f, %.4f, %.4f) nach 10 s ",
		(double)bb->GetPosition().x, (double)bb->GetPosition().y, (double)bb->GetPosition().z);
}

// ---------------------------------------------------------------- Distance
TEST_CASE("S8 Constraints", "DistanceConstraint: Seil haelt Laenge, Feder schwingt aus")
{
	// (a) starres Seil
	{
		World w;
		w.mSystem.GetPhysicsSettings().mAllowSleeping = false;
		BodyID a = AddAnchor(w, RVec3(0, 5, 0));
		BodyID b = w.AddBox(Vec3(0.25f, 0.25f, 0.25f), RVec3(0, 3, 0));
		DistanceConstraintSettings s;
		s.mSpace = EConstraintSpace::WorldSpace;
		s.mPoint1 = RVec3(0, 5, 0); s.mPoint2 = RVec3(0, 3, 0);
		Ref<Constraint> c = new DistanceConstraint(*w.mSystem.TryGetBody(a), *w.mSystem.TryGetBody(b), s);
		w.mSystem.AddConstraint(c);
		w.Step(600);
		float d = (ToVec3(w.mSystem.TryGetBody(b)->GetPosition()) - Vec3(0, 5, 0)).Length();
		CHECK_NEAR(d, 2.0f, 0.01);
		std::printf("\n      starres Seil: %.5f m (soll 2.0) ", (double)d);
	}
	// (b) Feder ueber Frequenz/Daempfung: muss messbar durchhaengen UND ausschwingen.
	// Erwartung fuer einen weichen Constraint: Ruhe-Dehnung ~ g/omega^2.
	{
		World w;
		w.mSystem.GetPhysicsSettings().mAllowSleeping = false;
		BodyID a = AddAnchor(w, RVec3(0, 5, 0));
		BodyID b = w.AddBox(Vec3(0.25f, 0.25f, 0.25f), RVec3(0, 3, 0));
		DistanceConstraintSettings s;
		s.mSpace = EConstraintSpace::WorldSpace;
		s.mPoint1 = RVec3(0, 5, 0); s.mPoint2 = RVec3(0, 3, 0);
		s.mLimitsSpring.mFrequency = 2.0f;
		s.mLimitsSpring.mDamping = 0.5f;
		Ref<Constraint> c = new DistanceConstraint(*w.mSystem.TryGetBody(a), *w.mSystem.TryGetBody(b), s);
		w.mSystem.AddConstraint(c);
		float vmax = 0.0f;
		for (int i = 0; i < 600; ++i)
		{
			w.Step(1);
			if (i > 30) vmax = Max(vmax, w.mSystem.TryGetBody(b)->GetLinearVelocity().Length());
		}
		float d = (ToVec3(w.mSystem.TryGetBody(b)->GetPosition()) - Vec3(0, 5, 0)).Length();
		float omega = 2.0f * cPi * 2.0f;
		float expected_sag = 9.81f / (omega * omega);
		float v_end = w.mSystem.TryGetBody(b)->GetLinearVelocity().Length();
		CHECK_MSG(d > 2.0f, "die Feder muss messbar durchhaengen");
		CHECK_NEAR(d - 2.0f, expected_sag, 0.02);
		CHECK_MSG(v_end < 0.02f, "nach 10 s muss die Feder ausgeschwungen sein");
		CHECK_MSG(vmax < 2.0f, "die Feder darf nicht aufschaukeln");
		std::printf("\n      Feder: Dehnung %.4f m (Theorie g/omega^2 = %.4f), |v|max %.4f, |v|Ende %.5f ",
			(double)(d - 2.0f), (double)expected_sag, (double)vmax, (double)v_end);
	}
}

// ---------------------------------------------------------------- Hinge
TEST_CASE("S8 Constraints", "HingeConstraint: Limits halten, Motor faehrt an")
{
	// (a) Limit
	{
		World w;
		w.mSystem.GetPhysicsSettings().mAllowSleeping = false;
		BodyID a = AddAnchor(w, RVec3(0, 5, 0));
		BodyID b = w.AddBox(Vec3(1.0f, 0.1f, 0.2f), RVec3(1, 5, 0));
		HingeConstraintSettings s;
		s.mSpace = EConstraintSpace::WorldSpace;
		s.mPoint1 = RVec3(0, 5, 0); s.mPoint2 = RVec3(0, 5, 0);
		s.mHingeAxis1 = s.mHingeAxis2 = Vec3::sAxisZ();
		s.mNormalAxis1 = s.mNormalAxis2 = Vec3::sAxisX();
		s.mLimitsMin = DegToRad(-30.0f); s.mLimitsMax = DegToRad(30.0f);
		HingeConstraint *h = new HingeConstraint(*w.mSystem.TryGetBody(a), *w.mSystem.TryGetBody(b), s);
		Ref<Constraint> c = h;
		w.mSystem.AddConstraint(c);
		w.Step(600);
		float ang = RadToDeg(h->GetCurrentAngle());
		CHECK_MSG(ang > -31.5f, "das untere Hinge-Limit muss halten");
		CHECK_MSG(ang < 0.0f, "die Klappe muss bis ans untere Limit fallen");
		std::printf("\n      Limit: Winkel %.3f Grad (Limit -30) ", (double)ang);
	}
	// (b) Geschwindigkeits-Motor
	{
		World w;
		w.mSystem.GetPhysicsSettings().mAllowSleeping = false;
		BodyID a = AddAnchor(w, RVec3(0, 5, 0));
		BodyID b = w.AddBox(Vec3(1.0f, 0.1f, 0.2f), RVec3(1, 5, 0));
		HingeConstraintSettings s;
		s.mSpace = EConstraintSpace::WorldSpace;
		s.mPoint1 = RVec3(0, 5, 0); s.mPoint2 = RVec3(0, 5, 0);
		s.mHingeAxis1 = s.mHingeAxis2 = Vec3::sAxisZ();
		s.mNormalAxis1 = s.mNormalAxis2 = Vec3::sAxisX();
		s.mMotorSettings.mState = EMotorState::Velocity;
		s.mMotorSettings.mTargetVelocity = 1.0f;              // rad/s
		s.mMotorSettings.SetTorqueLimit(20000.0f);   // Haltemoment der Klappe ist ~1570 Nm
		HingeConstraint *h = new HingeConstraint(*w.mSystem.TryGetBody(a), *w.mSystem.TryGetBody(b), s);
		Ref<Constraint> c = h;
		w.mSystem.AddConstraint(c);
		w.Step(120);                                          // 2 s
		float w_actual = (w.mSystem.TryGetBody(b)->GetAngularVelocity()).Dot(Vec3::sAxisZ());
		CHECK_NEAR(w_actual, 1.0f, 0.05);
		std::printf("\n      Motor: w=%.4f rad/s (Ziel 1.0), Winkel %.3f rad ", (double)w_actual, (double)h->GetCurrentAngle());
	}
	// (c) Positions-Motor (Servo)
	{
		World w;
		w.mSystem.GetPhysicsSettings().mAllowSleeping = false;
		BodyID a = AddAnchor(w, RVec3(0, 5, 0));
		BodyID b = w.AddBox(Vec3(1.0f, 0.1f, 0.2f), RVec3(1, 5, 0));
		HingeConstraintSettings s;
		s.mSpace = EConstraintSpace::WorldSpace;
		s.mPoint1 = RVec3(0, 5, 0); s.mPoint2 = RVec3(0, 5, 0);
		s.mHingeAxis1 = s.mHingeAxis2 = Vec3::sAxisZ();
		s.mNormalAxis1 = s.mNormalAxis2 = Vec3::sAxisX();
		s.mMotorSettings.mState = EMotorState::Position;
		s.mMotorSettings.mTargetPosition = DegToRad(45.0f);
		s.mMotorSettings.SetTorqueLimit(20000.0f);
		HingeConstraint *h = new HingeConstraint(*w.mSystem.TryGetBody(a), *w.mSystem.TryGetBody(b), s);
		Ref<Constraint> c = h;
		w.mSystem.AddConstraint(c);
		w.Step(300);
		float ang = RadToDeg(h->GetCurrentAngle());
		CHECK_NEAR(ang, 45.0f, 2.0);
		std::printf("\n      Servo: %.3f Grad (Ziel 45) ", (double)ang);
	}
}

// ---------------------------------------------------------------- Slider
TEST_CASE("S8 Constraints", "SliderConstraint: Achse, Limits und Motor")
{
	// (a) Limits — Schlitten faellt bis ans untere Limit und bleibt dort
	{
		World w;
		w.mSystem.GetPhysicsSettings().mAllowSleeping = false;
		BodyID a = AddAnchor(w, RVec3(0, 5, 0));
		BodyID b = w.AddBox(Vec3(0.25f, 0.25f, 0.25f), RVec3(0, 5, 0));
		SliderConstraintSettings s;
		s.mSpace = EConstraintSpace::WorldSpace;
		s.mAutoDetectPoint = false;
		s.mPoint1 = RVec3(0, 5, 0); s.mPoint2 = RVec3(0, 5, 0);
		s.mSliderAxis1 = s.mSliderAxis2 = Vec3::sAxisY();
		s.mNormalAxis1 = s.mNormalAxis2 = Vec3::sAxisX();
		s.mLimitsMin = -1.0f; s.mLimitsMax = 1.0f;
		SliderConstraint *sl = new SliderConstraint(*w.mSystem.TryGetBody(a), *w.mSystem.TryGetBody(b), s);
		Ref<Constraint> c = sl;
		w.mSystem.AddConstraint(c);
		w.Step(600);
		const Body *bb = w.mSystem.TryGetBody(b);
		CHECK_NEAR((float)bb->GetPosition().y, 4.0f, 0.02);     // 5 - 1
		CHECK_NEAR((float)bb->GetPosition().x, 0.0f, 0.005);    // Querrichtung gesperrt
		CHECK_NEAR((float)bb->GetPosition().z, 0.0f, 0.005);
		std::printf("\n      Slider-Limit: y=%.4f (soll 4.0), Querversatz %.5f ",
			(double)bb->GetPosition().y, (double)Vec3((float)bb->GetPosition().x, 0, (float)bb->GetPosition().z).Length());
	}
	// (b) Motor faehrt auf Zielposition
	{
		World w;
		w.mSystem.GetPhysicsSettings().mAllowSleeping = false;
		BodyID a = AddAnchor(w, RVec3(0, 5, 0));
		BodyID b = w.AddBox(Vec3(0.25f, 0.25f, 0.25f), RVec3(0, 5, 0));
		SliderConstraintSettings s;
		s.mSpace = EConstraintSpace::WorldSpace;
		s.mAutoDetectPoint = false;
		s.mPoint1 = RVec3(0, 5, 0); s.mPoint2 = RVec3(0, 5, 0);
		s.mSliderAxis1 = s.mSliderAxis2 = Vec3::sAxisX();
		s.mNormalAxis1 = s.mNormalAxis2 = Vec3::sAxisY();
		s.mMotorSettings.mState = EMotorState::Position;
		s.mMotorSettings.mTargetPosition = 2.0f;
		s.mMotorSettings.SetForceLimit(50000.0f);
		SliderConstraint *sl = new SliderConstraint(*w.mSystem.TryGetBody(a), *w.mSystem.TryGetBody(b), s);
		Ref<Constraint> c = sl;
		w.mSystem.AddConstraint(c);
		w.Step(300);
		CHECK_NEAR(sl->GetCurrentPosition(), 2.0f, 0.05);
		std::printf("\n      Slider-Servo: %.4f m (Ziel 2.0) ", (double)sl->GetCurrentPosition());
	}
}

// ---------------------------------------------------------------- Abnahme S4
TEST_CASE("S4 Solver", "20-Glied-Kette haengt nicht durch")
{
	World w;
	w.mSystem.GetPhysicsSettings().mAllowSleeping = false;
	const int n = 20;
	const float len = 0.5f;                 // Abstand der Gelenke
	BodyID anchor = AddAnchor(w, RVec3(0, 10, 0));
	std::vector<BodyID> ids;
	Body *prev = w.mSystem.TryGetBody(anchor);
	for (int i = 0; i < n; ++i)
	{
		RVec3 pos(0, 10.0f - (i + 1) * len, 0);
		BodyCreationSettings bs(new BoxShape(Vec3(0.2f, 0.2f, 0.2f)), pos, Quat::sIdentity(), EMotionType::Dynamic, LAYER_MOVING);
		bs.mLinearDamping = 0.0f; bs.mAngularDamping = 0.0f;
		BodyID id = w.mSystem.CreateAndAddBody(bs);
		ids.push_back(id);
		Body *cur = w.mSystem.TryGetBody(id);
		PointConstraintSettings ps;
		ps.mSpace = EConstraintSpace::WorldSpace;
		RVec3 joint(0, 10.0f - i * len, 0);
		ps.mPoint1 = joint; ps.mPoint2 = joint;
		Ref<Constraint> c = new PointConstraint(*prev, *cur, ps);
		w.mSystem.AddConstraint(c);
		prev = cur;
	}
	w.Step(600);                             // 10 s

	// Durchhang: Gesamtlaenge der Kette gegen die Soll-Laenge
	float total = 0.0f;
	Vec3 last(0, 10, 0);
	for (BodyID id : ids)
	{
		Vec3 p = ToVec3(w.mSystem.TryGetBody(id)->GetPosition());
		total += (p - last).Length();
		last = p;
	}
	float ideal = n * len;
	float stretch = total - ideal;
	float tip_y = (float)w.mSystem.TryGetBody(ids.back())->GetPosition().y;
	CHECK_MSG(stretch < 0.05f, "die Kette darf sich nicht messbar dehnen");
	CHECK_NEAR(tip_y, 10.0f - ideal, 0.05);
	std::printf("\n      Dehnung %.5f m auf %.1f m (%.3f %%), Spitze y=%.4f ",
		(double)stretch, (double)ideal, 100.0 * stretch / ideal, (double)tip_y);
}

// ---------------------------------------------------------------- Abnahme S8
TEST_CASE("S8 Constraints", "500-Body-Verbund mit 40 Gelenken bleibt starr")
{
	// Abnahme S8: "500-Body-Verbund mit 40 Gelenken bleibt bei 60 Hz visuell starr".
	// Verbund = kompakte Struktur aus 41 Koerpern, die ueber 40 FixedConstraints als
	// Spannbaum verbunden ist (8 x 5 Raster) und auf dem Boden steht. Dazu 460
	// freie Koerper als Umgebungslast.
	World w(1024);
	w.AddGround();
	const int nx = 8, ny = 5;
	const float sx = 0.5f, sy = 0.5f;
	std::vector<BodyID> grid;
	for (int y = 0; y < ny; ++y)
		for (int x = 0; x < nx; ++x)
		{
			BodyCreationSettings bs(new BoxShape(Vec3(0.24f, 0.24f, 0.24f)),
				RVec3(x * sx - 1.75f, 0.25f + y * sy, 0), Quat::sIdentity(), EMotionType::Dynamic, LAYER_MOVING);
			bs.mLinearDamping = 0.0f; bs.mAngularDamping = 0.0f;
			grid.push_back(w.mSystem.CreateAndAddBody(bs));
		}
	// Spannbaum: jeder Koerper ausser dem ersten bekommt genau ein Gelenk -> 39 Gelenke,
	// plus ein Gelenk gegen einen statischen Anker = 40.
	uint num_joints = 0;
	std::vector<std::pair<BodyID, BodyID>> pairs;
	for (int y = 0; y < ny; ++y)
		for (int x = 0; x < nx; ++x)
		{
			int i = y * nx + x;
			if (x == 0 && y == 0) continue;
			int j = (x > 0) ? (y * nx + x - 1) : ((y - 1) * nx);
			FixedConstraintSettings fs;
			w.mSystem.AddConstraint(new FixedConstraint(*w.mSystem.TryGetBody(grid[j]), *w.mSystem.TryGetBody(grid[i]), fs));
			pairs.push_back({ grid[j], grid[i] });
			++num_joints;
		}
	{
		BodyID anchor = AddAnchor(w, RVec3(-1.75f, 0.25f, 0));
		FixedConstraintSettings fs;
		w.mSystem.AddConstraint(new FixedConstraint(*w.mSystem.TryGetBody(anchor), *w.mSystem.TryGetBody(grid[0]), fs));
		++num_joints;
	}
	CHECK(num_joints == 40);

	CounterRNG rng(11);
	for (int i = 0; i < 460; ++i)
		w.AddBox(Vec3(0.2f, 0.2f, 0.2f), RVec3(rng.NextFloat(-15, 15), rng.NextFloat(0.3f, 6.0f), rng.NextFloat(-15, 15)));

	// Soll-Abstaende der Gelenkpaare merken
	std::vector<float> ref;
	for (auto &pr : pairs)
		ref.push_back((ToVec3(w.mSystem.TryGetBody(pr.first)->GetPosition()) - ToVec3(w.mSystem.TryGetBody(pr.second)->GetPosition())).Length());

	auto t0 = std::chrono::steady_clock::now();
	w.Step(300);                                          // 5 s
	auto t1 = std::chrono::steady_clock::now();
	double ms = std::chrono::duration<double, std::milli>(t1 - t0).count() / 300.0;

	// "visuell starr": kein Gelenkpaar darf sich um mehr als 1 cm verschieben
	float worst = 0.0f;
	for (size_t i = 0; i < pairs.size(); ++i)
	{
		float d = (ToVec3(w.mSystem.TryGetBody(pairs[i].first)->GetPosition())
		         - ToVec3(w.mSystem.TryGetBody(pairs[i].second)->GetPosition())).Length();
		worst = Max(worst, Abs(d - ref[i]));
	}
	CHECK_MSG(worst < 0.01f, "der Verbund muss visuell starr bleiben");
	std::printf("\n      501 Bodies, %u Gelenke: groesste Gelenkabweichung %.5f m, %.3f ms/Tick ", num_joints, (double)worst, ms);
}

// ---------------------------------------------------------------- Rollback mit Gelenken
TEST_CASE("S8 Constraints", "Rollback erhaelt den Gelenk-Zustand (Z2)")
{
	World w;
	w.mSystem.GetPhysicsSettings().mAllowSleeping = false;
	BodyID anchor = AddAnchor(w, RVec3(0, 10, 0));
	Body *prev = w.mSystem.TryGetBody(anchor);
	for (int i = 0; i < 8; ++i)
	{
		RVec3 pos(0.4f * (i + 1), 10, 0);
		BodyCreationSettings bs(new BoxShape(Vec3(0.15f, 0.15f, 0.15f)), pos, Quat::sIdentity(), EMotionType::Dynamic, LAYER_MOVING);
		bs.mLinearDamping = 0.0f; bs.mAngularDamping = 0.0f;
		Body *cur = w.mSystem.TryGetBody(w.mSystem.CreateAndAddBody(bs));
		PointConstraintSettings ps;
		ps.mSpace = EConstraintSpace::WorldSpace;
		ps.mPoint1 = ps.mPoint2 = RVec3(0.4f * i + 0.2f, 10, 0);
		Ref<Constraint> c = new PointConstraint(*prev, *cur, ps);
		w.mSystem.AddConstraint(c);
		prev = cur;
	}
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
	CHECK_MSG(w.mSystem.GetStateHash() == h_after, "Rollback + Replay muss auch mit Gelenken bit-identisch sein");
	std::printf("\n      8-Glied-Kette, %zu Bytes Snapshot ", snap.mData.size());
}
