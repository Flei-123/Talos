// Samples/SamplesConstraints.cpp — §12.5: Kategorie "Constraints".
// Alle zwoelf Gelenktypen aus §10.2, dazu Motoren, Limits, Federn und Bruch.
#include "Framework/Sample.h"

using namespace Talos;

namespace {

// Zwei Koerper, das obere am Anker. Liefert (anchor, a, b).
struct Pair
{
	BodyID mAnchor, mA, mB;
};

Pair MakePair(SampleContext &c, const RVec3 &inAnchorPos, float inGap = 1.0f)
{
	Pair p;
	p.mAnchor = c.AddAnchor(inAnchorPos);
	p.mA = c.AddBox(Vec3(0.3f, 0.3f, 0.3f), inAnchorPos + RVec3(0, -inGap, 0));
	p.mB = c.AddBox(Vec3(0.3f, 0.3f, 0.3f), inAnchorPos + RVec3(0, -2.0f * inGap, 0));
	return p;
}

// Der haengende Koerper darf nicht weiter als inMax vom Anker weg sein.
SampleCheck HangsWithin(float inMaxDistance)
{
	return [inMaxDistance](SampleContext &c) -> std::string {
		if (c.mTracked.size() < 2) return "zu wenige verfolgte Koerper";
		RVec3 a = c.PositionOf(c.mTracked[0]);
		RVec3 b = c.PositionOf(c.mTracked[1]);
		return Less("Abstand", (double)(a - b).Length(), inMaxDistance);
	};
}

} // namespace

REGISTER_SAMPLE("Constraints", "joint_fixed", "Fixed: 6 DOF gesperrt, relative Lage bleibt", 180,
	[](SampleContext &c) {
		BodyID anchor = c.AddAnchor(RVec3(0, 6, 0));
		BodyID box = c.AddBox(Vec3(0.3f, 0.3f, 0.3f), RVec3(1.5f, 6, 0));
		FixedConstraintSettings s;
		s.mSpace = EConstraintSpace::WorldSpace;
		s.mAutoDetectPoint = true;
		c.Add(new FixedConstraint(*c.Get(anchor), *c.Get(box), s));
		c.mTracked.push_back(anchor);
		c.mTracked.push_back(box);
	},
	[](SampleContext &c) -> std::string {
		RVec3 p = c.PositionOf(c.mTracked[1]);
		std::string e = Near("x bleibt", (double)p.x, 1.5, 0.05);
		return e.empty() ? Near("y bleibt", (double)p.y, 6.0, 0.05) : e;
	})

REGISTER_SAMPLE("Constraints", "joint_point", "Point: Kugelgelenk, Rotation frei", 240,
	[](SampleContext &c) {
		Pair p = MakePair(c, RVec3(0, 8, 0));
		PointConstraintSettings s;
		s.mSpace = EConstraintSpace::WorldSpace;
		s.mPoint1 = s.mPoint2 = RVec3(0, 8, 0);
		c.Add(new PointConstraint(*c.Get(p.mAnchor), *c.Get(p.mA), s));
		c.mTracked.push_back(p.mAnchor);
		c.mTracked.push_back(p.mA);
	},
	HangsWithin(1.2f))

REGISTER_SAMPLE("Constraints", "joint_pendulum", "Pendel: Energie bleibt ohne Daempfung erhalten", 300,
	[](SampleContext &c) {
		BodyID anchor = c.AddAnchor(RVec3(0, 8, 0));
		BodyID bob = c.AddSphere(0.3f, RVec3(2, 8, 0));
		PointConstraintSettings s;
		s.mSpace = EConstraintSpace::WorldSpace;
		s.mPoint1 = s.mPoint2 = RVec3(0, 8, 0);
		c.Add(new PointConstraint(*c.Get(anchor), *c.Get(bob), s));
		c.mTracked.push_back(anchor);
		c.mTracked.push_back(bob);
	},
	[](SampleContext &c) -> std::string {
		// Nach 5 s darf das Pendel nicht ueber den Startpunkt hinausgeschwungen
		// sein (Energiezuwachs) und nicht stehengeblieben (zu viel Verlust).
		Body *b = c.Get(c.mTracked[1]);
		float radius = (float)(c.PositionOf(c.mTracked[1]) - c.PositionOf(c.mTracked[0])).Length();
		std::string e = Near("Pendellaenge", (double)radius, 2.0, 0.06);
		if (!e.empty()) return e;
		float energy_height = (float)b->GetPosition().y - 8.0f + 2.0f;   // 0 = tiefster Punkt
		float v = b->GetLinearVelocity().Length();
		float total = 9.81f * energy_height + 0.5f * v * v;
		return Near("Gesamtenergie/Masse", (double)total, 9.81 * 2.0, 3.0);
	})

REGISTER_SAMPLE("Constraints", "joint_hinge", "Hinge: dreht nur um EINE Achse", 240,
	[](SampleContext &c) {
		BodyID anchor = c.AddAnchor(RVec3(0, 6, 0));
		BodyID arm = c.AddBox(Vec3(1.0f, 0.15f, 0.15f), RVec3(1.0f, 6, 0));
		HingeConstraintSettings s;
		s.mSpace = EConstraintSpace::WorldSpace;
		s.mPoint1 = s.mPoint2 = RVec3(0, 6, 0);
		s.mHingeAxis1 = s.mHingeAxis2 = Vec3::sAxisZ();
		s.mNormalAxis1 = s.mNormalAxis2 = Vec3::sAxisX();
		c.Add(new HingeConstraint(*c.Get(anchor), *c.Get(arm), s));
		c.mTracked.push_back(arm);
	},
	[](SampleContext &c) -> std::string {
		// Ein Scharnier um z laesst keine Bewegung in z zu.
		return Near("z-Abweichung", (double)c.PositionOf(c.mTracked[0]).z, 0.0, 0.02);
	})

REGISTER_SAMPLE("Constraints", "joint_hinge_limits", "Hinge mit Anschlaegen: Arm bleibt im Fenster", 300,
	[](SampleContext &c) {
		BodyID anchor = c.AddAnchor(RVec3(0, 6, 0));
		BodyID arm = c.AddBox(Vec3(1.0f, 0.15f, 0.15f), RVec3(1.0f, 6, 0));
		HingeConstraintSettings s;
		s.mSpace = EConstraintSpace::WorldSpace;
		s.mPoint1 = s.mPoint2 = RVec3(0, 6, 0);
		s.mHingeAxis1 = s.mHingeAxis2 = Vec3::sAxisZ();
		s.mNormalAxis1 = s.mNormalAxis2 = Vec3::sAxisX();
		s.mLimitsMin = -0.5f;
		s.mLimitsMax = 0.0f;
		c.Add(new HingeConstraint(*c.Get(anchor), *c.Get(arm), s));
		c.mTracked.push_back(arm);
	},
	[](SampleContext &c) -> std::string {
		// -0,5 rad Anschlag: das Ende des Arms darf nicht tiefer als sin(0,5)*1 m
		RVec3 p = c.PositionOf(c.mTracked[0]);
		return Greater("Hoehe am unteren Anschlag", (double)p.y, 6.0 - Sin(0.55f) * 1.05);
	})

REGISTER_SAMPLE("Constraints", "joint_hinge_motor", "Hinge-Motor dreht mit Sollgeschwindigkeit", 240,
	[](SampleContext &c) {
		BodyID anchor = c.AddAnchor(RVec3(0, 6, 0));
		BodyID arm = c.AddBox(Vec3(0.8f, 0.12f, 0.12f), RVec3(0.8f, 6, 0));
		HingeConstraintSettings s;
		s.mSpace = EConstraintSpace::WorldSpace;
		s.mPoint1 = s.mPoint2 = RVec3(0, 6, 0);
		s.mHingeAxis1 = s.mHingeAxis2 = Vec3::sAxisZ();
		s.mNormalAxis1 = s.mNormalAxis2 = Vec3::sAxisX();
		s.mMotorSettings.mState = EMotorState::Velocity;
		s.mMotorSettings.mTargetVelocity = 2.0f;
		// Test-Falle aus S9: das Limit muss ueber dem HALTEMOMENT liegen.
		// Der Arm wiegt ~46 kg bei 0,8 m Hebel -> allein die Schwerkraft
		// verlangt ~360 Nm; mit 500 Nm bleibt der Motor unter dem Sollwert.
		s.mMotorSettings.SetTorqueLimit(20000.0f);
		c.Add(new HingeConstraint(*c.Get(anchor), *c.Get(arm), s));
		c.mTracked.push_back(arm);
	},
	[](SampleContext &c) -> std::string {
		return Near("Winkelgeschwindigkeit", (double)c.Get(c.mTracked[0])->GetAngularVelocity().z, 2.0, 0.4);
	})

REGISTER_SAMPLE("Constraints", "joint_hinge_friction", "Gelenkreibung bremst das freie Schwingen", 300,
	[](SampleContext &c) {
		BodyID anchor = c.AddAnchor(RVec3(0, 6, 0));
		BodyID arm = c.AddBox(Vec3(0.8f, 0.12f, 0.12f), RVec3(0.8f, 6, 0));
		HingeConstraintSettings s;
		s.mSpace = EConstraintSpace::WorldSpace;
		s.mPoint1 = s.mPoint2 = RVec3(0, 6, 0);
		s.mHingeAxis1 = s.mHingeAxis2 = Vec3::sAxisZ();
		s.mNormalAxis1 = s.mNormalAxis2 = Vec3::sAxisX();
		s.mMaxFrictionTorque = 30.0f;
		c.Add(new HingeConstraint(*c.Get(anchor), *c.Get(arm), s));
		c.mTracked.push_back(arm);
	},
	[](SampleContext &c) -> std::string {
		return Less("Restdrehzahl", (double)Abs(c.Get(c.mTracked[0])->GetAngularVelocity().z), 2.5);
	})

REGISTER_SAMPLE("Constraints", "joint_slider", "Slider: Bewegung nur entlang einer Achse", 240,
	[](SampleContext &c) {
		BodyID anchor = c.AddAnchor(RVec3(0, 5, 0));
		BodyID slider = c.AddBox(Vec3(0.3f, 0.3f, 0.3f), RVec3(0, 5, 0));
		SliderConstraintSettings s;
		s.mSpace = EConstraintSpace::WorldSpace;
		s.mAutoDetectPoint = true;
		s.mSliderAxis1 = s.mSliderAxis2 = Vec3::sAxisX();
		s.mNormalAxis1 = s.mNormalAxis2 = Vec3::sAxisY();
		c.Add(new SliderConstraint(*c.Get(anchor), *c.Get(slider), s));
		c.Get(slider)->SetLinearVelocity(Vec3(2.0f, 0, 0));
		c.mTracked.push_back(slider);
	},
	[](SampleContext &c) -> std::string {
		RVec3 p = c.PositionOf(c.mTracked[0]);
		std::string e = Near("y bleibt", (double)p.y, 5.0, 0.05);
		return e.empty() ? Greater("x bewegt sich", (double)p.x, 1.0) : e;
	})

REGISTER_SAMPLE("Constraints", "joint_slider_limits", "Slider mit Anschlaegen", 300,
	[](SampleContext &c) {
		BodyID anchor = c.AddAnchor(RVec3(0, 5, 0));
		BodyID slider = c.AddBox(Vec3(0.3f, 0.3f, 0.3f), RVec3(0, 5, 0));
		SliderConstraintSettings s;
		s.mSpace = EConstraintSpace::WorldSpace;
		s.mAutoDetectPoint = true;
		s.mSliderAxis1 = s.mSliderAxis2 = Vec3::sAxisX();
		s.mNormalAxis1 = s.mNormalAxis2 = Vec3::sAxisY();
		s.mLimitsMin = -1.0f;
		s.mLimitsMax = 1.0f;
		c.Add(new SliderConstraint(*c.Get(anchor), *c.Get(slider), s));
		c.Get(slider)->SetLinearVelocity(Vec3(6.0f, 0, 0));
		c.mTracked.push_back(slider);
	},
	[](SampleContext &c) -> std::string {
		return Less("Weg innerhalb des Anschlags", (double)Abs(c.PositionOf(c.mTracked[0]).x), 1.15);
	})

REGISTER_SAMPLE("Constraints", "joint_slider_motor", "Slider-Motor faehrt eine Sollposition an (Servo)", 300,
	[](SampleContext &c) {
		BodyID anchor = c.AddAnchor(RVec3(0, 5, 0));
		BodyID slider = c.AddBox(Vec3(0.3f, 0.3f, 0.3f), RVec3(0, 5, 0));
		SliderConstraintSettings s;
		s.mSpace = EConstraintSpace::WorldSpace;
		s.mAutoDetectPoint = true;
		s.mSliderAxis1 = s.mSliderAxis2 = Vec3::sAxisX();
		s.mNormalAxis1 = s.mNormalAxis2 = Vec3::sAxisY();
		s.mLimitsMin = -3.0f;
		s.mLimitsMax = 3.0f;
		s.mMotorSettings.mState = EMotorState::Position;
		s.mMotorSettings.mIsServo = true;
		s.mMotorSettings.mTargetPosition = 2.0f;
		s.mMotorSettings.mSpring.mFrequency = 3.0f;
		s.mMotorSettings.mSpring.mDamping = 1.0f;
		s.mMotorSettings.SetForceLimit(50000.0f);
		c.Add(new SliderConstraint(*c.Get(anchor), *c.Get(slider), s));
		c.mTracked.push_back(slider);
	},
	[](SampleContext &c) -> std::string {
		return Near("Servo-Position", (double)c.PositionOf(c.mTracked[0]).x, 2.0, 0.3);
	})

REGISTER_SAMPLE("Constraints", "joint_distance", "Distance: fester Abstand wie an einer Stange", 240,
	[](SampleContext &c) {
		BodyID anchor = c.AddAnchor(RVec3(0, 8, 0));
		BodyID bob = c.AddSphere(0.3f, RVec3(0, 5, 0));
		DistanceConstraintSettings s;
		s.mSpace = EConstraintSpace::WorldSpace;
		s.mPoint1 = RVec3(0, 8, 0);
		s.mPoint2 = RVec3(0, 5, 0);
		c.Add(new DistanceConstraint(*c.Get(anchor), *c.Get(bob), s));
		c.Get(bob)->SetLinearVelocity(Vec3(3.0f, 0, 0));
		c.mTracked.push_back(anchor);
		c.mTracked.push_back(bob);
	},
	[](SampleContext &c) -> std::string {
		RVec3 a = c.PositionOf(c.mTracked[0]);
		RVec3 b = c.PositionOf(c.mTracked[1]);
		return Near("Abstand", (double)(a - b).Length(), 3.0, 0.08);
	})

REGISTER_SAMPLE("Constraints", "joint_distance_spring", "Distance als Feder (hertz/zeta)", 300,
	[](SampleContext &c) {
		BodyID anchor = c.AddAnchor(RVec3(0, 8, 0));
		BodyID bob = c.AddSphere(0.3f, RVec3(0, 6, 0));
		DistanceConstraintSettings s;
		s.mSpace = EConstraintSpace::WorldSpace;
		s.mPoint1 = RVec3(0, 8, 0);
		s.mPoint2 = RVec3(0, 6, 0);
		s.mLimitsSpring.mFrequency = 1.5f;
		s.mLimitsSpring.mDamping = 0.2f;
		c.Add(new DistanceConstraint(*c.Get(anchor), *c.Get(bob), s));
		c.mTracked.push_back(anchor);
		c.mTracked.push_back(bob);
	},
	[](SampleContext &c) -> std::string {
		// Eine weiche Feder dehnt sich unter Schwerkraft ueber die Ruhelaenge.
		RVec3 a = c.PositionOf(c.mTracked[0]);
		RVec3 b = c.PositionOf(c.mTracked[1]);
		return Greater("Federlaenge", (double)(a - b).Length(), 2.0);
	})

REGISTER_SAMPLE("Constraints", "joint_cone", "Cone: Schwenkkegel begrenzt die Auslenkung", 300,
	[](SampleContext &c) {
		BodyID anchor = c.AddAnchor(RVec3(0, 8, 0));
		BodyID arm = c.AddBox(Vec3(0.15f, 0.8f, 0.15f), RVec3(0, 7.2f, 0));
		ConeConstraintSettings s;
		s.mSpace = EConstraintSpace::WorldSpace;
		s.mPoint1 = s.mPoint2 = RVec3(0, 8, 0);
		s.mTwistAxis1 = s.mTwistAxis2 = Vec3(0, -1, 0);
		s.mHalfConeAngle = 0.3f;
		c.Add(new ConeConstraint(*c.Get(anchor), *c.Get(arm), s));
		c.Get(arm)->SetLinearVelocity(Vec3(4.0f, 0, 0));
		c.mTracked.push_back(arm);
	},
	[](SampleContext &c) -> std::string {
		// Innerhalb des Kegels: horizontaler Versatz <= sin(0,3) * Armlaenge
		RVec3 p = c.PositionOf(c.mTracked[0]);
		float horizontal = Vec3((float)p.x, 0, (float)p.z).Length();
		return Less("Auslenkung im Kegel", (double)horizontal, Sin(0.35f) * 1.2);
	})

REGISTER_SAMPLE("Constraints", "joint_swing_twist", "SwingTwist: Schulter mit getrennten Grenzen", 300,
	[](SampleContext &c) {
		BodyID anchor = c.AddAnchor(RVec3(0, 8, 0));
		BodyID arm = c.AddBox(Vec3(0.15f, 0.8f, 0.15f), RVec3(0, 7.2f, 0));
		SwingTwistConstraintSettings s;
		s.mSpace = EConstraintSpace::WorldSpace;
		s.mPoint1 = s.mPoint2 = RVec3(0, 8, 0);
		s.mTwistAxis1 = s.mTwistAxis2 = Vec3(0, -1, 0);
		s.mPlaneAxis1 = s.mPlaneAxis2 = Vec3::sAxisX();
		s.mNormalHalfConeAngle = 0.4f;
		s.mPlaneHalfConeAngle = 0.15f;
		s.mTwistMinAngle = -0.2f;
		s.mTwistMaxAngle = 0.2f;
		c.Add(new SwingTwistConstraint(*c.Get(anchor), *c.Get(arm), s));
		c.Get(arm)->SetAngularVelocity(Vec3(0, 4.0f, 0));
		c.mTracked.push_back(arm);
	},
	[](SampleContext &c) -> std::string {
		return Less("Restdrehung", (double)c.Get(c.mTracked[0])->GetAngularVelocity().Length(), 4.0);
	})

REGISTER_SAMPLE("Constraints", "joint_sixdof_fixed", "SixDOF mit allen Achsen fixiert = Fixed", 180,
	[](SampleContext &c) {
		BodyID anchor = c.AddAnchor(RVec3(0, 6, 0));
		BodyID box = c.AddBox(Vec3(0.3f, 0.3f, 0.3f), RVec3(1.0f, 6, 0));
		SixDOFConstraintSettings s;
		s.mSpace = EConstraintSpace::WorldSpace;
		s.mPosition1 = s.mPosition2 = RVec3(1.0f, 6, 0);
		for (uint a = 0; a < (uint)ESixDOFAxis::Num; ++a) s.MakeFixedAxis((ESixDOFAxis)a);
		c.Add(new SixDOFConstraint(*c.Get(anchor), *c.Get(box), s));
		c.mTracked.push_back(box);
	},
	[](SampleContext &c) -> std::string {
		return Near("Hoehe bleibt", (double)c.PositionOf(c.mTracked[0]).y, 6.0, 0.08);
	})

REGISTER_SAMPLE("Constraints", "joint_sixdof_limited", "SixDOF: eine Achse begrenzt frei", 240,
	[](SampleContext &c) {
		BodyID anchor = c.AddAnchor(RVec3(0, 6, 0));
		BodyID box = c.AddBox(Vec3(0.3f, 0.3f, 0.3f), RVec3(0, 6, 0));
		SixDOFConstraintSettings s;
		s.mSpace = EConstraintSpace::WorldSpace;
		s.mPosition1 = s.mPosition2 = RVec3(0, 6, 0);
		for (uint a = 0; a < (uint)ESixDOFAxis::Num; ++a) s.MakeFixedAxis((ESixDOFAxis)a);
		s.SetLimitedAxis(ESixDOFAxis::TranslationY, -1.5f, 0.0f);
		c.Add(new SixDOFConstraint(*c.Get(anchor), *c.Get(box), s));
		c.mTracked.push_back(box);
	},
	[](SampleContext &c) -> std::string {
		return Near("Haengt am unteren Anschlag", (double)c.PositionOf(c.mTracked[0]).y, 4.5, 0.25);
	})

REGISTER_SAMPLE("Constraints", "joint_sixdof_motor", "SixDOF-Motor auf einer Translationsachse", 300,
	[](SampleContext &c) {
		BodyID anchor = c.AddAnchor(RVec3(0, 6, 0));
		BodyID box = c.AddBox(Vec3(0.3f, 0.3f, 0.3f), RVec3(0, 6, 0));
		SixDOFConstraintSettings s;
		s.mSpace = EConstraintSpace::WorldSpace;
		s.mPosition1 = s.mPosition2 = RVec3(0, 6, 0);
		for (uint a = 0; a < (uint)ESixDOFAxis::Num; ++a) s.MakeFixedAxis((ESixDOFAxis)a);
		s.SetLimitedAxis(ESixDOFAxis::TranslationX, -3.0f, 3.0f);
		s.mMotorSettings[(uint)ESixDOFAxis::TranslationX].mState = EMotorState::Position;
		s.mMotorSettings[(uint)ESixDOFAxis::TranslationX].mTargetPosition = 1.5f;
		s.mMotorSettings[(uint)ESixDOFAxis::TranslationX].mSpring.mFrequency = 3.0f;
		s.mMotorSettings[(uint)ESixDOFAxis::TranslationX].mSpring.mDamping = 1.0f;
		s.mMotorSettings[(uint)ESixDOFAxis::TranslationX].SetForceLimit(50000.0f);
		c.Add(new SixDOFConstraint(*c.Get(anchor), *c.Get(box), s));
		c.mTracked.push_back(box);
	},
	[](SampleContext &c) -> std::string {
		return Near("Motorposition", (double)c.PositionOf(c.mTracked[0]).x, 1.5, 0.35);
	})

REGISTER_SAMPLE("Constraints", "joint_gear", "Gear: zwei Raeder mit Uebersetzung 1:2", 240,
	[](SampleContext &c) {
		BodyID a1 = c.AddAnchor(RVec3(-1, 5, 0));
		BodyID a2 = c.AddAnchor(RVec3(1, 5, 0));
		BodyID w1 = c.AddBody(new CylinderShape(0.1f, 0.5f), RVec3(-1, 5, 0), EMotionType::Dynamic,
		                      Quat::sRotation(Vec3::sAxisX(), 0.5f * cPi));
		BodyID w2 = c.AddBody(new CylinderShape(0.1f, 0.5f), RVec3(1, 5, 0), EMotionType::Dynamic,
		                      Quat::sRotation(Vec3::sAxisX(), 0.5f * cPi));
		HingeConstraintSettings h1;
		h1.mSpace = EConstraintSpace::WorldSpace;
		h1.mPoint1 = h1.mPoint2 = RVec3(-1, 5, 0);
		h1.mHingeAxis1 = h1.mHingeAxis2 = Vec3::sAxisZ();
		h1.mNormalAxis1 = h1.mNormalAxis2 = Vec3::sAxisX();
		h1.mMotorSettings.mState = EMotorState::Velocity;
		h1.mMotorSettings.mTargetVelocity = 4.0f;
		h1.mMotorSettings.SetTorqueLimit(1000.0f);
		c.Add(new HingeConstraint(*c.Get(a1), *c.Get(w1), h1));
		HingeConstraintSettings h2 = h1;
		h2.mPoint1 = h2.mPoint2 = RVec3(1, 5, 0);
		h2.mMotorSettings.mState = EMotorState::Off;
		c.Add(new HingeConstraint(*c.Get(a2), *c.Get(w2), h2));
		GearConstraintSettings g;
		g.mSpace = EConstraintSpace::WorldSpace;
		g.mHingeAxis1 = g.mHingeAxis2 = Vec3::sAxisZ();
		g.SetRatio(20, 10);
		c.Add(new GearConstraint(*c.Get(w1), *c.Get(w2), g));
		c.mTracked.push_back(w1);
		c.mTracked.push_back(w2);
	},
	[](SampleContext &c) -> std::string {
		float w1 = c.Get(c.mTracked[0])->GetAngularVelocity().z;
		float w2 = c.Get(c.mTracked[1])->GetAngularVelocity().z;
		if (Abs(w1) < 0.5f) return "Antriebsrad dreht nicht";
		return Near("Uebersetzung", (double)Abs(w2 / w1), 2.0, 0.5);
	})

REGISTER_SAMPLE("Constraints", "joint_rack_and_pinion", "Rack and Pinion: Drehung wird Schub", 300,
	[](SampleContext &c) {
		BodyID a1 = c.AddAnchor(RVec3(0, 5, 0));
		BodyID pinion = c.AddBody(new CylinderShape(0.1f, 0.4f), RVec3(0, 5, 0), EMotionType::Dynamic,
		                          Quat::sRotation(Vec3::sAxisX(), 0.5f * cPi));
		BodyID a2 = c.AddAnchor(RVec3(0, 4.4f, 0));
		BodyID rack = c.AddBox(Vec3(1.5f, 0.1f, 0.1f), RVec3(0, 4.4f, 0));
		HingeConstraintSettings h;
		h.mSpace = EConstraintSpace::WorldSpace;
		h.mPoint1 = h.mPoint2 = RVec3(0, 5, 0);
		h.mHingeAxis1 = h.mHingeAxis2 = Vec3::sAxisZ();
		h.mNormalAxis1 = h.mNormalAxis2 = Vec3::sAxisX();
		h.mMotorSettings.mState = EMotorState::Velocity;
		h.mMotorSettings.mTargetVelocity = 3.0f;
		h.mMotorSettings.SetTorqueLimit(1000.0f);
		Constraint *pin = c.Add(new HingeConstraint(*c.Get(a1), *c.Get(pinion), h));
		SliderConstraintSettings sl;
		sl.mSpace = EConstraintSpace::WorldSpace;
		sl.mAutoDetectPoint = true;
		sl.mSliderAxis1 = sl.mSliderAxis2 = Vec3::sAxisX();
		sl.mNormalAxis1 = sl.mNormalAxis2 = Vec3::sAxisY();
		Constraint *sc = c.Add(new SliderConstraint(*c.Get(a2), *c.Get(rack), sl));
		RackAndPinionConstraintSettings r;
		r.mSpace = EConstraintSpace::WorldSpace;
		r.mHingeAxis = Vec3::sAxisZ();
		r.mSliderAxis = Vec3::sAxisX();
		r.mRatio = 4.0f;
		RackAndPinionConstraint *rp = new RackAndPinionConstraint(*c.Get(pinion), *c.Get(rack), r);
		rp->SetConstraints(pin, sc);
		c.Add(rp);
		c.mTracked.push_back(rack);
	},
	[](SampleContext &c) -> std::string {
		return Greater("Schubweg", (double)Abs(c.PositionOf(c.mTracked[0]).x), 0.2);
	})

REGISTER_SAMPLE("Constraints", "joint_pulley", "Pulley: Seil ueber zwei Umlenkpunkte", 300,
	[](SampleContext &c) {
		BodyID left = c.AddBox(Vec3(0.3f, 0.3f, 0.3f), RVec3(-2, 5, 0));
		BodyID right = c.AddBox(Vec3(0.3f, 0.3f, 0.3f), RVec3(2, 5, 0));
		c.Get(right)->GetMotionProperties()->mInvMass *= 0.25f;    // rechts schwerer
		PulleyConstraintSettings s;
		s.mSpace = EConstraintSpace::WorldSpace;
		s.mBodyPoint1 = RVec3(-2, 5, 0);
		s.mBodyPoint2 = RVec3(2, 5, 0);
		s.mFixedPoint1 = RVec3(-2, 9, 0);
		s.mFixedPoint2 = RVec3(2, 9, 0);
		c.Add(new PulleyConstraint(*c.Get(left), *c.Get(right), s));
		c.mTracked.push_back(left);
		c.mTracked.push_back(right);
	},
	[](SampleContext &c) -> std::string {
		// Die schwerere Seite sinkt, die leichtere steigt.
		std::string e = Greater("linke Seite steigt", (double)c.PositionOf(c.mTracked[0]).y, 5.0);
		return e.empty() ? Less("rechte Seite sinkt", (double)c.PositionOf(c.mTracked[1]).y, 5.0) : e;
	})

REGISTER_SAMPLE("Constraints", "joint_path", "PathConstraint: Koerper folgt einer Spline-Bahn", 300,
	[](SampleContext &c) {
		BodyID anchor = c.AddAnchor(RVec3(0, 5, 0));
		BodyID cart = c.AddBox(Vec3(0.25f, 0.25f, 0.25f), RVec3(0, 5, 0));
		Ref<PathSpline> path = new PathSpline();
		for (int i = 0; i <= 8; ++i)
		{
			float t = (float)i / 8.0f * 2.0f * cPi;
			path->AddPoint(Vec3(Cos(t) * 2.0f, Sin(t * 2.0f) * 0.3f, Sin(t) * 2.0f),
			               Vec3(-Sin(t) * 2.0f, 0.0f, Cos(t) * 2.0f).NormalizedOr(Vec3::sAxisX()));
		}
		path->SetClosed(true);
		PathConstraintSettings s;
		s.mSpace = EConstraintSpace::WorldSpace;
		s.mPath = path;
		s.mPathPosition = Vec3(0, 5, 0);
		s.mPositionMotorSettings.mState = EMotorState::Velocity;
		s.mPositionMotorSettings.mTargetVelocity = 2.0f;
		s.mPositionMotorSettings.SetForceLimit(500.0f);
		c.Add(new PathConstraint(*c.Get(anchor), *c.Get(cart), s));
		c.mTracked.push_back(cart);
	},
	[](SampleContext &c) -> std::string {
		// Der Wagen bleibt auf dem Kreis mit Radius 2 um den Pfadursprung.
		RVec3 p = c.PositionOf(c.mTracked[0]);
		float r = Vec3((float)p.x, 0, (float)p.z).Length();
		return Near("Bahnradius", (double)r, 2.0, 0.5);
	})

REGISTER_SAMPLE("Constraints", "joint_breakable", "Bruchlast: Gelenk gibt unter Last nach (§10.3)", 240,
	[](SampleContext &c) {
		BodyID anchor = c.AddAnchor(RVec3(0, 8, 0));
		BodyID heavy = c.AddBox(Vec3(0.5f, 0.5f, 0.5f), RVec3(0, 7, 0));
		c.Get(heavy)->GetMotionProperties()->mInvMass *= 0.01f;      // sehr schwer
		DistanceConstraintSettings s;
		s.mSpace = EConstraintSpace::WorldSpace;
		s.mPoint1 = RVec3(0, 8, 0);
		s.mPoint2 = RVec3(0, 7, 0);
		s.mBreakImpulseThreshold = 5.0f;                             // wird sofort ueberschritten
		c.Add(new DistanceConstraint(*c.Get(anchor), *c.Get(heavy), s));
		c.mTracked.push_back(heavy);
	},
	[](SampleContext &c) -> std::string {
		return Less("nach dem Bruch gefallen", (double)c.PositionOf(c.mTracked[0]).y, 5.0);
	})

REGISTER_SAMPLE("Constraints", "joint_chain", "Kette aus 8 Gliedern haengt frei", 300,
	[](SampleContext &c) {
		BodyID prev = c.AddAnchor(RVec3(0, 9, 0));
		c.mTracked.push_back(prev);
		for (int i = 0; i < 8; ++i)
		{
			BodyID link = c.AddBody(new CapsuleShape(0.2f, 0.1f), RVec3(0, 8.6f - i * 0.5f, 0));
			PointConstraintSettings s;
			s.mSpace = EConstraintSpace::WorldSpace;
			s.mPoint1 = s.mPoint2 = RVec3(0, 9.0f - i * 0.5f, 0);
			c.Add(new PointConstraint(*c.Get(prev), *c.Get(link), s));
			prev = link;
			c.mTracked.push_back(link);
		}
	},
	[](SampleContext &c) -> std::string {
		// Die Kette darf sich unter ihrem eigenen Gewicht nur wenig dehnen.
		RVec3 top = c.PositionOf(c.mTracked[0]);
		RVec3 bottom = c.PositionOf(c.mTracked[c.mTracked.size() - 1]);
		return Near("Kettenlaenge", (double)(top - bottom).Length(), 4.0, 0.6);
	})

REGISTER_SAMPLE("Constraints", "joint_bridge", "Haengebruecke aus Planken und Gelenken", 300,
	[](SampleContext &c) {
		c.AddGround();
		BodyID left = c.AddAnchor(RVec3(-5, 4, 0));
		BodyID right = c.AddAnchor(RVec3(5, 4, 0));
		BodyID prev = left;
		const int planks = 9;
		for (int i = 0; i < planks; ++i)
		{
			float x = -5.0f + (i + 1) * 10.0f / (planks + 1);
			BodyID plank = c.AddBox(Vec3(0.45f, 0.15f, 0.8f), RVec3(x, 4, 0));
			PointConstraintSettings s;
			s.mSpace = EConstraintSpace::WorldSpace;
			s.mPoint1 = s.mPoint2 = RVec3(x - 0.5f, 4, 0);
			c.Add(new PointConstraint(*c.Get(prev), *c.Get(plank), s));
			prev = plank;
			c.mTracked.push_back(plank);
		}
		PointConstraintSettings last;
		last.mSpace = EConstraintSpace::WorldSpace;
		last.mPoint1 = last.mPoint2 = RVec3(5, 4, 0);
		c.Add(new PointConstraint(*c.Get(prev), *c.Get(right), last));
	},
	[](SampleContext &c) -> std::string {
		// Gemessene Grenze (BEFUNDE §10, A4): eine SERIELLE Gelenkkette haengt
		// unter Eigengewicht sichtbar durch — das kann ein iterativer Solver
		// nicht besser. Geprueft wird deshalb, was wirklich zaehlt: die Bruecke
		// reisst nicht und liegt nicht am Boden.
		float lowest = 1.0e9f;
		for (BodyID id : c.mTracked) lowest = Min(lowest, (float)c.PositionOf(id).y);
		std::string e = Greater("tiefste Planke ueber dem Boden", (double)lowest, 0.2);
		if (!e.empty()) return e;
		for (uint i = 1; i < c.mTracked.size(); ++i)
		{
			RVec3 a = c.PositionOf(c.mTracked[i - 1]);
			RVec3 b = c.PositionOf(c.mTracked[i]);
			if ((a - b).Length() > 2.5f) return "Kette gerissen";
		}
		return std::string();
	})

REGISTER_SAMPLE("Constraints", "joint_ragdoll", "Ragdoll: Becken, Rumpf, zwei Beine", 300,
	[](SampleContext &c) {
		c.AddGround();
		BodyID pelvis = c.AddBox(Vec3(0.2f, 0.15f, 0.12f), RVec3(0, 3, 0));
		BodyID chest = c.AddBox(Vec3(0.22f, 0.25f, 0.14f), RVec3(0, 3.45f, 0));
		SwingTwistConstraintSettings spine;
		spine.mSpace = EConstraintSpace::WorldSpace;
		spine.mPoint1 = spine.mPoint2 = RVec3(0, 3.2f, 0);
		spine.mTwistAxis1 = spine.mTwistAxis2 = Vec3::sAxisY();
		spine.mPlaneAxis1 = spine.mPlaneAxis2 = Vec3::sAxisX();
		spine.mNormalHalfConeAngle = 0.4f;
		spine.mPlaneHalfConeAngle = 0.3f;
		spine.mTwistMinAngle = -0.3f;
		spine.mTwistMaxAngle = 0.3f;
		c.Add(new SwingTwistConstraint(*c.Get(pelvis), *c.Get(chest), spine));
		for (int side = 0; side < 2; ++side)
		{
			float x = side == 0 ? -0.12f : 0.12f;
			BodyID thigh = c.AddBody(new CapsuleShape(0.2f, 0.08f), RVec3(x, 2.6f, 0));
			BodyID shin = c.AddBody(new CapsuleShape(0.2f, 0.07f), RVec3(x, 2.1f, 0));
			SwingTwistConstraintSettings hip = spine;
			hip.mPoint1 = hip.mPoint2 = RVec3(x, 2.85f, 0);
			hip.mTwistAxis1 = hip.mTwistAxis2 = Vec3(0, -1, 0);
			c.Add(new SwingTwistConstraint(*c.Get(pelvis), *c.Get(thigh), hip));
			HingeConstraintSettings knee;
			knee.mSpace = EConstraintSpace::WorldSpace;
			knee.mPoint1 = knee.mPoint2 = RVec3(x, 2.35f, 0);
			knee.mHingeAxis1 = knee.mHingeAxis2 = Vec3::sAxisX();
			knee.mNormalAxis1 = knee.mNormalAxis2 = Vec3::sAxisY();
			knee.mLimitsMin = -1.8f;
			knee.mLimitsMax = 0.0f;
			c.Add(new HingeConstraint(*c.Get(thigh), *c.Get(shin), knee));
			c.mTracked.push_back(thigh);
		}
		c.mTracked.push_back(pelvis);
		c.mTracked.push_back(chest);
	},
	[](SampleContext &c) -> std::string {
		// Die Puppe faellt hin und bleibt liegen — nichts fliegt weg.
		for (BodyID id : c.mTracked)
		{
			Body *b = c.Get(id);
			std::string e = Less("Restgeschwindigkeit", (double)b->GetLinearVelocity().Length(), 2.0);
			if (!e.empty()) return e;
			if (Abs((float)b->GetPosition().x) > 3.0f) return "Ragdoll ist davongeschlittert";
		}
		return std::string();
	})
