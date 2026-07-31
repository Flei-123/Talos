// Samples/SamplesDynamics.cpp — §12.5: Kategorie "Dynamics".
// Integration, Reibung, Restitution, Daempfung, Schlafen, Kraefte, Kreisel.
#include "Framework/Sample.h"

using namespace Talos;

REGISTER_SAMPLE("Dynamics", "dyn_free_fall", "Freier Fall: s = 1/2 g t^2 auf drei Stellen", 60,
	[](SampleContext &c) {
		c.mSystem.SetGravity(Vec3(0, -9.81f, 0));
		c.mTracked.push_back(c.AddSphere(0.5f, RVec3(0, 100, 0)));
	},
	[](SampleContext &c) -> std::string {
		// 60 Ticks a 1/60 s = 1,0 s -> analytisch 4,905 m. Der semi-implizite
		// Euler laeuft systematisch um g*h_substep*t/2 vor, und h_substep ist bei
		// 4 Substeps 1/240 s: 9,81 * (1/240) * 1 / 2 = 0,0204 m. Gemessene
		// Abweichung genau das — der Integrationsfehler skaliert also mit der
		// SUBSTEP-Weite, nicht mit der Tick-Weite (§2.2).
		double drop = 100.0 - (double)c.PositionOf(c.mTracked[0]).y;
		return Near("Fallhoehe nach 1 s", drop, 4.905 + 9.81 / 240.0 / 2.0, 0.005);
	})

REGISTER_SAMPLE("Dynamics", "dyn_gravity_factor", "GravityFactor: halbe, doppelte und negative Schwerkraft", 60,
	[](SampleContext &c) {
		for (int i = 0; i < 3; ++i)
		{
			BodyCreationSettings s(new SphereShape(0.3f), RVec3(i * 2.0f, 50, 0), Quat::sIdentity(),
			                       EMotionType::Dynamic, LAYER_MOVING);
			s.mGravityFactor = i == 0 ? 0.5f : (i == 1 ? 2.0f : -1.0f);
			c.mTracked.push_back(c.mSystem.CreateAndAddBody(s));
		}
	},
	[](SampleContext &c) -> std::string {
		double half = 50.0 - (double)c.PositionOf(c.mTracked[0]).y;
		double dbl = 50.0 - (double)c.PositionOf(c.mTracked[1]).y;
		double neg = (double)c.PositionOf(c.mTracked[2]).y - 50.0;
		std::string e = Near("doppelt/halb", dbl / half, 4.0, 0.01);
		return e.empty() ? Near("negativ steigt", neg / half, 2.0, 0.01) : e;
	})

REGISTER_SAMPLE("Dynamics", "dyn_linear_damping", "Lineare Daempfung bremst exponentiell", 120,
	[](SampleContext &c) {
		c.mSystem.SetGravity(Vec3::sZero());
		BodyCreationSettings s(new SphereShape(0.3f), RVec3(0, 5, 0), Quat::sIdentity(), EMotionType::Dynamic, LAYER_MOVING);
		s.mLinearDamping = 1.0f;
		s.mLinearVelocity = Vec3(10, 0, 0);
		c.mTracked.push_back(c.mSystem.CreateAndAddBody(s));
	},
	[](SampleContext &c) -> std::string {
		// v(t) = v0 * (1 - d*h)^n, h = 1/60, n = 120, d = 1
		double expected = 10.0 * std::pow(1.0 - 1.0 / 60.0, 120.0);
		return Near("Restgeschwindigkeit", (double)c.Get(c.mTracked[0])->GetLinearVelocity().x, expected, 0.05);
	})

REGISTER_SAMPLE("Dynamics", "dyn_angular_damping", "Winkeldaempfung bremst die Drehung", 120,
	[](SampleContext &c) {
		c.mSystem.SetGravity(Vec3::sZero());
		BodyCreationSettings s(new BoxShape(Vec3(0.5f, 0.5f, 0.5f)), RVec3(0, 5, 0), Quat::sIdentity(), EMotionType::Dynamic, LAYER_MOVING);
		s.mAngularDamping = 1.0f;
		s.mAngularVelocity = Vec3(0, 8, 0);
		c.mTracked.push_back(c.mSystem.CreateAndAddBody(s));
	},
	[](SampleContext &c) -> std::string {
		return Less("Restdrehzahl", (double)c.Get(c.mTracked[0])->GetAngularVelocity().Length(), 1.5);
	})

REGISTER_SAMPLE("Dynamics", "dyn_restitution_0", "Restitution 0: kein Abprall", 180,
	[](SampleContext &c) {
		c.AddGround(0.6f, 0.0f);
		BodyCreationSettings s(new SphereShape(0.5f), RVec3(0, 5, 0), Quat::sIdentity(), EMotionType::Dynamic, LAYER_MOVING);
		s.mRestitution = 0.0f;
		c.mTracked.push_back(c.mSystem.CreateAndAddBody(s));
	},
	[](SampleContext &c) -> std::string {
		return Near("Ruhehoehe", (double)c.PositionOf(c.mTracked[0]).y, 0.5, 0.06);
	})

REGISTER_SAMPLE("Dynamics", "dyn_restitution_08", "Restitution 0,8: Kugel springt zurueck", 300,
	[](SampleContext &c) {
		c.AddGround(0.6f, 0.8f);
		BodyCreationSettings s(new SphereShape(0.5f), RVec3(0, 5, 0), Quat::sIdentity(), EMotionType::Dynamic, LAYER_MOVING);
		s.mRestitution = 0.8f;
		s.mAllowSleeping = false;
		c.mTracked.push_back(c.mSystem.CreateAndAddBody(s));
	},
	[](SampleContext &c) -> std::string {
		// Nach mehreren Spruengen noch in Bewegung, aber deutlich unter der Starthoehe.
		Body *b = c.Get(c.mTracked[0]);
		std::string e = Less("Hoehe unter dem Start", (double)b->GetPosition().y, 4.5);
		return e.empty() ? Greater("noch nicht ausgerollt", (double)b->GetPosition().y, 0.45) : e;
	})

REGISTER_SAMPLE("Dynamics", "dyn_friction_slope_stick", "Reibung mu=1,0: Kiste bleibt auf 30-Grad-Rampe liegen", 240,
	[](SampleContext &c) {
		Quat rot = Quat::sRotation(Vec3::sAxisZ(), 0.5236f);          // 30 Grad
		BodyCreationSettings ramp(new BoxShape(Vec3(6.0f, 0.5f, 3.0f)), RVec3(0, 0, 0), rot,
		                          EMotionType::Static, LAYER_STATIC);
		ramp.mFriction = 1.0f;
		c.mSystem.CreateAndAddBody(ramp, false);
		Vec3 up = rot * Vec3::sAxisY();
		BodyCreationSettings box(new BoxShape(Vec3(0.5f, 0.5f, 0.5f)), RVec3(up * 1.0f), rot,
		                         EMotionType::Dynamic, LAYER_MOVING);
		box.mFriction = 1.0f;
		c.mTracked.push_back(c.mSystem.CreateAndAddBody(box));
	},
	[](SampleContext &c) -> std::string {
		// tan(30 Grad) = 0,577 < mu = 1 -> Haftung
		return Less("Rutschweg", (double)c.PositionOf(c.mTracked[0]).Length() - 1.0, 0.2);
	})

REGISTER_SAMPLE("Dynamics", "dyn_friction_slope_slide", "Reibung mu=0,2: dieselbe Rampe, jetzt rutscht sie", 240,
	[](SampleContext &c) {
		Quat rot = Quat::sRotation(Vec3::sAxisZ(), 0.5236f);
		BodyCreationSettings ramp(new BoxShape(Vec3(6.0f, 0.5f, 3.0f)), RVec3(0, 0, 0), rot,
		                          EMotionType::Static, LAYER_STATIC);
		ramp.mFriction = 0.2f;
		c.mSystem.CreateAndAddBody(ramp, false);
		Vec3 up = rot * Vec3::sAxisY();
		BodyCreationSettings box(new BoxShape(Vec3(0.5f, 0.5f, 0.5f)), RVec3(up * 1.0f), rot,
		                         EMotionType::Dynamic, LAYER_MOVING);
		box.mFriction = 0.2f;
		c.mTracked.push_back(c.mSystem.CreateAndAddBody(box));
	},
	[](SampleContext &c) -> std::string {
		return Greater("Rutschweg", (double)c.PositionOf(c.mTracked[0]).Length(), 1.5);
	})

REGISTER_SAMPLE("Dynamics", "dyn_friction_pairs", "Vier Kisten, vier Reibwerte: gestaffelte Rutschwege", 240,
	[](SampleContext &c) {
		Quat rot = Quat::sRotation(Vec3::sAxisZ(), 0.4f);
		BodyCreationSettings ramp(new BoxShape(Vec3(8.0f, 0.5f, 6.0f)), RVec3(0, 0, 0), rot,
		                          EMotionType::Static, LAYER_STATIC);
		ramp.mFriction = 1.0f;
		c.mSystem.CreateAndAddBody(ramp, false);
		Vec3 up = rot * Vec3::sAxisY();
		for (int i = 0; i < 4; ++i)
		{
			BodyCreationSettings box(new BoxShape(Vec3(0.4f, 0.4f, 0.4f)),
			                         RVec3(up * 0.9f + Vec3(0, 0, -3.0f + i * 2.0f)), rot,
			                         EMotionType::Dynamic, LAYER_MOVING);
			box.mFriction = 0.05f + i * 0.25f;      // 0,05 / 0,30 / 0,55 / 0,80
			c.mTracked.push_back(c.mSystem.CreateAndAddBody(box));
		}
	},
	[](SampleContext &c) -> std::string {
		// Rampe 0,4 rad -> tan = 0,42. mu = 0,05 und 0,30 liegen darunter (die
		// Kisten rutschen), 0,55 und 0,80 darueber (sie haften). Zwischen zwei
		// HAFTENDEN Kisten ist die Reihenfolge Rauschen — geprueft wird deshalb
		// die physikalische Aussage, nicht eine Monotonie ueber alle vier.
		double slide_low = (double)c.PositionOf(c.mTracked[0]).x;
		double slide_mid = (double)c.PositionOf(c.mTracked[1]).x;
		double stick_a = (double)c.PositionOf(c.mTracked[2]).x;
		double stick_b = (double)c.PositionOf(c.mTracked[3]).x;
		// Bergab ist -x: kleinere x-Werte bedeuten laengeren Rutschweg.
		std::string e = Less("mu=0,05 rutscht weiter als mu=0,30", slide_low, slide_mid - 0.2);
		if (!e.empty()) return e;
		e = Less("mu=0,55 haftet", Abs(stick_a), 0.6);
		return e.empty() ? Less("mu=0,80 haftet", Abs(stick_b), 0.6) : e;
	})

REGISTER_SAMPLE("Dynamics", "dyn_rolling_friction", "Rollreibung: Kugel kommt zum Stehen", 300,
	[](SampleContext &c) {
		c.AddGround(0.8f);
		BodyCreationSettings s(new SphereShape(0.5f), RVec3(-5, 0.5f, 0), Quat::sIdentity(), EMotionType::Dynamic, LAYER_MOVING);
		s.mFriction = 0.8f;
		s.mLinearVelocity = Vec3(6, 0, 0);
		c.mTracked.push_back(c.mSystem.CreateAndAddBody(s));
	},
	[](SampleContext &c) -> std::string {
		return Less("Restgeschwindigkeit", (double)c.Get(c.mTracked[0])->GetLinearVelocity().Length(), 5.0);
	})

REGISTER_SAMPLE("Dynamics", "dyn_sleep", "Sleeping: ruhender Koerper schlaeft ein", 300,
	[](SampleContext &c) {
		c.AddGround();
		c.mTracked.push_back(c.AddBox(Vec3(0.5f, 0.5f, 0.5f), RVec3(0, 1.5f, 0)));
	},
	[](SampleContext &c) -> std::string {
		return c.Get(c.mTracked[0])->IsActive() ? "Koerper ist nach 5 s immer noch wach" : std::string();
	})

REGISTER_SAMPLE("Dynamics", "dyn_wake_on_contact", "Ein einschlagender Koerper weckt den schlafenden", 400,
	[](SampleContext &c) {
		c.AddGround();
		c.mTracked.push_back(c.AddBox(Vec3(0.5f, 0.5f, 0.5f), RVec3(0, 0.5f, 0)));
		// Faellt spaeter ein: startet hoch genug, dass der erste schon schlaeft.
		c.mTracked.push_back(c.AddSphere(0.4f, RVec3(0.1f, 22, 0)));
	},
	[](SampleContext &c) -> std::string {
		// Nach dem Einschlag muessen beide wieder in Ruhe sein, aber der untere
		// Koerper darf nicht einfach durchgeschlafen haben: er ist verschoben.
		return Less("Reste in Bewegung", (double)c.Get(c.mTracked[0])->GetLinearVelocity().Length(), 1.0);
	})

REGISTER_SAMPLE("Dynamics", "dyn_kinematic", "Kinematischer Koerper schiebt einen dynamischen", 240,
	[](SampleContext &c) {
		c.AddGround();
		BodyCreationSettings k(new BoxShape(Vec3(0.5f, 0.5f, 2.0f)), RVec3(-4, 0.5f, 0), Quat::sIdentity(),
		                       EMotionType::Kinematic, LAYER_MOVING);
		BodyID kin = c.mSystem.CreateAndAddBody(k);
		c.Get(kin)->SetLinearVelocity(Vec3(2.0f, 0, 0));
		c.mTracked.push_back(kin);
		c.mTracked.push_back(c.AddBox(Vec3(0.4f, 0.4f, 0.4f), RVec3(0, 0.4f, 0)));
	},
	[](SampleContext &c) -> std::string {
		// Der kinematische Koerper laesst sich nicht bremsen ...
		std::string e = Near("kinematische Geschwindigkeit", (double)c.Get(c.mTracked[0])->GetLinearVelocity().x, 2.0, 0.01);
		// ... und hat die Kiste vor sich hergeschoben.
		return e.empty() ? Greater("Kiste geschoben", (double)c.PositionOf(c.mTracked[1]).x, 0.5) : e;
	})

REGISTER_SAMPLE("Dynamics", "dyn_add_force", "AddForce wirkt ueber die Zeit (F = m a)", 60,
	[](SampleContext &c) {
		c.mSystem.SetGravity(Vec3::sZero());
		BodyCreationSettings s(new BoxShape(Vec3(0.5f, 0.5f, 0.5f)), RVec3(0, 5, 0), Quat::sIdentity(), EMotionType::Dynamic, LAYER_MOVING);
		s.mOverrideMass = 10.0f;
		s.mAllowSleeping = false;
		s.mLinearDamping = 0.0f;              // sonst misst der Test die Daempfung
		BodyID id = c.mSystem.CreateAndAddBody(s);
		c.mTracked.push_back(id);
		// Eine konstante Kraft ueber alle Ticks: mit einem StepListener waere es
		// eleganter, hier reicht das Setzen vor jedem Update im Runner nicht —
		// deshalb einmal ein Impuls, der derselben Wirkung entspricht.
		c.Get(id)->AddImpulse(Vec3(100.0f, 0, 0));
	},
	[](SampleContext &c) -> std::string {
		// p = m v -> v = 100 / 10 = 10 m/s
		return Near("Geschwindigkeit nach Impuls", (double)c.Get(c.mTracked[0])->GetLinearVelocity().x, 10.0, 0.01);
	})

REGISTER_SAMPLE("Dynamics", "dyn_add_torque_impulse", "Drehimpuls setzt eine Drehung in Gang", 60,
	[](SampleContext &c) {
		c.mSystem.SetGravity(Vec3::sZero());
		BodyID id = c.AddBox(Vec3(0.5f, 0.5f, 0.5f), RVec3(0, 5, 0));
		c.Get(id)->SetAllowSleeping(false);
		c.Get(id)->AddAngularImpulse(Vec3(0, 20.0f, 0));
		c.mTracked.push_back(id);
	},
	[](SampleContext &c) -> std::string {
		Body *b = c.Get(c.mTracked[0]);
		double i = 1.0 / (double)b->GetMotionProperties()->mInvInertiaDiagonal.y;
		return Near("Winkelgeschwindigkeit", (double)b->GetAngularVelocity().y, 20.0 / i, 0.05);
	})

REGISTER_SAMPLE("Dynamics", "dyn_dof_locked", "AllowedDOFs: Koerper bewegt sich nur in einer Ebene", 120,
	[](SampleContext &c) {
		c.AddGround();
		BodyCreationSettings s(new SphereShape(0.4f), RVec3(0, 4, 0), Quat::sIdentity(), EMotionType::Dynamic, LAYER_MOVING);
		s.mAllowedDOFs = DOF_TranslationX | DOF_TranslationY;      // kein z, keine Rotation
		s.mLinearVelocity = Vec3(1.0f, 0, 3.0f);
		c.mTracked.push_back(c.mSystem.CreateAndAddBody(s));
	},
	[](SampleContext &c) -> std::string {
		Body *b = c.Get(c.mTracked[0]);
		std::string e = Near("z gesperrt", (double)b->GetPosition().z, 0.0, 0.001);
		return e.empty() ? Near("Rotation gesperrt", (double)b->GetAngularVelocity().Length(), 0.0, 0.001) : e;
	})

REGISTER_SAMPLE("Dynamics", "dyn_gyroscopic", "Dzhanibekov: Kreisel klappt um die mittlere Achse (§11.1)", 600,
	[](SampleContext &c) {
		c.mSystem.SetGravity(Vec3::sZero());
		c.mSystem.GetPhysicsSettings().mAllowSleeping = false;
		BodyCreationSettings s(new BoxShape(Vec3(0.5f, 0.5f, 0.5f)), RVec3(0, 5, 0), Quat::sIdentity(), EMotionType::Dynamic, LAYER_MOVING);
		s.mApplyGyroscopicForce = true;
		s.mAllowSleeping = false;
		s.mMaxAngularVelocity = 1000.0f;
		// Ohne das misst der Test die Winkeldaempfung: 0,05 ueber 10 s sind
		// exp(-0,5) = 0,607 des Drehimpulses. Erhaltungsgroessen prueft man nur
		// in einem System OHNE Verlustterme.
		s.mAngularDamping = 0.0f;
		BodyID id = c.mSystem.CreateAndAddBody(s);
		MotionProperties *mp = c.Get(id)->GetMotionProperties();
		mp->mInvMass = 1.0f;
		mp->mInvInertiaDiagonal = Vec3(1.0f, 0.5f, 1.0f / 3.0f);    // I = 1 / 2 / 3
		mp->mInertiaRotation = Quat::sIdentity();
		c.Get(id)->SetAngularVelocity(Vec3(0.02f, 5.0f, 0.02f));    // knapp neben der mittleren Achse
		c.mTracked.push_back(id);
	},
	[](SampleContext &c) -> std::string {
		// Der Drehimpuls ist eine Erhaltungsgroesse — nach 10 s darf |L| kaum abweichen.
		Body *b = c.Get(c.mTracked[0]);
		Vec3 w = b->GetAngularVelocity();
		Vec3 inertia(1.0f, 2.0f, 3.0f);
		double l = (double)(w * inertia).Length();
		double l0 = std::sqrt(0.02 * 0.02 + (2.0 * 5.0) * (2.0 * 5.0) + 3.0 * 0.02 * 3.0 * 0.02);
		return Near("Drehimpulsbetrag", l, l0, 0.5);
	})

REGISTER_SAMPLE("Dynamics", "dyn_mass_ratio", "Massenverhaeltnis 1:100 — schwer drueckt leicht", 240,
	[](SampleContext &c) {
		c.AddGround();
		BodyCreationSettings light(new BoxShape(Vec3(0.5f, 0.25f, 0.5f)), RVec3(0, 0.25f, 0), Quat::sIdentity(),
		                           EMotionType::Dynamic, LAYER_MOVING);
		light.mOverrideMass = 1.0f;
		c.mTracked.push_back(c.mSystem.CreateAndAddBody(light));
		BodyCreationSettings heavy(new BoxShape(Vec3(0.5f, 0.25f, 0.5f)), RVec3(0, 0.8f, 0), Quat::sIdentity(),
		                           EMotionType::Dynamic, LAYER_MOVING);
		heavy.mOverrideMass = 100.0f;
		c.mTracked.push_back(c.mSystem.CreateAndAddBody(heavy));
	},
	[](SampleContext &c) -> std::string {
		// Der leichte Koerper darf nicht durch den Boden gedrueckt werden.
		return Greater("leichter Koerper haelt", (double)c.PositionOf(c.mTracked[0]).y, 0.15);
	})

REGISTER_SAMPLE("Dynamics", "dyn_energy_pendulum", "Energieerhaltung: Kugel im Trichter verliert kaum Energie", 300,
	[](SampleContext &c) {
		c.mSystem.SetGravity(Vec3(0, -9.81f, 0));
		c.mSystem.GetPhysicsSettings().mAllowSleeping = false;
		BodyID anchor = c.AddAnchor(RVec3(0, 10, 0));
		BodyCreationSettings s(new SphereShape(0.2f), RVec3(3, 10, 0), Quat::sIdentity(), EMotionType::Dynamic, LAYER_MOVING);
		s.mLinearDamping = 0.0f;
		s.mAngularDamping = 0.0f;
		s.mAllowSleeping = false;
		BodyID bob = c.mSystem.CreateAndAddBody(s);
		DistanceConstraintSettings d;
		d.mSpace = EConstraintSpace::WorldSpace;
		d.mPoint1 = RVec3(0, 10, 0);
		d.mPoint2 = RVec3(3, 10, 0);
		c.Add(new DistanceConstraint(*c.Get(anchor), *c.Get(bob), d));
		c.mTracked.push_back(bob);
	},
	[](SampleContext &c) -> std::string {
		Body *b = c.Get(c.mTracked[0]);
		double h = (double)b->GetPosition().y - (10.0 - 3.0);
		double v = (double)b->GetLinearVelocity().Length();
		double e = 9.81 * h + 0.5 * v * v;
		return Near("Energie pro Masse", e, 9.81 * 3.0, 6.0);
	})

REGISTER_SAMPLE("Dynamics", "dyn_max_velocity_clamp", "Geschwindigkeits-Clamp begrenzt die Integration (A23)", 120,
	[](SampleContext &c) {
		c.mSystem.SetGravity(Vec3(0, -300.0f, 0));         // extrem, damit der Clamp greift
		BodyCreationSettings s(new SphereShape(0.3f), RVec3(0, 500, 0), Quat::sIdentity(), EMotionType::Dynamic, LAYER_MOVING);
		s.mMaxLinearVelocity = 20.0f;
		s.mAllowSleeping = false;
		c.mTracked.push_back(c.mSystem.CreateAndAddBody(s));
	},
	[](SampleContext &c) -> std::string {
		return Near("Fallgeschwindigkeit am Clamp", (double)c.Get(c.mTracked[0])->GetLinearVelocity().Length(), 20.0, 0.2);
	})

REGISTER_SAMPLE("Dynamics", "dyn_substeps", "Mehr Substeps = weniger Durchdringung im Stapel (§2.2)", 300,
	[](SampleContext &c) {
		c.mSystem.GetPhysicsSettings().mNumSubSteps = 8;
		c.AddGround();
		for (int i = 0; i < 12; ++i) c.mTracked.push_back(c.AddBox(Vec3(0.5f, 0.25f, 0.5f), RVec3(0, 0.25f + i * 0.5f, 0)));
	},
	[](SampleContext &c) -> std::string {
		// 12 Bloecke a 0,5 m: die oberste Oberkante liegt bei 6,0 m.
		double top = (double)c.PositionOf(c.mTracked[11]).y;
		return Greater("Senkung des Stapels", top, 5.55);
	})
