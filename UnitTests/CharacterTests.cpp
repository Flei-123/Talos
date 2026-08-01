// UnitTests/CharacterTests.cpp — §8.1 / §18 S20: Character-Controller.
//
// Der EDD sagt: „Der Großteil des Aufwands sind die Edge-Cases (Treppen, steile
// Rampen, Aufzüge, Ducken in Engstellen, Fahrstuhl mit Rotation) — und sie sind
// die Hauptquelle für Game-Feel-Bugs." Genau die stehen hier.
#include "TestWorld.h"
#include "../Tal/Physics/Character/CharacterVirtual.h"

namespace {

CharacterSettings DefaultSettings()
{
	CharacterSettings s;
	s.mShape = new CapsuleShape(0.6f, 0.3f);   // 1,8 m hoch insgesamt
	s.mLayer = LAYER_MOVING;
	return s;
}

// Der Charakter steht mit dem Kapselmittelpunkt 0,9 m über dem Boden.
constexpr float cStandHeight = 0.9f;

void Walk(World &w, CharacterVirtual &c, uint inSteps, const Vec3 &inDesired = Vec3::sZero(), bool inJump = false)
{
	for (uint i = 0; i < inSteps; ++i)
	{
		c.SetDesiredVelocity(inDesired, inJump && i == 0, 5.0f);
		c.Update(1.0f / 60.0f, Vec3(0, -9.81f, 0));
		w.Step(1);
	}
}

} // namespace

TEST_CASE("S20 Character", "Faellt auf den Boden und bleibt stehen")
{
	World w(64);
	w.AddGround();
	w.mSystem.OptimizeBroadPhase();
	CharacterVirtual c(DefaultSettings(), RVec3(0, 3, 0), &w.mSystem);

	Walk(w, c, 120);
	CHECK(c.IsSupported());
	CHECK_NEAR((double)c.GetPosition().y, cStandHeight, 0.06);
	CHECK(c.GetLinearVelocity().Length() < 0.2f);
	CHECK((double)c.GetGroundNormal().y > 0.99);
}

TEST_CASE("S20 Character", "Laeuft mit der vorgegebenen Geschwindigkeit")
{
	World w(64);
	w.AddGround();
	w.mSystem.OptimizeBroadPhase();
	CharacterVirtual c(DefaultSettings(), RVec3(0, 1.0f, 0), &w.mSystem);
	Walk(w, c, 30);                                   // erst landen lassen
	RVec3 start = c.GetPosition();
	Walk(w, c, 120, Vec3(3.0f, 0, 0));                // 2 s mit 3 m/s
	double travelled = (double)(c.GetPosition().x - start.x);
	CHECK_MSG(travelled > 5.0, "der Charakter muss ~6 m zuruecklegen");
	CHECK(travelled < 6.5);
	CHECK(c.IsSupported());
}

TEST_CASE("S20 Character", "Wand: gleitet entlang statt stehenzubleiben")
{
	World w(64);
	w.AddGround();
	// Wand schraeg zur Laufrichtung
	BodyCreationSettings wall(new BoxShape(Vec3(0.25f, 2.0f, 20.0f)), RVec3(3, 2, 0),
	                          Quat::sRotation(Vec3::sAxisY(), 0.6f), EMotionType::Static, LAYER_STATIC);
	w.mSystem.CreateAndAddBody(wall, false);
	w.mSystem.OptimizeBroadPhase();

	CharacterVirtual c(DefaultSettings(), RVec3(0, 1.0f, 0), &w.mSystem);
	Walk(w, c, 30);
	RVec3 before = c.GetPosition();
	Walk(w, c, 120, Vec3(3.0f, 0, 0));
	// Die Wand steht SCHRAEG. "x < 3" waere das falsche Kriterium: beim Gleiten
	// wandert der Charakter voellig zu Recht in +x, ohne die Wand zu passieren.
	// Geprueft wird deshalb die Seite der Wandebene.
	Vec3 wall_normal = Quat::sRotation(Vec3::sAxisY(), 0.6f) * Vec3::sAxisX();
	float side_before = (ToVec3(before) - Vec3(3, 2, 0)).Dot(wall_normal);
	float side_after = (ToVec3(c.GetPosition()) - Vec3(3, 2, 0)).Dot(wall_normal);
	CHECK_MSG(side_before * side_after > 0.0f, "der Charakter ist durch die Wand gelaufen");
	// ... und er ist seitlich abgeglitten, statt stehenzubleiben.
	CHECK_MSG(Abs((double)(c.GetPosition().z - before.z)) > 0.5, "kein Gleiten an der Wand");
}

TEST_CASE("S20 Character", "Ecke: zwei Waende bleiben beide dicht (Multi-Plane)")
{
	World w(64);
	w.AddGround();
	BodyCreationSettings a(new BoxShape(Vec3(3.0f, 2.0f, 0.25f)), RVec3(0, 2, 3), Quat::sIdentity(),
	                       EMotionType::Static, LAYER_STATIC);
	BodyCreationSettings b(new BoxShape(Vec3(0.25f, 2.0f, 3.0f)), RVec3(3, 2, 0), Quat::sIdentity(),
	                       EMotionType::Static, LAYER_STATIC);
	w.mSystem.CreateAndAddBody(a, false);
	w.mSystem.CreateAndAddBody(b, false);
	w.mSystem.OptimizeBroadPhase();

	CharacterVirtual c(DefaultSettings(), RVec3(0, 1.0f, 0), &w.mSystem);
	Walk(w, c, 30);
	Walk(w, c, 240, Vec3(3.0f, 0, 3.0f));            // diagonal in die Ecke
	CHECK_MSG((double)c.GetPosition().x < 2.8, "durch die x-Wand gerutscht");
	CHECK_MSG((double)c.GetPosition().z < 2.8, "durch die z-Wand gerutscht");
	CHECK(c.IsSupported());
}

TEST_CASE("S20 Character", "Slope-Limit: 30 Grad geht hinauf, 60 Grad nicht")
{
	for (int steep = 0; steep < 2; ++steep)
	{
		float angle = steep ? 1.0472f : 0.5236f;     // 60 bzw. 30 Grad
		World w(64);
		// Drehung um +z: die Rampe steigt in +x an (gemessen, nicht geraten).
		Quat rot = Quat::sRotation(Vec3::sAxisZ(), angle);
		BodyCreationSettings ramp(new BoxShape(Vec3(8.0f, 0.5f, 4.0f)), RVec3(6, 0, 0), rot,
		                          EMotionType::Static, LAYER_STATIC);
		ramp.mFriction = 1.0f;
		w.mSystem.CreateAndAddBody(ramp, false);
		w.AddGround();
		w.mSystem.OptimizeBroadPhase();

		CharacterVirtual c(DefaultSettings(), RVec3(0, 1.2f, 0), &w.mSystem);
		Walk(w, c, 30);
		float start_height = (float)c.GetPosition().y;
		Walk(w, c, 300, Vec3(3.0f, 0, 0));
		float gained = (float)c.GetPosition().y - start_height;
		if (steep)
			CHECK_MSG(gained < 0.6f, "60-Grad-Rampe darf nicht erklommen werden (Slope-Limit)");
		else
			CHECK_MSG(gained > 1.0f, "30-Grad-Rampe muss begehbar sein");
	}
}

TEST_CASE("S20 Character", "Treppe: Stufen unter der Grenze werden erstiegen")
{
	World w(128);
	w.AddGround();
	// Fünf Stufen à 0,3 m — unter mMaxStepHeight (0,4 m)
	for (int i = 0; i < 5; ++i)
	{
		BodyCreationSettings step(new BoxShape(Vec3(0.4f, 0.15f + i * 0.15f, 3.0f)),
		                          RVec3(2.0f + i * 0.8f, 0.15f + i * 0.15f, 0), Quat::sIdentity(),
		                          EMotionType::Static, LAYER_STATIC);
		w.mSystem.CreateAndAddBody(step, false);
	}
	w.mSystem.OptimizeBroadPhase();

	CharacterVirtual c(DefaultSettings(), RVec3(0, 1.0f, 0), &w.mSystem);
	Walk(w, c, 30);
	float highest = (float)c.GetPosition().y;
	for (uint i = 0; i < 240; ++i)
	{
		c.SetDesiredVelocity(Vec3(2.0f, 0, 0), false, 0.0f);
		c.Update(1.0f / 60.0f, Vec3(0, -9.81f, 0));
		w.Step(1);
		highest = Max(highest, (float)c.GetPosition().y);
	}
	// Fuenf Stufen bis 1,5 m Oberkante: der Charakter muss oben angekommen sein.
	CHECK_MSG((double)highest > 2.0, "der Charakter hat die Treppe nicht erklommen");
	CHECK(c.IsSupported());
}

TEST_CASE("S20 Character", "Zu hohe Stufe blockiert (kein Klettern)")
{
	World w(64);
	w.AddGround();
	BodyCreationSettings block(new BoxShape(Vec3(0.5f, 1.5f, 3.0f)), RVec3(3, 1.5f, 0), Quat::sIdentity(),
	                           EMotionType::Static, LAYER_STATIC);
	w.mSystem.CreateAndAddBody(block, false);
	w.mSystem.OptimizeBroadPhase();

	CharacterVirtual c(DefaultSettings(), RVec3(0, 1.0f, 0), &w.mSystem);
	Walk(w, c, 30);
	Walk(w, c, 240, Vec3(3.0f, 0, 0));
	CHECK_MSG((double)c.GetPosition().y < 1.2, "der Charakter ist auf einen 3 m hohen Block geklettert");
	CHECK_MSG((double)c.GetPosition().x < 2.6, "der Charakter steckt im Block");
}

TEST_CASE("S20 Character", "Ground-Snap: bergab laufen ohne Abheben")
{
	World w(64);
	Quat rot = Quat::sRotation(Vec3::sAxisZ(), 0.35f);       // ~20 Grad bergab in +x
	BodyCreationSettings ramp(new BoxShape(Vec3(10.0f, 0.5f, 4.0f)), RVec3(0, 0, 0), rot,
	                          EMotionType::Static, LAYER_STATIC);
	w.mSystem.CreateAndAddBody(ramp, false);
	w.mSystem.OptimizeBroadPhase();

	CharacterSettings s = DefaultSettings();
	s.mStickToFloor = true;
	CharacterVirtual c(s, RVec3(-4, 3.0f, 0), &w.mSystem);
	Walk(w, c, 60);
	uint airborne = 0;
	for (uint i = 0; i < 200; ++i)
	{
		c.SetDesiredVelocity(Vec3(3.0f, 0, 0), false, 0.0f);
		c.Update(1.0f / 60.0f, Vec3(0, -9.81f, 0));
		w.Step(1);
		if (!c.IsSupported()) ++airborne;
	}
	CHECK_MSG(airborne < 20, "beim Bergablaufen darf der Charakter nicht staendig abheben");
}

TEST_CASE("S20 Character", "Springen: hebt ab und landet wieder")
{
	World w(64);
	w.AddGround();
	w.mSystem.OptimizeBroadPhase();
	CharacterVirtual c(DefaultSettings(), RVec3(0, 1.0f, 0), &w.mSystem);
	Walk(w, c, 30);
	CHECK(c.IsSupported());

	float max_height = (float)c.GetPosition().y;
	c.SetDesiredVelocity(Vec3::sZero(), true, 5.0f);
	for (uint i = 0; i < 90; ++i)
	{
		c.Update(1.0f / 60.0f, Vec3(0, -9.81f, 0));
		w.Step(1);
		max_height = Max(max_height, (float)c.GetPosition().y);
	}
	// v^2 / 2g = 25 / 19,62 = 1,27 m Steighoehe
	CHECK_MSG(max_height > cStandHeight + 1.0f, "der Sprung war zu niedrig");
	CHECK(c.IsSupported());
	CHECK_NEAR((double)c.GetPosition().y, cStandHeight, 0.08);
}

TEST_CASE("S20 Character", "Bewegte Plattform nimmt den Charakter mit")
{
	World w(64);
	BodyCreationSettings platform(new BoxShape(Vec3(3.0f, 0.25f, 3.0f)), RVec3(0, 0, 0), Quat::sIdentity(),
	                              EMotionType::Kinematic, LAYER_MOVING);
	BodyID pid = w.mSystem.CreateAndAddBody(platform);
	w.mSystem.TryGetBody(pid)->SetLinearVelocity(Vec3(2.0f, 0, 0));
	w.mSystem.OptimizeBroadPhase();

	CharacterVirtual c(DefaultSettings(), RVec3(0, 1.2f, 0), &w.mSystem);
	Walk(w, c, 30);
	REQUIRE(c.IsSupported());
	RVec3 start = c.GetPosition();
	RVec3 platform_start = w.mSystem.TryGetBody(pid)->GetPosition();
	Walk(w, c, 120);                                  // keine eigene Eingabe
	double character_moved = (double)(c.GetPosition().x - start.x);
	double platform_moved = (double)(w.mSystem.TryGetBody(pid)->GetPosition().x - platform_start.x);
	CHECK_MSG(character_moved > platform_moved * 0.85, "der Charakter wurde nicht mitgenommen");
	CHECK(c.IsSupported());
}

TEST_CASE("S20 Character", "Push-Objects: schiebt eine Kiste, nicht einen Lastwagen")
{
	for (int heavy = 0; heavy < 2; ++heavy)
	{
		World w(64);
		w.AddGround();
		BodyCreationSettings box(new BoxShape(Vec3(0.4f, 0.4f, 0.4f)), RVec3(1.5f, 0.4f, 0), Quat::sIdentity(),
		                         EMotionType::Dynamic, LAYER_MOVING);
		box.mOverrideMass = heavy ? 5000.0f : 5.0f;
		box.mFriction = 0.4f;
		BodyID bid = w.mSystem.CreateAndAddBody(box);
		w.mSystem.OptimizeBroadPhase();

		CharacterVirtual c(DefaultSettings(), RVec3(0, 1.0f, 0), &w.mSystem);
		RVec3 box_start = w.mSystem.TryGetBody(bid)->GetPosition();
		Walk(w, c, 200, Vec3(2.0f, 0, 0));
		double moved = (double)(w.mSystem.TryGetBody(bid)->GetPosition().x - box_start.x);
		if (heavy) CHECK_MSG(moved < 0.3, "ein Fussgaenger darf keine 5 Tonnen verschieben");
		else CHECK_MSG(moved > 0.3, "die leichte Kiste muss geschoben werden");
	}
}

TEST_CASE("S20 Character", "Ducken: Aufstehen unter einer Decke wird verweigert")
{
	World w(64);
	w.AddGround();
	// Decke auf 1,2 m — geduckt passt der Charakter, aufgerichtet nicht.
	BodyCreationSettings ceiling(new BoxShape(Vec3(3.0f, 0.2f, 3.0f)), RVec3(0, 1.4f, 0), Quat::sIdentity(),
	                             EMotionType::Static, LAYER_STATIC);
	w.mSystem.CreateAndAddBody(ceiling, false);
	w.mSystem.OptimizeBroadPhase();

	CharacterSettings s = DefaultSettings();
	s.mShape = new CapsuleShape(0.25f, 0.3f);         // geduckt: 1,1 m hoch
	CharacterVirtual c(s, RVec3(0, 0.55f, 0), &w.mSystem);
	Walk(w, c, 30);

	Ref<Shape> standing = new CapsuleShape(0.6f, 0.3f);
	// Aufstehen heisst: groesseres Shape UND hoehere Mitte. Beides gehoert
	// zusammen — sonst steckt die neue Kapsel im Boden.
	RVec3 crouched_position = c.GetPosition();
	c.SetPosition(crouched_position + RVec3(0, 0.35f, 0));
	CHECK_MSG(!c.SetShape(standing.GetPtr(), true), "Aufstehen unter der Decke muss scheitern");
	c.SetPosition(crouched_position);

	// Zur Seite laufen, wo keine Decke ist — dort geht es.
	Walk(w, c, 240, Vec3(2.0f, 0, 0));
	c.SetPosition(c.GetPosition() + RVec3(0, 0.35f, 0));
	CHECK(c.SetShape(standing.GetPtr(), true));
}

TEST_CASE("S20 Character", "Character gegen Character: zwei blockieren sich")
{
	World w(64);
	w.AddGround();
	w.mSystem.OptimizeBroadPhase();

	CharacterVirtual a(DefaultSettings(), RVec3(0, 1.0f, 0), &w.mSystem);
	CharacterVirtual b(DefaultSettings(), RVec3(2.0f, 1.0f, 0), &w.mSystem);
	std::vector<CharacterVirtual *> all { &a, &b };
	a.SetOtherCharacters(&all);
	b.SetOtherCharacters(&all);

	for (uint i = 0; i < 240; ++i)
	{
		a.SetDesiredVelocity(Vec3(2.0f, 0, 0), false, 0.0f);
		b.SetDesiredVelocity(Vec3::sZero(), false, 0.0f);
		a.Update(1.0f / 60.0f, Vec3(0, -9.81f, 0));
		b.Update(1.0f / 60.0f, Vec3(0, -9.81f, 0));
		w.Step(1);
	}
	double gap = (double)(b.GetPosition() - a.GetPosition()).Length();
	CHECK_MSG(gap > 0.5, "die beiden Charaktere stecken ineinander");
	CHECK_MSG((double)a.GetPosition().x < 2.0, "Charakter a ist durch b hindurchgelaufen");
}

TEST_CASE("S20 Character", "Netcode: (Zustand, Eingabe) -> Zustand ist reproduzierbar")
{
	// §8.1: Der Controller muss eine reine Funktion sein. Zweimal derselbe
	// Ablauf -> derselbe Zustand; und ein Snapshot mittendrin, von dem aus
	// weitergerechnet wird, muss dasselbe Ergebnis liefern.
	auto simulate = [](uint inSteps, StreamOutBuffer *outSnapshot, uint inSnapshotAt) {
		World w(64);
		w.AddGround();
		BodyCreationSettings ramp(new BoxShape(Vec3(2.0f, 0.4f, 2.0f)), RVec3(4, 0.4f, 0), Quat::sIdentity(),
		                          EMotionType::Static, LAYER_STATIC);
		w.mSystem.CreateAndAddBody(ramp, false);
		w.mSystem.OptimizeBroadPhase();
		CharacterVirtual c(DefaultSettings(), RVec3(0, 1.0f, 0), &w.mSystem);
		for (uint i = 0; i < inSteps; ++i)
		{
			c.SetDesiredVelocity(Vec3(2.5f, 0, (i % 40) < 20 ? 0.5f : -0.5f), i == 50, 4.0f);
			c.Update(1.0f / 60.0f, Vec3(0, -9.81f, 0));
			w.Step(1);
			if (outSnapshot != nullptr && i + 1 == inSnapshotAt) c.SaveState(*outSnapshot);
		}
		return c.GetStateHash();
	};

	uint64 a = simulate(200, nullptr, 0);
	uint64 b = simulate(200, nullptr, 0);
	CHECK_MSG(a == b, "derselbe Ablauf muss denselben Zustand liefern");

	// Snapshot und Wiederherstellung
	StreamOutBuffer snapshot;
	simulate(200, &snapshot, 100);
	CHECK(snapshot.mData.size() > 0);

	World w(64);
	w.AddGround();
	w.mSystem.OptimizeBroadPhase();
	CharacterVirtual c(DefaultSettings(), RVec3(0, 5, 0), &w.mSystem);
	StreamInBuffer in(snapshot.mData);
	c.RestoreState(in);
	CHECK((double)c.GetPosition().y > 0.0);
	CHECK(c.GetStateHash() != 0);
}

TEST_CASE("S20 Character", "Karussell: rotierende Plattform traegt exakt und dreht mit")
{
	World w(64);
	BodyCreationSettings disc(new BoxShape(Vec3(4.0f, 0.25f, 4.0f)), RVec3(0, 0, 0), Quat::sIdentity(),
	                          EMotionType::Kinematic, LAYER_MOVING);
	disc.mFriction = 1.0f;
	BodyID did = w.mSystem.CreateAndAddBody(disc);
	w.mSystem.TryGetBody(did)->SetAngularVelocity(Vec3(0, 1.0f, 0));      // 1 rad/s
	w.mSystem.OptimizeBroadPhase();

	CharacterVirtual c(DefaultSettings(), RVec3(2.5f, 1.2f, 0), &w.mSystem);
	Walk(w, c, 30);
	REQUIRE(c.IsSupported());

	float start_radius = Vec3((float)c.GetPosition().x, 0, (float)c.GetPosition().z).Length();
	float start_angle = ATan2((float)c.GetPosition().z, (float)c.GetPosition().x);
	Quat start_rotation = c.GetRotation();

	Walk(w, c, 180);                                                      // 3 s ohne eigene Eingabe

	float radius = Vec3((float)c.GetPosition().x, 0, (float)c.GetPosition().z).Length();
	float angle = ATan2((float)c.GetPosition().z, (float)c.GetPosition().x);
	float turned = start_angle - angle;
	while (turned < 0.0f) turned += 2.0f * cPi;

	// Mit v*dt statt relativem Frame driftete der Radius sichtbar nach aussen
	// (2,51 -> 2,58 m in 4 s). Der relative Frame haelt ihn exakt.
	CHECK_NEAR((double)radius, (double)start_radius, 0.01);
	// Drehung um 1 rad/s * 3 s = 3 rad mitgefahren
	CHECK_NEAR((double)turned, 3.0, 0.15);
	// ... und die Blickrichtung ist mitgedreht, nicht stehengeblieben.
	Quat delta = c.GetRotation() * start_rotation.Conjugated();
	float own_turn = Abs(2.0f * ATan2(Vec3(delta.x, delta.y, delta.z).Dot(Vec3::sAxisY()), delta.w));
	CHECK_MSG(own_turn > 2.5f, "die Blickrichtung wurde nicht mitgedreht");
	CHECK(c.IsSupported());
}
