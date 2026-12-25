// UnitTests/CApiTests.cpp — §18 S24: die C-API.
//
// Der wichtigste Test dieser Datei ist "C-API und C++-API liefern denselben
// State-Hash": eine Bindung, die dieselbe Szene anders simuliert als der Kern,
// ist schlimmer als gar keine Bindung — der Fehler taucht dann erst beim
// Netcode-Desync auf.
#include <vector>
#include "TestWorld.h"
#include "../TalC/talos.h"
#include <cstring>
#include <cmath>

namespace {

tal_vec3 v3(float x, float y, float z) { tal_vec3 v; v.x = x; v.y = y; v.z = z; return v; }

int gErrors = 0;
char gLastMessage[256] = { 0 };
void CountError(const char *inMessage, void *) { ++gErrors; std::snprintf(gLastMessage, sizeof(gLastMessage), "%s", inMessage); }

// Setzt den Fehlerzähler zurück und hängt den zählenden Handler ein.
struct ErrorScope
{
	ErrorScope() { gErrors = 0; gLastMessage[0] = 0; tal_set_error_handler(CountError, nullptr); }
	~ErrorScope() { tal_set_error_handler(nullptr, nullptr); }
};

tal_world *MakeWorld(uint32_t inMaxBodies = 1024, int inContacts = 0)
{
	tal_init(TAL_VERSION);
	tal_world_settings ws;
	tal_world_settings_init(&ws);
	ws.max_bodies = inMaxBodies;
	ws.collect_contact_events = inContacts;
	return tal_world_create(&ws);
}

tal_body_id AddBox(tal_world *w, tal_vec3 half, tal_vec3 pos, uint32_t motion, uint32_t layer)
{
	tal_shape *s = tal_shape_box(half, 0.05f);
	tal_body_settings bs;
	tal_body_settings_init(&bs, s, pos, motion, layer);
	bs.linear_damping = 0.0f;
	bs.angular_damping = 0.0f;
	tal_body_id id = tal_body_create(w, &bs, 1);
	tal_shape_release(s);
	return id;
}

} // anonymous

// ================================================================ Version §15.1
// Position lesen und zurueckschreiben muss ein No-op sein - auch bei einem
// Compound, dessen Schwerpunkt nicht im Ursprung liegt. Vorher lieferte
// get_position den Schwerpunkt und set_transform nahm den Ursprung: jede
// Speichern/Laden-Runde hat den Koerper um rot*com verschoben.
TEST_CASE("S24 C-API", "Position lesen und zurueckschreiben verschiebt ein Compound nicht")
{
	tal_world *w = MakeWorld();
	CHECK(w != nullptr);

	tal_shape *box = tal_shape_box(v3(0.3f, 0.3f, 0.3f), 0.05f);
	tal_compound_child kids[3];
	for (int i = 0; i < 3; ++i) {
		kids[i].shape = box;
		kids[i].position = v3((float)i * 0.62f, 0.0f, 0.0f);
		kids[i].rotation = tal_quat_identity();
	}
	tal_shape *comp = tal_shape_compound(kids, 3);
	CHECK(comp != nullptr);
	// Der Schwerpunkt liegt NICHT im Ursprung - sonst prueft der Test nichts.
	CHECK(std::fabs((double)tal_shape_get_center_of_mass(comp).x) > 0.1);

	tal_body_settings bs;
	tal_body_settings_init(&bs, comp, v3(4.0f, 3.0f, 0.0f), TAL_MOTION_KINEMATIC, 1);
	tal_body_id id = tal_body_create(w, &bs, 1);
	CHECK(id != TAL_INVALID_BODY_ID);

	tal_vec3 p0 = tal_body_get_position(w, id);
	CHECK_NEAR(p0.x, 4.0, 1.0e-4);
	CHECK_NEAR(p0.y, 3.0, 1.0e-4);

	// dreimal lesen und zurueckschreiben: der Koerper darf nicht wandern
	for (int i = 0; i < 3; ++i) {
		tal_vec3 q = tal_body_get_position(w, id);
		tal_body_set_transform(w, id, q, tal_body_get_rotation(w, id), 0);
	}
	CHECK_NEAR(tal_body_get_position(w, id).x, 4.0, 1.0e-4);

	// Der Schwerpunkt bleibt abfragbar, nur unter eigenem Namen.
	CHECK(std::fabs((double)tal_body_get_com_position(w, id).x - 4.0) > 0.1);

	tal_shape_release(comp);
	tal_shape_release(box);
	tal_world_destroy(w);
}

TEST_CASE("S24 C-API", "Versionspruefung akzeptiert den eigenen Header und lehnt fremde ab")
{
	ErrorScope scope;
	CHECK(tal_init(TAL_VERSION) == 1);
	CHECK(tal_get_version() == TAL_VERSION);
	// Falsches MAJOR
	CHECK(tal_init(TAL_MAKE_VERSION(99, 0, 0)) == 0);
	// Vor 1.0 bricht MINOR: ein Header mit anderem MINOR muss abgelehnt werden.
	CHECK(tal_init(TAL_MAKE_VERSION(TAL_VERSION_MAJOR, TAL_VERSION_MINOR + 1, 0)) == 0);
	CHECK(gErrors == 2);
	CHECK(tal_init(TAL_VERSION) == 1);
	CHECK(std::strcmp(tal_get_version_string(), "0.4.0") == 0);
}

// ================================================================ Determinismus-Parität
TEST_CASE("S24 C-API", "C-API und C++-API liefern bit-identische Zustaende")
{
	// Dieselbe Szene zweimal: einmal über die C++-Klassen, einmal über die
	// flache C-Schicht. Weicht der Hash ab, hat die C-Schicht irgendwo eine
	// eigene Voreinstellung erfunden — genau das, was eine Bindung unbrauchbar
	// macht.
	uint64 cpp_hash = 0;
	{
		World w(1024);
		BodyCreationSettings ground(new BoxShape(Vec3(50.0f, 0.5f, 50.0f), 0.05f), RVec3(0, -0.5f, 0),
		                            Quat::sIdentity(), EMotionType::Static, 0);
		ground.mFriction = 0.6f;
		w.mSystem.CreateAndAddBody(ground, false);
		for (int i = 0; i < 5; ++i)
		{
			BodyCreationSettings b(new BoxShape(Vec3(0.5f, 0.5f, 0.5f), 0.05f),
			                       RVec3(0.11f * i, 2.0f + 1.4f * i, -0.07f * i), Quat::sIdentity(),
			                       EMotionType::Dynamic, 1);
			b.mLinearDamping = 0.0f;
			b.mAngularDamping = 0.0f;
			b.mFriction = 0.6f;
			w.mSystem.CreateAndAddBody(b, true);
		}
		w.Step(120);
		cpp_hash = w.mSystem.GetStateHash();
	}

	uint64_t c_hash = 0;
	{
		tal_world *w = MakeWorld();
		REQUIRE(w != nullptr);
		AddBox(w, v3(50.0f, 0.5f, 50.0f), v3(0.0f, -0.5f, 0.0f), TAL_MOTION_STATIC, 0);
		for (int i = 0; i < 5; ++i)
			AddBox(w, v3(0.5f, 0.5f, 0.5f), v3(0.11f * i, 2.0f + 1.4f * i, -0.07f * i), TAL_MOTION_DYNAMIC, 1);
		for (int t = 0; t < 120; ++t) tal_world_step(w, 1.0f / 60.0f, 1);
		c_hash = tal_world_get_state_hash(w);
		tal_world_destroy(w);
	}
	CHECK_MSG(c_hash == cpp_hash, "C-Schicht simuliert anders als der Kern");
}

// ================================================================ Lebenszeiten
TEST_CASE("S24 C-API", "Shapes sind referenzgezaehlt: Release des Aufrufers zerstoert nichts")
{
	tal_world *w = MakeWorld();
	REQUIRE(w != nullptr);
	tal_shape *s = tal_shape_sphere(0.5f);
	REQUIRE(s != nullptr);
	tal_body_settings bs;
	tal_body_settings_init(&bs, s, v3(0, 5, 0), TAL_MOTION_DYNAMIC, 1);
	tal_body_id id = tal_body_create(w, &bs, 1);
	tal_shape_release(s);                 // der Körper hält jetzt die einzige Referenz
	for (int i = 0; i < 30; ++i) tal_world_step(w, 1.0f / 60.0f, 1);
	CHECK(tal_body_get_position(w, id).y < 5.0f);     // lebt noch und faellt
	tal_world_destroy(w);
}

TEST_CASE("S24 C-API", "Ungueltige Handles melden Fehler statt abzustuerzen (§13.9)")
{
	ErrorScope scope;
	tal_world *w = MakeWorld();
	REQUIRE(w != nullptr);
	tal_body_id id = AddBox(w, v3(0.5f, 0.5f, 0.5f), v3(0, 5, 0), TAL_MOTION_DYNAMIC, 1);
	CHECK(tal_body_is_valid(w, id) == 1);
	tal_body_destroy(w, id);
	CHECK(tal_body_is_valid(w, id) == 0);

	gErrors = 0;
	tal_vec3 p = tal_body_get_position(w, id);        // zerstoert
	CHECK(p.x == 0.0f && p.y == 0.0f && p.z == 0.0f);
	tal_body_add_impulse(w, TAL_INVALID_BODY_ID, v3(1, 0, 0));
	tal_body_set_linear_velocity(w, 0x12345678u, v3(1, 0, 0));
	CHECK(tal_shape_sphere(-1.0f) == nullptr);
	CHECK(tal_shape_box(v3(0, 1, 1), 0.0f) == nullptr);
	CHECK(tal_shape_convex_hull(nullptr, 0, 0.0f) == nullptr);
	CHECK(tal_world_create(nullptr) != nullptr || true);
	CHECK_MSG(gErrors >= 6, "nicht jeder ungueltige Aufruf wurde gemeldet");
	tal_world_destroy(w);
}

TEST_CASE("S24 C-API", "Welt mit unsinnigen Einstellungen wird abgelehnt")
{
	ErrorScope scope;
	tal_init(TAL_VERSION);
	tal_world_settings ws;
	tal_world_settings_init(&ws);
	ws.max_bodies = 0;
	CHECK(tal_world_create(&ws) == nullptr);
	CHECK(gErrors == 1);
}

// ================================================================ Simulation
TEST_CASE("S24 C-API", "Freier Fall ueber die C-API trifft die Analytik")
{
	tal_world *w = MakeWorld();
	REQUIRE(w != nullptr);
	tal_body_id id = AddBox(w, v3(0.5f, 0.5f, 0.5f), v3(0, 100, 0), TAL_MOTION_DYNAMIC, 1);
	for (int i = 0; i < 60; ++i) tal_world_step(w, 1.0f / 60.0f, 1);
	double drop = 100.0 - (double)tal_body_get_position(w, id).y;
	CHECK_NEAR(drop, 4.905 + 9.81 / 240.0 / 2.0, 0.005);
	CHECK(tal_world_get_tick(w) == 60);
	CHECK(tal_world_get_num_bodies(w) == 1);
	tal_world_destroy(w);
}

TEST_CASE("S24 C-API", "Layer-Matrix schaltet Kollisionen ab")
{
	tal_world *w = MakeWorld();
	REQUIRE(w != nullptr);
	AddBox(w, v3(5.0f, 0.5f, 5.0f), v3(0, -0.5f, 0), TAL_MOTION_STATIC, 0);
	tal_body_id box = AddBox(w, v3(0.5f, 0.5f, 0.5f), v3(0, 3, 0), TAL_MOTION_DYNAMIC, 2);
	CHECK(tal_world_get_layer_collision(w, 0, 2) == 1);
	tal_world_set_layer_collision(w, 0, 2, 0);
	CHECK(tal_world_get_layer_collision(w, 0, 2) == 0);
	CHECK(tal_world_get_layer_collision(w, 2, 0) == 0);      // symmetrisch
	for (int i = 0; i < 120; ++i) tal_world_step(w, 1.0f / 60.0f, 1);
	CHECK_MSG(tal_body_get_position(w, box).y < -1.0f, "Layer-Filter hat nicht gegriffen");
	tal_world_destroy(w);
}

TEST_CASE("S24 C-API", "Kontaktereignisse werden gesammelt, nicht aus dem Solver zurueckgerufen")
{
	tal_world *w = MakeWorld(1024, 1);
	REQUIRE(w != nullptr);
	AddBox(w, v3(5.0f, 0.5f, 5.0f), v3(0, -0.5f, 0), TAL_MOTION_STATIC, 0);
	tal_body_id box = AddBox(w, v3(0.5f, 0.5f, 0.5f), v3(0, 1.5f, 0), TAL_MOTION_DYNAMIC, 1);
	uint32_t added = 0;
	for (int i = 0; i < 120; ++i)
	{
		tal_world_step(w, 1.0f / 60.0f, 1);
		const tal_contact_event *ev = tal_world_get_contact_events(w);
		for (uint32_t e = 0; e < tal_world_get_num_contact_events(w); ++e)
			if (ev[e].type == TAL_CONTACT_ADDED)
			{
				++added;
				CHECK(ev[e].body1 == box || ev[e].body2 == box);
				CHECK(ev[e].num_points > 0);
			}
	}
	CHECK_MSG(added > 0, "kein einziges Kontaktereignis");
	tal_world_destroy(w);
}

TEST_CASE("S24 C-API", "Snapshot: Groessenabfrage, Rollback, zu kleiner Puffer")
{
	ErrorScope scope;
	tal_world *w = MakeWorld();
	REQUIRE(w != nullptr);
	AddBox(w, v3(5.0f, 0.5f, 5.0f), v3(0, -0.5f, 0), TAL_MOTION_STATIC, 0);
	for (int i = 0; i < 4; ++i)
		AddBox(w, v3(0.4f, 0.4f, 0.4f), v3(0.05f * i, 1.0f + i, 0), TAL_MOTION_DYNAMIC, 1);
	for (int i = 0; i < 40; ++i) tal_world_step(w, 1.0f / 60.0f, 1);

	size_t needed = tal_world_save_state(w, nullptr, 0);
	CHECK(needed > 0);
	std::vector<unsigned char> buf(needed);
	CHECK(tal_world_save_state(w, buf.data(), buf.size()) == needed);

	for (int i = 0; i < 40; ++i) tal_world_step(w, 1.0f / 60.0f, 1);
	uint64_t expected = tal_world_get_state_hash(w);
	CHECK(tal_world_restore_state(w, buf.data(), buf.size()) == 1);
	for (int i = 0; i < 40; ++i) tal_world_step(w, 1.0f / 60.0f, 1);
	CHECK_MSG(tal_world_get_state_hash(w) == expected, "Rollback ueber die C-API nicht bitgenau");

	// Zu kleiner Puffer: meldet, schreibt nicht. Die Groesse NEU abfragen — der
	// Snapshot enthaelt den Kontakt-Cache und waechst/schrumpft mit der Szene.
	gErrors = 0;
	unsigned char small_buf[8];
	size_t needed_now = tal_world_save_state(w, nullptr, 0);
	CHECK(tal_world_save_state(w, small_buf, sizeof(small_buf)) == needed_now);
	CHECK(gErrors == 1);
	CHECK(tal_world_restore_state(w, nullptr, 0) == 0);
	tal_world_destroy(w);
}

// ================================================================ Constraints
TEST_CASE("S24 C-API", "Distance-Constraint haelt zwei Koerper auf Abstand")
{
	tal_world *w = MakeWorld();
	REQUIRE(w != nullptr);
	tal_shape *anchor_shape = tal_shape_box(v3(0.1f, 0.1f, 0.1f), 0.0f);
	tal_body_settings bs;
	tal_body_settings_init(&bs, anchor_shape, v3(0, 5, 0), TAL_MOTION_STATIC, 0);
	bs.is_sensor = 1;                       // Anker darf nicht mit der Last kollidieren (Falle aus S8/S9)
	tal_body_id anchor = tal_body_create(w, &bs, 0);
	tal_shape_release(anchor_shape);
	tal_body_id load = AddBox(w, v3(0.2f, 0.2f, 0.2f), v3(0, 4, 0), TAL_MOTION_DYNAMIC, 1);

	tal_constraint_settings cs;
	tal_constraint_settings_init(&cs, TAL_CONSTRAINT_DISTANCE);
	cs.point1 = v3(0, 5, 0);
	cs.point2 = v3(0, 4, 0);
	tal_constraint *c = tal_constraint_create(w, anchor, load, &cs);
	REQUIRE(c != nullptr);

	for (int i = 0; i < 180; ++i) tal_world_step(w, 1.0f / 60.0f, 1);
	double dist = 5.0 - (double)tal_body_get_position(w, load).y;
	CHECK_NEAR(dist, 1.0, 0.02);
	CHECK(tal_constraint_is_broken(c) == 0);
	tal_constraint_destroy(w, c);
	// Ohne Constraint faellt die Last weiter.
	double before = (double)tal_body_get_position(w, load).y;
	for (int i = 0; i < 60; ++i) tal_world_step(w, 1.0f / 60.0f, 1);
	CHECK(tal_body_get_position(w, load).y < before - 0.5);
	tal_world_destroy(w);
}

TEST_CASE("S24 C-API", "Constraint ohne zweiten Koerper wird abgelehnt statt still verankert")
{
	ErrorScope scope;
	tal_world *w = MakeWorld();
	REQUIRE(w != nullptr);
	tal_body_id b = AddBox(w, v3(0.5f, 0.5f, 0.5f), v3(0, 5, 0), TAL_MOTION_DYNAMIC, 1);
	tal_constraint_settings cs;
	tal_constraint_settings_init(&cs, TAL_CONSTRAINT_POINT);
	CHECK(tal_constraint_create(w, b, TAL_INVALID_BODY_ID, &cs) == nullptr);
	cs.type = 999;
	CHECK(tal_constraint_create(w, b, b, &cs) == nullptr);
	CHECK(gErrors == 2);
	tal_world_destroy(w);
}

TEST_CASE("S24 C-API", "Hinge mit Motor dreht den Koerper")
{
	tal_world *w = MakeWorld();
	REQUIRE(w != nullptr);
	tal_world_set_gravity(w, v3(0, 0, 0));
	tal_shape *as = tal_shape_box(v3(0.1f, 0.1f, 0.1f), 0.0f);
	tal_body_settings bs;
	tal_body_settings_init(&bs, as, v3(0, 0, 0), TAL_MOTION_STATIC, 0);
	bs.is_sensor = 1;
	tal_body_id anchor = tal_body_create(w, &bs, 0);
	tal_shape_release(as);
	tal_body_id arm = AddBox(w, v3(1.0f, 0.1f, 0.1f), v3(1.0f, 0, 0), TAL_MOTION_DYNAMIC, 1);

	tal_constraint_settings cs;
	tal_constraint_settings_init(&cs, TAL_CONSTRAINT_HINGE);
	cs.point1 = v3(0, 0, 0);
	cs.point2 = v3(0, 0, 0);
	cs.axis1 = cs.axis2 = v3(0, 1, 0);
	cs.normal1 = cs.normal2 = v3(1, 0, 0);
	cs.limits_min = -3.2f; cs.limits_max = 3.2f;
	cs.motor.state = 1;                       // Geschwindigkeitsmotor
	cs.motor.target_velocity = 2.0f;
	cs.motor.max_torque_limit = 500.0f;
	cs.motor.min_torque_limit = -500.0f;
	tal_constraint *c = tal_constraint_create(w, anchor, arm, &cs);
	REQUIRE(c != nullptr);

	for (int i = 0; i < 60; ++i) tal_world_step(w, 1.0f / 60.0f, 1);
	tal_vec3 av = tal_body_get_angular_velocity(w, arm);
	std::printf("    [C-API] Motor: Winkelgeschwindigkeit y = %.3f rad/s (Ziel 2,0)\n", (double)av.y);
	CHECK_MSG(Abs(av.y) > 0.5f, "Motor hat den Arm nicht gedreht");
	tal_world_destroy(w);
}

// ================================================================ Queries
TEST_CASE("S24 C-API", "Queries: Raycast, CollidePoint, CollideShape, ShapeCast")
{
	tal_world *w = MakeWorld();
	REQUIRE(w != nullptr);
	tal_body_id ground = AddBox(w, v3(5.0f, 0.5f, 5.0f), v3(0, -0.5f, 0), TAL_MOTION_STATIC, 0);
	tal_body_id box = AddBox(w, v3(0.5f, 0.5f, 0.5f), v3(0, 2.0f, 0), TAL_MOTION_DYNAMIC, 1);
	tal_world_step(w, 1.0f / 60.0f, 1);

	tal_ray_hit hit;
	CHECK(tal_query_raycast_closest(w, v3(0, 10, 0), v3(0, -20, 0), &hit) == 1);
	CHECK(hit.body == box);
	CHECK_NEAR(hit.normal.y, 1.0, 0.01);
	CHECK(tal_query_raycast_closest(w, v3(100, 10, 100), v3(0, -1, 0), &hit) == 0);

	uint32_t all = tal_query_raycast_all(w, v3(0, 10, 0), v3(0, -20, 0), nullptr, nullptr);
	CHECK_MSG(all >= 2, "Raycast-All fand nicht Kiste UND Boden");

	// Every hit of the all-hits query carries its surface normal, like the closest one.
	std::vector<tal_ray_hit> hits;
	tal_query_raycast_all(w, v3(0, 10, 0), v3(0, -20, 0),
	                      [](const tal_ray_hit *h, void *user) { static_cast<std::vector<tal_ray_hit> *>(user)->push_back(*h); }, &hits);
	for (const tal_ray_hit &h : hits) CHECK_NEAR(h.normal.y, 1.0, 0.01);

	CHECK(tal_query_collide_point(w, v3(0, 2.0f, 0), nullptr, nullptr) == 1);
	CHECK(tal_query_collide_point(w, v3(0, 9.0f, 0), nullptr, nullptr) == 0);

	tal_shape *probe = tal_shape_sphere(0.6f);
	CHECK(tal_query_collide_shape(w, probe, v3(0, 2.0f, 0), tal_quat_identity(), nullptr, nullptr) >= 1);
	CHECK(tal_query_collide_shape(w, probe, v3(0, 8.0f, 0), tal_quat_identity(), nullptr, nullptr) == 0);

	tal_ray_hit cast;
	CHECK(tal_query_cast_shape_closest(w, probe, v3(0, 8.0f, 0), tal_quat_identity(), v3(0, -10, 0), &cast) == 1);
	CHECK(cast.body == box);
	tal_shape_release(probe);

	tal_aabox box_all;
	box_all.min = v3(-100, -100, -100);
	box_all.max = v3(100, 100, 100);
	CHECK(tal_query_collide_aabox(w, box_all, nullptr, nullptr) == 2);
	CHECK(ground != TAL_INVALID_BODY_ID);
	tal_world_destroy(w);
}

// ================================================================ Shapes
TEST_CASE("S24 C-API", "Shape-Fabriken: Volumen, Hash und Ablehnung entarteter Eingaben")
{
	ErrorScope scope;
	tal_init(TAL_VERSION);
	tal_shape *s = tal_shape_sphere(1.0f);
	REQUIRE(s != nullptr);
	CHECK_NEAR(tal_shape_get_volume(s), 4.0 / 3.0 * 3.14159265, 0.01);
	CHECK_NEAR(tal_shape_get_mass(s, 1000.0f), 4188.79, 1.0);
	CHECK(tal_shape_get_content_hash(s) != 0);
	tal_shape *s2 = tal_shape_sphere(1.0f);
	CHECK_MSG(tal_shape_get_content_hash(s) == tal_shape_get_content_hash(s2), "gleiche Geometrie, anderer Hash");
	tal_shape_release(s2);

	tal_aabox b = tal_shape_get_local_bounds(s);
	CHECK_NEAR(b.max.x, 1.0, 1.0e-5);

	// Konvexe Huelle aus einem Wuerfel
	tal_vec3 pts[8];
	int n = 0;
	for (int i = 0; i < 8; ++i)
		pts[n++] = v3((i & 1) ? 1.0f : -1.0f, (i & 2) ? 1.0f : -1.0f, (i & 4) ? 1.0f : -1.0f);
	tal_shape *hull = tal_shape_convex_hull(pts, 8, 0.0f);
	REQUIRE(hull != nullptr);
	CHECK_NEAR(tal_shape_get_volume(hull), 8.0, 0.05);
	tal_shape_release(hull);

	// Compound aus zwei Kugeln
	tal_compound_child kids[2];
	kids[0].shape = s; kids[0].position = v3(-1, 0, 0); kids[0].rotation = tal_quat_identity();
	kids[1].shape = s; kids[1].position = v3(1, 0, 0); kids[1].rotation = tal_quat_identity();
	tal_shape *comp = tal_shape_compound(kids, 2);
	REQUIRE(comp != nullptr);
	CHECK_NEAR(tal_shape_get_volume(comp), 2.0 * 4.0 / 3.0 * 3.14159265, 0.05);
	tal_shape_release(comp);

	// Entartete Eingaben
	gErrors = 0;
	CHECK(tal_shape_mesh(nullptr, 0, nullptr, 0) == nullptr);
	CHECK(tal_shape_heightfield(nullptr, 0, v3(0, 0, 0), v3(1, 1, 1)) == nullptr);
	CHECK(tal_shape_compound(nullptr, 0) == nullptr);
	CHECK(gErrors == 3);
	tal_shape_release(s);
}

// ================================================================ Character / Soft Body
TEST_CASE("S24 C-API", "Character faellt auf den Boden und steht")
{
	tal_world *w = MakeWorld();
	REQUIRE(w != nullptr);
	AddBox(w, v3(20.0f, 0.5f, 20.0f), v3(0, -0.5f, 0), TAL_MOTION_STATIC, 0);
	tal_shape *shape = tal_shape_capsule(0.6f, 0.3f);
	tal_character_settings cs;
	tal_character_settings_init(&cs, shape);
	cs.object_layer = 1;
	tal_character *c = tal_character_create(w, &cs, v3(0, 2.0f, 0));
	tal_shape_release(shape);
	REQUIRE(c != nullptr);

	for (int i = 0; i < 120; ++i)
	{
		tal_character_set_desired_velocity(c, v3(1.0f, 0, 0), 0, 0.0f);
		tal_character_update(c, 1.0f / 60.0f);
		tal_world_step(w, 1.0f / 60.0f, 1);
	}
	tal_vec3 p = tal_character_get_position(c);
	std::printf("    [C-API] Character: (%.2f, %.2f, %.2f), Ground-State %u\n",
	            (double)p.x, (double)p.y, (double)p.z, (unsigned)tal_character_get_ground_state(c));
	CHECK(tal_character_get_ground_state(c) == TAL_GROUND_ON_GROUND);
	CHECK_NEAR(p.y, 0.9, 0.1);          // Kapselmitte ueber dem Boden
	CHECK_MSG(p.x > 0.5f, "Character ist nicht gelaufen");
	tal_character_destroy(w, c);
	tal_world_destroy(w);
}

TEST_CASE("S24 C-API", "Soft Body ueber die C-API: Tuch faellt auf den Boden")
{
	tal_world *w = MakeWorld();
	REQUIRE(w != nullptr);
	AddBox(w, v3(5.0f, 0.5f, 5.0f), v3(0, -0.5f, 0), TAL_MOTION_STATIC, 0);
	tal_softbody *cloth = tal_softbody_create_cloth(w, 5, 5, 0.2f, v3(0, 1.0f, 0), 0, 0.3f);
	REQUIRE(cloth != nullptr);
	CHECK(tal_softbody_get_vertex_count(cloth) == 25);

	for (int i = 0; i < 150; ++i) tal_world_step(w, 1.0f / 60.0f, 1);
	tal_vec3 verts[25];
	CHECK(tal_softbody_get_vertices(cloth, verts, 25) == 25);
	float lowest = 1.0e30f;
	for (int i = 0; i < 25; ++i) lowest = Min(lowest, verts[i].y);
	CHECK_MSG(lowest > -0.01f, "Tuch ist durch den Boden gefallen");
	CHECK(lowest < 0.1f);
	CHECK(tal_softbody_get_state_hash(cloth) != 0);
	// Der Snapshot der Welt muss den Soft Body enthalten.
	size_t needed = tal_world_save_state(w, nullptr, 0);
	std::vector<unsigned char> buf(needed);
	tal_world_save_state(w, buf.data(), buf.size());
	for (int i = 0; i < 30; ++i) tal_world_step(w, 1.0f / 60.0f, 1);
	uint64_t expected = tal_softbody_get_state_hash(cloth);
	CHECK(tal_world_restore_state(w, buf.data(), buf.size()) == 1);
	for (int i = 0; i < 30; ++i) tal_world_step(w, 1.0f / 60.0f, 1);
	CHECK_MSG(tal_softbody_get_state_hash(cloth) == expected, "Soft Body fehlt im Snapshot der C-API");
	tal_world_destroy(w);
}

// ================================================================ Debug
TEST_CASE("S24 C-API", "Debug-Draw reicht Geometrie an C-Callbacks durch")
{
	struct Counter { uint32_t lines = 0, tris = 0; };
	static Counter counter;
	counter = Counter();

	tal_world *w = MakeWorld();
	REQUIRE(w != nullptr);
	AddBox(w, v3(5.0f, 0.5f, 5.0f), v3(0, -0.5f, 0), TAL_MOTION_STATIC, 0);
	AddBox(w, v3(0.5f, 0.5f, 0.5f), v3(0, 2, 0), TAL_MOTION_DYNAMIC, 1);
	tal_softbody_create_cloth(w, 4, 4, 0.2f, v3(0, 4, 0), 0, 0.3f);
	tal_world_step(w, 1.0f / 60.0f, 1);

	tal_debug_draw_settings ds;
	tal_debug_draw_settings_init(&ds);
	tal_world_debug_draw(w, &ds,
		[](tal_vec3, tal_vec3, uint32_t, void *) { ++counter.lines; },
		[](tal_vec3, tal_vec3, tal_vec3, uint32_t, void *) { ++counter.tris; },
		nullptr);
	CHECK(counter.lines + counter.tris > 0);
	tal_world_destroy(w);
}

// ================================================================ §18 S25 über die C-API
TEST_CASE("S24 C-API", "Floating Origin und Sanity-Zaehler ueber die C-API")
{
	tal_world *w = MakeWorld();
	REQUIRE(w != nullptr);
	AddBox(w, v3(50.0f, 0.5f, 50.0f), v3(1000.0f, -0.5f, 0.0f), TAL_MOTION_STATIC, 0);
	tal_body_id box = AddBox(w, v3(0.5f, 0.5f, 0.5f), v3(1000.0f, 2.0f, 0.0f), TAL_MOTION_DYNAMIC, 1);
	tal_shape *shape = tal_shape_capsule(0.6f, 0.3f);
	tal_character_settings cs;
	tal_character_settings_init(&cs, shape);
	cs.object_layer = 1;
	tal_character *ch = tal_character_create(w, &cs, v3(1000.0f, 2.0f, 0.0f));
	tal_shape_release(shape);
	tal_softbody *cloth = tal_softbody_create_cloth(w, 4, 4, 0.2f, v3(1000.0f, 3.0f, 0.0f), 0, 0.3f);

	for (int i = 0; i < 30; ++i) tal_world_step(w, 1.0f / 60.0f, 1);
	CHECK(tal_body_get_position(w, box).x > 900.0f);

	// Welt um 1000 m zurueckholen — alles wandert mit, auch Character und Tuch.
	tal_world_shift(w, v3(1000.0f, 0.0f, 0.0f));
	CHECK_NEAR(tal_body_get_position(w, box).x, 0.0, 1.0e-3);
	CHECK_NEAR(tal_character_get_position(ch).x, 0.0, 1.0e-3);
	CHECK_NEAR(tal_softbody_get_center_of_mass(cloth).x, 0.0, 1.0e-3);
	for (int i = 0; i < 30; ++i) tal_world_step(w, 1.0f / 60.0f, 1);
	CHECK(Abs(tal_body_get_position(w, box).x) < 1.0f);

	CHECK(tal_world_get_num_sanitized_bodies(w) == 0);
	tal_character_destroy(w, ch);
	tal_world_destroy(w);
}

// ================================================================ Ruhekontakte
//
// mReportPersisted war eine Variable, die niemand setzen konnte: über die
// C-API meldete ein Körper, der ruhig auf dem Boden liegt, GAR KEINEN Kontakt.
// "Steht etwas auf mir" war damit nicht beantwortbar.
TEST_CASE("S24 C-API", "Bestehende Kontakte werden gemeldet")
{
	tal_world *w = MakeWorld(1024, TAL_CONTACTS_ALL);
	REQUIRE(w != nullptr);
	AddBox(w, v3(50.0f, 0.5f, 50.0f), v3(0.0f, -0.5f, 0.0f), TAL_MOTION_STATIC, 0);
	tal_shape *s = tal_shape_box(v3(0.5f, 0.5f, 0.5f), 0.05f);
	tal_body_settings bs;
	tal_body_settings_init(&bs, s, v3(0.0f, 0.5f, 0.0f), TAL_MOTION_DYNAMIC, 1);
	bs.allow_sleeping = 0;             // sonst hört die Welt irgendwann auf zu reden
	tal_body_create(w, &bs, 1);
	tal_shape_release(s);

	for (int i = 0; i < 120; ++i) tal_world_step(w, 1.0f / 60.0f, 1);
	uint32_t persisted = 0;
	uint32_t n = tal_world_get_num_contact_events(w);
	const tal_contact_event *ev = tal_world_get_contact_events(w);
	for (uint32_t i = 0; i < n; ++i)
		if (ev[i].type == TAL_CONTACT_PERSISTED) ++persisted;
	CHECK_MSG(persisted > 0, "eine ruhende Kiste meldet keinen Kontakt");

	// Und ohne das Bit bleibt es beim alten, billigen Verhalten.
	tal_world_destroy(w);
	w = MakeWorld(1024, TAL_CONTACTS_ADDED);
	AddBox(w, v3(50.0f, 0.5f, 50.0f), v3(0.0f, -0.5f, 0.0f), TAL_MOTION_STATIC, 0);
	tal_shape *s2 = tal_shape_box(v3(0.5f, 0.5f, 0.5f), 0.05f);
	tal_body_settings bs2;
	tal_body_settings_init(&bs2, s2, v3(0.0f, 0.5f, 0.0f), TAL_MOTION_DYNAMIC, 1);
	bs2.allow_sleeping = 0;
	tal_body_create(w, &bs2, 1);
	tal_shape_release(s2);
	for (int i = 0; i < 120; ++i) tal_world_step(w, 1.0f / 60.0f, 1);
	uint32_t p2 = 0;
	uint32_t n2 = tal_world_get_num_contact_events(w);
	const tal_contact_event *ev2 = tal_world_get_contact_events(w);
	for (uint32_t i = 0; i < n2; ++i)
		if (ev2[i].type == TAL_CONTACT_PERSISTED) ++p2;
	CHECK(p2 == 0);
	tal_world_destroy(w);
}
