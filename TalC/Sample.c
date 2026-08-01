/* TalC/Sample.c — die C-API von C aus, mit einem C-Compiler übersetzt.
 *
 * Diese Datei ist KEIN Beispiel im Sinne von „nett zu haben". Sie ist der
 * Beweis, dass talos.h wirklich C ist: ein C++-Compiler akzeptiert `bool`,
 * Überladungen, `//`-Kommentare in C89 und Vieles mehr, was ein C-Compiler
 * ablehnt. Ohne diese Übersetzungseinheit hätte niemand geprüft, was die
 * Datei behauptet zu sein.
 *
 * Übersetzt in build.sh mit: gcc -std=c11 -Wall -Wextra -pedantic
 * Rückgabewert 0 = alles wie erwartet, sonst die Nummer des fehlgeschlagenen
 * Schritts — damit taugt das Programm als CI-Schritt.
 */
#include "talos.h"
#include <stdio.h>
#include <math.h>

static int gNumErrors = 0;
static char gLastMessage[256];

static void on_error(const char *in_message, void *in_user)
{
	(void)in_user;
	++gNumErrors;
	snprintf(gLastMessage, sizeof(gLastMessage), "%s", in_message);
}

static tal_vec3 v3(float x, float y, float z)
{
	tal_vec3 v;
	v.x = x; v.y = y; v.z = z;
	return v;
}

#define CHECK(step, cond, ...)                                                 \
	do {                                                                       \
		if (!(cond)) {                                                         \
			printf("  FEHLER in Schritt %d: ", (step));                        \
			printf(__VA_ARGS__);                                               \
			printf("\n");                                                      \
			return (step);                                                     \
		}                                                                      \
	} while (0)

int main(void)
{
	tal_world_settings ws;
	tal_world *world;
	tal_shape *ground_shape, *box_shape;
	tal_body_settings bs;
	tal_body_id ground, box;
	tal_ray_hit hit;
	tal_vec3 p;
	uint64_t hash_a, hash_b;
	int i;

	printf("TALOS C-API Sample — Version %s\n", tal_get_version_string());

	tal_set_error_handler(on_error, NULL);

	/* 1. Versionsprüfung (§15.1, Ziel Z8) */
	CHECK(1, tal_init(TAL_VERSION) == 1, "tal_init hat den eigenen Header abgelehnt");
	/* Eine absichtlich falsche Version MUSS scheitern — sonst ist die Prüfung Zierrat. */
	CHECK(1, tal_init(TAL_MAKE_VERSION(99, 0, 0)) == 0, "tal_init akzeptierte Version 99.0.0");
	gNumErrors = 0;
	tal_init(TAL_VERSION);

	/* 2. Welt */
	tal_world_settings_init(&ws);
	ws.max_bodies = 1024;
	ws.collect_contact_events = 1;
	world = tal_world_create(&ws);
	CHECK(2, world != NULL, "tal_world_create lieferte NULL");

	/* 3. Boden und fallende Kiste */
	ground_shape = tal_shape_box(v3(50.0f, 0.5f, 50.0f), 0.05f);
	box_shape = tal_shape_box(v3(0.5f, 0.5f, 0.5f), 0.05f);
	CHECK(3, ground_shape != NULL && box_shape != NULL, "Shape-Erzeugung fehlgeschlagen");

	tal_body_settings_init(&bs, ground_shape, v3(0.0f, -0.5f, 0.0f), TAL_MOTION_STATIC, 0);
	ground = tal_body_create(world, &bs, 0);
	tal_body_settings_init(&bs, box_shape, v3(0.0f, 5.0f, 0.0f), TAL_MOTION_DYNAMIC, 1);
	bs.linear_damping = 0.0f;
	box = tal_body_create(world, &bs, 1);
	CHECK(3, ground != TAL_INVALID_BODY_ID && box != TAL_INVALID_BODY_ID, "tal_body_create fehlgeschlagen");

	/* Die Shapes gehören jetzt den Körpern; unsere Referenz geben wir ab. */
	tal_shape_release(ground_shape);
	tal_shape_release(box_shape);

	/* 4. Simulieren und dabei Kontaktereignisse mitzaehlen (§11.3): die Ereignis-
	 *    liste gilt nur bis zum naechsten Step — wer sie nicht abholt, hat sie
	 *    verpasst. Genau deshalb steht das hier IN der Schleife. */
	{
		unsigned added = 0;
		for (i = 0; i < 120; ++i)
		{
			uint32_t e, n;
			const tal_contact_event *ev;
			tal_world_step(world, 1.0f / 60.0f, 1);
			ev = tal_world_get_contact_events(world);
			n = tal_world_get_num_contact_events(world);
			for (e = 0; e < n; ++e)
				if (ev[e].type == TAL_CONTACT_ADDED) ++added;
		}
		printf("  Kontaktereignisse (neu) waehrend 2 s: %u\n", added);
		CHECK(4, added > 0, "kein einziges Kontaktereignis");
	}
	p = tal_body_get_position(world, box);
	printf("  Kiste nach 2 s: y = %.4f (erwartet ~0,5)\n", (double)p.y);
	CHECK(4, fabs((double)p.y - 0.5) < 0.05, "Kiste liegt nicht auf dem Boden: y = %.4f", (double)p.y);

	/* 6. Raycast von oben auf die Kiste */
	CHECK(6, tal_query_raycast_closest(world, v3(0.0f, 5.0f, 0.0f), v3(0.0f, -10.0f, 0.0f), &hit) == 1,
	      "Raycast traf nichts");
	CHECK(6, hit.body == box, "Raycast traf den falschen Koerper");
	printf("  Raycast: Treffer bei y = %.4f, Normale (%.2f, %.2f, %.2f)\n",
	       (double)hit.position.y, (double)hit.normal.x, (double)hit.normal.y, (double)hit.normal.z);

	/* 7. Determinismus: Zustand sichern, weiterlaufen, zurückspulen (§5.5) */
	{
		static unsigned char buffer[1 << 20];
		size_t needed = tal_world_save_state(world, NULL, 0);
		CHECK(7, needed > 0 && needed <= sizeof(buffer), "Snapshot passt nicht in den Puffer (%zu Bytes)", needed);
		tal_world_save_state(world, buffer, sizeof(buffer));
		for (i = 0; i < 30; ++i) tal_world_step(world, 1.0f / 60.0f, 1);
		hash_a = tal_world_get_state_hash(world);
		CHECK(7, tal_world_restore_state(world, buffer, needed) == 1, "RestoreState fehlgeschlagen");
		for (i = 0; i < 30; ++i) tal_world_step(world, 1.0f / 60.0f, 1);
		hash_b = tal_world_get_state_hash(world);
		CHECK(7, hash_a == hash_b, "Rollback nicht bitgenau (%llx != %llx)",
		      (unsigned long long)hash_a, (unsigned long long)hash_b);
		printf("  Rollback bitgenau, Hash %016llx\n", (unsigned long long)hash_a);
	}

	/* 8. Ungültige Eingaben dürfen NICHT abstürzen (§13.9) */
	gNumErrors = 0;
	(void)tal_body_get_position(world, 0x00ff00ffu);        /* es gibt keinen solchen Koerper */
	tal_body_add_impulse(world, TAL_INVALID_BODY_ID, v3(1.0f, 0.0f, 0.0f));
	(void)tal_shape_sphere(-1.0f);
	CHECK(8, gNumErrors == 3, "erwartet 3 gemeldete Fehler, gezaehlt %d", gNumErrors);
	printf("  Fehlerbehandlung: 3 ungueltige Aufrufe sauber gemeldet (\"%s\")\n", gLastMessage);

	/* 9. Ein Tuch, damit auch der Soft-Body-Pfad über C erreichbar ist */
	{
		tal_softbody *cloth = tal_softbody_create_cloth(world, 5, 5, 0.2f, v3(0.0f, 2.0f, 0.0f), 4u, 0.3f);
		CHECK(9, cloth != NULL, "tal_softbody_create_cloth lieferte NULL");
		for (i = 0; i < 60; ++i) tal_world_step(world, 1.0f / 60.0f, 1);
		printf("  Tuch: %u Vertices, Schwerpunkt y = %.4f\n",
		       (unsigned)tal_softbody_get_vertex_count(cloth),
		       (double)tal_softbody_get_center_of_mass(cloth).y);
	}

	tal_world_destroy(world);
	printf("C-API Sample: alles bestanden\n");
	return 0;
}
