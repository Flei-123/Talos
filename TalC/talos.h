/* TalC/talos.h — TALOS C-API (§15.1, §18 S24).
 *
 * DIE EINZIGE ABI-GRENZE. Bindings für C#, Rust, Zig, Python setzen hier an und
 * NICHT auf der C++-API: C++ hat keine stabile ABI (Name-Mangling, Layout von
 * std::vector, Exception-Modell), C hat eine.
 *
 * Regeln, die diese Datei durchhält:
 *   1. NUR C89-verträgliche Konstrukte. Keine Default-Argumente, kein bool,
 *      keine Überladung, keine Templates. Übersetzt mit gcc -std=c11 -pedantic.
 *   2. Alle Handles sind OPAK. Die Anwendung sieht nie ein C++-Objekt, nie eine
 *      Struct-Größe aus dem Kern. Damit ändert eine neue Solver-Variable in
 *      Body oder PhysicsSystem die ABI NICHT.
 *   3. Alle sichtbaren Structs sind POD mit festgelegter Größe. Die Größen sind
 *      in TalC.cpp per static_assert festgenagelt (§15.1) — wer ein Feld
 *      einfügt, bricht den Build und nicht die Anwendung des Nutzers.
 *   4. KEIN Absturz bei ungültiger Eingabe (§13.9). Ungültige Handles, Null-
 *      Zeiger und kaputte Puffer melden über den Fehler-Callback und liefern
 *      einen definierten Rückgabewert.
 *   5. Rückgabewerte: 0/negativ = Fehler, sonst Erfolg. Keine Exceptions über
 *      die Grenze — eine C++-Exception, die durch C-Rahmen läuft, ist
 *      undefiniertes Verhalten.
 *
 * VERSIONIERUNG (§15.1, Ziel Z8): tal_init(TAL_VERSION) schlägt fehl, wenn
 * Header und Binärdatei auseinanderlaufen. Semantic Versioning: MINOR fügt nur
 * an, MAJOR darf brechen.
 *
 * LEBENSZEITEN:
 *   - tal_shape ist REFERENZGEZÄHLT. tal_shape_* gibt eine Referenz zurück, die
 *     der Aufrufer mit tal_shape_release() abgibt. Körper halten ihre eigene.
 *   - tal_body_id ist ein WERT (Index + Generation), kein Zeiger. Ein Zugriff
 *     auf einen zerstörten Körper liefert einen Fehler, keinen Absturz — genau
 *     dafür steckt die Generation in der ID.
 *   - tal_constraint, tal_character, tal_softbody gehören der Anwendung; sie
 *     müssen VOR der Welt zerstört werden.
 *   - Zeiger, die diese API zurückgibt (Kontaktereignisse), gelten bis zum
 *     nächsten tal_world_step() derselben Welt.
 *
 * THREADING-CONTRACT (§15.2): Während tal_world_step() läuft, ist JEDE
 * verändernde Funktion dieser API verboten (Körper erzeugen/zerstören, Shapes
 * ändern, Constraints hinzufügen, Transforms setzen). Der CHECKED-Build
 * (TAL_ENABLE_ASSERTS) prüft das; im Release meldet die API den Verstoß über
 * den Fehler-Callback und macht nichts. Callbacks sammeln nur — die Anwendung
 * wirkt NACH dem Step (§11.3, Deferred Event Queue).
 *
 * EINHEITEN (§15.6): Meter, Kilogramm, Sekunden. Die Voreinstellungen sind auf
 * Objekte von 0,1 bis 10 m getunt.
 */
#ifndef TALOS_C_API_H
#define TALOS_C_API_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------------------------------------------------------- Version */
/* Vor 1.0 gilt die 0.x-Regel: MINOR darf brechen. tal_init() verlangt deshalb
 * bei MAJOR 0 eine exakte MINOR-Uebereinstimmung. */
#define TAL_VERSION_MAJOR 0
#define TAL_VERSION_MINOR 4
#define TAL_VERSION_PATCH 0
#define TAL_MAKE_VERSION(ma, mi, pa) (((uint32_t)(ma) << 16) | ((uint32_t)(mi) << 8) | (uint32_t)(pa))
#define TAL_VERSION TAL_MAKE_VERSION(TAL_VERSION_MAJOR, TAL_VERSION_MINOR, TAL_VERSION_PATCH)

/* ---------------------------------------------------------------- Grundtypen */
typedef struct tal_vec3 { float x, y, z; } tal_vec3;
typedef struct tal_quat { float x, y, z, w; } tal_quat;
typedef struct tal_aabox { tal_vec3 min, max; } tal_aabox;

typedef uint32_t tal_body_id;
#define TAL_INVALID_BODY_ID 0xffffffffu

/* Opake Handles — nie dereferenzieren. */
typedef struct tal_world tal_world;
typedef struct tal_shape tal_shape;
typedef struct tal_constraint tal_constraint;
typedef struct tal_character tal_character;
typedef struct tal_softbody tal_softbody;

typedef enum tal_motion_type {
	TAL_MOTION_STATIC = 0,
	TAL_MOTION_KINEMATIC = 1,
	TAL_MOTION_DYNAMIC = 2
} tal_motion_type;

typedef enum tal_motion_quality {
	TAL_QUALITY_DISCRETE = 0,
	TAL_QUALITY_LINEAR_CAST = 1      /* CCD, opt-in (§3.4) */
} tal_motion_quality;

typedef enum tal_ground_state {
	TAL_GROUND_ON_GROUND = 0,
	TAL_GROUND_ON_STEEP = 1,
	TAL_GROUND_NOT_SUPPORTED = 2,
	TAL_GROUND_IN_AIR = 3
} tal_ground_state;

typedef enum tal_contact_event_type {
	TAL_CONTACT_ADDED = 0,
	TAL_CONTACT_PERSISTED = 1,
	TAL_CONTACT_REMOVED = 2
} tal_contact_event_type;

/* Freiheitsgrade sperren (§11.1) — 2D-Physik ohne eigene Engine. */
#define TAL_DOF_TRANSLATION_X 1
#define TAL_DOF_TRANSLATION_Y 2
#define TAL_DOF_TRANSLATION_Z 4
#define TAL_DOF_ROTATION_X    8
#define TAL_DOF_ROTATION_Y   16
#define TAL_DOF_ROTATION_Z   32
#define TAL_DOF_ALL          63
#define TAL_DOF_PLANE_2D     (TAL_DOF_TRANSLATION_X | TAL_DOF_TRANSLATION_Y | TAL_DOF_ROTATION_Z)

/* Fehlerflags aus tal_world_step (§11.5) */
#define TAL_STEP_OK                    0u
#define TAL_STEP_MANIFOLD_CACHE_FULL   1u
#define TAL_STEP_BODY_PAIR_CACHE_FULL  2u
#define TAL_STEP_CONSTRAINTS_FULL      4u
#define TAL_STEP_ARENA_OVERFLOW        8u

/* ---------------------------------------------------------------- Init/Fehler */

/* Muss vor allem anderen aufgerufen werden. Liefert 1 bei Erfolg, 0 wenn
 * Header und Bibliothek nicht zusammenpassen (Ziel Z8). */
int tal_init(uint32_t in_header_version);
uint32_t tal_get_version(void);
const char *tal_get_version_string(void);

/* §13.9 Kategorien: die Anwendung entscheidet, was sie mit welcher Meldung
 * tut. Ein gemeinsamer Log-Kanal zwaenge sie, den Text zu parsen. */
typedef enum tal_error_category {
	TAL_ERROR_INVALID_PARAMETER = 0,   /* Aufrufer hat Unsinn uebergeben */
	TAL_ERROR_DEBUG_WARNING = 1,       /* verdaechtig, Simulation laeuft weiter */
	TAL_ERROR_PERFORMANCE_WARNING = 2  /* teuer, aber korrekt */
} tal_error_category;

typedef void (*tal_error_fn)(const char *in_message, void *in_user);
/* Wie tal_set_error_handler, aber mit Kategorie — auch fuer Meldungen aus dem
 * Kern (§13.1 Sanity-Check, §13.9 Validierung). */
typedef void (*tal_error_category_fn)(uint32_t in_category, const char *in_message, void *in_user);
void tal_set_error_handler_ex(tal_error_category_fn in_fn, void *in_user);
/* Ohne gesetzten Handler schreibt die API nach stderr. */
void tal_set_error_handler(tal_error_fn in_fn, void *in_user);
/* Letzte Fehlermeldung (thread-lokal), leer wenn kein Fehler. */
const char *tal_get_last_error(void);
void tal_clear_last_error(void);

/* Was die Kontaktliste aufsammelt. Bitmaske, damit die teure Variante nicht
 * jeder zahlt: bestehende Kontakte sind pro Tick so viele, wie Koerper sich
 * beruehren, neue nur so viele, wie neu dazukommen.
 *   OFF        gar nichts (spart die Liste ganz)
 *   ADDED      neue und geloeste Kontakte  -> "es hat gekracht"
 *   PERSISTED  zusaetzlich die bestehenden -> "steht etwas auf mir"
 * ADDED allein war lange die einzige Moeglichkeit; ein Koerper, der ruhig auf
 * dem Boden liegt, meldete damit gar nichts. */
#define TAL_CONTACTS_OFF       0
#define TAL_CONTACTS_ADDED     1
#define TAL_CONTACTS_PERSISTED 2
#define TAL_CONTACTS_ALL       (TAL_CONTACTS_ADDED | TAL_CONTACTS_PERSISTED)

/* ---------------------------------------------------------------- Welt */
typedef struct tal_world_settings {
	uint32_t max_bodies;             /* Voreinstellung 10240 */
	uint32_t num_threads;            /* 0 = single-threaded (deterministisch identisch) */
	uint32_t temp_allocator_bytes;   /* Frame-Arena (§15.3), Voreinstellung 32 MiB */
	uint32_t num_position_steps;     /* 0 = Voreinstellung der Engine */
	tal_vec3 gravity;
	int      collect_contact_events; /* TAL_CONTACTS_*, siehe oben */
	uint32_t num_velocity_steps;     /* 0 = Voreinstellung der Engine (1/Substep).
	                                    Wer Jolt-artige Festigkeit will: ~10. Ohne
	                                    diesen Hebel sank eine fallende 1-m-Kiste
	                                    ~7 cm in den Boden ein (Z5-Folgetest). */
	uint32_t reserved[3];            /* MINOR-Erweiterungen ohne ABI-Bruch */
} tal_world_settings;

void tal_world_settings_init(tal_world_settings *out_settings);
tal_world *tal_world_create(const tal_world_settings *in_settings);
void tal_world_destroy(tal_world *in_world);

void tal_world_set_gravity(tal_world *in_world, tal_vec3 in_gravity);
tal_vec3 tal_world_get_gravity(const tal_world *in_world);
/* Kollisionsmatrix über Objekt-Layer (0..31). Voreinstellung: alles kollidiert
 * mit allem AUSSER statisch gegen statisch. */
void tal_world_set_layer_collision(tal_world *in_world, uint32_t in_layer1, uint32_t in_layer2, int in_enable);
int  tal_world_get_layer_collision(const tal_world *in_world, uint32_t in_layer1, uint32_t in_layer2);

/* Ein Tick. in_collision_steps ist die Zahl der Kollisionsschritte (1 ist der
 * Normalfall; die Substeps des Solvers stellt tal_world_settings). */
uint32_t tal_world_step(tal_world *in_world, float in_delta_time, int in_collision_steps);

uint32_t tal_world_get_tick(const tal_world *in_world);
uint32_t tal_world_get_num_bodies(const tal_world *in_world);
uint32_t tal_world_get_num_active_bodies(const tal_world *in_world);
uint32_t tal_world_get_num_contacts(const tal_world *in_world);
uint32_t tal_world_get_num_islands(const tal_world *in_world);
void     tal_world_optimize_broadphase(tal_world *in_world);

/* Determinismus §5.4/§5.5 */
uint64_t tal_world_get_state_hash(const tal_world *in_world);
/* Schreibt den Zustand nach out_buffer. Liefert die BENÖTIGTE Größe. Mit
 * out_buffer == NULL nur die Größe abfragen (zwei Aufrufe, kein malloc in der
 * Bibliothek). Ist in_size zu klein, wird nichts geschrieben. */
size_t tal_world_save_state(const tal_world *in_world, void *out_buffer, size_t in_size);
int    tal_world_restore_state(tal_world *in_world, const void *in_buffer, size_t in_size);

/* Kontaktereignisse des letzten Steps (§11.3). Der Zeiger gilt bis zum nächsten
 * tal_world_step(). Nur gefüllt, wenn collect_contact_events gesetzt war. */
typedef struct tal_contact_event {
	uint32_t    type;                /* tal_contact_event_type */
	tal_body_id body1, body2;
	tal_vec3    position;            /* Weltkoordinaten, erster Kontaktpunkt */
	tal_vec3    normal;              /* zeigt von body1 nach body2 */
	float       penetration;
	uint32_t    num_points;
} tal_contact_event;

/* §13.2 Floating Origin: die ganze Welt um in_offset verschieben. Alles
 * Relative (Geschwindigkeiten, Impulse, Kontakt-Cache) bleibt unberuehrt.
 * Charaktere und Soft Bodies dieser Welt wandern mit. */
void tal_world_shift(tal_world *in_world, tal_vec3 in_offset);
/* §13.1: Koerper, die wegen NaN/Inf deaktiviert werden mussten (seit Start). */
uint32_t tal_world_get_num_sanitized_bodies(const tal_world *in_world);

uint32_t tal_world_get_num_contact_events(const tal_world *in_world);
const tal_contact_event *tal_world_get_contact_events(const tal_world *in_world);

/* ---------------------------------------------------------------- Shapes */
tal_shape *tal_shape_sphere(float in_radius);
tal_shape *tal_shape_box(tal_vec3 in_half_extent, float in_convex_radius);
tal_shape *tal_shape_capsule(float in_half_height, float in_radius);
tal_shape *tal_shape_cylinder(float in_half_height, float in_radius, float in_convex_radius);
tal_shape *tal_shape_plane(tal_vec3 in_normal, float in_distance);
/* Konvexe Hülle aus einer Punktwolke (§9.1/§14.1). NULL bei entarteter Eingabe. */
tal_shape *tal_shape_convex_hull(const tal_vec3 *in_points, uint32_t in_num_points, float in_convex_radius);
/* Dreiecksnetz, nur für statische/kinematische Körper (§9.2). */
tal_shape *tal_shape_mesh(const tal_vec3 *in_vertices, uint32_t in_num_vertices,
                          const uint32_t *in_indices, uint32_t in_num_triangles);
/* Heightfield: in_sample_count x in_sample_count Höhenwerte. */
tal_shape *tal_shape_heightfield(const float *in_samples, uint32_t in_sample_count,
                                 tal_vec3 in_offset, tal_vec3 in_scale);
tal_shape *tal_shape_scaled(tal_shape *in_shape, tal_vec3 in_scale);
tal_shape *tal_shape_rotated_translated(tal_shape *in_shape, tal_vec3 in_position, tal_quat in_rotation);
tal_shape *tal_shape_offset_center_of_mass(tal_shape *in_shape, tal_vec3 in_offset);

typedef struct tal_compound_child {
	tal_shape *shape;
	tal_vec3   position;
	tal_quat   rotation;
} tal_compound_child;
tal_shape *tal_shape_compound(const tal_compound_child *in_children, uint32_t in_num_children);

void  tal_shape_add_ref(tal_shape *in_shape);
void  tal_shape_release(tal_shape *in_shape);
float tal_shape_get_volume(const tal_shape *in_shape);
float tal_shape_get_mass(const tal_shape *in_shape, float in_density);
tal_vec3 tal_shape_get_center_of_mass(const tal_shape *in_shape);
tal_aabox tal_shape_get_local_bounds(const tal_shape *in_shape);
/* Inhaltshash (§14.6): gleiche Geometrie -> gleicher Hash, unabhängig vom Bau. */
uint64_t tal_shape_get_content_hash(const tal_shape *in_shape);

/* ---------------------------------------------------------------- Körper */
typedef struct tal_body_settings {
	tal_shape      *shape;
	tal_vec3        position;
	tal_quat        rotation;
	tal_vec3        linear_velocity;
	tal_vec3        angular_velocity;
	tal_vec3        scale;
	uint32_t        motion_type;      /* tal_motion_type */
	uint32_t        motion_quality;   /* tal_motion_quality */
	uint32_t        object_layer;
	uint32_t        allowed_dofs;
	float           friction;
	float           restitution;
	float           linear_damping;
	float           angular_damping;
	float           gravity_factor;
	float           override_mass;    /* > 0 = Masse erzwingen */
	float           inertia_scale;
	float           max_linear_velocity;
	float           max_angular_velocity;
	int             is_sensor;
	int             allow_sleeping;
	int             apply_gyroscopic_force;
	uint64_t        user_data;
	uint32_t        reserved[4];
} tal_body_settings;

void tal_body_settings_init(tal_body_settings *out_settings, tal_shape *in_shape,
                            tal_vec3 in_position, uint32_t in_motion_type, uint32_t in_object_layer);

tal_body_id tal_body_create(tal_world *in_world, const tal_body_settings *in_settings, int in_activate);
void tal_body_destroy(tal_world *in_world, tal_body_id in_body);
void tal_body_remove(tal_world *in_world, tal_body_id in_body);
int  tal_body_is_valid(const tal_world *in_world, tal_body_id in_body);

/* Shape-Ursprung - derselbe Punkt, den tal_body_set_transform setzt. */
tal_vec3 tal_body_get_position(const tal_world *in_world, tal_body_id in_body);
/* Massenschwerpunkt in Weltkoordinaten. Bei Compound/ConvexHull ein ANDERER
   Punkt als der Ursprung, bei Kugel/Box derselbe. */
tal_vec3 tal_body_get_com_position(const tal_world *in_world, tal_body_id in_body);
tal_quat tal_body_get_rotation(const tal_world *in_world, tal_body_id in_body);
void tal_body_set_transform(tal_world *in_world, tal_body_id in_body, tal_vec3 in_position,
                            tal_quat in_rotation, int in_activate);
tal_vec3 tal_body_get_linear_velocity(const tal_world *in_world, tal_body_id in_body);
tal_vec3 tal_body_get_angular_velocity(const tal_world *in_world, tal_body_id in_body);
void tal_body_set_linear_velocity(tal_world *in_world, tal_body_id in_body, tal_vec3 in_velocity);
void tal_body_set_angular_velocity(tal_world *in_world, tal_body_id in_body, tal_vec3 in_velocity);
void tal_body_add_force(tal_world *in_world, tal_body_id in_body, tal_vec3 in_force);
void tal_body_add_force_at(tal_world *in_world, tal_body_id in_body, tal_vec3 in_force, tal_vec3 in_position);
void tal_body_add_torque(tal_world *in_world, tal_body_id in_body, tal_vec3 in_torque);
void tal_body_add_impulse(tal_world *in_world, tal_body_id in_body, tal_vec3 in_impulse);
void tal_body_add_impulse_at(tal_world *in_world, tal_body_id in_body, tal_vec3 in_impulse, tal_vec3 in_position);
void tal_body_add_angular_impulse(tal_world *in_world, tal_body_id in_body, tal_vec3 in_impulse);

float tal_body_get_mass(const tal_world *in_world, tal_body_id in_body);
uint32_t tal_body_get_motion_type(const tal_world *in_world, tal_body_id in_body);
void tal_body_set_motion_type(tal_world *in_world, tal_body_id in_body, uint32_t in_motion_type, int in_activate);
float tal_body_get_friction(const tal_world *in_world, tal_body_id in_body);
void  tal_body_set_friction(tal_world *in_world, tal_body_id in_body, float in_friction);
/* tal_body_get/set_friction is the static coefficient. The kinetic one follows
 * it until set (negative = follow again). Rolling friction slows whatever rolls
 * on or with this body; a contact takes the larger of the two. Tyre grip scales
 * the force a vehicle wheel can transmit on this body (1 = dry asphalt). */
float tal_body_get_kinetic_friction(const tal_world *in_world, tal_body_id in_body);
void  tal_body_set_kinetic_friction(tal_world *in_world, tal_body_id in_body, float in_friction);
float tal_body_get_rolling_friction(const tal_world *in_world, tal_body_id in_body);
void  tal_body_set_rolling_friction(tal_world *in_world, tal_body_id in_body, float in_friction);
float tal_body_get_tire_grip(const tal_world *in_world, tal_body_id in_body);
void  tal_body_set_tire_grip(tal_world *in_world, tal_body_id in_body, float in_grip);
float tal_body_get_restitution(const tal_world *in_world, tal_body_id in_body);
void  tal_body_set_restitution(tal_world *in_world, tal_body_id in_body, float in_restitution);
uint64_t tal_body_get_user_data(const tal_world *in_world, tal_body_id in_body);
void  tal_body_set_user_data(tal_world *in_world, tal_body_id in_body, uint64_t in_user_data);
int   tal_body_is_active(const tal_world *in_world, tal_body_id in_body);
void  tal_body_activate(tal_world *in_world, tal_body_id in_body);
void  tal_body_deactivate(tal_world *in_world, tal_body_id in_body);
tal_aabox tal_body_get_world_bounds(const tal_world *in_world, tal_body_id in_body);

/* ---------------------------------------------------------------- Constraints */
typedef struct tal_spring_settings {
	float frequency;     /* Hz; 0 = harter Constraint */
	float damping;       /* zeta */
	float stiffness;     /* Alternative zur Frequenz */
} tal_spring_settings;

typedef struct tal_motor_settings {
	uint32_t state;              /* 0 = aus, 1 = Geschwindigkeit, 2 = Position */
	tal_spring_settings spring;
	float min_force_limit, max_force_limit;
	float min_torque_limit, max_torque_limit;
	float target_velocity, target_position;
	int   is_servo;
} tal_motor_settings;

/* Alle Punkte/Achsen in WELTKOORDINATEN — das ist die Variante, die man ohne
 * Kenntnis der internen COM-Frames richtig hinbekommt. */
typedef struct tal_constraint_settings {
	uint32_t type;               /* tal_constraint_type */
	tal_vec3 point1, point2;
	tal_vec3 axis1, axis2;       /* Hinge-/Slider-Achse */
	tal_vec3 normal1, normal2;
	float    limits_min, limits_max;
	float    min_distance, max_distance;   /* Distance */
	float    half_cone_angle;              /* Cone */
	float    max_friction;
	float    break_impulse_threshold;
	tal_spring_settings limits_spring;
	tal_motor_settings  motor;
	uint64_t user_data;
	uint32_t reserved[4];
} tal_constraint_settings;

typedef enum tal_constraint_type {
	TAL_CONSTRAINT_FIXED = 0,
	TAL_CONSTRAINT_POINT = 1,
	TAL_CONSTRAINT_DISTANCE = 2,
	TAL_CONSTRAINT_HINGE = 3,
	TAL_CONSTRAINT_SLIDER = 4,
	TAL_CONSTRAINT_CONE = 5
} tal_constraint_type;

void tal_constraint_settings_init(tal_constraint_settings *out_settings, uint32_t in_type);
/* body2 darf TAL_INVALID_BODY_ID sein: dann wird gegen die Welt verankert. */
tal_constraint *tal_constraint_create(tal_world *in_world, tal_body_id in_body1, tal_body_id in_body2,
                                      const tal_constraint_settings *in_settings);
void tal_constraint_destroy(tal_world *in_world, tal_constraint *in_constraint);
int  tal_constraint_is_broken(const tal_constraint *in_constraint);
void tal_constraint_set_enabled(tal_constraint *in_constraint, int in_enabled);
tal_vec3 tal_constraint_get_total_lambda_position(const tal_constraint *in_constraint);
void tal_constraint_set_motor(tal_constraint *in_constraint, const tal_motor_settings *in_motor);

/* ---------------------------------------------------------------- Queries §11.4 */
typedef struct tal_ray_hit {
	tal_body_id body;
	float       fraction;
	tal_vec3    position;
	tal_vec3    normal;
	uint32_t    sub_shape_id;
} tal_ray_hit;

/* 1 = Treffer. in_direction ist NICHT normalisiert: seine Länge ist die
 * maximale Distanz. */
int tal_query_raycast_closest(const tal_world *in_world, tal_vec3 in_origin, tal_vec3 in_direction,
                              tal_ray_hit *out_hit);

typedef void (*tal_ray_hit_fn)(const tal_ray_hit *in_hit, void *in_user);
uint32_t tal_query_raycast_all(const tal_world *in_world, tal_vec3 in_origin, tal_vec3 in_direction,
                               tal_ray_hit_fn in_fn, void *in_user);

typedef void (*tal_body_fn)(tal_body_id in_body, void *in_user);
uint32_t tal_query_collide_point(const tal_world *in_world, tal_vec3 in_point, tal_body_fn in_fn, void *in_user);
uint32_t tal_query_collide_shape(const tal_world *in_world, const tal_shape *in_shape,
                                 tal_vec3 in_position, tal_quat in_rotation,
                                 tal_body_fn in_fn, void *in_user);
uint32_t tal_query_collide_aabox(const tal_world *in_world, tal_aabox in_box, tal_body_fn in_fn, void *in_user);
int tal_query_cast_shape_closest(const tal_world *in_world, const tal_shape *in_shape,
                                 tal_vec3 in_position, tal_quat in_rotation, tal_vec3 in_direction,
                                 tal_ray_hit *out_hit);

/* ---------------------------------------------------------------- Character §8.1 */
typedef struct tal_character_settings {
	tal_shape *shape;
	float    max_slope_angle;          /* rad */
	float    max_step_height;
	float    step_down_distance;
	float    padding;
	float    mass;
	float    max_push_force;
	uint32_t max_slide_iterations;
	uint32_t object_layer;
	int      can_push_bodies;
	int      stick_to_floor;
	int      follow_platform_rotation;
	uint32_t reserved[4];
} tal_character_settings;

void tal_character_settings_init(tal_character_settings *out_settings, tal_shape *in_shape);
tal_character *tal_character_create(tal_world *in_world, const tal_character_settings *in_settings,
                                    tal_vec3 in_position);
/* Symmetrisch zu tal_constraint_destroy: die Welt fuehrt eine Liste ihrer
 * Charaktere (fuer tal_world_shift), deshalb muss sie beim Zerstoeren dabei sein. */
void tal_character_destroy(tal_world *in_world, tal_character *in_character);
/* Eingabe: horizontale Wunschgeschwindigkeit + Sprung. Danach update(). */
void tal_character_set_desired_velocity(tal_character *in_character, tal_vec3 in_horizontal_velocity,
                                        int in_jump, float in_jump_speed);
void tal_character_update(tal_character *in_character, float in_delta_time);
tal_vec3 tal_character_get_position(const tal_character *in_character);
void tal_character_set_position(tal_character *in_character, tal_vec3 in_position);
tal_vec3 tal_character_get_linear_velocity(const tal_character *in_character);
void tal_character_set_linear_velocity(tal_character *in_character, tal_vec3 in_velocity);
uint32_t tal_character_get_ground_state(const tal_character *in_character);
tal_vec3 tal_character_get_ground_normal(const tal_character *in_character);
tal_body_id tal_character_get_ground_body(const tal_character *in_character);

/* ---------------------------------------------------------------- Vehicle §8.5
 * Wheels stand on whatever a sphere cast finds below them. The vehicle steps
 * itself inside tal_world_step() and is part of the world state. */
#define TAL_MAX_WHEELS 16
#define TAL_MAX_GEARS  8
typedef struct tal_vehicle tal_vehicle;

typedef struct tal_wheel_settings {
	tal_vec3 position;               /* suspension mount, chassis shape space */
	float    radius, width;
	float    suspension_min_length, suspension_max_length;
	float    suspension_frequency;   /* Hz */
	float    suspension_damping;     /* 1 = critical */
	float    max_steer_angle;        /* radians, 0 = not steered */
	float    max_brake_torque, max_handbrake_torque;
	float    peak_friction, slide_friction;
	float    rolling_resistance;     /* the ground's rolling friction is added */
	float    inertia;                /* wheel spin inertia, kg m^2 */
	int      driven;
} tal_wheel_settings;

typedef struct tal_anti_roll_bar {
	uint32_t left_wheel, right_wheel;
	float    stiffness;
} tal_anti_roll_bar;

typedef struct tal_vehicle_settings {
	const tal_wheel_settings *wheels;
	uint32_t num_wheels;
	const tal_anti_roll_bar *anti_roll_bars;
	uint32_t num_anti_roll_bars;
	tal_vec3 forward, up;            /* chassis local */
	float    max_engine_torque, min_rpm, max_rpm, peak_rpm;
	float    gear_ratios[TAL_MAX_GEARS];
	uint32_t num_gears;
	float    reverse_ratio, differential_ratio;
	float    shift_up_rpm, shift_down_rpm, shift_time;
	uint32_t reserved[4];
} tal_vehicle_settings;

/* forward -1..1 (negative near standstill selects reverse), steer -1..1
 * (positive rotates the wheels about `up`), brake and handbrake 0..1. */
typedef struct tal_vehicle_input {
	float forward, steer, brake, handbrake;
} tal_vehicle_input;

typedef struct tal_vehicle_state {
	float    speed;                  /* m/s along forward, signed */
	float    engine_rpm;
	int      gear;                   /* <0 reverse */
	uint32_t num_wheels;
} tal_vehicle_state;

typedef struct tal_wheel_state {
	int         contact, sliding;
	tal_body_id ground;              /* TAL_INVALID_BODY_ID in the air */
	tal_vec3    center;              /* world */
	float       suspension_length;
	float       steer_angle;
	float       angular_velocity;    /* rad/s */
	float       rotation_angle;      /* radians, for drawing */
	float       load;                /* N */
	float       slip;                /* m/s between tyre and ground, along the wheel */
} tal_wheel_state;

void tal_wheel_settings_init(tal_wheel_settings *out_settings);
void tal_vehicle_settings_init(tal_vehicle_settings *out_settings);
tal_vehicle *tal_vehicle_create(tal_world *in_world, tal_body_id in_chassis, const tal_vehicle_settings *in_settings);
void tal_vehicle_destroy(tal_world *in_world, tal_vehicle *in_vehicle);
void tal_vehicle_set_input(tal_vehicle *in_vehicle, const tal_vehicle_input *in_input);
/* Off by default. antilock: the foot brake never locks a wheel that has grip; traction: the engine never spins one. */
void tal_vehicle_set_assists(tal_vehicle *in_vehicle, int in_antilock, int in_traction);
void tal_vehicle_get_state(const tal_vehicle *in_vehicle, tal_vehicle_state *out_state);
int  tal_vehicle_get_wheel(const tal_vehicle *in_vehicle, uint32_t in_wheel, tal_wheel_state *out_state);

/* ---------------------------------------------------------------- Soft Body §18 S23 */
/* fix_mask: Bit0 = Ecke (0,0), Bit1 = Ecke (nx-1,0), Bit2 = ganze Reihe z=0. */
tal_softbody *tal_softbody_create_cloth(tal_world *in_world, uint32_t in_num_x, uint32_t in_num_z,
                                        float in_spacing, tal_vec3 in_position, uint32_t in_fix_mask,
                                        float in_mass_per_area);
tal_softbody *tal_softbody_create_box(tal_world *in_world, tal_vec3 in_half_extent, tal_vec3 in_position,
                                      float in_density);
void tal_softbody_destroy(tal_softbody *in_body);
uint32_t tal_softbody_get_vertex_count(const tal_softbody *in_body);
/* Schreibt bis zu in_max Vertices in WELTkoordinaten. Liefert die geschriebene Zahl. */
uint32_t tal_softbody_get_vertices(const tal_softbody *in_body, tal_vec3 *out_vertices, uint32_t in_max);
void tal_softbody_set_vertex_inv_mass(tal_softbody *in_body, uint32_t in_index, float in_inv_mass);
void tal_softbody_set_linear_velocity(tal_softbody *in_body, tal_vec3 in_velocity);
tal_vec3 tal_softbody_get_center_of_mass(const tal_softbody *in_body);
float tal_softbody_get_volume(const tal_softbody *in_body);
uint64_t tal_softbody_get_state_hash(const tal_softbody *in_body);

/* ---------------------------------------------------------------- Debug §12.1 */
typedef void (*tal_draw_line_fn)(tal_vec3 in_from, tal_vec3 in_to, uint32_t in_color, void *in_user);
typedef void (*tal_draw_triangle_fn)(tal_vec3 in_v1, tal_vec3 in_v2, tal_vec3 in_v3, uint32_t in_color, void *in_user);

typedef struct tal_debug_draw_settings {
	int draw_bodies;
	int draw_constraints;
	int draw_contacts;
	int draw_broadphase;
	int draw_soft_bodies;
	uint32_t reserved[4];
} tal_debug_draw_settings;

void tal_debug_draw_settings_init(tal_debug_draw_settings *out_settings);
void tal_world_debug_draw(const tal_world *in_world, const tal_debug_draw_settings *in_settings,
                          tal_draw_line_fn in_line_fn, tal_draw_triangle_fn in_triangle_fn, void *in_user);

/* ---------------------------------------------------------------- Mathe-Hilfen */
tal_quat tal_quat_identity(void);
tal_quat tal_quat_from_axis_angle(tal_vec3 in_axis, float in_angle);
tal_quat tal_quat_multiply(tal_quat in_a, tal_quat in_b);
tal_vec3 tal_quat_rotate(tal_quat in_q, tal_vec3 in_v);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* TALOS_C_API_H */
