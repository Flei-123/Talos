// TalC/TalC.cpp — Implementierung der C-API (§15.1, §18 S24).
//
// Diese Datei ist die EINZIGE Stelle, an der C++ auf C trifft. Drei Regeln, die
// hier durchgehalten werden und den Rest der Bibliothek freihalten:
//
//   1. KEINE Exception verlässt diese Datei. Eine C++-Exception, die durch
//      C-Stackrahmen läuft, ist undefiniertes Verhalten — auch dann, wenn es
//      auf der Entwicklungsmaschine „funktioniert".
//   2. JEDES Handle wird geprüft, bevor es benutzt wird (§13.9). Eine ungültige
//      BodyID liefert einen Fehler, keinen Absturz — dafür trägt die ID eine
//      Generation.
//   3. Die ABI wird per static_assert festgenagelt. Wer ein Feld in eine
//      sichtbare Struct einfügt, bricht den BUILD und nicht die Anwendung des
//      Nutzers.
#include "talos.h"
#include "TalCInternal.h"

#include "../Tal/Physics/PhysicsSystem.h"
#include "../Tal/Physics/Constraints/BasicConstraints.h"
#include "../Tal/Physics/Constraints/AdvancedConstraints.h"
#include "../Tal/Physics/Character/CharacterVirtual.h"
#include "../Tal/Physics/SoftBody/SoftBody.h"
#include "../Tal/Collision/Shape/ConvexShapes.h"
#include "../Tal/Collision/Shape/SimpleShapes.h"
#include "../Tal/Collision/Shape/ConvexHullShape.h"
#include "../Tal/Collision/Shape/MeshShape.h"
#include "../Tal/Collision/Shape/HeightFieldShape.h"
#include "../Tal/Collision/Shape/CompoundShape.h"
#include "../Tal/Collision/Shape/DecoratedShape.h"
#include "../Tal/Renderer/DebugRenderer.h"

#include <algorithm>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

using namespace Talos;

// ================================================================ ABI (§15.1)
// Diese Zahlen sind ein Versprechen. Sie dürfen sich in einem MINOR-Release
// NICHT ändern — deshalb stehen sie hier und nicht im Kommentar.
// Structs that carry pointers have a second promised size for 32-bit
// WebAssembly, the only 32-bit target.
#define TAL_ABI_POINTER_SIZE(type, size64, size32) \
	static_assert(sizeof(type) == (sizeof(void *) == 8 ? (size64) : (size32)), "ABI: " #type)

static_assert(sizeof(tal_vec3) == 12, "ABI: tal_vec3");
static_assert(sizeof(tal_quat) == 16, "ABI: tal_quat");
static_assert(sizeof(tal_aabox) == 24, "ABI: tal_aabox");
static_assert(sizeof(tal_body_id) == 4, "ABI: tal_body_id");
static_assert(sizeof(tal_contact_event) == 44, "ABI: tal_contact_event");
TAL_ABI_POINTER_SIZE(tal_compound_child, 40, 32);
static_assert(sizeof(tal_spring_settings) == 12, "ABI: tal_spring_settings");
static_assert(sizeof(tal_ray_hit) == 36, "ABI: tal_ray_hit");
// Die großen Settings-Structs tragen `reserved[4]`, damit ein MINOR-Release
// Felder nachreichen kann, ohne die Größe zu ändern.
static_assert(sizeof(tal_world_settings) == 48, "ABI: tal_world_settings");
static_assert(sizeof(tal_body_settings) == 160, "ABI: tal_body_settings");
TAL_ABI_POINTER_SIZE(tal_character_settings, 72, 64);
static_assert(sizeof(tal_debug_draw_settings) == 36, "ABI: tal_debug_draw_settings");
static_assert(sizeof(tal_constraint_settings) == 184, "ABI: tal_constraint_settings");
static_assert(sizeof(tal_motor_settings) == 44, "ABI: tal_motor_settings");

// ================================================================ Fehler
namespace {

tal_error_fn gErrorFn = nullptr;
void        *gErrorUser = nullptr;
thread_local char gLastError[512] = { 0 };
bool gInitialized = false;

void Err(const char *inFormat, ...)
{
	va_list args;
	va_start(args, inFormat);
	std::vsnprintf(gLastError, sizeof(gLastError), inFormat, args);
	va_end(args);
	if (gErrorFn != nullptr) gErrorFn(gLastError, gErrorUser);
	else std::fprintf(stderr, "[talos] %s\n", gLastError);
}

// --- Konvertierungen. Vec3 ist intern 16 Byte (SIMD-Padding), tal_vec3 sind 12.
// Deshalb wird KOPIERT und nicht gecastet; ein reinterpret_cast waere hier der
// klassische stille ABI-Fehler.
TAL_INLINE Vec3 V(const tal_vec3 &v) { return Vec3(v.x, v.y, v.z); }
TAL_INLINE tal_vec3 C(const Vec3 &v) { tal_vec3 r; r.x = v.x; r.y = v.y; r.z = v.z; return r; }
#ifdef TAL_DOUBLE_PRECISION
TAL_INLINE tal_vec3 C(const RVec3 &v) { return C(ToVec3(v)); }
#endif
TAL_INLINE Quat Q(const tal_quat &q) { return Quat(q.x, q.y, q.z, q.w); }
TAL_INLINE tal_quat C(const Quat &q) { tal_quat r; r.x = q.x; r.y = q.y; r.z = q.z; r.w = q.w; return r; }
TAL_INLINE tal_aabox C(const AABox &b) { tal_aabox r; r.min = C(b.mMin); r.max = C(b.mMax); return r; }
TAL_INLINE tal_vec3 Zero3() { tal_vec3 r; r.x = r.y = r.z = 0.0f; return r; }

Shape *S(tal_shape *s) { return reinterpret_cast<Shape *>(s); }
const Shape *S(const tal_shape *s) { return reinterpret_cast<const Shape *>(s); }
tal_shape *H(Shape *s) { return reinterpret_cast<tal_shape *>(s); }
// Ein neu gebautes Shape hat Refcount 0. Die API gibt IMMER eine Referenz
// heraus, die der Aufrufer mit tal_shape_release() wieder abgibt.
tal_shape *Publish(Shape *s) { if (s != nullptr) s->AddRef(); return H(s); }

Constraint *Cn(tal_constraint *c) { return reinterpret_cast<Constraint *>(c); }
const Constraint *Cn(const tal_constraint *c) { return reinterpret_cast<const Constraint *>(c); }
CharacterVirtual *Ch(tal_character *c) { return reinterpret_cast<CharacterVirtual *>(c); }
const CharacterVirtual *Ch(const tal_character *c) { return reinterpret_cast<const CharacterVirtual *>(c); }

} // anonymous

// ================================================================ Welt
namespace {

// Layer-Matrix: 32 Layer als Bitmasken. Voreinstellung „alles gegen alles ausser
// statisch gegen statisch" wird über die Motion-Typen erledigt, nicht hier —
// die Matrix ist reine Anwendungslogik.
class CLayerFilter final : public ObjectLayerPairFilter
{
public:
	bool ShouldCollide(ObjectLayer a, ObjectLayer b) const override
	{
		if (a >= 32 || b >= 32) return true;
		return (mMask[a] & (1u << b)) != 0;
	}
	uint32 mMask[32];
};

class CBPFilter final : public ObjectVsBroadPhaseLayerFilter
{
public:
	bool ShouldCollide(ObjectLayer, BroadPhaseLayer) const override { return true; }
};

class CContactListener final : public ContactListener
{
public:
	void OnContactAdded(const Body &b1, const Body &b2, const ContactManifold &m, ContactSettings &) override
	{ Add(TAL_CONTACT_ADDED, b1, b2, m); }
	void OnContactPersisted(const Body &b1, const Body &b2, const ContactManifold &m, ContactSettings &) override
	{ if (mReportPersisted) Add(TAL_CONTACT_PERSISTED, b1, b2, m); }
	void OnContactRemoved(const SubShapeIDPair &inPair) override
	{
		tal_contact_event e;
		std::memset(&e, 0, sizeof(e));
		e.type = TAL_CONTACT_REMOVED;
		e.body1 = inPair.mBody1.GetIndexAndSequenceNumber();
		e.body2 = inPair.mBody2.GetIndexAndSequenceNumber();
		mEvents.push_back(e);
	}
	void Add(uint32 inType, const Body &b1, const Body &b2, const ContactManifold &m)
	{
		tal_contact_event e;
		std::memset(&e, 0, sizeof(e));
		e.type = inType;
		e.body1 = b1.GetID().GetIndexAndSequenceNumber();
		e.body2 = b2.GetID().GetIndexAndSequenceNumber();
		e.normal = C(m.mWorldSpaceNormal);
		e.penetration = m.mPenetrationDepth;
		e.num_points = m.mNumPoints;
		if (m.mNumPoints > 0) e.position = C(m.mBaseOffset + m.mPoints[0].mPosition1);
		mEvents.push_back(e);
	}
	std::vector<tal_contact_event> mEvents;
	bool mReportPersisted = false;
};

class CDebugRenderer final : public DebugRenderer
{
public:
	CDebugRenderer(tal_draw_line_fn inLine, tal_draw_triangle_fn inTri, void *inUser)
		: mLine(inLine), mTri(inTri), mUser(inUser) {}
	void DrawLine(const RVec3 &f, const RVec3 &t, Color c) override
	{ if (mLine) mLine(C(f), C(t), c.GetUInt32(), mUser); }
	void DrawTriangle(const RVec3 &a, const RVec3 &b, const RVec3 &c, Color col, ECastShadow) override
	{ if (mTri) mTri(C(a), C(b), C(c), col.GetUInt32(), mUser); }
	void DrawText3D(const RVec3 &, const std::string &, Color, float) override {}
private:
	tal_draw_line_fn mLine;
	tal_draw_triangle_fn mTri;
	void *mUser;
};

} // anonymous

struct tal_world
{
	PhysicsSystem mSystem;
	CLayerFilter  mLayerFilter;
	CBPFilter     mBPFilter;
	CContactListener mContacts;
	std::unique_ptr<JobSystem> mJobs;
	std::unique_ptr<TempAllocatorImpl> mTemp;
	std::vector<Ref<Constraint>> mConstraints;
	std::vector<Ref<SoftBody>> mSoftBodies;
	std::vector<CharacterVirtual *> mCharacters;   // fuer tal_world_shift
	std::vector<uint8> mScratch;      // Puffer fuer SaveState-Groessenabfragen
	bool mInStep = false;
	bool mCollectContacts = false;
};

namespace {

// §15.2 Threading-Contract: waehrend tal_world_step() ist jede veraendernde
// Funktion verboten. Im CHECKED-Build ist das eine Assertion, im Release ein
// gemeldeter Fehler und ein No-op — niemals ein halb ausgefuehrter Zustand.
bool MutationAllowed(tal_world *w, const char *inFn)
{
	if (w == nullptr) { Err("%s: NULL-Welt", inFn); return false; }
	if (w->mInStep)
	{
		Err("%s: waehrend tal_world_step() verboten (§15.2)", inFn);
		TAL_ASSERT(false);
		return false;
	}
	return true;
}

Body *GetBody(tal_world *w, tal_body_id id, const char *inFn)
{
	if (w == nullptr) { Err("%s: NULL-Welt", inFn); return nullptr; }
	Body *b = w->mSystem.TryGetBody(BodyID(id));
	if (b == nullptr) Err("%s: ungueltige BodyID 0x%08x", inFn, (unsigned)id);
	return b;
}
const Body *GetBody(const tal_world *w, tal_body_id id, const char *inFn)
{
	return GetBody(const_cast<tal_world *>(w), id, inFn);
}

} // anonymous

// ================================================================ Init
int tal_init(uint32_t in_header_version)
{
	uint32_t major_header = in_header_version >> 16;
	uint32_t major_lib = TAL_VERSION >> 16;
	uint32_t minor_header = (in_header_version >> 8) & 0xff;
	if (major_header != major_lib || (major_lib == 0 && minor_header != TAL_VERSION_MINOR))
	{
		Err("Versionskonflikt: Header %u.%u.%u, Bibliothek %u.%u.%u — MAJOR muss uebereinstimmen",
		    (unsigned)(in_header_version >> 16), (unsigned)((in_header_version >> 8) & 0xff), (unsigned)(in_header_version & 0xff),
		    (unsigned)TAL_VERSION_MAJOR, (unsigned)TAL_VERSION_MINOR, (unsigned)TAL_VERSION_PATCH);
		return 0;
	}
	// Eine Anwendung, die gegen einen NEUEREN Header uebersetzt wurde als die
	// Bibliothek, ruft womoeglich Funktionen auf, die es nicht gibt. Andersherum
	// (Bibliothek neuer) ist erlaubt — das ist der Sinn von Semantic Versioning.
	if (minor_header > TAL_VERSION_MINOR)
	{
		Err("Header ist neuer (MINOR %u) als die Bibliothek (MINOR %u)",
		    (unsigned)minor_header, (unsigned)TAL_VERSION_MINOR);
		return 0;
	}
	gInitialized = true;
	return 1;
}

uint32_t tal_get_version(void) { return TAL_VERSION; }

const char *tal_get_version_string(void)
{
	static char buf[32];
	std::snprintf(buf, sizeof(buf), "%d.%d.%d", TAL_VERSION_MAJOR, TAL_VERSION_MINOR, TAL_VERSION_PATCH);
	return buf;
}

void tal_set_error_handler(tal_error_fn in_fn, void *in_user) { gErrorFn = in_fn; gErrorUser = in_user; }

// Der Kern meldet ueber SetErrorCallback (§13.9); hier wird das an den
// C-Handler durchgereicht, damit eine C-Anwendung EINEN Kanal hat.
static tal_error_category_fn gCategoryFn = nullptr;
static void *gCategoryUser = nullptr;
static void CoreErrorBridge(EErrorCategory inCategory, const char *inMessage, void *)
{
	std::snprintf(gLastError, sizeof(gLastError), "%s", inMessage);
	if (gCategoryFn != nullptr) gCategoryFn((uint32_t)inCategory, inMessage, gCategoryUser);
	else if (gErrorFn != nullptr) gErrorFn(inMessage, gErrorUser);
}

void tal_set_error_handler_ex(tal_error_category_fn in_fn, void *in_user)
{
	gCategoryFn = in_fn;
	gCategoryUser = in_user;
	SetErrorCallback(in_fn != nullptr ? CoreErrorBridge : nullptr, nullptr);
}
const char *tal_get_last_error(void) { return gLastError; }
void tal_clear_last_error(void) { gLastError[0] = 0; }

// ================================================================ Welt
void tal_world_settings_init(tal_world_settings *out_settings)
{
	if (out_settings == nullptr) { Err("tal_world_settings_init: NULL"); return; }
	std::memset(out_settings, 0, sizeof(*out_settings));
	out_settings->max_bodies = 10240;
	out_settings->num_threads = 0;
	out_settings->temp_allocator_bytes = 32u * 1024u * 1024u;
	out_settings->num_position_steps = 0;
	out_settings->gravity.x = 0.0f; out_settings->gravity.y = -9.81f; out_settings->gravity.z = 0.0f;
	out_settings->collect_contact_events = 0;
}

tal_world *tal_world_create(const tal_world_settings *in_settings)
{
	if (!gInitialized) { Err("tal_world_create: tal_init(TAL_VERSION) wurde nicht aufgerufen"); return nullptr; }
	tal_world_settings def;
	if (in_settings == nullptr) { tal_world_settings_init(&def); in_settings = &def; }
	if (in_settings->max_bodies == 0 || in_settings->max_bodies > 8u * 1024u * 1024u)
	{ Err("tal_world_create: max_bodies %u ausserhalb 1..8388608", (unsigned)in_settings->max_bodies); return nullptr; }

	tal_world *w = new (std::nothrow) tal_world();
	if (w == nullptr) { Err("tal_world_create: kein Speicher"); return nullptr; }

	for (uint i = 0; i < 32; ++i) w->mLayerFilter.mMask[i] = 0xffffffffu;   // alles gegen alles
	w->mSystem.Init(in_settings->max_bodies, &w->mBPFilter, &w->mLayerFilter);
	w->mSystem.SetGravity(V(in_settings->gravity));
	if (in_settings->num_position_steps > 0)
		w->mSystem.GetPhysicsSettings().mNumPositionIterations = in_settings->num_position_steps;
	if (in_settings->num_velocity_steps > 0)
		w->mSystem.GetPhysicsSettings().mNumVelocityIterations = in_settings->num_velocity_steps;
	uint temp_bytes = in_settings->temp_allocator_bytes ? in_settings->temp_allocator_bytes : (32u * 1024u * 1024u);
	w->mTemp.reset(new TempAllocatorImpl(temp_bytes));
	if (in_settings->num_threads > 0) w->mJobs.reset(new JobSystemThreadPool(in_settings->num_threads));
	else w->mJobs.reset(new JobSystemSingleThreaded());
	w->mCollectContacts = in_settings->collect_contact_events != 0;
	// Bit 1 schaltet die BESTEHENDEN Kontakte dazu. Ohne das war mReportPersisted
	// eine Variable, die nie jemand setzen konnte: ein Koerper, der ruhig auf dem
	// Boden liegt, meldete GAR KEINEN Kontakt, und "steht etwas auf mir" war ueber
	// die C-API nicht beantwortbar.
	w->mContacts.mReportPersisted = (in_settings->collect_contact_events & TAL_CONTACTS_PERSISTED) != 0;
	if (w->mCollectContacts) w->mSystem.SetContactListener(&w->mContacts);
	return w;
}

void tal_world_destroy(tal_world *in_world)
{
	if (in_world == nullptr) return;
	// Reihenfolge: erst was auf die Welt zeigt, dann die Welt.
	in_world->mSoftBodies.clear();
	in_world->mConstraints.clear();
	delete in_world;
}

void tal_world_set_gravity(tal_world *in_world, tal_vec3 in_gravity)
{
	if (!MutationAllowed(in_world, "tal_world_set_gravity")) return;
	in_world->mSystem.SetGravity(V(in_gravity));
}

tal_vec3 tal_world_get_gravity(const tal_world *in_world)
{
	if (in_world == nullptr) { Err("tal_world_get_gravity: NULL"); return Zero3(); }
	return C(in_world->mSystem.GetGravity());
}

void tal_world_set_layer_collision(tal_world *in_world, uint32_t in_layer1, uint32_t in_layer2, int in_enable)
{
	if (!MutationAllowed(in_world, "tal_world_set_layer_collision")) return;
	if (in_layer1 >= 32 || in_layer2 >= 32) { Err("tal_world_set_layer_collision: Layer > 31"); return; }
	if (in_enable)
	{
		in_world->mLayerFilter.mMask[in_layer1] |= (1u << in_layer2);
		in_world->mLayerFilter.mMask[in_layer2] |= (1u << in_layer1);
	}
	else
	{
		in_world->mLayerFilter.mMask[in_layer1] &= ~(1u << in_layer2);
		in_world->mLayerFilter.mMask[in_layer2] &= ~(1u << in_layer1);
	}
}

int tal_world_get_layer_collision(const tal_world *in_world, uint32_t in_layer1, uint32_t in_layer2)
{
	if (in_world == nullptr || in_layer1 >= 32 || in_layer2 >= 32) return 0;
	return (in_world->mLayerFilter.mMask[in_layer1] & (1u << in_layer2)) != 0 ? 1 : 0;
}

uint32_t tal_world_step(tal_world *in_world, float in_delta_time, int in_collision_steps)
{
	if (in_world == nullptr) { Err("tal_world_step: NULL-Welt"); return 0; }
	if (in_world->mInStep) { Err("tal_world_step: rekursiver Aufruf"); return 0; }
	if (!(in_delta_time > 0.0f) || !IsFinite(in_delta_time))
	{ Err("tal_world_step: dt %g ist nicht positiv/endlich", (double)in_delta_time); return 0; }
	if (in_collision_steps < 1) in_collision_steps = 1;

	in_world->mContacts.mEvents.clear();
	in_world->mInStep = true;
	uint32 errors = in_world->mSystem.Update(in_delta_time, (uint)in_collision_steps,
	                                         in_world->mTemp.get(), in_world->mJobs.get());
	in_world->mInStep = false;
	return errors;
}

uint32_t tal_world_get_tick(const tal_world *w) { return w ? w->mSystem.GetTick() : 0; }
uint32_t tal_world_get_num_bodies(const tal_world *w) { return w ? w->mSystem.GetBodyManager().GetNumBodies() : 0; }
uint32_t tal_world_get_num_active_bodies(const tal_world *w) { return w ? w->mSystem.GetBodyManager().GetNumActiveBodies() : 0; }
uint32_t tal_world_get_num_contacts(const tal_world *w) { return w ? w->mSystem.GetNumContactConstraints() : 0; }
uint32_t tal_world_get_num_islands(const tal_world *w) { return w ? w->mSystem.GetNumIslands() : 0; }
void     tal_world_optimize_broadphase(tal_world *w) { if (MutationAllowed(w, "tal_world_optimize_broadphase")) w->mSystem.OptimizeBroadPhase(); }
uint64_t tal_world_get_state_hash(const tal_world *w) { return w ? w->mSystem.GetStateHash() : 0; }

size_t tal_world_save_state(const tal_world *in_world, void *out_buffer, size_t in_size)
{
	if (in_world == nullptr) { Err("tal_world_save_state: NULL"); return 0; }
	StreamOutBuffer out;
	in_world->mSystem.SaveState(out);
	// Soft Bodies gehoeren nicht dem PhysicsSystem — ohne sie waere der Snapshot
	// unvollstaendig und ein Rollback traegen falsch (§18 S23).
	for (const Ref<SoftBody> &sb : in_world->mSoftBodies) sb->SaveState(out);
	size_t needed = out.mData.size();
	if (out_buffer == nullptr) return needed;
	if (in_size < needed) { Err("tal_world_save_state: Puffer zu klein (%zu < %zu)", in_size, needed); return needed; }
	std::memcpy(out_buffer, out.mData.data(), needed);
	return needed;
}

int tal_world_restore_state(tal_world *in_world, const void *in_buffer, size_t in_size)
{
	if (!MutationAllowed(in_world, "tal_world_restore_state")) return 0;
	if (in_buffer == nullptr || in_size == 0) { Err("tal_world_restore_state: leerer Puffer"); return 0; }
	StreamInBuffer in((const uint8 *)in_buffer, in_size);
	if (!in_world->mSystem.RestoreState(in)) { Err("tal_world_restore_state: Zustand nicht lesbar"); return 0; }
	for (const Ref<SoftBody> &sb : in_world->mSoftBodies)
		if (!sb->RestoreState(in)) { Err("tal_world_restore_state: Soft-Body-Zustand nicht lesbar"); return 0; }
	return 1;
}

void tal_world_shift(tal_world *in_world, tal_vec3 in_offset)
{
	if (!MutationAllowed(in_world, "tal_world_shift")) return;
	RVec3 off = ToRVec3(V(in_offset));
	in_world->mSystem.ShiftWorld(off);
	// Charaktere und Soft Bodies haengen nicht am BodyManager — sie muessen
	// ausdruecklich mitwandern, sonst steht der Spieler ploetzlich 50 km weit weg.
	for (const Ref<SoftBody> &sb : in_world->mSoftBodies) sb->SetPosition(sb->GetPosition() - off);
	for (CharacterVirtual *c : in_world->mCharacters) c->SetPosition(c->GetPosition() - off);
}

uint32_t tal_world_get_num_sanitized_bodies(const tal_world *w)
{ return w ? w->mSystem.GetNumSanitizedBodies() : 0; }

uint32_t tal_world_get_num_contact_events(const tal_world *w)
{ return w ? (uint32_t)w->mContacts.mEvents.size() : 0; }

const tal_contact_event *tal_world_get_contact_events(const tal_world *w)
{ return (w && !w->mContacts.mEvents.empty()) ? w->mContacts.mEvents.data() : nullptr; }

// ================================================================ Shapes
tal_shape *tal_shape_sphere(float in_radius)
{
	if (!(in_radius > 0.0f)) { Err("tal_shape_sphere: Radius %g <= 0", (double)in_radius); return nullptr; }
	return Publish(new SphereShape(in_radius));
}

tal_shape *tal_shape_box(tal_vec3 in_half_extent, float in_convex_radius)
{
	Vec3 h = V(in_half_extent);
	if (h.x <= 0.0f || h.y <= 0.0f || h.z <= 0.0f) { Err("tal_shape_box: Halbmasse <= 0"); return nullptr; }
	float cr = Min(in_convex_radius, h.ReduceMin() * 0.5f);
	return Publish(new BoxShape(h, Max(0.0f, cr)));
}

tal_shape *tal_shape_capsule(float in_half_height, float in_radius)
{
	if (!(in_radius > 0.0f) || in_half_height < 0.0f) { Err("tal_shape_capsule: ungueltige Masse"); return nullptr; }
	return Publish(new CapsuleShape(in_half_height, in_radius));
}

tal_shape *tal_shape_cylinder(float in_half_height, float in_radius, float in_convex_radius)
{
	if (!(in_radius > 0.0f) || !(in_half_height > 0.0f)) { Err("tal_shape_cylinder: ungueltige Masse"); return nullptr; }
	float cr = Min(in_convex_radius, Min(in_radius, in_half_height) * 0.5f);
	return Publish(new CylinderShape(in_half_height, in_radius, Max(0.0f, cr)));
}

tal_shape *tal_shape_plane(tal_vec3 in_normal, float in_distance)
{
	Vec3 n = V(in_normal);
	if (n.IsNearZero()) { Err("tal_shape_plane: Normale ist null"); return nullptr; }
	return Publish(new PlaneShape(TalPlane(n.Normalized(), in_distance)));
}

tal_shape *tal_shape_convex_hull(const tal_vec3 *in_points, uint32_t in_num_points, float in_convex_radius)
{
	if (in_points == nullptr || in_num_points < 4) { Err("tal_shape_convex_hull: mindestens 4 Punkte noetig"); return nullptr; }
	std::vector<Vec3> pts(in_num_points);
	for (uint32_t i = 0; i < in_num_points; ++i) pts[i] = V(in_points[i]);
	Result<Ref<ConvexHullShape>> r = ConvexHullShape::sCreate(pts, Max(0.0f, in_convex_radius));
	if (!r.IsValid()) { Err("tal_shape_convex_hull: %s", r.GetMessage()); return nullptr; }
	return Publish(r.Get().GetPtr());
}

tal_shape *tal_shape_mesh(const tal_vec3 *in_vertices, uint32_t in_num_vertices,
                          const uint32_t *in_indices, uint32_t in_num_triangles)
{
	if (in_vertices == nullptr || in_indices == nullptr || in_num_vertices < 3 || in_num_triangles == 0)
	{ Err("tal_shape_mesh: leere Eingabe"); return nullptr; }
	std::vector<Vec3> verts(in_num_vertices);
	for (uint32_t i = 0; i < in_num_vertices; ++i) verts[i] = V(in_vertices[i]);
	std::vector<IndexedTriangle> tris(in_num_triangles);
	for (uint32_t t = 0; t < in_num_triangles; ++t)
		for (uint k = 0; k < 3; ++k)
		{
			uint32_t idx = in_indices[t * 3 + k];
			if (idx >= in_num_vertices) { Err("tal_shape_mesh: Index %u >= %u", (unsigned)idx, (unsigned)in_num_vertices); return nullptr; }
			tris[t].mIdx[k] = idx;
		}
	Result<Ref<MeshShape>> r = MeshShape::sCreate(verts, tris);
	if (!r.IsValid()) { Err("tal_shape_mesh: %s", r.GetMessage()); return nullptr; }
	return Publish(r.Get().GetPtr());
}

tal_shape *tal_shape_heightfield(const float *in_samples, uint32_t in_sample_count, tal_vec3 in_offset, tal_vec3 in_scale)
{
	if (in_samples == nullptr || in_sample_count < 2) { Err("tal_shape_heightfield: zu wenige Samples"); return nullptr; }
	std::vector<float> h(in_samples, in_samples + (size_t)in_sample_count * in_sample_count);
	Result<Ref<HeightFieldShape>> r = HeightFieldShape::sCreate(h, in_sample_count, V(in_offset), V(in_scale));
	if (!r.IsValid()) { Err("tal_shape_heightfield: %s", r.GetMessage()); return nullptr; }
	return Publish(r.Get().GetPtr());
}

tal_shape *tal_shape_scaled(tal_shape *in_shape, tal_vec3 in_scale)
{
	if (in_shape == nullptr) { Err("tal_shape_scaled: NULL"); return nullptr; }
	Vec3 s = V(in_scale);
	if (!S(in_shape)->IsValidScale(s))
	{
		Vec3 fixed = S(in_shape)->MakeScaleValid(s);
		Err("tal_shape_scaled: Skalierung (%g,%g,%g) ist fuer diese Form unzulaessig, verwende (%g,%g,%g)",
		    (double)s.x, (double)s.y, (double)s.z, (double)fixed.x, (double)fixed.y, (double)fixed.z);
		s = fixed;
	}
	return Publish(new ScaledShape(S(in_shape), s));
}

tal_shape *tal_shape_rotated_translated(tal_shape *in_shape, tal_vec3 in_position, tal_quat in_rotation)
{
	if (in_shape == nullptr) { Err("tal_shape_rotated_translated: NULL"); return nullptr; }
	return Publish(new RotatedTranslatedShape(V(in_position), Q(in_rotation).Normalized(), S(in_shape)));
}

tal_shape *tal_shape_offset_center_of_mass(tal_shape *in_shape, tal_vec3 in_offset)
{
	if (in_shape == nullptr) { Err("tal_shape_offset_center_of_mass: NULL"); return nullptr; }
	return Publish(new OffsetCenterOfMassShape(V(in_offset), S(in_shape)));
}

tal_shape *tal_shape_compound(const tal_compound_child *in_children, uint32_t in_num_children)
{
	if (in_children == nullptr || in_num_children == 0) { Err("tal_shape_compound: keine Kinder"); return nullptr; }
	std::vector<CompoundShape::SubShape> subs(in_num_children);
	for (uint32_t i = 0; i < in_num_children; ++i)
	{
		if (in_children[i].shape == nullptr) { Err("tal_shape_compound: Kind %u ist NULL", (unsigned)i); return nullptr; }
		subs[i].mShape = S(in_children[i].shape);
		subs[i].mPosition = V(in_children[i].position);
		subs[i].mRotation = Q(in_children[i].rotation).Normalized();
	}
	Result<Ref<StaticCompoundShape>> r = StaticCompoundShape::sCreate(subs);
	if (!r.IsValid()) { Err("tal_shape_compound: %s", r.GetMessage()); return nullptr; }
	return Publish(r.Get().GetPtr());
}

void tal_shape_add_ref(tal_shape *in_shape) { if (in_shape) S(in_shape)->AddRef(); }
void tal_shape_release(tal_shape *in_shape) { if (in_shape) S(in_shape)->Release(); }

float tal_shape_get_volume(const tal_shape *s) { return s ? S(s)->GetVolume() : 0.0f; }

float tal_shape_get_mass(const tal_shape *s, float in_density)
{
	if (s == nullptr) return 0.0f;
	MassProperties mp = S(s)->GetMassProperties();
	// GetMassProperties rechnet mit der Dichte der Form; hier wird auf die
	// gewuenschte Dichte umgerechnet, statt eine zweite Wahrheit zu erfinden.
	float vol = S(s)->GetVolume();
	return in_density > 0.0f ? vol * in_density : mp.mMass;
}

tal_vec3 tal_shape_get_center_of_mass(const tal_shape *s) { return s ? C(S(s)->GetCenterOfMass()) : Zero3(); }
tal_aabox tal_shape_get_local_bounds(const tal_shape *s)
{
	tal_aabox b; b.min = Zero3(); b.max = Zero3();
	return s ? C(S(s)->GetLocalBounds()) : b;
}
uint64_t tal_shape_get_content_hash(const tal_shape *s) { return s ? S(s)->GetContentHash() : 0; }

// ================================================================ Körper
void tal_body_settings_init(tal_body_settings *out_settings, tal_shape *in_shape,
                            tal_vec3 in_position, uint32_t in_motion_type, uint32_t in_object_layer)
{
	if (out_settings == nullptr) { Err("tal_body_settings_init: NULL"); return; }
	std::memset(out_settings, 0, sizeof(*out_settings));
	out_settings->shape = in_shape;
	out_settings->position = in_position;
	out_settings->rotation = tal_quat_identity();
	out_settings->scale.x = out_settings->scale.y = out_settings->scale.z = 1.0f;
	out_settings->motion_type = in_motion_type;
	out_settings->motion_quality = TAL_QUALITY_DISCRETE;
	out_settings->object_layer = in_object_layer;
	out_settings->allowed_dofs = TAL_DOF_ALL;
	out_settings->friction = 0.6f;
	out_settings->restitution = 0.0f;
	out_settings->linear_damping = 0.05f;
	out_settings->angular_damping = 0.05f;
	out_settings->gravity_factor = 1.0f;
	out_settings->inertia_scale = 1.0f;
	out_settings->max_linear_velocity = 500.0f;
	out_settings->max_angular_velocity = 0.25f * 3.14159265f * 60.0f;
	out_settings->allow_sleeping = 1;
}

tal_body_id tal_body_create(tal_world *in_world, const tal_body_settings *in_settings, int in_activate)
{
	if (!MutationAllowed(in_world, "tal_body_create")) return TAL_INVALID_BODY_ID;
	if (in_settings == nullptr || in_settings->shape == nullptr)
	{ Err("tal_body_create: Settings oder Shape ist NULL"); return TAL_INVALID_BODY_ID; }
	if (in_settings->motion_type > TAL_MOTION_DYNAMIC)
	{ Err("tal_body_create: motion_type %u unbekannt", (unsigned)in_settings->motion_type); return TAL_INVALID_BODY_ID; }

	BodyCreationSettings s;
	s.mShape = S(in_settings->shape);
	s.mPosition = ToRVec3(V(in_settings->position));
	s.mRotation = Q(in_settings->rotation).Normalized();
	s.mLinearVelocity = V(in_settings->linear_velocity);
	s.mAngularVelocity = V(in_settings->angular_velocity);
	s.mScale = V(in_settings->scale);
	if (s.mScale.IsNearZero()) s.mScale = Vec3::sOne();
	s.mMotionType = (EMotionType)in_settings->motion_type;
	s.mMotionQuality = in_settings->motion_quality == TAL_QUALITY_LINEAR_CAST ? EMotionQuality::LinearCast : EMotionQuality::Discrete;
	s.mObjectLayer = (ObjectLayer)in_settings->object_layer;
	s.mAllowedDOFs = (uint8)(in_settings->allowed_dofs & TAL_DOF_ALL);
	if (s.mAllowedDOFs == 0) s.mAllowedDOFs = DOF_All;
	s.mFriction = in_settings->friction;
	s.mRestitution = in_settings->restitution;
	s.mLinearDamping = in_settings->linear_damping;
	s.mAngularDamping = in_settings->angular_damping;
	s.mGravityFactor = in_settings->gravity_factor;
	s.mOverrideMass = in_settings->override_mass;
	s.mInertiaScale = in_settings->inertia_scale > 0.0f ? in_settings->inertia_scale : 1.0f;
	s.mMaxLinearVelocity = in_settings->max_linear_velocity > 0.0f ? in_settings->max_linear_velocity : 500.0f;
	s.mMaxAngularVelocity = in_settings->max_angular_velocity > 0.0f ? in_settings->max_angular_velocity : 47.1238898f;
	s.mIsSensor = in_settings->is_sensor != 0;
	s.mAllowSleeping = in_settings->allow_sleeping != 0;
	s.mApplyGyroscopicForce = in_settings->apply_gyroscopic_force != 0;
	s.mUserData = in_settings->user_data;

	BodyID id = in_world->mSystem.CreateAndAddBody(s, in_activate != 0 && s.mMotionType != EMotionType::Static);
	if (id.IsInvalid()) { Err("tal_body_create: Welt ist voll (max_bodies)"); return TAL_INVALID_BODY_ID; }
	return id.GetIndexAndSequenceNumber();
}

void tal_body_destroy(tal_world *in_world, tal_body_id in_body)
{
	if (!MutationAllowed(in_world, "tal_body_destroy")) return;
	if (GetBody(in_world, in_body, "tal_body_destroy") == nullptr) return;
	in_world->mSystem.DestroyBody(BodyID(in_body));
}

void tal_body_remove(tal_world *in_world, tal_body_id in_body)
{
	if (!MutationAllowed(in_world, "tal_body_remove")) return;
	if (GetBody(in_world, in_body, "tal_body_remove") == nullptr) return;
	in_world->mSystem.RemoveBody(BodyID(in_body));
}

int tal_body_is_valid(const tal_world *in_world, tal_body_id in_body)
{
	if (in_world == nullptr) return 0;
	return const_cast<tal_world *>(in_world)->mSystem.TryGetBody(BodyID(in_body)) != nullptr ? 1 : 0;
}

tal_vec3 tal_body_get_position(const tal_world *w, tal_body_id id)
{
	const Body *b = GetBody(w, id, "tal_body_get_position");
	/* Shape-URSPRUNG, nicht Schwerpunkt: genau der Punkt, den
	   tal_body_set_transform entgegennimmt. Sonst wandert ein Koerper, dessen
	   Position gelesen und spaeter zurueckgeschrieben wird, bei jeder Runde um
	   rot*com weiter - bei Compounds sichtbar, bei Kugeln nie. */
	return b ? C(b->GetShapeOrigin()) : Zero3();
}

tal_vec3 tal_body_get_com_position(const tal_world *w, tal_body_id id)
{
	const Body *b = GetBody(w, id, "tal_body_get_com_position");
	return b ? C(b->GetPosition()) : Zero3();
}

tal_quat tal_body_get_rotation(const tal_world *w, tal_body_id id)
{
	const Body *b = GetBody(w, id, "tal_body_get_rotation");
	return b ? C(b->GetRotation()) : tal_quat_identity();
}

void tal_body_set_transform(tal_world *w, tal_body_id id, tal_vec3 p, tal_quat r, int activate)
{
	if (!MutationAllowed(w, "tal_body_set_transform")) return;
	if (GetBody(w, id, "tal_body_set_transform") == nullptr) return;
	w->mSystem.SetPosition(BodyID(id), ToRVec3(V(p)), Q(r).Normalized(), activate != 0);
}

tal_vec3 tal_body_get_linear_velocity(const tal_world *w, tal_body_id id)
{
	const Body *b = GetBody(w, id, "tal_body_get_linear_velocity");
	return b ? C(b->GetLinearVelocity()) : Zero3();
}

tal_vec3 tal_body_get_angular_velocity(const tal_world *w, tal_body_id id)
{
	const Body *b = GetBody(w, id, "tal_body_get_angular_velocity");
	return b ? C(b->GetAngularVelocity()) : Zero3();
}

void tal_body_set_linear_velocity(tal_world *w, tal_body_id id, tal_vec3 v)
{
	if (!MutationAllowed(w, "tal_body_set_linear_velocity")) return;
	Body *b = GetBody(w, id, "tal_body_set_linear_velocity");
	if (b) { b->SetLinearVelocity(V(v)); w->mSystem.ActivateBody(BodyID(id)); }
}

void tal_body_set_angular_velocity(tal_world *w, tal_body_id id, tal_vec3 v)
{
	if (!MutationAllowed(w, "tal_body_set_angular_velocity")) return;
	Body *b = GetBody(w, id, "tal_body_set_angular_velocity");
	if (b) { b->SetAngularVelocity(V(v)); w->mSystem.ActivateBody(BodyID(id)); }
}

#define TAL_C_BODY_FORCE(fn_name, call)                                        \
	void fn_name(tal_world *w, tal_body_id id, tal_vec3 v)                     \
	{                                                                          \
		if (!MutationAllowed(w, #fn_name)) return;                             \
		Body *b = GetBody(w, id, #fn_name);                                    \
		if (b == nullptr) return;                                              \
		if (!b->IsDynamic()) { Err("%s: Koerper ist nicht dynamisch", #fn_name); return; } \
		w->mSystem.ActivateBody(BodyID(id));                                   \
		call;                                                                  \
	}

TAL_C_BODY_FORCE(tal_body_add_force, b->AddForce(V(v)))
TAL_C_BODY_FORCE(tal_body_add_torque, b->AddTorque(V(v)))
TAL_C_BODY_FORCE(tal_body_add_impulse, b->AddImpulse(V(v)))
TAL_C_BODY_FORCE(tal_body_add_angular_impulse, b->AddAngularImpulse(V(v)))
#undef TAL_C_BODY_FORCE

void tal_body_add_force_at(tal_world *w, tal_body_id id, tal_vec3 f, tal_vec3 p)
{
	if (!MutationAllowed(w, "tal_body_add_force_at")) return;
	Body *b = GetBody(w, id, "tal_body_add_force_at");
	if (b == nullptr || !b->IsDynamic()) return;
	w->mSystem.ActivateBody(BodyID(id));
	b->AddForce(V(f), ToRVec3(V(p)));
}

void tal_body_add_impulse_at(tal_world *w, tal_body_id id, tal_vec3 i, tal_vec3 p)
{
	if (!MutationAllowed(w, "tal_body_add_impulse_at")) return;
	Body *b = GetBody(w, id, "tal_body_add_impulse_at");
	if (b == nullptr || !b->IsDynamic()) return;
	w->mSystem.ActivateBody(BodyID(id));
	b->AddImpulse(V(i), ToRVec3(V(p)));
}

float tal_body_get_mass(const tal_world *w, tal_body_id id)
{
	const Body *b = GetBody(w, id, "tal_body_get_mass");
	if (b == nullptr || b->GetMotionProperties() == nullptr) return 0.0f;
	float inv = b->GetMotionProperties()->GetInverseMass();
	return inv > 0.0f ? 1.0f / inv : 0.0f;
}

uint32_t tal_body_get_motion_type(const tal_world *w, tal_body_id id)
{
	const Body *b = GetBody(w, id, "tal_body_get_motion_type");
	return b ? (uint32_t)b->GetMotionType() : (uint32_t)TAL_MOTION_STATIC;
}

void tal_body_set_motion_type(tal_world *w, tal_body_id id, uint32_t in_type, int in_activate)
{
	if (!MutationAllowed(w, "tal_body_set_motion_type")) return;
	Body *b = GetBody(w, id, "tal_body_set_motion_type");
	if (b == nullptr) return;
	if (in_type > TAL_MOTION_DYNAMIC) { Err("tal_body_set_motion_type: unbekannt"); return; }
	if (in_type != TAL_MOTION_STATIC && b->GetMotionProperties() == nullptr)
	{ Err("tal_body_set_motion_type: statisch erzeugter Koerper hat keine MotionProperties"); return; }
	b->mMotionType = (EMotionType)in_type;
	if (in_activate && in_type == TAL_MOTION_DYNAMIC) w->mSystem.ActivateBody(BodyID(id));
}

float tal_body_get_friction(const tal_world *w, tal_body_id id)
{
	const Body *b = GetBody(w, id, "tal_body_get_friction");
	return b ? b->GetFriction() : 0.0f;
}
void tal_body_set_friction(tal_world *w, tal_body_id id, float f)
{
	Body *b = GetBody(w, id, "tal_body_set_friction");
	if (b) b->SetFriction(f);
}
float tal_body_get_kinetic_friction(const tal_world *w, tal_body_id id)
{
	const Body *b = GetBody(w, id, "tal_body_get_kinetic_friction");
	return b ? b->GetKineticFriction() : 0.0f;
}

void tal_body_set_kinetic_friction(tal_world *w, tal_body_id id, float f)
{
	if (!MutationAllowed(w, "tal_body_set_kinetic_friction")) return;
	Body *b = GetBody(w, id, "tal_body_set_kinetic_friction");
	if (b) b->SetKineticFriction(f);
}

float tal_body_get_rolling_friction(const tal_world *w, tal_body_id id)
{
	const Body *b = GetBody(w, id, "tal_body_get_rolling_friction");
	return b ? b->GetRollingFriction() : 0.0f;
}

void tal_body_set_rolling_friction(tal_world *w, tal_body_id id, float f)
{
	if (!MutationAllowed(w, "tal_body_set_rolling_friction")) return;
	Body *b = GetBody(w, id, "tal_body_set_rolling_friction");
	if (b) b->SetRollingFriction(f);
}

float tal_body_get_tire_grip(const tal_world *w, tal_body_id id)
{
	const Body *b = GetBody(w, id, "tal_body_get_tire_grip");
	return b ? b->GetTireGrip() : 0.0f;
}

void tal_body_set_tire_grip(tal_world *w, tal_body_id id, float f)
{
	if (!MutationAllowed(w, "tal_body_set_tire_grip")) return;
	Body *b = GetBody(w, id, "tal_body_set_tire_grip");
	if (b) b->SetTireGrip(f);
}

float tal_body_get_restitution(const tal_world *w, tal_body_id id)
{
	const Body *b = GetBody(w, id, "tal_body_get_restitution");
	return b ? b->GetRestitution() : 0.0f;
}
void tal_body_set_restitution(tal_world *w, tal_body_id id, float r)
{
	Body *b = GetBody(w, id, "tal_body_set_restitution");
	if (b) b->SetRestitution(r);
}
uint64_t tal_body_get_user_data(const tal_world *w, tal_body_id id)
{
	const Body *b = GetBody(w, id, "tal_body_get_user_data");
	return b ? b->GetUserData() : 0;
}
void tal_body_set_user_data(tal_world *w, tal_body_id id, uint64_t u)
{
	Body *b = GetBody(w, id, "tal_body_set_user_data");
	if (b) b->SetUserData(u);
}
int tal_body_is_active(const tal_world *w, tal_body_id id)
{
	const Body *b = GetBody(w, id, "tal_body_is_active");
	return (b != nullptr && b->IsActive()) ? 1 : 0;
}
void tal_body_activate(tal_world *w, tal_body_id id)
{
	if (!MutationAllowed(w, "tal_body_activate")) return;
	if (GetBody(w, id, "tal_body_activate")) w->mSystem.ActivateBody(BodyID(id));
}
void tal_body_deactivate(tal_world *w, tal_body_id id)
{
	if (!MutationAllowed(w, "tal_body_deactivate")) return;
	if (GetBody(w, id, "tal_body_deactivate")) w->mSystem.DeactivateBody(BodyID(id));
}
tal_aabox tal_body_get_world_bounds(const tal_world *w, tal_body_id id)
{
	tal_aabox out; out.min = Zero3(); out.max = Zero3();
	const Body *b = GetBody(w, id, "tal_body_get_world_bounds");
	return b ? C(b->GetWorldSpaceBounds()) : out;
}

// ================================================================ Constraints
namespace {

void FillSpring(SpringSettings &out, const tal_spring_settings &in)
{
	out.mFrequency = in.frequency;
	out.mDamping = in.damping;
	out.mStiffness = in.stiffness;
}
void FillMotor(MotorSettings &out, const tal_motor_settings &in)
{
	out.mState = in.state == 1 ? EMotorState::Velocity : (in.state == 2 ? EMotorState::Position : EMotorState::Off);
	FillSpring(out.mSpring, in.spring);
	if (in.max_force_limit != 0.0f) { out.mMinForceLimit = in.min_force_limit; out.mMaxForceLimit = in.max_force_limit; }
	if (in.max_torque_limit != 0.0f) { out.mMinTorqueLimit = in.min_torque_limit; out.mMaxTorqueLimit = in.max_torque_limit; }
	out.mTargetVelocity = in.target_velocity;
	out.mTargetPosition = in.target_position;
	out.mIsServo = in.is_servo != 0;
}

} // anonymous

void tal_constraint_settings_init(tal_constraint_settings *out_settings, uint32_t in_type)
{
	if (out_settings == nullptr) { Err("tal_constraint_settings_init: NULL"); return; }
	std::memset(out_settings, 0, sizeof(*out_settings));
	out_settings->type = in_type;
	out_settings->axis1.y = 1.0f; out_settings->axis2.y = 1.0f;      // Hinge-Achse Y
	out_settings->normal1.x = 1.0f; out_settings->normal2.x = 1.0f;
	out_settings->limits_min = -3.14159265f;
	out_settings->limits_max = 3.14159265f;
	out_settings->min_distance = -1.0f;      // < 0 = aus dem Startabstand ableiten
	out_settings->max_distance = -1.0f;
	out_settings->half_cone_angle = 0.5f;
	out_settings->break_impulse_threshold = 1.0e30f;
	out_settings->limits_spring.damping = 1.0f;
	out_settings->motor.spring.damping = 1.0f;
}

tal_constraint *tal_constraint_create(tal_world *in_world, tal_body_id in_body1, tal_body_id in_body2,
                                      const tal_constraint_settings *in_settings)
{
	if (!MutationAllowed(in_world, "tal_constraint_create")) return nullptr;
	if (in_settings == nullptr) { Err("tal_constraint_create: Settings NULL"); return nullptr; }
	Body *b1 = GetBody(in_world, in_body1, "tal_constraint_create");
	if (b1 == nullptr) return nullptr;
	Body *b2 = nullptr;
	if (in_body2 != TAL_INVALID_BODY_ID)
	{
		b2 = GetBody(in_world, in_body2, "tal_constraint_create");
		if (b2 == nullptr) return nullptr;
	}
	else
	{
		// Gegen die Welt verankern: dafuer braucht es einen zweiten Koerper.
		// Statt hier still einen zu erzeugen (und ihn nie wieder aufzuraeumen)
		// ist das ein klarer Fehler — der Anwender legt selbst einen statischen
		// Sensor-Anker an. Das ist genau die Falle aus S8/S9.
		Err("tal_constraint_create: body2 fehlt. Fuer einen Weltanker einen statischen Sensor-Koerper anlegen");
		return nullptr;
	}

	Constraint *c = nullptr;
	RVec3 p1 = ToRVec3(V(in_settings->point1));
	RVec3 p2 = ToRVec3(V(in_settings->point2));
	switch (in_settings->type)
	{
	case TAL_CONSTRAINT_FIXED:
	{
		FixedConstraintSettings s;
		s.mSpace = EConstraintSpace::WorldSpace;
		s.mAutoDetectPoint = true;
		s.mBreakImpulseThreshold = in_settings->break_impulse_threshold;
		s.mUserData = in_settings->user_data;
		c = new FixedConstraint(*b1, *b2, s);
		break;
	}
	case TAL_CONSTRAINT_POINT:
	{
		PointConstraintSettings s;
		s.mSpace = EConstraintSpace::WorldSpace;
		s.mPoint1 = p1; s.mPoint2 = p2;
		s.mBreakImpulseThreshold = in_settings->break_impulse_threshold;
		s.mUserData = in_settings->user_data;
		c = new PointConstraint(*b1, *b2, s);
		break;
	}
	case TAL_CONSTRAINT_DISTANCE:
	{
		DistanceConstraintSettings s;
		s.mSpace = EConstraintSpace::WorldSpace;
		s.mPoint1 = p1; s.mPoint2 = p2;
		s.mMinDistance = in_settings->min_distance;
		s.mMaxDistance = in_settings->max_distance;
		FillSpring(s.mLimitsSpring, in_settings->limits_spring);
		s.mBreakImpulseThreshold = in_settings->break_impulse_threshold;
		s.mUserData = in_settings->user_data;
		c = new DistanceConstraint(*b1, *b2, s);
		break;
	}
	case TAL_CONSTRAINT_HINGE:
	{
		HingeConstraintSettings s;
		s.mSpace = EConstraintSpace::WorldSpace;
		s.mPoint1 = p1; s.mPoint2 = p2;
		s.mHingeAxis1 = V(in_settings->axis1).NormalizedOr(Vec3::sAxisY());
		s.mHingeAxis2 = V(in_settings->axis2).NormalizedOr(Vec3::sAxisY());
		s.mNormalAxis1 = V(in_settings->normal1).NormalizedOr(Vec3::sAxisX());
		s.mNormalAxis2 = V(in_settings->normal2).NormalizedOr(Vec3::sAxisX());
		s.mLimitsMin = in_settings->limits_min;
		s.mLimitsMax = in_settings->limits_max;
		s.mMaxFrictionTorque = in_settings->max_friction;
		FillSpring(s.mLimitsSpring, in_settings->limits_spring);
		FillMotor(s.mMotorSettings, in_settings->motor);
		s.mBreakImpulseThreshold = in_settings->break_impulse_threshold;
		s.mUserData = in_settings->user_data;
		c = new HingeConstraint(*b1, *b2, s);
		break;
	}
	case TAL_CONSTRAINT_SLIDER:
	{
		SliderConstraintSettings s;
		s.mSpace = EConstraintSpace::WorldSpace;
		s.mAutoDetectPoint = true;
		s.mSliderAxis1 = V(in_settings->axis1).NormalizedOr(Vec3::sAxisX());
		s.mSliderAxis2 = V(in_settings->axis2).NormalizedOr(Vec3::sAxisX());
		s.mNormalAxis1 = V(in_settings->normal1).NormalizedOr(Vec3::sAxisY());
		s.mNormalAxis2 = V(in_settings->normal2).NormalizedOr(Vec3::sAxisY());
		s.mLimitsMin = in_settings->limits_min;
		s.mLimitsMax = in_settings->limits_max;
		s.mMaxFrictionForce = in_settings->max_friction;
		FillSpring(s.mLimitsSpring, in_settings->limits_spring);
		FillMotor(s.mMotorSettings, in_settings->motor);
		s.mBreakImpulseThreshold = in_settings->break_impulse_threshold;
		s.mUserData = in_settings->user_data;
		c = new SliderConstraint(*b1, *b2, s);
		break;
	}
	case TAL_CONSTRAINT_CONE:
	{
		ConeConstraintSettings s;
		s.mSpace = EConstraintSpace::WorldSpace;
		s.mPoint1 = p1; s.mPoint2 = p2;
		s.mTwistAxis1 = V(in_settings->axis1).NormalizedOr(Vec3::sAxisX());
		s.mTwistAxis2 = V(in_settings->axis2).NormalizedOr(Vec3::sAxisX());
		s.mHalfConeAngle = in_settings->half_cone_angle;
		s.mBreakImpulseThreshold = in_settings->break_impulse_threshold;
		s.mUserData = in_settings->user_data;
		c = new ConeConstraint(*b1, *b2, s);
		break;
	}
	default:
		Err("tal_constraint_create: Typ %u unbekannt", (unsigned)in_settings->type);
		return nullptr;
	}

	in_world->mSystem.AddConstraint(c);
	in_world->mConstraints.push_back(Ref<Constraint>(c));
	return reinterpret_cast<tal_constraint *>(c);
}

void tal_constraint_destroy(tal_world *in_world, tal_constraint *in_constraint)
{
	if (!MutationAllowed(in_world, "tal_constraint_destroy")) return;
	if (in_constraint == nullptr) return;
	Constraint *c = Cn(in_constraint);
	// Beide Koerper aufwecken. Ohne das bleibt ein haengender Koerper nach dem
	// Durchtrennen des Seils in der Luft stehen: er schlief, und das Entfernen
	// eines Constraints ist fuer den Sleeping-Code kein Ereignis. Genau diese
	// Frage stellt sonst jeder Anwender einmal.
	Body *cb1 = nullptr, *cb2 = nullptr;
	c->GetBodies(cb1, cb2);
	if (cb1 != nullptr) in_world->mSystem.ActivateBody(cb1->GetID());
	if (cb2 != nullptr) in_world->mSystem.ActivateBody(cb2->GetID());
	in_world->mSystem.RemoveConstraint(c);
	for (size_t i = 0; i < in_world->mConstraints.size(); ++i)
		if (in_world->mConstraints[i].GetPtr() == c)
		{
			in_world->mConstraints.erase(in_world->mConstraints.begin() + i);
			return;
		}
	Err("tal_constraint_destroy: Constraint gehoert nicht zu dieser Welt");
}

int tal_constraint_is_broken(const tal_constraint *c) { return (c && Cn(c)->IsBroken()) ? 1 : 0; }
void tal_constraint_set_enabled(tal_constraint *c, int e) { if (c) Cn(c)->SetEnabled(e != 0); }
tal_vec3 tal_constraint_get_total_lambda_position(const tal_constraint *c)
{ return c ? C(Cn(c)->GetTotalLambdaPosition()) : Zero3(); }

void tal_constraint_set_motor(tal_constraint *in_constraint, const tal_motor_settings *in_motor)
{
	if (in_constraint == nullptr || in_motor == nullptr) { Err("tal_constraint_set_motor: NULL"); return; }
	Constraint *c = Cn(in_constraint);
	if (HingeConstraint *h = dynamic_cast<HingeConstraint *>(c))
	{ FillMotor(h->GetMotorSettings(), *in_motor); return; }
	if (SliderConstraint *s = dynamic_cast<SliderConstraint *>(c))
	{ FillMotor(s->GetMotorSettings(), *in_motor); return; }
	Err("tal_constraint_set_motor: dieser Constraint-Typ hat keinen Motor");
}

// ================================================================ Queries
// One place turns a cast result into the C struct, so every ray query reports
// the surface normal.
static void FillRayHit(const tal_world *in_world, const RRayCast &in_ray, const RayCastResult &in_result, tal_ray_hit *out_hit)
{
	std::memset(out_hit, 0, sizeof(*out_hit));
	out_hit->body = in_result.mBodyID.GetIndexAndSequenceNumber();
	out_hit->fraction = in_result.mFraction;
	RVec3 position = in_ray.GetPointOnRay(in_result.mFraction);
	out_hit->position = C(position);
	const Body *body = const_cast<tal_world *>(in_world)->mSystem.TryGetBody(in_result.mBodyID);
	if (body != nullptr)
	{
		RMat44 inverse = body->GetWorldTransform().InversedRotationTranslation();
		Vec3 local = ToVec3(inverse * ToVec3(position));
		out_hit->normal = C((body->GetRotation() * body->GetShape()->GetSurfaceNormal(in_result.mSubShapeID2, local)).NormalizedOr(Vec3::sAxisY()));
	}
	out_hit->sub_shape_id = in_result.mSubShapeID2.GetValue();
}

int tal_query_raycast_closest(const tal_world *in_world, tal_vec3 in_origin, tal_vec3 in_direction, tal_ray_hit *out_hit)
{
	if (in_world == nullptr || out_hit == nullptr) { Err("tal_query_raycast_closest: NULL"); return 0; }
	std::memset(out_hit, 0, sizeof(*out_hit));
	out_hit->body = TAL_INVALID_BODY_ID;
	RRayCast ray(ToRVec3(V(in_origin)), V(in_direction));
	RayCastResult res;
	if (!in_world->mSystem.CastRayClosest(ray, res)) return 0;
	FillRayHit(in_world, ray, res, out_hit);
	return 1;
}

uint32_t tal_query_raycast_all(const tal_world *in_world, tal_vec3 in_origin, tal_vec3 in_direction,
                               tal_ray_hit_fn in_fn, void *in_user)
{
	if (in_world == nullptr) { Err("tal_query_raycast_all: NULL"); return 0; }
	RRayCast ray(ToRVec3(V(in_origin)), V(in_direction));
	RayCastSettings settings;
	AllHitCollisionCollector<RayCastResult> collector;
	BroadPhaseLayerFilter bp; ObjectLayerFilter ol; BodyFilter bf;
	in_world->mSystem.CastRay(ray, settings, collector, bp, ol, bf);
	std::sort(collector.mHits.begin(), collector.mHits.end());      // Regel Q2
	for (const RayCastResult &r : collector.mHits)
	{
		if (in_fn != nullptr)
		{
			tal_ray_hit h;
			FillRayHit(in_world, ray, r, &h);
			in_fn(&h, in_user);
		}
	}
	return (uint32_t)collector.mHits.size();
}

uint32_t tal_query_collide_point(const tal_world *in_world, tal_vec3 in_point, tal_body_fn in_fn, void *in_user)
{
	if (in_world == nullptr) { Err("tal_query_collide_point: NULL"); return 0; }
	AllHitCollisionCollector<CollidePointResult> collector;
	BroadPhaseLayerFilter bp; ObjectLayerFilter ol; BodyFilter bf;
	in_world->mSystem.CollidePoint(ToRVec3(V(in_point)), collector, bp, ol, bf);
	std::sort(collector.mHits.begin(), collector.mHits.end());
	for (const CollidePointResult &r : collector.mHits)
		if (in_fn) in_fn(r.mBodyID.GetIndexAndSequenceNumber(), in_user);
	return (uint32_t)collector.mHits.size();
}

uint32_t tal_query_collide_shape(const tal_world *in_world, const tal_shape *in_shape,
                                 tal_vec3 in_position, tal_quat in_rotation, tal_body_fn in_fn, void *in_user)
{
	if (in_world == nullptr || in_shape == nullptr) { Err("tal_query_collide_shape: NULL"); return 0; }
	AllHitCollisionCollector<CollideShapeResult> collector;
	CollideShapeSettings settings;
	BroadPhaseLayerFilter bp; ObjectLayerFilter ol; BodyFilter bf;
	in_world->mSystem.CollideShape(S(in_shape), Vec3::sOne(),
	                               RMat44::sRotationTranslation(Q(in_rotation).Normalized(), ToRVec3(V(in_position))),
	                               settings, collector, bp, ol, bf);
	std::sort(collector.mHits.begin(), collector.mHits.end());
	uint32_t n = 0;
	BodyID last;
	for (const CollideShapeResult &r : collector.mHits)
	{
		if (r.mBodyID2 == last) continue;            // je Koerper einmal melden
		last = r.mBodyID2;
		++n;
		if (in_fn) in_fn(r.mBodyID2.GetIndexAndSequenceNumber(), in_user);
	}
	return n;
}

uint32_t tal_query_collide_aabox(const tal_world *in_world, tal_aabox in_box, tal_body_fn in_fn, void *in_user)
{
	if (in_world == nullptr) { Err("tal_query_collide_aabox: NULL"); return 0; }
	tal_world *w = const_cast<tal_world *>(in_world);
	w->mSystem.OptimizeBroadPhase();
	std::vector<BodyID> hits;
	BroadPhaseLayerFilter bp;
	w->mSystem.GetBroadPhase().CollideAABox(AABox(V(in_box.min), V(in_box.max)), hits, bp);
	std::sort(hits.begin(), hits.end());
	for (BodyID id : hits) if (in_fn) in_fn(id.GetIndexAndSequenceNumber(), in_user);
	return (uint32_t)hits.size();
}

int tal_query_cast_shape_closest(const tal_world *in_world, const tal_shape *in_shape,
                                 tal_vec3 in_position, tal_quat in_rotation, tal_vec3 in_direction,
                                 tal_ray_hit *out_hit)
{
	if (in_world == nullptr || in_shape == nullptr || out_hit == nullptr) { Err("tal_query_cast_shape_closest: NULL"); return 0; }
	std::memset(out_hit, 0, sizeof(*out_hit));
	out_hit->body = TAL_INVALID_BODY_ID;
	ClosestHitCollisionCollector<ShapeCastResult> collector;
	ShapeCastSettings settings;
	BroadPhaseLayerFilter bp; ObjectLayerFilter ol; BodyFilter bf;
	in_world->mSystem.CastShape(S(in_shape), Vec3::sOne(),
	                            RMat44::sRotationTranslation(Q(in_rotation).Normalized(), ToRVec3(V(in_position))),
	                            V(in_direction), settings, collector, bp, ol, bf);
	if (!collector.HadHit()) return 0;
	out_hit->body = collector.mHit.mBodyID2.GetIndexAndSequenceNumber();
	out_hit->fraction = collector.mHit.mFraction;
	out_hit->position = C(collector.mHit.mContactPointOn2);
	out_hit->normal = C((-collector.mHit.mPenetrationAxis).NormalizedOr(Vec3::sAxisY()));
	out_hit->sub_shape_id = collector.mHit.mSubShapeID2.GetValue();
	return 1;
}

// ================================================================ Character
void tal_character_settings_init(tal_character_settings *out_settings, tal_shape *in_shape)
{
	if (out_settings == nullptr) { Err("tal_character_settings_init: NULL"); return; }
	std::memset(out_settings, 0, sizeof(*out_settings));
	out_settings->shape = in_shape;
	out_settings->max_slope_angle = 0.7854f;
	out_settings->max_step_height = 0.4f;
	out_settings->step_down_distance = 0.4f;
	out_settings->padding = 0.02f;
	out_settings->mass = 70.0f;
	out_settings->max_push_force = 200.0f;
	out_settings->max_slide_iterations = 5;
	out_settings->object_layer = 1;
	out_settings->can_push_bodies = 1;
	out_settings->stick_to_floor = 1;
	out_settings->follow_platform_rotation = 1;
}

tal_character *tal_character_create(tal_world *in_world, const tal_character_settings *in_settings, tal_vec3 in_position)
{
	if (!MutationAllowed(in_world, "tal_character_create")) return nullptr;
	if (in_settings == nullptr || in_settings->shape == nullptr) { Err("tal_character_create: Shape NULL"); return nullptr; }
	CharacterSettings s;
	s.mShape = S(in_settings->shape);
	s.mMaxSlopeAngle = in_settings->max_slope_angle;
	s.mMaxStepHeight = in_settings->max_step_height;
	s.mStepDownDistance = in_settings->step_down_distance;
	s.mCharacterPadding = in_settings->padding;
	s.mMass = in_settings->mass;
	s.mMaxPushForce = in_settings->max_push_force;
	s.mMaxSlideIterations = in_settings->max_slide_iterations ? in_settings->max_slide_iterations : 5;
	s.mLayer = (ObjectLayer)in_settings->object_layer;
	s.mCanPushBodies = in_settings->can_push_bodies != 0;
	s.mStickToFloor = in_settings->stick_to_floor != 0;
	s.mFollowPlatformRotation = in_settings->follow_platform_rotation != 0;
	CharacterVirtual *c = new CharacterVirtual(s, ToRVec3(V(in_position)), &in_world->mSystem);
	in_world->mCharacters.push_back(c);
	return reinterpret_cast<tal_character *>(c);
}

void tal_character_destroy(tal_world *in_world, tal_character *c)
{
	if (c == nullptr) return;
	CharacterVirtual *cv = Ch(c);
	if (in_world != nullptr)
		for (size_t i = 0; i < in_world->mCharacters.size(); ++i)
			if (in_world->mCharacters[i] == cv) { in_world->mCharacters.erase(in_world->mCharacters.begin() + i); break; }
	delete cv;
}

void tal_character_set_desired_velocity(tal_character *c, tal_vec3 v, int jump, float jump_speed)
{
	if (c == nullptr) { Err("tal_character_set_desired_velocity: NULL"); return; }
	Ch(c)->SetDesiredVelocity(V(v), jump != 0, jump_speed);
}

void tal_character_update(tal_character *c, float dt)
{
	if (c == nullptr) { Err("tal_character_update: NULL"); return; }
	if (!(dt > 0.0f)) { Err("tal_character_update: dt <= 0"); return; }
	Ch(c)->Update(dt, Vec3(0.0f, -9.81f, 0.0f));
}

tal_vec3 tal_character_get_position(const tal_character *c) { return c ? C(Ch(c)->GetPosition()) : Zero3(); }
void tal_character_set_position(tal_character *c, tal_vec3 p) { if (c) Ch(c)->SetPosition(ToRVec3(V(p))); }
tal_vec3 tal_character_get_linear_velocity(const tal_character *c) { return c ? C(Ch(c)->GetLinearVelocity()) : Zero3(); }
void tal_character_set_linear_velocity(tal_character *c, tal_vec3 v) { if (c) Ch(c)->SetLinearVelocity(V(v)); }
uint32_t tal_character_get_ground_state(const tal_character *c) { return c ? (uint32_t)Ch(c)->GetGroundState() : (uint32_t)TAL_GROUND_IN_AIR; }
tal_vec3 tal_character_get_ground_normal(const tal_character *c) { return c ? C(Ch(c)->GetGroundNormal()) : Zero3(); }
tal_body_id tal_character_get_ground_body(const tal_character *c)
{ return c ? Ch(c)->GetGroundBodyID().GetIndexAndSequenceNumber() : TAL_INVALID_BODY_ID; }

// ================================================================ Soft Body
namespace {

SoftBody *Sb(tal_softbody *b) { return reinterpret_cast<SoftBody *>(b); }
const SoftBody *Sb(const tal_softbody *b) { return reinterpret_cast<const SoftBody *>(b); }

tal_softbody *RegisterSoftBody(tal_world *w, SoftBody *b)
{
	b->AddToPhysicsSystem();
	w->mSoftBodies.push_back(Ref<SoftBody>(b));
	return reinterpret_cast<tal_softbody *>(b);
}

} // anonymous

tal_softbody *tal_softbody_create_cloth(tal_world *in_world, uint32_t in_num_x, uint32_t in_num_z,
                                        float in_spacing, tal_vec3 in_position, uint32_t in_fix_mask,
                                        float in_mass_per_area)
{
	if (!MutationAllowed(in_world, "tal_softbody_create_cloth")) return nullptr;
	if (in_num_x < 2 || in_num_z < 2 || !(in_spacing > 0.0f)) { Err("tal_softbody_create_cloth: ungueltige Masse"); return nullptr; }
	SoftBodyCreationSettings s;
	s.mSettings = SoftBodySharedSettings::sCreateCloth(in_num_x, in_num_z, in_spacing, 0.0f, 1.0e-4f, in_fix_mask);
	if (in_mass_per_area > 0.0f) s.mSettings->CalculateMassFromArea(in_mass_per_area);
	s.mPosition = ToRVec3(V(in_position));
	s.mVertexRadius = 0.02f;
	return RegisterSoftBody(in_world, new SoftBody(s, in_world->mSystem));
}

tal_softbody *tal_softbody_create_box(tal_world *in_world, tal_vec3 in_half_extent, tal_vec3 in_position, float in_density)
{
	if (!MutationAllowed(in_world, "tal_softbody_create_box")) return nullptr;
	Vec3 h = V(in_half_extent);
	if (h.x <= 0.0f || h.y <= 0.0f || h.z <= 0.0f) { Err("tal_softbody_create_box: Halbmasse <= 0"); return nullptr; }
	SoftBodyCreationSettings s;
	s.mSettings = SoftBodySharedSettings::sCreateBox(h, 1.0e-4f, 0.0f);
	if (in_density > 0.0f) s.mSettings->CalculateMassFromVolume(in_density);
	s.mPosition = ToRVec3(V(in_position));
	s.mVertexRadius = 0.02f;
	return RegisterSoftBody(in_world, new SoftBody(s, in_world->mSystem));
}

void tal_softbody_destroy(tal_softbody *in_body)
{
	// Der Soft Body haengt als StepListener in der Welt. Ihn hier einfach zu
	// loeschen wuerde einen baumelnden Zeiger hinterlassen — deshalb gibt die
	// Welt ihn frei, und diese Funktion existiert nur der Symmetrie halber.
	if (in_body == nullptr) return;
	Err("tal_softbody_destroy: Soft Bodies werden mit der Welt freigegeben (StepListener-Bindung)");
}

uint32_t tal_softbody_get_vertex_count(const tal_softbody *b) { return b ? Sb(b)->GetVertexCount() : 0; }

uint32_t tal_softbody_get_vertices(const tal_softbody *b, tal_vec3 *out_vertices, uint32_t in_max)
{
	if (b == nullptr || out_vertices == nullptr) { Err("tal_softbody_get_vertices: NULL"); return 0; }
	uint32_t n = Min<uint32_t>(in_max, Sb(b)->GetVertexCount());
	for (uint32_t i = 0; i < n; ++i) out_vertices[i] = C(Sb(b)->GetVertexPosition(i));
	return n;
}

void tal_softbody_set_vertex_inv_mass(tal_softbody *b, uint32_t i, float m)
{ if (b) Sb(b)->SetVertexInvMass(i, m); }
void tal_softbody_set_linear_velocity(tal_softbody *b, tal_vec3 v) { if (b) Sb(b)->SetLinearVelocity(V(v)); }
tal_vec3 tal_softbody_get_center_of_mass(const tal_softbody *b) { return b ? C(Sb(b)->GetWorldCenterOfMass()) : Zero3(); }
float tal_softbody_get_volume(const tal_softbody *b) { return b ? Sb(b)->GetVolume() : 0.0f; }
uint64_t tal_softbody_get_state_hash(const tal_softbody *b) { return b ? Sb(b)->GetStateHash() : 0; }

// ================================================================ Debug §12.1
void tal_debug_draw_settings_init(tal_debug_draw_settings *out_settings)
{
	if (out_settings == nullptr) { Err("tal_debug_draw_settings_init: NULL"); return; }
	std::memset(out_settings, 0, sizeof(*out_settings));
	out_settings->draw_bodies = 1;
	out_settings->draw_constraints = 1;
	out_settings->draw_soft_bodies = 1;
}

void tal_world_debug_draw(const tal_world *in_world, const tal_debug_draw_settings *in_settings,
                          tal_draw_line_fn in_line_fn, tal_draw_triangle_fn in_triangle_fn, void *in_user)
{
	if (in_world == nullptr) { Err("tal_world_debug_draw: NULL"); return; }
	tal_debug_draw_settings def;
	if (in_settings == nullptr) { tal_debug_draw_settings_init(&def); in_settings = &def; }
	CDebugRenderer r(in_line_fn, in_triangle_fn, in_user);
	const PhysicsSystem &sys = in_world->mSystem;
	if (in_settings->draw_bodies) sys.DrawBodies(&r);
	if (in_settings->draw_constraints) sys.DrawConstraints(&r);
	if (in_settings->draw_contacts) sys.DrawContacts(&r);
	if (in_settings->draw_broadphase) sys.DrawBroadPhase(&r);
	if (in_settings->draw_soft_bodies)
		for (const Ref<SoftBody> &sb : in_world->mSoftBodies) sb->Draw(&r);
}

// ================================================================ Mathe
tal_quat tal_quat_identity(void) { tal_quat q; q.x = q.y = q.z = 0.0f; q.w = 1.0f; return q; }

tal_quat tal_quat_from_axis_angle(tal_vec3 in_axis, float in_angle)
{
	Vec3 a = V(in_axis).NormalizedOr(Vec3::sAxisY());
	return C(Quat::sRotation(a, in_angle));
}

tal_quat tal_quat_multiply(tal_quat a, tal_quat b) { return C(Q(a) * Q(b)); }
tal_vec3 tal_quat_rotate(tal_quat q, tal_vec3 v) { return C(Q(q).Normalized() * V(v)); }

// Access for the other C API translation units, see TalCInternal.h.
namespace talc {
Talos::PhysicsSystem &System(tal_world *inWorld) { return inWorld->mSystem; }
std::vector<Talos::Ref<Talos::Constraint>> &OwnedConstraints(tal_world *inWorld) { return inWorld->mConstraints; }
bool CanMutate(tal_world *inWorld, const char *inFunction) { return MutationAllowed(inWorld, inFunction); }
Talos::Body *FindBody(tal_world *inWorld, tal_body_id inBody, const char *inFunction) { return GetBody(inWorld, inBody, inFunction); }
void Report(const char *inMessage) { Err("%s", inMessage); }
} // namespace talc
