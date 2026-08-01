// Samples/Framework/Sample.h — §12.5 / §18 S17.
//
// Ein Sample ist eine benannte Szene plus eine Erwartung. Es hat eine
// DOPPELROLLE (EDD §12.5): ausfuehrbare Dokumentation UND CI-Test. Deshalb ist
// jedes Sample headless lauffaehig und liefert am Ende einen State-Hash; die
// Suite prueft pro Sample:
//
//   1. Determinismus (Z1): zweimal derselbe Lauf -> derselbe Hash.
//   2. Rollback (Z2):  SaveState -> weiterlaufen -> RestoreState -> weiterlaufen
//                      ergibt bitgenau denselben Hash. Damit testet die
//                      Sample-Suite die Serialisierung gratis mit.
//   3. Gesundheit:     alles endlich, Rotationen normalisiert, Clamps gewahrt.
//   4. Erwartung:      der Check des Samples selbst (optional, aber die Regel).
//
// Ein Sample beschreibt NUR die Szene. Es steppt nicht selbst und gibt nichts
// aus — sonst laesst es sich nicht dreimal hintereinander laufen lassen.
#pragma once
#include "../../Tal/Physics/PhysicsSystem.h"
#include "../../Tal/Collision/Shape/ConvexShapes.h"
#include "../../Tal/Collision/Shape/SimpleShapes.h"
#include "../../Tal/Collision/Shape/CompoundShape.h"
#include "../../Tal/Collision/Shape/DecoratedShape.h"
#include "../../Tal/Collision/Shape/ConvexHullShape.h"
#include "../../Tal/Collision/Shape/MeshShape.h"
#include "../../Tal/Collision/Shape/HeightFieldShape.h"
#include "../../Tal/Physics/Constraints/BasicConstraints.h"
#include "../../Tal/Physics/Constraints/AdvancedConstraints.h"
#include "../../Tal/Physics/SoftBody/SoftBody.h"
#include <functional>
#include <string>
#include <vector>

namespace Talos {

enum Layers : ObjectLayer { LAYER_STATIC = 0, LAYER_MOVING = 1 };

class SampleLayerFilter final : public ObjectLayerPairFilter
{
public:
	bool ShouldCollide(ObjectLayer a, ObjectLayer b) const override { return a == LAYER_MOVING || b == LAYER_MOVING; }
};
class SampleBPFilter final : public ObjectVsBroadPhaseLayerFilter
{
public:
	bool ShouldCollide(ObjectLayer a, BroadPhaseLayer b) const override
	{ return a == LAYER_MOVING || b == BroadPhaseLayers::DYNAMIC; }
};

// Der Kontext, den ein Sample bekommt. Bewusst schlank: wer mehr braucht,
// greift auf mSystem zu.
struct SampleContext
{
	SampleLayerFilter mLayerFilter;
	SampleBPFilter    mBPFilter;
	PhysicsSystem     mSystem;
	TempAllocatorImpl mTemp { 32 * 1024 * 1024 };
	JobSystemSingleThreaded mJobs;
	std::vector<BodyID> mTracked;        // Koerper, die der Check anschaut
	std::vector<Ref<Constraint>> mConstraints;
	// §18 S23: Soft Bodies gehoeren NICHT dem PhysicsSystem — also muessen
	// Hash und Snapshot sie hier mitnehmen, sonst prueft die Suite bei einem
	// Tuch-Sample nur die Rigid Bodies und meldet gruen, waehrend das Tuch
	// beliebig driftet.
	std::vector<Ref<SoftBody>> mSoftBodies;

	explicit SampleContext(uint inMaxBodies = 4096) { mSystem.Init(inMaxBodies, &mBPFilter, &mLayerFilter); }

	void Step(uint inSteps = 1, float inDt = 1.0f / 60.0f)
	{
		for (uint i = 0; i < inSteps; ++i) mSystem.Update(inDt, 1, &mTemp, &mJobs);
	}

	// --- Bequemlichkeit fuer die Szenen
	BodyID AddGround(float inFriction = 0.6f, float inRestitution = 0.0f, float inHalf = 50.0f)
	{
		BodyCreationSettings s(new BoxShape(Vec3(inHalf, 0.5f, inHalf)), RVec3(0, -0.5f, 0), Quat::sIdentity(),
		                       EMotionType::Static, LAYER_STATIC);
		s.mFriction = inFriction;
		s.mRestitution = inRestitution;
		return mSystem.CreateAndAddBody(s, false);
	}
	BodyID AddBody(const Shape *inShape, const RVec3 &inPos, EMotionType inMotion = EMotionType::Dynamic,
	               const Quat &inRot = Quat::sIdentity())
	{
		BodyCreationSettings s(inShape, inPos, inRot, inMotion,
		                       inMotion == EMotionType::Static ? LAYER_STATIC : LAYER_MOVING);
		s.mLinearDamping = 0.0f;
		s.mAngularDamping = 0.0f;
		return mSystem.CreateAndAddBody(s, inMotion != EMotionType::Static);
	}
	BodyID AddBox(const Vec3 &inHalf, const RVec3 &inPos, EMotionType inMotion = EMotionType::Dynamic,
	              const Quat &inRot = Quat::sIdentity())
	{ return AddBody(new BoxShape(inHalf), inPos, inMotion, inRot); }
	BodyID AddSphere(float inRadius, const RVec3 &inPos, EMotionType inMotion = EMotionType::Dynamic)
	{ return AddBody(new SphereShape(inRadius), inPos, inMotion); }
	// Statischer Anker fuer Gelenke MUSS ein Sensor sein, sonst kollidiert er mit
	// dem, was an ihm haengt (Test-Falle aus S8/S9).
	BodyID AddAnchor(const RVec3 &inPos)
	{
		BodyCreationSettings s(new BoxShape(Vec3(0.1f, 0.1f, 0.1f)), inPos, Quat::sIdentity(),
		                       EMotionType::Static, LAYER_STATIC);
		s.mIsSensor = true;
		return mSystem.CreateAndAddBody(s, false);
	}
	SoftBody *AddSoftBody(const SoftBodyCreationSettings &inSettings)
	{
		Ref<SoftBody> b = new SoftBody(inSettings, mSystem);
		b->AddToPhysicsSystem();
		mSoftBodies.push_back(b);
		return b.GetPtr();
	}
	uint64 StateHash() const
	{
		uint64 h = mSystem.GetStateHash();
		for (const Ref<SoftBody> &b : mSoftBodies) h = HashCombine(h, b->GetStateHash());
		return h;
	}
	void SaveAll(StreamOut &inStream) const
	{
		mSystem.SaveState(inStream);
		for (const Ref<SoftBody> &b : mSoftBodies) b->SaveState(inStream);
	}
	bool RestoreAll(StreamIn &inStream)
	{
		if (!mSystem.RestoreState(inStream)) return false;
		for (const Ref<SoftBody> &b : mSoftBodies) if (!b->RestoreState(inStream)) return false;
		return true;
	}
	Body *Get(BodyID inID) { return mSystem.TryGetBody(inID); }
	RVec3 PositionOf(BodyID inID) { Body *b = Get(inID); return b ? b->GetPosition() : RVec3(0, 0, 0); }
	Constraint *Add(Constraint *inConstraint)
	{
		mSystem.AddConstraint(inConstraint);
		mConstraints.push_back(Ref<Constraint>(inConstraint));
		return inConstraint;
	}
};

// Ergebnis eines Checks: leerer String = bestanden.
using SampleCheck = std::function<std::string(SampleContext &)>;

struct Sample
{
	const char *mCategory;
	const char *mName;
	const char *mWhat;                 // was das Sample zeigt (ausfuehrbare Doku)
	uint mTicks;
	std::function<void(SampleContext &)> mBuild;
	SampleCheck mCheck;                // darf leer sein
	// Wenn gesetzt: der Rollback-Test (Z2) wird fuer dieses Sample uebersprungen
	// und der Grund ausgegeben. Nur fuer BEKANNTE, dokumentierte Abweichungen —
	// ein stiller Ausschluss waere Schoenfaerberei.
	const char *mSkipRollback = nullptr;
};

std::vector<Sample> &GetSamples();

// Registrierung. Der anonyme Namespace ist Pflicht: zwei REGISTER_SAMPLE auf
// derselben Zeile in verschiedenen Dateien erzeugten sonst zwei Klassen gleichen
// Namens mit inline-Ctor -> ODR-Verletzung, und eines der beiden Samples wuerde
// nie registriert (genau dieser Bug hat in S0 vier Unit-Tests stillgelegt).
#define TAL_SAMPLE_CAT2(a, b) a##b
#define TAL_SAMPLE_CAT(a, b) TAL_SAMPLE_CAT2(a, b)
#define REGISTER_SAMPLE(category, name, what, ticks, build_fn, check_fn)         \
	namespace {                                                                  \
		struct TAL_SAMPLE_CAT(_sample_reg_, __LINE__) {                          \
			TAL_SAMPLE_CAT(_sample_reg_, __LINE__)()                             \
			{ GetSamples().push_back({ category, name, what, ticks, build_fn, check_fn, nullptr }); } \
		} TAL_SAMPLE_CAT(_sample_reg_inst_, __LINE__);                           \
	}

// Wie REGISTER_SAMPLE, aber ohne Rollback-Pruefung, mit Begruendung.
#define REGISTER_SAMPLE_NO_ROLLBACK(category, name, what, ticks, build_fn, check_fn, reason) \
	namespace {                                                                  \
		struct TAL_SAMPLE_CAT(_sample_reg_, __LINE__) {                          \
			TAL_SAMPLE_CAT(_sample_reg_, __LINE__)()                             \
			{ GetSamples().push_back({ category, name, what, ticks, build_fn, check_fn, reason }); } \
		} TAL_SAMPLE_CAT(_sample_reg_inst_, __LINE__);                           \
	}

// Hilfen fuer Checks
inline std::string Fail(const char *inWhat, double inGot, double inWant, double inTol)
{
	char buf[256];
	std::snprintf(buf, sizeof(buf), "%s: %.5g (erwartet %.5g +- %.4g)", inWhat, inGot, inWant, inTol);
	return buf;
}
inline std::string Near(const char *inWhat, double inGot, double inWant, double inTol)
{
	return Abs(inGot - inWant) <= inTol ? std::string() : Fail(inWhat, inGot, inWant, inTol);
}
inline std::string Greater(const char *inWhat, double inGot, double inThreshold)
{
	if (inGot > inThreshold) return std::string();
	char buf[256];
	std::snprintf(buf, sizeof(buf), "%s: %.5g (erwartet > %.5g)", inWhat, inGot, inThreshold);
	return buf;
}
inline std::string Less(const char *inWhat, double inGot, double inThreshold)
{
	if (inGot < inThreshold) return std::string();
	char buf[256];
	std::snprintf(buf, sizeof(buf), "%s: %.5g (erwartet < %.5g)", inWhat, inGot, inThreshold);
	return buf;
}

} // namespace Talos
