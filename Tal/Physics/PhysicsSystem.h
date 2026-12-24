// Tal/Physics/PhysicsSystem.h — Welt, Solver-Pipeline (§2.3), Events (§11.3)
#pragma once
#include "BodyManager.h"
#include "BroadPhaseQuadTree.h"
#include "IslandBuilder.h"
#include "../Collision/ContactManifold.h"
#include "Constraints/Constraint.h"
#include "../Renderer/DebugRenderer.h"
#include <atomic>
#include <functional>
#include "../Core/JobSystem.h"
#include "../Core/Memory.h"
#include "../Core/Stream.h"
#include <vector>
#include <mutex>

namespace Talos {

class DebugRenderer;

// ---------------------------------------------------------------- Filter §11.2
class ObjectLayerPairFilter
{
public:
	virtual ~ObjectLayerPairFilter() = default;
	virtual bool ShouldCollide(ObjectLayer inLayer1, ObjectLayer inLayer2) const { return true; }
};
class ObjectVsBroadPhaseLayerFilter
{
public:
	virtual ~ObjectVsBroadPhaseLayerFilter() = default;
	virtual bool ShouldCollide(ObjectLayer inLayer1, BroadPhaseLayer inLayer2) const { return true; }
};

// ---------------------------------------------------------------- ContactListener §11.3
enum class EValidateResult : uint8 { AcceptAllContactsForThisBodyPair, AcceptContact, RejectContact, RejectAllContactsForThisBodyPair };

struct ContactSettings
{
	float mCombinedFriction = 0.6f;
	float mCombinedRestitution = 0.0f;
	FrictionPair mFriction;                     // §4.1 vollstaendiges Reibungsmodell
	Vec3  mRelativeLinearSurfaceVelocity = Vec3::sZero();   // Foerderbaender (§11.3)
	Vec3  mRelativeAngularSurfaceVelocity = Vec3::sZero();
	float mInvMassScale1 = 1.0f, mInvMassScale2 = 1.0f;
	float mInvInertiaScale1 = 1.0f, mInvInertiaScale2 = 1.0f;
	bool  mIsSensor = false;
};

struct SubShapeIDPair
{
	BodyID mBody1, mBody2;
	SubShapeID mSubShape1, mSubShape2;
	bool operator == (const SubShapeIDPair &o) const
	{ return mBody1 == o.mBody1 && mBody2 == o.mBody2 && mSubShape1 == o.mSubShape1 && mSubShape2 == o.mSubShape2; }
	bool operator < (const SubShapeIDPair &o) const
	{
		if (mBody1 != o.mBody1) return mBody1 < o.mBody1;
		if (mBody2 != o.mBody2) return mBody2 < o.mBody2;
		if (!(mSubShape1 == o.mSubShape1)) return mSubShape1 < o.mSubShape1;
		return mSubShape2 < o.mSubShape2;
	}
};

class ContactListener
{
public:
	virtual ~ContactListener() = default;
	virtual EValidateResult OnContactValidate(const Body &inBody1, const Body &inBody2, const RVec3 &inBaseOffset, const ContactManifold &inManifold)
	{ return EValidateResult::AcceptAllContactsForThisBodyPair; }
	virtual void OnContactAdded(const Body &inBody1, const Body &inBody2, const ContactManifold &inManifold, ContactSettings &ioSettings) {}
	virtual void OnContactPersisted(const Body &inBody1, const Body &inBody2, const ContactManifold &inManifold, ContactSettings &ioSettings) {}
	virtual void OnContactRemoved(const SubShapeIDPair &inSubShapePair) {}
};

class StepListener
{
public:
	virtual ~StepListener() = default;
	virtual void OnStep(float inDeltaTime, class PhysicsSystem &ioSystem) = 0;
};

// ---------------------------------------------------------------- Kontakt-Cache §5.5 Nr.3
struct CachedContact
{
	SubShapeIDPair mKey;
	uint32 mNumPoints = 0;
	uint32 mFeatureIDs[cMaxContactPoints] = { 0,0,0,0 };
	float  mNormalImpulse[cMaxContactPoints] = { 0,0,0,0 };
	float  mTangent1Impulse[cMaxContactPoints] = { 0,0,0,0 };
	float  mTangent2Impulse[cMaxContactPoints] = { 0,0,0,0 };
	// §13.8: Reibungs-ANKERPUNKTE statt reiner Geschwindigkeitsreibung.
	// Ohne sie driftet ein hoher Stapel tangential weg ("Kartenhaus").
	// §3.3 Rueckfall-Zuordnung: lokale Lage jedes Punktes am VORTICK. Wird nur
	// gebraucht, wenn die Feature-ID nicht mehr passt (Manifold-Flip-Flop, §13.7).
	Vec3   mLocalPoint1[cMaxContactPoints];
	Vec3   mFrictionAnchor1[cMaxContactPoints], mFrictionAnchor2[cMaxContactPoints];
	uint8  mHasFrictionAnchor[cMaxContactPoints] = { 0,0,0,0 };
	bool   mSliding = false;             // §4.3 Regel F2: Simulationszustand, kein Cache
	uint32 mAge = 0;                     // Manifold-Alter/Lebensdauer
	bool operator < (const CachedContact &o) const { return mKey < o.mKey; }
};

// ---------------------------------------------------------------- Solver-Constraint
struct ContactConstraint
{
	Body  *mBody1 = nullptr;
	Body  *mBody2 = nullptr;
	uint32 mCacheIndex = cInvalidIndex;
	Vec3   mNormal = Vec3::sAxisY();
	Vec3   mTangent1 = Vec3::sAxisX(), mTangent2 = Vec3::sAxisZ();
	Vec3   mSurfaceVelocity = Vec3::sZero();
	FrictionPair mFriction;
	float  mRestitution = 0.0f;
	float  mInvMassScale1 = 1.0f, mInvMassScale2 = 1.0f;
	float  mInvInertiaScale1 = 1.0f, mInvInertiaScale2 = 1.0f;
	bool   mSettingsFromListener = false;   // A29: Listener hat die Werte gesetzt
	// A30: Jacobi loest die Punkte EINES Manifolds gegen denselben Zustand. Hat
	// ein Koerperpaar mehrere Manifolds (Compound gegen Compound: ein Manifold je
	// Sub-Shape-Paar), gilt diese Naeherung nicht mehr — die Ueberschaetzung
	// summiert sich ueber die Manifolds und der Kontakt wird zu weich.
	bool   mUseJacobi = true;
	bool   mSliding = false;
	bool   mIsSensor = false;
	uint32 mNumPoints = 0;
	uint32 mColor = cInvalidIndex;
	float  mContactRadius = 0.0f;
	float  mRollingRadius = 0.0f;
	float  mRollingMass = 0.0f, mSpinMass = 0.0f;
	float  mRollingImpulse = 0.0f, mSpinImpulse = 0.0f;

	struct Point
	{
		float  mPositionImpulse = 0.0f;        // NGS-Pseudo-Impuls
		Vec3   mLocalAnchor1, mLocalAnchor2;   // im jeweiligen Body-Frame, relativ zum COM
		// World lever arms at detection time. The solver pushes along these for the
		// whole step: a rolling body's material anchor turns away from the contact.
		Vec3   mArm1, mArm2;
		float  mNormalMass = 0.0f, mTangentMass1 = 0.0f, mTangentMass2 = 0.0f;
		float  mNormalImpulse = 0.0f, mTangentImpulse1 = 0.0f, mTangentImpulse2 = 0.0f;
		Vec3   mFrictionAnchor1, mFrictionAnchor2;   // §13.8, im jeweiligen Body-Frame
		bool   mHasFrictionAnchor = false;
		float  mRelativeVelocity = 0.0f;       // fuer den Restitution-Pass
		float  mSeparation = 0.0f;
		uint32 mFeatureID = 0;
	} mPoints[cMaxContactPoints];
};

// ---------------------------------------------------------------- PhysicsSystem
enum EPhysicsUpdateError : uint32
{
	EPhysicsUpdateError_None = 0,
	EPhysicsUpdateError_ManifoldCacheFull = 1,
	EPhysicsUpdateError_BodyPairCacheFull = 2,
	EPhysicsUpdateError_ContactConstraintsFull = 4,
	EPhysicsUpdateError_ArenaOverflow = 8,
};

class PhysicsSystem
{
public:
	void Init(uint inMaxBodies, ObjectVsBroadPhaseLayerFilter *inObjectVsBroadPhase, ObjectLayerPairFilter *inObjectLayerPair);

	// --- Bodies
	Body *CreateBody(const BodyCreationSettings &inSettings);
	void  AddBody(Body *inBody, bool inActivate = true);
	BodyID CreateAndAddBody(const BodyCreationSettings &inSettings, bool inActivate = true);
	void  RemoveBody(const BodyID &inID);
	void  DestroyBody(const BodyID &inID);
	Body *TryGetBody(const BodyID &inID) { return mBodyManager.TryGetBody(inID); }
	const Body *TryGetBody(const BodyID &inID) const { return mBodyManager.TryGetBody(inID); }
	BodyManager &GetBodyManager() { return mBodyManager; }
	const BodyManager &GetBodyManager() const { return mBodyManager; }
	BroadPhase &GetBroadPhase() { return mBroadPhase; }
	const BroadPhase &GetBroadPhase() const { return mBroadPhase; }
	void  ActivateBody(const BodyID &inID);
	void  DeactivateBody(const BodyID &inID);
	void  SetPosition(const BodyID &inID, const RVec3 &inPosition, const Quat &inRotation, bool inActivate = true);

	// --- Constraints
	void AddConstraint(Constraint *inConstraint);
	void RemoveConstraint(Constraint *inConstraint);
	const std::vector<Ref<Constraint>> &GetConstraints() const { return mConstraints; }

	// --- Simulation
	uint32 Update(float inDeltaTime, uint inCollisionSteps, TempAllocator *inTempAllocator, JobSystem *inJobSystem);

	Vec3 GetGravity() const { return mGravity; }
	void SetGravity(const Vec3 &inGravity) { mGravity = inGravity; }
	PhysicsSettings &GetPhysicsSettings() { return mSettings; }
	const PhysicsSettings &GetPhysicsSettings() const { return mSettings; }
	void SetContactListener(ContactListener *inListener) { mContactListener = inListener; }
	void AddStepListener(StepListener *inListener) { mStepListeners.push_back(inListener); }
	void RemoveStepListener(StepListener *inListener)
	{
		for (size_t i = 0; i < mStepListeners.size(); ++i)
			if (mStepListeners[i] == inListener) { mStepListeners.erase(mStepListeners.begin() + i); return; }
	}
	void SetMaterialPairTable(const MaterialPairTable *inTable) { mMaterialPairs = inTable; }
	uint32 GetTick() const { return mTick; }

	// §13.2 Floating Origin: die ganze Welt um inOffset verschieben. Damit
	// bleibt eine 1000-km-Welt in der Naehe des Ursprungs rechenbar, OHNE
	// double zu brauchen. Verschoben werden Koerper, ihre Schlaf-Referenzen,
	// die CCD-Historie und die Broadphase — Constraint-Anker sind body-lokal
	// und brauchen nichts. Relative Groessen (Geschwindigkeiten, Impulse,
	// Kontakt-Cache) bleiben unberuehrt: das ist der Punkt der Uebung.
	void ShiftWorld(const RVec3 &inOffset);

	// §13.1 letzte Verteidigungslinie: ein Koerper mit NaN/Inf vergiftet ueber
	// Islands in ein bis zwei Ticks die ganze Szene. Nach der Integration wird
	// jeder aktive Koerper geprueft; wer nicht endlich ist, wird deaktiviert
	// und gemeldet, statt den Rest anzustecken. Zaehler fuer Tests/CI.
	uint GetNumSanitizedBodies() const { return mNumSanitizedBodies; }

	// --- Determinismus §5.4/§5.5
	uint64 GetStateHash() const;
	void   SaveState(StreamOut &inStream) const;
	bool   RestoreState(StreamIn &inStream);

	// --- Statistik
	uint GetNumContactConstraints() const { return (uint)mContactConstraints.size(); }
	const std::vector<ContactConstraint> &GetContactConstraints() const { return mContactConstraints; }
	uint GetNumIslands() const { return mIslandBuilder.GetNumIslands(); }
	uint GetNumColors() const { return mNumColors; }
	const std::vector<uint32> &GetColor(uint inIndex) const { return mColors[inIndex]; }
	uint GetNumOverflowConstraints() const { return (uint)mOverflowConstraints.size(); }
	const std::vector<uint32> &GetColorSizes() const { return mColorSizes; }

	// --- Debug §12.1
	void DrawBodies(DebugRenderer *inRenderer, const BodyDrawSettings &inSettings = BodyDrawSettings()) const;
	void DrawConstraints(DebugRenderer *inRenderer) const;
	void DrawContacts(DebugRenderer *inRenderer, const ContactDrawSettings &inSettings = ContactDrawSettings()) const;
	void DrawBroadPhase(DebugRenderer *inRenderer) const;
	// §12.1 CCD-Sweeps als Kapselspur (Strecke des letzten Ticks)
	void DrawCCDSweeps(DebugRenderer *inRenderer) const;
	// Alles auf einmal
	void DrawAll(DebugRenderer *inRenderer) const;

	// --- Queries §11.4 (in PhysicsQueries.cpp)
	void CastRay(const RRayCast &inRay, const RayCastSettings &inSettings, CollisionCollector<RayCastResult> &ioCollector,
	             const BroadPhaseLayerFilter &inBPFilter, const ObjectLayerFilter &inLayerFilter, const BodyFilter &inBodyFilter) const;
	bool CastRayClosest(const RRayCast &inRay, RayCastResult &outResult) const;
	void CollidePoint(const RVec3 &inPoint, CollisionCollector<CollidePointResult> &ioCollector,
	                  const BroadPhaseLayerFilter &inBPFilter, const ObjectLayerFilter &inLayerFilter, const BodyFilter &inBodyFilter) const;
	void CollideShape(const Shape *inShape, const Vec3 &inScale, const RMat44 &inTransform, const CollideShapeSettings &inSettings,
	                  CollisionCollector<CollideShapeResult> &ioCollector,
	                  const BroadPhaseLayerFilter &inBPFilter, const ObjectLayerFilter &inLayerFilter, const BodyFilter &inBodyFilter) const;
	void CastShape(const Shape *inShape, const Vec3 &inScale, const RMat44 &inTransform, const Vec3 &inDirection,
	               const ShapeCastSettings &inSettings, CollisionCollector<ShapeCastResult> &ioCollector,
	               const BroadPhaseLayerFilter &inBPFilter, const ObjectLayerFilter &inLayerFilter, const BodyFilter &inBodyFilter) const;
	// §11.4 direkt, ohne Welt
	static void CollideShapeVsShape(const Shape *inShape1, const RMat44 &inTransform1, const Vec3 &inScale1,
	                                const Shape *inShape2, const RMat44 &inTransform2, const Vec3 &inScale2,
	                                const CollideShapeSettings &inSettings, CollisionCollector<CollideShapeResult> &ioCollector);
	// §3.1/§11.4: Broadphase-Baeume neu bauen. Queries rufen das bei Bedarf selbst
	// auf — ohne das lieferte JEDE Query vor dem ersten Update() null Treffer.
	void OptimizeBroadPhase();

	// §11.4 GetTriangles: Iteration ueber die Geometrie (Navmesh-Bau, Debug)
	void GetTriangles(const AABox &inBox, std::vector<Vec3> &outTriangles,
	                  const BroadPhaseLayerFilter &inBPFilter = BroadPhaseLayerFilter(),
	                  const ObjectLayerFilter &inLayerFilter = ObjectLayerFilter()) const;

	// §3.4 Linear Cast (opt-in CCD). Statistik des letzten Updates.
	// §3.3/§13.7: Punkte, die im Warm-Start KEINE passende Feature-ID im
	// Vortick-Cache gefunden haben. Jeder Fehlschlag ist ein verlorener
	// akkumulierter Impuls — die haeufigste Jitter- und Kipp-Ursache.
	uint GetNumWarmStartMisses() const { return mNumWarmStartMisses; }
	uint GetNumWarmStartMatches() const { return mNumWarmStartMatches; }
	// Fehlschlaege, die ueber die geometrische Rueckfall-Zuordnung gerettet wurden
	uint GetNumWarmStartRecovered() const { return mNumWarmStartRecovered; }
	// Diagnose: kleinster gefundener Abstand bei einem nicht geretteten Fehlschlag
	float GetWorstWarmStartDistance() const { return mWorstWarmStartDistance; }
	uint GetNumCCDCasts() const { return mNumCCDCasts; }
	uint GetNumCCDHits() const { return mNumCCDHits; }

private:
	// §3.4: Bodies mit EMotionQuality::LinearCast gegen Tunneling absichern.
	void DoLinearCastCCD(float inDeltaTime);
	std::vector<BodyID> mCCDBodies;
	std::vector<RVec3>  mCCDPrevPositions;
	std::vector<Quat>   mCCDPrevRotations;
	uint mNumCCDCasts = 0, mNumCCDHits = 0;
	uint mNumWarmStartMisses = 0, mNumWarmStartMatches = 0, mNumWarmStartRecovered = 0;
	uint mNumSanitizedBodies = 0;
	void SanitizeActiveBodies();
	float mWorstWarmStartDistance = 0.0f;
	// Lazy-Rebuild der Broadphase fuer Queries vor dem ersten Update
	mutable bool mBroadPhaseValid = false;
	void EnsureBroadPhase() const;

	// Solver-Pipeline (§2.3)
	void FindCollisions(float inDeltaTime, JobSystem *inJobSystem);
	void BuildIslands();
	void BuildConstraintColors();
	// §6.4: alle Farbtoepfe in EINER Parallel-Region, Batch-Claim per Atomic,
	// Spin-Barriere zwischen den Toepfen (Farbe N+1 darf erst laufen, wenn N fertig
	// ist — sonst schreiben zwei Threads denselben Body).
	void RunColors(JobSystem *inJobSystem, const std::function<void(uint32)> &inSolveItem);
	static constexpr uint cMaxRuntimeColors = 64;
	std::atomic<uint32> mColorNextBatch[cMaxRuntimeColors];
	std::atomic<uint32> mColorDoneBatches[cMaxRuntimeColors];
	void SolveVelocitySubstep(float inSubDeltaTime, bool inUseBias, JobSystem *inJobSystem);
	void WarmStartContacts(JobSystem *inJobSystem);
	void IntegrateVelocities(float inSubDeltaTime);
	void IntegratePositions(float inSubDeltaTime);
	void ApplyRestitution();
	void StoreImpulses();
	void UpdateFrictionState();          // §4.3 Regel F3
	void UpdateSleeping(float inDeltaTime);
	void UpdatePrevVelocities();         // §4.2 Regel F1
	void DispatchDeferredEvents();
	void PrepareContactConstraint(ContactConstraint &ioConstraint, const ContactManifold &inManifold, float inDeltaTime);
	void SolveContact(ContactConstraint &ioConstraint, float inSubDeltaTime, bool inUseBias);
	void SolveContactPosition(ContactConstraint &ioConstraint, float inBaumgarte);
public:
	// Diagnose (§18): Summe der Kontaktimpulse des letzten Update-Aufrufs.
	float mDiagNormalImpulse = 0.0f, mDiagFrictionImpulse = 0.0f;
	Vec3  mDiagFrictionVector = Vec3::sZero();   // VEKTORIELLE Summe (Netto)
	struct DiagPoint { float mPn, mPt1, mPt2; };
	DiagPoint mDiagPoints[8] = {};
	uint mDiagNumPoints = 0;
private:
	void SolvePositions(JobSystem *inJobSystem);
	void WarmStartContact(ContactConstraint &ioConstraint);

	BodyManager     mBodyManager;
	BroadPhase      mBroadPhase;
	IslandBuilder   mIslandBuilder;
	PhysicsSettings mSettings;
	Vec3            mGravity = Vec3(0.0f, -9.81f, 0.0f);
	uint32          mTick = 0;

	ObjectVsBroadPhaseLayerFilter *mObjectVsBroadPhaseFilter = nullptr;
	ObjectLayerPairFilter         *mObjectLayerPairFilter = nullptr;
	ContactListener               *mContactListener = nullptr;
	const MaterialPairTable       *mMaterialPairs = nullptr;
	std::vector<StepListener *>    mStepListeners;
	std::vector<Constraint *>      mSolvedConstraints;   // scratch list of one step

	std::vector<BroadPhase::BodyPair>  mBodyPairs;
	std::vector<ContactManifold>       mManifolds;
	std::vector<SubShapeIDPair>        mManifoldKeys;
	// §6.6: null malloc im Tick — diese Puffer behalten ihre Kapazitaet ueber Ticks.
	std::vector<std::vector<ContactManifold>> mPerPairManifolds;
	std::vector<ContactConstraint>     mContactConstraints;
	std::vector<CachedContact>         mContactCache;      // sortiert nach Key
	std::vector<CachedContact>         mPrevContactCache;
	std::vector<Ref<Constraint>>       mConstraints;

	// Graph-Coloring §6.2
	std::vector<std::vector<uint32>>   mColors;
	std::vector<uint32>                mColorSizes;
	std::vector<uint32>                mOverflowConstraints;
	std::vector<std::vector<uint32>>   mConstraintColors;
	std::vector<uint32>                mConstraintOverflow;
	uint                               mNumColors = 0;

	// Deferred Event Queue §11.3
	struct ContactEvent { uint8 mType; SubShapeIDPair mKey; uint32 mManifoldIndex; };
	std::vector<ContactEvent>          mEvents;

	uint32 mUpdateErrors = 0;
	friend class BodyInterface;
};

} // namespace Talos
