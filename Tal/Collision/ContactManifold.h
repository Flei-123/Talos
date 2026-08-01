// Tal/Collision/ContactManifold.h — One-Shot-Manifold (§3.3)
#pragma once
#include <atomic>
#include "Shape/ConvexShape.h"

namespace Talos {

static constexpr uint cMaxContactPoints = 4;

struct ManifoldPoint
{
	Vec3   mPosition1 = Vec3::sZero();   // Welt, auf Shape 1
	Vec3   mPosition2 = Vec3::sZero();   // Welt, auf Shape 2
	float  mSeparation = 0.0f;           // < 0 = Durchdringung
	uint32 mFeatureID = 0;               // §3.3: Warm Starting ueber Feature-IDs, NICHT ueber Positionen
};

struct ContactManifold
{
	Vec3          mWorldSpaceNormal = Vec3::sAxisY();   // zeigt von Shape 1 nach Shape 2
	float         mPenetrationDepth = 0.0f;             // tiefster Punkt (> 0 = Durchdringung)
	ManifoldPoint mPoints[cMaxContactPoints];
	uint          mNumPoints = 0;
	SubShapeID    mSubShapeID1, mSubShapeID2;
	// §13.2 Regel N1: mPosition1/2 sind RELATIV zu diesem Basispunkt, nicht
	// absolut. Im float-Modus ist er immer null (dann ist "relativ" gleich
	// "absolut" und es aendert sich kein Bit); im Double-Modus ist er der
	// Ursprung von Shape 1. Nur so bleibt die Narrowphase in float rechenbar,
	// waehrend die Welt Kilometer weit vom Ursprung entfernt liegt.
	RVec3         mBaseOffset = RVec3::sZero();

	void Clear() { mNumPoints = 0; }
	bool IsEmpty() const { return mNumPoints == 0; }
	void SwapShapes()
	{
		mWorldSpaceNormal = -mWorldSpaceNormal;
		for (uint i = 0; i < mNumPoints; ++i) { Vec3 t = mPoints[i].mPosition1; mPoints[i].mPosition1 = mPoints[i].mPosition2; mPoints[i].mPosition2 = t; }
		SubShapeID t = mSubShapeID1; mSubShapeID1 = mSubShapeID2; mSubShapeID2 = t;
	}
};

// §3.2/§3.3: Konvex gegen Konvex, One-Shot-Manifold per Clipping.
// inTransform1/2 bilden Shape-lokale Koordinaten in den Weltraum ab.
// inMaxSeparation = spekulative Distanz (§3.4).
bool CollideConvexVsConvex(const ConvexShape &inShape1, const Mat44 &inTransform1, const Vec3 &inScale1,
                           const ConvexShape &inShape2, const Mat44 &inTransform2, const Vec3 &inScale2,
                           float inMaxSeparation, ContactManifold &outManifold);

// Statistikzaehler fuer den Gauss-Map-Nachweis (§3.2 Tabelle)
// §3.2 Diagnose der Gauss-Map-Pruning-Rate. Die Narrowphase laeuft PARALLEL,
// also muessen die Zaehler atomar sein — ThreadSanitizer hat hier ein echtes
// Datenrennen gemeldet. Relaxed reicht: es sind Diagnosezahlen, keine
// Synchronisation, und §6.5 verbietet nur FLOAT-Atomics.
struct SATStats
{
	std::atomic<uint64> mEdgePairsTested { 0 };
	std::atomic<uint64> mEdgePairsTotal { 0 };
	void Reset() { mEdgePairsTested.store(0, std::memory_order_relaxed); mEdgePairsTotal.store(0, std::memory_order_relaxed); }
	uint64 GetTested() const { return mEdgePairsTested.load(std::memory_order_relaxed); }
	uint64 GetTotal() const { return mEdgePairsTotal.load(std::memory_order_relaxed); }
};
extern SATStats gSATStats;

} // namespace Talos
