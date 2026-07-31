// Tls/Collision/ContactManifold.h — One-Shot-Manifold (§3.3)
#pragma once
#include "Shape/ConvexShape.h"

namespace Tls {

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
struct SATStats { uint64 mEdgePairsTested = 0; uint64 mEdgePairsTotal = 0; };
extern SATStats gSATStats;

} // namespace Tls
