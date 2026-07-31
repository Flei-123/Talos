// Tal/Collision/CollisionTypes.h — Query- und Kontaktstrukturen (§11.4)
#pragma once
#include "../Math/Math.h"
#include "SubShapeID.h"
#include "../Physics/BodyID.h"
#include <vector>
#include <algorithm>

namespace Talos {

class Shape;
class PhysicsMaterial;

// ---------------------------------------------------------------- Ray
struct RayCast
{
	RayCast() = default;
	RayCast(const Vec3 &inOrigin, const Vec3 &inDirection) : mOrigin(inOrigin), mDirection(inDirection) {}
	Vec3 GetPointOnRay(float inFraction) const { return mOrigin + mDirection * inFraction; }
	Vec3 mOrigin = Vec3::sZero();
	Vec3 mDirection = Vec3::sZero();   // nicht normalisiert: Laenge = maximale Distanz
};

enum class EBackFaceMode : uint8 { IgnoreBackFaces, CollideWithBackFaces };

struct RayCastSettings
{
	EBackFaceMode mBackFaceModeTriangles = EBackFaceMode::IgnoreBackFaces;
	EBackFaceMode mBackFaceModeConvex    = EBackFaceMode::IgnoreBackFaces;
	bool          mTreatConvexAsSolid    = true;   // §11.4
};

struct RayCastResult
{
	float      mFraction = 1.0f + 1.0e-6f;
	BodyID     mBodyID;
	SubShapeID mSubShapeID2;
	float GetEarlyOutFraction() const { return mFraction; }
	// Regel Q2 (§11.4): deterministische Sortierung nach BodyID, dann SubShapeID
	bool operator < (const RayCastResult &o) const
	{
		if (mFraction != o.mFraction) return mFraction < o.mFraction;
		if (mBodyID != o.mBodyID) return mBodyID < o.mBodyID;
		return mSubShapeID2 < o.mSubShapeID2;
	}
};

// ---------------------------------------------------------------- Punkt/Overlap
struct CollidePointResult
{
	BodyID     mBodyID;
	SubShapeID mSubShapeID2;
	float GetEarlyOutFraction() const { return 0.0f; }
	bool operator < (const CollidePointResult &o) const
	{
		if (mBodyID != o.mBodyID) return mBodyID < o.mBodyID;
		return mSubShapeID2 < o.mSubShapeID2;
	}
};

// ---------------------------------------------------------------- Shape vs Shape
struct CollideShapeResult
{
	Vec3       mContactPointOn1 = Vec3::sZero();   // Welt
	Vec3       mContactPointOn2 = Vec3::sZero();   // Welt
	Vec3       mPenetrationAxis = Vec3::sZero();   // zeigt von 1 nach 2, nicht normalisiert
	float      mPenetrationDepth = 0.0f;
	SubShapeID mSubShapeID1, mSubShapeID2;
	BodyID     mBodyID2;
	std::vector<Vec3> mShape1Face, mShape2Face;
	float GetEarlyOutFraction() const { return -mPenetrationDepth; }
	bool operator < (const CollideShapeResult &o) const
	{
		if (mBodyID2 != o.mBodyID2) return mBodyID2 < o.mBodyID2;
		if (!(mSubShapeID2 == o.mSubShapeID2)) return mSubShapeID2 < o.mSubShapeID2;
		return mSubShapeID1 < o.mSubShapeID1;
	}
};

struct ShapeCastResult : public CollideShapeResult
{
	float mFraction = 1.0f;
	bool  mIsBackFaceHit = false;
	float GetEarlyOutFraction() const { return mFraction; }
	bool operator < (const ShapeCastResult &o) const
	{
		if (mFraction != o.mFraction) return mFraction < o.mFraction;
		if (mBodyID2 != o.mBodyID2) return mBodyID2 < o.mBodyID2;
		return mSubShapeID2 < o.mSubShapeID2;
	}
};

enum class EActiveEdgeMode : uint8 { CollideOnlyWithActive, CollideWithAll };
enum class ECollectFacesMode : uint8 { CollectFaces, NoFaces };

struct CollideShapeSettings
{
	float             mMaxSeparationDistance = 0.0f;   // spekulativer Abstand
	EActiveEdgeMode   mActiveEdgeMode = EActiveEdgeMode::CollideOnlyWithActive;
	ECollectFacesMode mCollectFacesMode = ECollectFacesMode::NoFaces;
	Vec3              mActiveEdgeMovementDirection = Vec3::sZero();
	EBackFaceMode     mBackFaceMode = EBackFaceMode::IgnoreBackFaces;
};

struct ShapeCastSettings : public CollideShapeSettings
{
	bool  mReturnDeepestPoint = false;
	bool  mUseShrunkenShapeAndConvexRadius = true;
};

} // namespace Talos
