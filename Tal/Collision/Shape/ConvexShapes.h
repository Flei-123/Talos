// Tal/Collision/Shape/ConvexShapes.h — §9.1 Konvexe Primitive
#pragma once
#include "ConvexShape.h"

namespace Talos {

// Generische Massenberechnung ueber ein geschlossenes Dreiecksnetz (Mirtich / Divergenzsatz) §14.5
MassProperties ComputeMassPropertiesOfMesh(const Vec3 *inVertices, const uint32 *inIndices, uint inNumTriangles, float inDensity, Vec3 *outCenterOfMass = nullptr);
float          ComputeVolumeOfMesh(const Vec3 *inVertices, const uint32 *inIndices, uint inNumTriangles);
// Rotationskoerper aus einem Profil (x = Radius, y = Hoehe) tessellieren
void           TessellateProfile(const std::vector<Vec3> &inProfile, uint inSegments, std::vector<Vec3> &outVerts, std::vector<uint32> &outIndices);

// ---------------------------------------------------------------- Sphere §9.1
class SphereShape final : public ConvexShape
{
public:
	explicit SphereShape(float inRadius = 0.5f, float inDensity = 1000.0f)
		: ConvexShape(EShapeSubType::Sphere), mRadius(inRadius) { mDensity = inDensity; }

	float GetRadius() const { return mRadius; }

	Vec3  GetSupportUnscaled(const Vec3 &) const override { return Vec3::sZero(); }
	float GetConvexRadius() const override { return mRadius; }
	void  GetSupportingFace(const Vec3 &, const Vec3 &, SupportingFace &outFace) const override { outFace.Clear(); }

	AABox GetLocalBounds() const override { return AABox(Vec3::sReplicate(-mRadius), Vec3::sReplicate(mRadius)); }
	float GetInnerRadius() const override { return mRadius; }
	float GetVolume() const override { return (4.0f / 3.0f) * cPi * mRadius * mRadius * mRadius; }
	MassProperties GetMassProperties() const override;
	Vec3  GetSurfaceNormal(const SubShapeID &, const Vec3 &inLocalPos) const override { return inLocalPos.NormalizedOr(Vec3::sAxisY()); }
	// §9.1: Nur uniforme Skalierung erlaubt — Validierung noetig
	bool  IsValidScale(const Vec3 &inScale) const override;
	Vec3  MakeScaleValid(const Vec3 &inScale) const override { float s = inScale.Abs3().ReduceMax(); return Vec3::sReplicate(inScale.x < 0.0f ? -s : s); }
	bool  CastRay(const RayCast &inRay, const SubShapeIDCreator &inCreator, RayCastResult &ioHit) const override;
	void  CastRay(const RayCast &inRay, const RayCastSettings &inSettings, const SubShapeIDCreator &inCreator, CollisionCollector<RayCastResult> &ioCollector) const override;
	void  CollidePoint(const Vec3 &inPoint, const SubShapeIDCreator &inCreator, CollisionCollector<CollidePointResult> &ioCollector) const override;
	void  GetTrianglesForDebug(std::vector<Vec3> &outTriangles, const Vec3 &inScale) const override;
	void  SaveBinaryState(StreamOut &inStream) const override;
	uint64 GetContentHash() const override;
	ShapeStats GetStats() const override { return { sizeof(*this), 0, 1 }; }

private:
	float mRadius;
};

// ---------------------------------------------------------------- Box §9.1
class BoxShape final : public ConvexShape
{
public:
	// §9.1: Convex Radius <= 10 % der kleinsten Dimension
	explicit BoxShape(const Vec3 &inHalfExtent = Vec3(0.5f, 0.5f, 0.5f), float inConvexRadius = 0.05f, float inDensity = 1000.0f);

	Vec3  GetHalfExtent() const { return mHalfExtent; }

	Vec3  GetSupportUnscaled(const Vec3 &inDirection) const override
	{
		Vec3 he = mHalfExtent - Vec3::sReplicate(mConvexRadius);
		return Vec3(inDirection.x >= 0.0f ? he.x : -he.x,
		            inDirection.y >= 0.0f ? he.y : -he.y,
		            inDirection.z >= 0.0f ? he.z : -he.z);
	}
	float GetConvexRadius() const override { return mConvexRadius; }
	void  GetSupportingFace(const Vec3 &inDirection, const Vec3 &inScale, SupportingFace &outFace) const override;
	const Polyhedron *GetPolyhedron() const override { return &mPolyhedron; }

	AABox GetLocalBounds() const override { return AABox(-mHalfExtent, mHalfExtent); }
	float GetInnerRadius() const override { return mHalfExtent.ReduceMin(); }
	float GetVolume() const override { return 8.0f * mHalfExtent.x * mHalfExtent.y * mHalfExtent.z; }
	MassProperties GetMassProperties() const override;
	Vec3  GetSurfaceNormal(const SubShapeID &, const Vec3 &inLocalPos) const override;
	bool  CastRay(const RayCast &inRay, const SubShapeIDCreator &inCreator, RayCastResult &ioHit) const override;
	void  CastRay(const RayCast &inRay, const RayCastSettings &inSettings, const SubShapeIDCreator &inCreator, CollisionCollector<RayCastResult> &ioCollector) const override;
	void  CollidePoint(const Vec3 &inPoint, const SubShapeIDCreator &inCreator, CollisionCollector<CollidePointResult> &ioCollector) const override;
	void  GetTrianglesForDebug(std::vector<Vec3> &outTriangles, const Vec3 &inScale) const override;
	void  SaveBinaryState(StreamOut &inStream) const override;
	uint64 GetContentHash() const override;
	ShapeStats GetStats() const override { return { sizeof(*this), 12, 1 }; }

private:
	void BuildPolyhedron();
	Vec3       mHalfExtent;
	float      mConvexRadius;
	Polyhedron mPolyhedron;
};

// ---------------------------------------------------------------- Capsule §9.1
class CapsuleShape final : public ConvexShape
{
public:
	explicit CapsuleShape(float inHalfHeightOfCylinder = 0.5f, float inRadius = 0.25f, float inDensity = 1000.0f)
		: ConvexShape(EShapeSubType::Capsule), mHalfHeight(inHalfHeightOfCylinder), mRadius(inRadius) { mDensity = inDensity; }

	float GetRadius() const { return mRadius; }
	float GetHalfHeightOfCylinder() const { return mHalfHeight; }

	Vec3  GetSupportUnscaled(const Vec3 &inDirection) const override { return Vec3(0.0f, inDirection.y >= 0.0f ? mHalfHeight : -mHalfHeight, 0.0f); }
	float GetConvexRadius() const override { return mRadius; }
	void  GetSupportingFace(const Vec3 &inDirection, const Vec3 &inScale, SupportingFace &outFace) const override;

	AABox GetLocalBounds() const override { return AABox(Vec3(-mRadius, -mHalfHeight - mRadius, -mRadius), Vec3(mRadius, mHalfHeight + mRadius, mRadius)); }
	float GetInnerRadius() const override { return mRadius; }
	float GetVolume() const override { return cPi * mRadius * mRadius * (2.0f * mHalfHeight + (4.0f / 3.0f) * mRadius); }
	MassProperties GetMassProperties() const override;
	Vec3  GetSurfaceNormal(const SubShapeID &, const Vec3 &inLocalPos) const override;
	// §9.1: Nur uniforme XZ-Skalierung
	bool  IsValidScale(const Vec3 &inScale) const override;
	Vec3  MakeScaleValid(const Vec3 &inScale) const override;
	bool  CastRay(const RayCast &inRay, const SubShapeIDCreator &inCreator, RayCastResult &ioHit) const override;
	void  CastRay(const RayCast &inRay, const RayCastSettings &inSettings, const SubShapeIDCreator &inCreator, CollisionCollector<RayCastResult> &ioCollector) const override;
	void  CollidePoint(const Vec3 &inPoint, const SubShapeIDCreator &inCreator, CollisionCollector<CollidePointResult> &ioCollector) const override;
	void  GetTrianglesForDebug(std::vector<Vec3> &outTriangles, const Vec3 &inScale) const override;
	void  SaveBinaryState(StreamOut &inStream) const override;
	uint64 GetContentHash() const override;

private:
	float mHalfHeight, mRadius;
};

// ---------------------------------------------------------------- TaperedCapsule §9.1
class TaperedCapsuleShape final : public ConvexShape
{
public:
	TaperedCapsuleShape(float inHalfHeight = 0.5f, float inTopRadius = 0.2f, float inBottomRadius = 0.4f, float inDensity = 1000.0f);

	Vec3  GetSupportUnscaled(const Vec3 &inDirection) const override;
	float GetConvexRadius() const override { return Min(mTopRadius, mBottomRadius); }
	void  GetSupportingFace(const Vec3 &, const Vec3 &, SupportingFace &outFace) const override { outFace.Clear(); }

	AABox GetLocalBounds() const override
	{
		float r = Max(mTopRadius, mBottomRadius);
		return AABox(Vec3(-r, -mHalfHeight - mBottomRadius, -r), Vec3(r, mHalfHeight + mTopRadius, r));
	}
	float GetInnerRadius() const override { return Min(mTopRadius, mBottomRadius); }
	Vec3  GetCenterOfMass() const override { return mCenterOfMass; }
	float GetVolume() const override { return mCachedVolume; }
	MassProperties GetMassProperties() const override { return mCachedMass; }
	Vec3  GetSurfaceNormal(const SubShapeID &, const Vec3 &inLocalPos) const override;
	bool  IsValidScale(const Vec3 &inScale) const override;
	Vec3  MakeScaleValid(const Vec3 &inScale) const override;
	void  BuildMesh(std::vector<Vec3> &outVerts, std::vector<uint32> &outIndices) const;
	// §9.1: kein analytischer LinearCast-Sonderfall -> generischer GJK-Pfad
	bool  CastRay(const RayCast &inRay, const SubShapeIDCreator &inCreator, RayCastResult &ioHit) const override;
	void  CastRay(const RayCast &inRay, const RayCastSettings &inSettings, const SubShapeIDCreator &inCreator, CollisionCollector<RayCastResult> &ioCollector) const override;
	void  CollidePoint(const Vec3 &inPoint, const SubShapeIDCreator &inCreator, CollisionCollector<CollidePointResult> &ioCollector) const override;
	void  GetTrianglesForDebug(std::vector<Vec3> &outTriangles, const Vec3 &inScale) const override;
	void  SaveBinaryState(StreamOut &inStream) const override;
	uint64 GetContentHash() const override;

private:
	float mHalfHeight, mTopRadius, mBottomRadius;
	Vec3  mTopCenter, mBottomCenter;
	Vec3  mCenterOfMass = Vec3::sZero();
	float mCachedVolume = 0.0f;
	MassProperties mCachedMass;
};

// ---------------------------------------------------------------- Cylinder §9.1
class CylinderShape final : public ConvexShape
{
public:
	explicit CylinderShape(float inHalfHeight = 0.5f, float inRadius = 0.5f, float inConvexRadius = 0.05f, float inDensity = 1000.0f);

	float GetRadius() const { return mRadius; }
	float GetHalfHeight() const { return mHalfHeight; }

	Vec3  GetSupportUnscaled(const Vec3 &inDirection) const override
	{
		float r = mRadius - mConvexRadius, h = mHalfHeight - mConvexRadius;
		Vec3 radial(inDirection.x, 0.0f, inDirection.z);
		float len = radial.Length();
		Vec3 p = len > 1.0e-12f ? radial * (r / len) : Vec3::sZero();
		p.y = inDirection.y >= 0.0f ? h : -h;
		return p;
	}
	float GetConvexRadius() const override { return mConvexRadius; }
	void  GetSupportingFace(const Vec3 &inDirection, const Vec3 &inScale, SupportingFace &outFace) const override;

	AABox GetLocalBounds() const override { return AABox(Vec3(-mRadius, -mHalfHeight, -mRadius), Vec3(mRadius, mHalfHeight, mRadius)); }
	float GetInnerRadius() const override { return Min(mRadius, mHalfHeight); }
	float GetVolume() const override { return cPi * mRadius * mRadius * 2.0f * mHalfHeight; }
	MassProperties GetMassProperties() const override;
	Vec3  GetSurfaceNormal(const SubShapeID &, const Vec3 &inLocalPos) const override;
	bool  IsValidScale(const Vec3 &inScale) const override;
	Vec3  MakeScaleValid(const Vec3 &inScale) const override;
	bool  CastRay(const RayCast &inRay, const SubShapeIDCreator &inCreator, RayCastResult &ioHit) const override;
	void  CastRay(const RayCast &inRay, const RayCastSettings &inSettings, const SubShapeIDCreator &inCreator, CollisionCollector<RayCastResult> &ioCollector) const override;
	void  CollidePoint(const Vec3 &inPoint, const SubShapeIDCreator &inCreator, CollisionCollector<CollidePointResult> &ioCollector) const override;
	void  GetTrianglesForDebug(std::vector<Vec3> &outTriangles, const Vec3 &inScale) const override;
	void  SaveBinaryState(StreamOut &inStream) const override;
	uint64 GetContentHash() const override;

private:
	float mHalfHeight, mRadius, mConvexRadius;
};

// ---------------------------------------------------------------- TaperedCylinder §9.1
class TaperedCylinderShape final : public ConvexShape
{
public:
	TaperedCylinderShape(float inHalfHeight = 0.5f, float inTopRadius = 0.2f, float inBottomRadius = 0.5f, float inConvexRadius = 0.05f, float inDensity = 1000.0f);

	Vec3  GetSupportUnscaled(const Vec3 &inDirection) const override;
	float GetConvexRadius() const override { return mConvexRadius; }
	void  GetSupportingFace(const Vec3 &inDirection, const Vec3 &inScale, SupportingFace &outFace) const override;

	AABox GetLocalBounds() const override
	{
		float r = Max(mTopRadius, mBottomRadius);
		return AABox(Vec3(-r, -mHalfHeight, -r), Vec3(r, mHalfHeight, r));
	}
	float GetInnerRadius() const override { return Min(Min(mTopRadius, mBottomRadius), mHalfHeight); }
	Vec3  GetCenterOfMass() const override { return mCenterOfMass; }
	float GetVolume() const override
	{
		return cPi * (2.0f * mHalfHeight) / 3.0f * (mTopRadius * mTopRadius + mTopRadius * mBottomRadius + mBottomRadius * mBottomRadius);
	}
	MassProperties GetMassProperties() const override { return mCachedMass; }
	void  BuildMesh(std::vector<Vec3> &outVerts, std::vector<uint32> &outIndices) const;
	Vec3  GetSurfaceNormal(const SubShapeID &, const Vec3 &inLocalPos) const override;
	bool  IsValidScale(const Vec3 &inScale) const override;
	Vec3  MakeScaleValid(const Vec3 &inScale) const override;
	bool  CastRay(const RayCast &inRay, const SubShapeIDCreator &inCreator, RayCastResult &ioHit) const override;
	void  CastRay(const RayCast &inRay, const RayCastSettings &inSettings, const SubShapeIDCreator &inCreator, CollisionCollector<RayCastResult> &ioCollector) const override;
	void  CollidePoint(const Vec3 &inPoint, const SubShapeIDCreator &inCreator, CollisionCollector<CollidePointResult> &ioCollector) const override;
	void  GetTrianglesForDebug(std::vector<Vec3> &outTriangles, const Vec3 &inScale) const override;
	void  SaveBinaryState(StreamOut &inStream) const override;
	uint64 GetContentHash() const override;

private:
	float mHalfHeight, mTopRadius, mBottomRadius, mConvexRadius;
	Vec3  mCenterOfMass = Vec3::sZero();
	MassProperties mCachedMass;
};

// ---------------------------------------------------------------- Triangle §9.1
class TriangleShape final : public ConvexShape
{
public:
	TriangleShape(const Vec3 &inV1 = Vec3::sZero(), const Vec3 &inV2 = Vec3::sAxisX(), const Vec3 &inV3 = Vec3::sAxisZ(),
	              float inConvexRadius = 0.0f, float inDensity = 1000.0f);

	const Vec3 &GetVertex(uint i) const { return mV[i]; }

	Vec3  GetSupportUnscaled(const Vec3 &inDirection) const override
	{
		float d0 = mV[0].Dot(inDirection), d1 = mV[1].Dot(inDirection), d2 = mV[2].Dot(inDirection);
		return d0 >= d1 ? (d0 >= d2 ? mV[0] : mV[2]) : (d1 >= d2 ? mV[1] : mV[2]);
	}
	float GetConvexRadius() const override { return mConvexRadius; }
	void  GetSupportingFace(const Vec3 &inDirection, const Vec3 &inScale, SupportingFace &outFace) const override;
	const Polyhedron *GetPolyhedron() const override { return &mPolyhedron; }

	AABox GetLocalBounds() const override
	{
		AABox b; b.Encapsulate(mV[0]); b.Encapsulate(mV[1]); b.Encapsulate(mV[2]);
		b.ExpandBy(Vec3::sReplicate(mConvexRadius));
		return b;
	}
	float GetInnerRadius() const override { return mConvexRadius; }
	float GetVolume() const override { return 0.0f; }
	MassProperties GetMassProperties() const override;
	Vec3  GetSurfaceNormal(const SubShapeID &, const Vec3 &) const override { return mNormal; }
	bool  CastRay(const RayCast &inRay, const SubShapeIDCreator &inCreator, RayCastResult &ioHit) const override;
	void  CastRay(const RayCast &inRay, const RayCastSettings &inSettings, const SubShapeIDCreator &inCreator, CollisionCollector<RayCastResult> &ioCollector) const override;
	void  CollidePoint(const Vec3 &inPoint, const SubShapeIDCreator &inCreator, CollisionCollector<CollidePointResult> &ioCollector) const override;
	void  GetTrianglesForDebug(std::vector<Vec3> &outTriangles, const Vec3 &inScale) const override;
	void  SaveBinaryState(StreamOut &inStream) const override;
	uint64 GetContentHash() const override;

	// Active-Edge-Flags (§14.3) — Bit 0..2 fuer die drei Kanten
	uint8 mActiveEdges = 0b111;

private:
	void BuildPolyhedron();
	Vec3       mV[3];
	Vec3       mNormal;
	float      mConvexRadius;
	Polyhedron mPolyhedron;
};

} // namespace Talos
