// Tal/Collision/Shape/HeightFieldShape.h — §9.3: regelmaessiges Grid, quantisierte
// Samples, Bloecke, Loecher, Material pro Quad, Laufzeit-Editierung
#pragma once
#include "MeshShape.h"

namespace Talos {

class HeightFieldShape final : public Shape
{
public:
	HeightFieldShape() : Shape(EShapeType::HeightField, EShapeSubType::HeightField) {}

	static constexpr float cNoCollisionValue = 3.402823466e+38f;   // Loch

	static Result<Ref<HeightFieldShape>> sCreate(const std::vector<float> &inHeightSamples, uint inSampleCount,
	                                             const Vec3 &inOffset = Vec3::sZero(), const Vec3 &inScale = Vec3::sOne());

	uint  GetSampleCount() const { return mSampleCount; }
	float GetHeight(uint inX, uint inZ) const;
	bool  IsHole(uint inX, uint inZ) const;
	Vec3  GetPosition(uint inX, uint inZ) const;
	// Laufzeit-Editierung (§9.3)
	void  SetHeights(uint inX, uint inZ, uint inSizeX, uint inSizeZ, const float *inHeights);
	void  CollectTriangles(const AABox &inBox, std::vector<TriangleHit> &outTriangles) const;

	AABox GetLocalBounds() const override { return mLocalBounds; }
	float GetInnerRadius() const override { return 0.0f; }
	float GetVolume() const override { return 0.0f; }
	MassProperties GetMassProperties() const override;
	uint  GetSubShapeIDBitsRecursive() const override { return BitsNeeded(Max<uint32>(1, mSampleCount * mSampleCount * 2)); }
	const PhysicsMaterial *GetMaterial(const SubShapeID &inSubShapeID) const override;
	Vec3  GetSurfaceNormal(const SubShapeID &inSubShapeID, const Vec3 &inLocalSurfacePosition) const override;
	bool  CastRay(const RayCast &inRay, const SubShapeIDCreator &inCreator, RayCastResult &ioHit) const override;
	void  CastRay(const RayCast &inRay, const RayCastSettings &inSettings, const SubShapeIDCreator &inCreator, CollisionCollector<RayCastResult> &ioCollector) const override;
	void  CollidePoint(const Vec3 &, const SubShapeIDCreator &, CollisionCollector<CollidePointResult> &) const override {}
	void  GetTrianglesForDebug(std::vector<Vec3> &outTriangles, const Vec3 &inScale) const override;
	void  SaveBinaryState(StreamOut &inStream) const override;
	uint64 GetContentHash() const override;
	ShapeStats GetStats() const override;

	std::vector<uint16> mMaterialPerQuad;
	std::vector<Ref<PhysicsMaterial>> mMaterials;

	// §12.3 Cache-Pfad: kompilierter Zustand (Samples + Bounds, ohne Neuberechnung)
	void  SaveCompiledState(StreamOut &inStream) const;
	static Result<Ref<HeightFieldShape>> sRestoreCompiledState(StreamIn &inStream, uint32 inVersion);

private:
	void RecalculateBounds();
	std::vector<float> mHeights;
	uint   mSampleCount = 0;
	Vec3   mOffset = Vec3::sZero();
	Vec3   mScale = Vec3::sOne();
	AABox  mLocalBounds;
};

} // namespace Talos
