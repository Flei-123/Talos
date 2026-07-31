// Tal/Collision/Shape/MeshShape.h — §9.3: Triangle Soup + komprimiertes BVH.
// Nur statisch/kinematisch. Braucht Active-Edge-Flags (§14.3), sonst Ghost-Collisions.
#pragma once
#include "Shape.h"

namespace Talos {

struct TriangleHit
{
	Vec3   mV[3];
	uint32 mTriangleIndex = 0;
	uint8  mActiveEdges = 0b111;
	uint16 mMaterialIndex = 0;
};

struct IndexedTriangle
{
	uint32 mIdx[3];
	uint16 mMaterialIndex = 0;
};

class MeshShape final : public Shape
{
public:
	MeshShape() : Shape(EShapeType::Mesh, EShapeSubType::Mesh) {}

	// §14.3: baut BVH, Active-Edges und prueft auf degenerierte Dreiecke
	static Result<Ref<MeshShape>> sCreate(const std::vector<Vec3> &inVertices, const std::vector<IndexedTriangle> &inTriangles,
	                                      const std::vector<Ref<PhysicsMaterial>> &inMaterials = {});

	uint GetNumTriangles() const { return (uint)mTriangles.size(); }
	void CollectTriangles(const AABox &inBox, std::vector<TriangleHit> &outTriangles) const;

	AABox GetLocalBounds() const override { return mLocalBounds; }
	float GetInnerRadius() const override { return 0.0f; }
	float GetVolume() const override { return 0.0f; }
	MassProperties GetMassProperties() const override;
	uint  GetSubShapeIDBitsRecursive() const override { return BitsNeeded(Max<uint32>(1, (uint32)mTriangles.size())); }
	const PhysicsMaterial *GetMaterial(const SubShapeID &inSubShapeID) const override;
	Vec3  GetSurfaceNormal(const SubShapeID &inSubShapeID, const Vec3 &inLocalSurfacePosition) const override;
	bool  CastRay(const RayCast &inRay, const SubShapeIDCreator &inCreator, RayCastResult &ioHit) const override;
	void  CastRay(const RayCast &inRay, const RayCastSettings &inSettings, const SubShapeIDCreator &inCreator, CollisionCollector<RayCastResult> &ioCollector) const override;
	void  CollidePoint(const Vec3 &, const SubShapeIDCreator &, CollisionCollector<CollidePointResult> &) const override {}
	void  GetTrianglesForDebug(std::vector<Vec3> &outTriangles, const Vec3 &inScale) const override;
	void  GetActiveEdgesForDebug(std::vector<Vec3> &outLines, const Vec3 &inScale) const override;
	void  SaveBinaryState(StreamOut &inStream) const override;
	// §12.3 Cache-Pfad: KOMPILIERTER Zustand (BVH, Reihenfolge, Active-Edges).
	// Genau hier lohnt sich der Cache — der Bake kostet den BVH-Bau.
	void  SaveCompiledState(StreamOut &inStream) const;
	static Result<Ref<MeshShape>> sRestoreCompiledState(StreamIn &inStream, uint32 inVersion);
	uint64 GetContentHash() const override;
	ShapeStats GetStats() const override;

	// §14.3 Statistik der Aufbereitung
	struct BuildStats { uint mNumDegenerate = 0; uint mNumWelded = 0; uint mNumActiveEdges = 0; uint mNumInternalEdges = 0; };
	const BuildStats &GetBuildStats() const { return mBuildStats; }

private:
	// Quantisiertes BVH: 4-wide, Bounds als 16-bit-Offsets zur Node-Box (§9.3)
	struct BVHNode
	{
		AABox  mBounds[4];
		uint32 mChild[4] = { 0xffffffffu, 0xffffffffu, 0xffffffffu, 0xffffffffu };
		uint16 mTriBegin[4] = { 0,0,0,0 };
		uint16 mTriCount[4] = { 0,0,0,0 };
	};
	uint32 BuildBVH(uint32 inBegin, uint32 inEnd);
	void   ComputeActiveEdges();

	std::vector<Vec3>            mVertices;
	std::vector<IndexedTriangle> mTriangles;
	std::vector<uint8>           mActiveEdges;
	std::vector<uint32>          mOrder;
	std::vector<BVHNode>         mNodes;
	std::vector<Ref<PhysicsMaterial>> mMaterials;
	uint32                       mRoot = 0xffffffffu;
	AABox                        mLocalBounds;
	BuildStats                   mBuildStats;
	static constexpr uint32 cLeafBit = 0x80000000u;
	static constexpr uint32 cEmpty = 0xffffffffu;
	static constexpr uint   cMaxTrianglesPerLeaf = 8;
};

} // namespace Talos
