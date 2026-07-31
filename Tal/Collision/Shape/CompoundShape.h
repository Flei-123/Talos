// Tal/Collision/Shape/CompoundShape.h — §9.2 Komposition
#pragma once
#include "Shape.h"

namespace Talos {

class CompoundShape : public Shape
{
public:
	struct SubShape
	{
		Ref<Shape> mShape;
		Vec3   mPosition = Vec3::sZero();
		Quat   mRotation = Quat::sIdentity();
		uint32 mUserData = 0;
		Mat44 GetLocalTransform() const { return Mat44::sRotationTranslation(mRotation, mPosition); }
	};

	CompoundShape(EShapeSubType inSubType) : Shape(EShapeType::Compound, inSubType) {}

	uint GetNumSubShapes() const { return (uint)mSubShapes.size(); }
	const SubShape &GetSubShape(uint inIndex) const { return mSubShapes[inIndex]; }
	const std::vector<SubShape> &GetSubShapes() const { return mSubShapes; }

	Vec3  GetCenterOfMass() const override { return mCenterOfMass; }
	AABox GetLocalBounds() const override { return mLocalBounds; }
	float GetInnerRadius() const override { return mInnerRadius; }
	float GetVolume() const override;
	MassProperties GetMassProperties() const override;
	uint  GetSubShapeIDBitsRecursive() const override;
	const PhysicsMaterial *GetMaterial(const SubShapeID &inSubShapeID) const override;
	Vec3  GetSurfaceNormal(const SubShapeID &inSubShapeID, const Vec3 &inLocalSurfacePosition) const override;
	bool  CastRay(const RayCast &inRay, const SubShapeIDCreator &inCreator, RayCastResult &ioHit) const override;
	void  CastRay(const RayCast &inRay, const RayCastSettings &inSettings, const SubShapeIDCreator &inCreator, CollisionCollector<RayCastResult> &ioCollector) const override;
	void  CollidePoint(const Vec3 &inPoint, const SubShapeIDCreator &inCreator, CollisionCollector<CollidePointResult> &ioCollector) const override;
	void  GetTrianglesForDebug(std::vector<Vec3> &outTriangles, const Vec3 &inScale) const override;
	void  SaveBinaryState(StreamOut &inStream) const override;
	uint64 GetContentHash() const override;
	ShapeStats GetStats() const override;
	bool  IsValidScale(const Vec3 &inScale) const override;

	// §9.2 SubShapeID: Bit-Pfad, kein Index. Zerlegt eine ID in Sub-Shape + Rest.
	uint32 DecodeSubShapeIndex(const SubShapeID &inID, SubShapeID &outRemainder) const
	{
		return inID.PopID(GetLocalSubShapeIDBits(), outRemainder);
	}
	uint GetLocalSubShapeIDBits() const { return BitsNeeded(Max<uint32>(1, (uint32)mSubShapes.size())); }

protected:
	void CalculateDerived();

	std::vector<SubShape> mSubShapes;
	Vec3           mCenterOfMass = Vec3::sZero();
	AABox          mLocalBounds;
	float          mInnerRadius = 0.0f;
	MassProperties mMassProperties;
	float          mVolume = 0.0f;
};

// §9.2: Unveraenderliche Sub-Shape-Liste mit internem AABB-Tree
class StaticCompoundShape final : public CompoundShape
{
public:
	StaticCompoundShape() : CompoundShape(EShapeSubType::StaticCompound) {}
	static Result<Ref<StaticCompoundShape>> sCreate(const std::vector<SubShape> &inSubShapes);
	static constexpr uint cMaxSubShapes = 65536;   // typisches Limit 2^16
};

// §9.2: Add/Remove/Modify zur Laufzeit, flache Liste, COM-Nachfuehrung. Basis fuer §16.1
class MutableCompoundShape final : public CompoundShape
{
public:
	MutableCompoundShape() : CompoundShape(EShapeSubType::MutableCompound) {}
	uint AddShape(const Vec3 &inPosition, const Quat &inRotation, const Shape *inShape, uint32 inUserData = 0);
	void RemoveShape(uint inIndex);
	void ModifyShape(uint inIndex, const Vec3 &inPosition, const Quat &inRotation);
	void ModifyShape(uint inIndex, const Vec3 &inPosition, const Quat &inRotation, const Shape *inShape);
	void AdjustCenterOfMass() { CalculateDerived(); }
	// §16.1 Compound-Merge: mehrere Compounds zu einem verschmelzen
	static Ref<MutableCompoundShape> sMerge(const std::vector<const CompoundShape *> &inShapes,
	                                        const std::vector<Mat44> &inTransforms);
};

} // namespace Talos
