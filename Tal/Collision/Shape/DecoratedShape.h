// Tal/Collision/Shape/DecoratedShape.h — §9.2 Dekoratoren
#pragma once
#include "Shape.h"

namespace Talos {

class DecoratedShape : public Shape
{
public:
	DecoratedShape(EShapeSubType inSubType, const Shape *inInner)
		: Shape(EShapeType::Decorated, inSubType), mInnerShape(const_cast<Shape *>(inInner)) {}
	const Shape *GetInnerShape() const { return mInnerShape.GetPtr(); }
	uint GetSubShapeIDBitsRecursive() const override { return mInnerShape->GetSubShapeIDBitsRecursive(); }
	const PhysicsMaterial *GetMaterial(const SubShapeID &inID) const override { return mInnerShape->GetMaterial(inID); }
protected:
	Ref<Shape> mInnerShape;
};

// Offset-Dekorator, konvexitaetserhaltend
class RotatedTranslatedShape final : public DecoratedShape
{
public:
	RotatedTranslatedShape(const Vec3 &inPosition, const Quat &inRotation, const Shape *inInner)
		: DecoratedShape(EShapeSubType::RotatedTranslated, inInner), mPosition(inPosition), mRotation(inRotation.Normalized()) {}

	const Vec3 &GetPosition() const { return mPosition; }
	const Quat &GetRotation() const { return mRotation; }
	Mat44 GetLocalTransform() const { return Mat44::sRotationTranslation(mRotation, mPosition); }

	Vec3  GetCenterOfMass() const override { return mPosition + mRotation * mInnerShape->GetCenterOfMass(); }
	AABox GetLocalBounds() const override { return mInnerShape->GetLocalBounds().Transformed(GetLocalTransform()); }
	float GetInnerRadius() const override { return mInnerShape->GetInnerRadius(); }
	float GetVolume() const override { return mInnerShape->GetVolume(); }
	MassProperties GetMassProperties() const override
	{
		MassProperties mp = mInnerShape->GetMassProperties();
		mp.Rotate(Mat44::sRotation(mRotation));
		return mp;
	}
	Vec3 GetSurfaceNormal(const SubShapeID &inID, const Vec3 &inPos) const override
	{
		return mRotation * mInnerShape->GetSurfaceNormal(inID, mRotation.InverseRotate(inPos - mPosition));
	}
	bool CastRay(const RayCast &inRay, const SubShapeIDCreator &inCreator, RayCastResult &ioHit) const override
	{
		RayCast local(mRotation.InverseRotate(inRay.mOrigin - mPosition), mRotation.InverseRotate(inRay.mDirection));
		return mInnerShape->CastRay(local, inCreator, ioHit);
	}
	void CastRay(const RayCast &inRay, const RayCastSettings &inSettings, const SubShapeIDCreator &inCreator, CollisionCollector<RayCastResult> &ioCollector) const override
	{
		RayCast local(mRotation.InverseRotate(inRay.mOrigin - mPosition), mRotation.InverseRotate(inRay.mDirection));
		mInnerShape->CastRay(local, inSettings, inCreator, ioCollector);
	}
	void CollidePoint(const Vec3 &inPoint, const SubShapeIDCreator &inCreator, CollisionCollector<CollidePointResult> &ioCollector) const override
	{
		mInnerShape->CollidePoint(mRotation.InverseRotate(inPoint - mPosition), inCreator, ioCollector);
	}
	void GetTrianglesForDebug(std::vector<Vec3> &outTriangles, const Vec3 &inScale) const override
	{
		std::vector<Vec3> tris;
		mInnerShape->GetTrianglesForDebug(tris, Vec3::sOne());
		Mat44 t = GetLocalTransform();
		for (const Vec3 &v : tris) outTriangles.push_back((t * v) * inScale);
	}
	uint64 GetContentHash() const override
	{
		uint64 h = Shape::GetContentHash();
		h = HashCombine(h, mInnerShape->GetContentHash());
		h = HashFloat(mPosition.x, h); h = HashFloat(mPosition.y, h); h = HashFloat(mPosition.z, h);
		h = HashFloat(mRotation.x, h); h = HashFloat(mRotation.w, h);
		return h;
	}
private:
	Vec3 mPosition;
	Quat mRotation;
};

// Nicht-uniforme Skalierung als Dekorator. MUSS validieren (§9.2).
class ScaledShape final : public DecoratedShape
{
public:
	ScaledShape(const Shape *inInner, const Vec3 &inScale)
		: DecoratedShape(EShapeSubType::Scaled, inInner), mScale(inScale) {}

	const Vec3 &GetScale() const { return mScale; }

	Vec3  GetCenterOfMass() const override { return mInnerShape->GetCenterOfMass() * mScale; }
	AABox GetLocalBounds() const override { return mInnerShape->GetLocalBounds().Scaled(mScale); }
	float GetInnerRadius() const override { return mInnerShape->GetInnerRadius() * mScale.Abs3().ReduceMin(); }
	float GetVolume() const override { return mInnerShape->GetVolume() * Abs(mScale.x * mScale.y * mScale.z); }
	MassProperties GetMassProperties() const override
	{
		MassProperties mp = mInnerShape->GetMassProperties();
		mp.Scale(mScale);
		return mp;
	}
	// §9.2: negative Scale = Spiegelung -> Winding kippt
	bool IsValidScale(const Vec3 &inScale) const override { return mInnerShape->IsValidScale(inScale * mScale); }
	Vec3 MakeScaleValid(const Vec3 &inScale) const override { return mInnerShape->MakeScaleValid(inScale * mScale) / mScale; }
	bool IsInsideOut() const { return mScale.x * mScale.y * mScale.z < 0.0f; }

	Vec3 GetSurfaceNormal(const SubShapeID &inID, const Vec3 &inPos) const override
	{
		Vec3 n = mInnerShape->GetSurfaceNormal(inID, inPos / mScale);
		return (n / mScale).NormalizedOr(Vec3::sAxisY());
	}
	bool CastRay(const RayCast &inRay, const SubShapeIDCreator &inCreator, RayCastResult &ioHit) const override
	{
		RayCast local(inRay.mOrigin / mScale, inRay.mDirection / mScale);
		return mInnerShape->CastRay(local, inCreator, ioHit);
	}
	void CastRay(const RayCast &inRay, const RayCastSettings &inSettings, const SubShapeIDCreator &inCreator, CollisionCollector<RayCastResult> &ioCollector) const override
	{
		RayCast local(inRay.mOrigin / mScale, inRay.mDirection / mScale);
		mInnerShape->CastRay(local, inSettings, inCreator, ioCollector);
	}
	void CollidePoint(const Vec3 &inPoint, const SubShapeIDCreator &inCreator, CollisionCollector<CollidePointResult> &ioCollector) const override
	{
		mInnerShape->CollidePoint(inPoint / mScale, inCreator, ioCollector);
	}
	void GetTrianglesForDebug(std::vector<Vec3> &outTriangles, const Vec3 &inScale) const override
	{
		mInnerShape->GetTrianglesForDebug(outTriangles, inScale * mScale);
	}
	uint64 GetContentHash() const override
	{
		uint64 h = Shape::GetContentHash();
		h = HashCombine(h, mInnerShape->GetContentHash());
		h = HashFloat(mScale.x, h); h = HashFloat(mScale.y, h); h = HashFloat(mScale.z, h);
		return h;
	}
private:
	Vec3 mScale;
};

// Verschiebt den COM ohne Geometrieaenderung. Fahrzeuge brauchen das (§9.2).
class OffsetCenterOfMassShape final : public DecoratedShape
{
public:
	OffsetCenterOfMassShape(const Vec3 &inOffset, const Shape *inInner)
		: DecoratedShape(EShapeSubType::OffsetCenterOfMass, inInner), mOffset(inOffset) {}

	const Vec3 &GetOffset() const { return mOffset; }
	Vec3  GetCenterOfMass() const override { return mInnerShape->GetCenterOfMass() + mOffset; }
	AABox GetLocalBounds() const override { return mInnerShape->GetLocalBounds(); }
	float GetInnerRadius() const override { return mInnerShape->GetInnerRadius(); }
	float GetVolume() const override { return mInnerShape->GetVolume(); }
	MassProperties GetMassProperties() const override { return mInnerShape->GetMassProperties(); }
	Vec3  GetSurfaceNormal(const SubShapeID &inID, const Vec3 &inPos) const override { return mInnerShape->GetSurfaceNormal(inID, inPos); }
	bool  CastRay(const RayCast &inRay, const SubShapeIDCreator &inCreator, RayCastResult &ioHit) const override { return mInnerShape->CastRay(inRay, inCreator, ioHit); }
	void  CastRay(const RayCast &inRay, const RayCastSettings &inSettings, const SubShapeIDCreator &inCreator, CollisionCollector<RayCastResult> &ioCollector) const override { mInnerShape->CastRay(inRay, inSettings, inCreator, ioCollector); }
	void  CollidePoint(const Vec3 &inPoint, const SubShapeIDCreator &inCreator, CollisionCollector<CollidePointResult> &ioCollector) const override { mInnerShape->CollidePoint(inPoint, inCreator, ioCollector); }
	void  GetTrianglesForDebug(std::vector<Vec3> &outTriangles, const Vec3 &inScale) const override { mInnerShape->GetTrianglesForDebug(outTriangles, inScale); }
	uint64 GetContentHash() const override
	{
		uint64 h = Shape::GetContentHash();
		h = HashCombine(h, mInnerShape->GetContentHash());
		h = HashFloat(mOffset.x, h); h = HashFloat(mOffset.y, h); h = HashFloat(mOffset.z, h);
		return h;
	}
private:
	Vec3 mOffset;
};

} // namespace Talos
