#include "CompoundShape.h"
#include <algorithm>

namespace Talos {

void CompoundShape::CalculateDerived()
{
	mLocalBounds = AABox();
	mVolume = 0.0f;
	float total_mass = 0.0f;
	Vec3 weighted = Vec3::sZero();
	for (const SubShape &s : mSubShapes)
	{
		mLocalBounds.Encapsulate(s.mShape->GetLocalBounds().Transformed(s.GetLocalTransform()));
		mVolume += s.mShape->GetVolume();
		MassProperties mp = s.mShape->GetMassProperties();
		Vec3 com = s.mPosition + s.mRotation * s.mShape->GetCenterOfMass();
		total_mass += mp.mMass;
		weighted += com * mp.mMass;
	}
	mCenterOfMass = total_mass > 0.0f ? weighted / total_mass : mLocalBounds.GetCenter();
	if (mSubShapes.empty()) { mLocalBounds = AABox(Vec3::sZero(), Vec3::sZero()); mCenterOfMass = Vec3::sZero(); }

	// Steiner-Kombination um den gemeinsamen COM (§18 S10)
	MassProperties total;
	total.mMass = 0.0f;
	total.mInertia = Mat44::sZero();
	total.mInertia.mCol[3] = Vec4(0,0,0,1);
	for (const SubShape &s : mSubShapes)
	{
		MassProperties mp = s.mShape->GetMassProperties();
		if (mp.mMass <= 0.0f) continue;
		mp.Rotate(Mat44::sRotation(s.mRotation));
		Vec3 com = s.mPosition + s.mRotation * s.mShape->GetCenterOfMass();
		mp.Translate(com - mCenterOfMass);
		total.Add(mp);
	}
	mMassProperties = total;

	float inner = 1.0e30f;
	for (const SubShape &s : mSubShapes) inner = Min(inner, s.mShape->GetInnerRadius());
	mInnerRadius = mSubShapes.empty() ? 0.0f : inner;
}

float CompoundShape::GetVolume() const { return mVolume; }
MassProperties CompoundShape::GetMassProperties() const { return mMassProperties; }
uint CompoundShape::GetSubShapeIDBitsRecursive() const
{
	uint max_child = 0;
	for (const SubShape &s : mSubShapes) max_child = Max(max_child, s.mShape->GetSubShapeIDBitsRecursive());
	return GetLocalSubShapeIDBits() + max_child;
}
bool CompoundShape::IsValidScale(const Vec3 &inScale) const
{
	if (!Shape::IsValidScale(inScale)) return false;
	for (const SubShape &s : mSubShapes)
	{
		// Rotierte Sub-Shapes vertragen nur uniforme Skalierung (§9.2)
		if (!(s.mRotation == Quat::sIdentity()))
		{
			Vec3 a = inScale.Abs3();
			if (Abs(a.x - a.y) > 1.0e-5f * a.x || Abs(a.x - a.z) > 1.0e-5f * a.x) return false;
		}
		if (!s.mShape->IsValidScale(inScale)) return false;
	}
	return true;
}
const PhysicsMaterial *CompoundShape::GetMaterial(const SubShapeID &inSubShapeID) const
{
	SubShapeID rest;
	uint32 idx = DecodeSubShapeIndex(inSubShapeID, rest);
	if (idx >= mSubShapes.size()) return PhysicsMaterial::sDefault();
	return mSubShapes[idx].mShape->GetMaterial(rest);
}
Vec3 CompoundShape::GetSurfaceNormal(const SubShapeID &inSubShapeID, const Vec3 &inLocalPos) const
{
	SubShapeID rest;
	uint32 idx = DecodeSubShapeIndex(inSubShapeID, rest);
	if (idx >= mSubShapes.size()) return Vec3::sAxisY();
	const SubShape &s = mSubShapes[idx];
	Vec3 local = s.mRotation.InverseRotate(inLocalPos - s.mPosition);
	return s.mRotation * s.mShape->GetSurfaceNormal(rest, local);
}
bool CompoundShape::CastRay(const RayCast &inRay, const SubShapeIDCreator &inCreator, RayCastResult &ioHit) const
{
	bool hit = false;
	uint bits = GetLocalSubShapeIDBits();
	for (uint i = 0; i < mSubShapes.size(); ++i)
	{
		const SubShape &s = mSubShapes[i];
		RayCast local(s.mRotation.InverseRotate(inRay.mOrigin - s.mPosition), s.mRotation.InverseRotate(inRay.mDirection));
		if (s.mShape->CastRay(local, inCreator.PushID(i, bits), ioHit)) hit = true;
	}
	return hit;
}
void CompoundShape::CastRay(const RayCast &inRay, const RayCastSettings &inSettings, const SubShapeIDCreator &inCreator, CollisionCollector<RayCastResult> &ioCollector) const
{
	uint bits = GetLocalSubShapeIDBits();
	for (uint i = 0; i < mSubShapes.size(); ++i)
	{
		const SubShape &s = mSubShapes[i];
		RayCast local(s.mRotation.InverseRotate(inRay.mOrigin - s.mPosition), s.mRotation.InverseRotate(inRay.mDirection));
		s.mShape->CastRay(local, inSettings, inCreator.PushID(i, bits), ioCollector);
	}
}
void CompoundShape::CollidePoint(const Vec3 &inPoint, const SubShapeIDCreator &inCreator, CollisionCollector<CollidePointResult> &ioCollector) const
{
	uint bits = GetLocalSubShapeIDBits();
	for (uint i = 0; i < mSubShapes.size(); ++i)
	{
		const SubShape &s = mSubShapes[i];
		s.mShape->CollidePoint(s.mRotation.InverseRotate(inPoint - s.mPosition), inCreator.PushID(i, bits), ioCollector);
	}
}
void CompoundShape::GetTrianglesForDebug(std::vector<Vec3> &outTriangles, const Vec3 &inScale) const
{
	for (const SubShape &s : mSubShapes)
	{
		std::vector<Vec3> tris;
		s.mShape->GetTrianglesForDebug(tris, Vec3::sOne());
		Mat44 t = s.GetLocalTransform();
		for (const Vec3 &v : tris) outTriangles.push_back((t * v) * inScale);
	}
}
void CompoundShape::SaveBinaryState(StreamOut &inStream) const
{
	Shape::SaveBinaryState(inStream);
	uint32 n = (uint32)mSubShapes.size();
	inStream.Write(n);
	for (const SubShape &s : mSubShapes)
	{
		inStream.Write(s.mPosition); inStream.Write(s.mRotation); inStream.Write(s.mUserData);
		s.mShape->SaveBinaryState(inStream);
	}
}
uint64 CompoundShape::GetContentHash() const
{
	uint64 h = Shape::GetContentHash();
	for (const SubShape &s : mSubShapes)
	{
		h = HashCombine(h, s.mShape->GetContentHash());
		h = HashFloat(s.mPosition.x, h); h = HashFloat(s.mPosition.y, h); h = HashFloat(s.mPosition.z, h);
		h = HashFloat(s.mRotation.x, h); h = HashFloat(s.mRotation.y, h);
		h = HashFloat(s.mRotation.z, h); h = HashFloat(s.mRotation.w, h);
	}
	return h;
}
ShapeStats CompoundShape::GetStats() const
{
	ShapeStats s;
	s.mSizeBytes = sizeof(*this) + mSubShapes.size() * sizeof(SubShape);
	s.mNumShapes = 1;
	for (const SubShape &sub : mSubShapes)
	{
		ShapeStats cs = sub.mShape->GetStats();
		s.mSizeBytes += cs.mSizeBytes; s.mNumTriangles += cs.mNumTriangles; s.mNumShapes += cs.mNumShapes;
	}
	return s;
}

Result<Ref<StaticCompoundShape>> StaticCompoundShape::sCreate(const std::vector<SubShape> &inSubShapes)
{
	using R = Result<Ref<StaticCompoundShape>>;
	if (inSubShapes.size() < 1) return R::Fail(EError::InvalidArgument, "Compound braucht mindestens ein Sub-Shape");
	if (inSubShapes.size() > cMaxSubShapes) return R::Fail(EError::TooManyPoints, "mehr als 2^16 Sub-Shapes");
	for (const SubShape &s : inSubShapes)
		if (s.mShape.GetPtr() == nullptr) return R::Fail(EError::InvalidArgument, "Sub-Shape ist null");
	Ref<StaticCompoundShape> shape = new StaticCompoundShape();
	shape->mSubShapes = inSubShapes;
	for (SubShape &s : shape->mSubShapes) s.mRotation = s.mRotation.Normalized();
	shape->CalculateDerived();
	return R(shape);
}

uint MutableCompoundShape::AddShape(const Vec3 &inPosition, const Quat &inRotation, const Shape *inShape, uint32 inUserData)
{
	SubShape s;
	s.mShape = const_cast<Shape *>(inShape);
	s.mPosition = inPosition;
	s.mRotation = inRotation.Normalized();
	s.mUserData = inUserData;
	mSubShapes.push_back(s);
	CalculateDerived();
	return (uint)mSubShapes.size() - 1;
}
void MutableCompoundShape::RemoveShape(uint inIndex)
{
	if (inIndex >= mSubShapes.size()) return;
	mSubShapes.erase(mSubShapes.begin() + inIndex);
	CalculateDerived();
}
void MutableCompoundShape::ModifyShape(uint inIndex, const Vec3 &inPosition, const Quat &inRotation)
{
	if (inIndex >= mSubShapes.size()) return;
	mSubShapes[inIndex].mPosition = inPosition;
	mSubShapes[inIndex].mRotation = inRotation.Normalized();
	CalculateDerived();
}
void MutableCompoundShape::ModifyShape(uint inIndex, const Vec3 &inPosition, const Quat &inRotation, const Shape *inShape)
{
	if (inIndex >= mSubShapes.size()) return;
	mSubShapes[inIndex].mShape = const_cast<Shape *>(inShape);
	ModifyShape(inIndex, inPosition, inRotation);
}
Ref<MutableCompoundShape> MutableCompoundShape::sMerge(const std::vector<const CompoundShape *> &inShapes, const std::vector<Mat44> &inTransforms)
{
	Ref<MutableCompoundShape> r = new MutableCompoundShape();
	for (uint i = 0; i < inShapes.size(); ++i)
	{
		const Mat44 &t = i < inTransforms.size() ? inTransforms[i] : Mat44::sIdentity();
		Quat q = t.GetQuaternion();
		for (const SubShape &s : inShapes[i]->GetSubShapes())
		{
			SubShape ns = s;
			ns.mPosition = t * s.mPosition;
			ns.mRotation = (q * s.mRotation).Normalized();
			r->mSubShapes.push_back(ns);
		}
	}
	r->CalculateDerived();
	return r;
}

} // namespace Talos
