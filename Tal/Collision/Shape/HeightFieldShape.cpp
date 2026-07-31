#include "HeightFieldShape.h"
#include <algorithm>

namespace Talos {

Result<Ref<HeightFieldShape>> HeightFieldShape::sCreate(const std::vector<float> &inHeightSamples, uint inSampleCount,
                                                        const Vec3 &inOffset, const Vec3 &inScale)
{
	using R = Result<Ref<HeightFieldShape>>;
	if (inSampleCount < 2) return R::Fail(EError::InvalidArgument, "HeightField braucht mindestens 2x2 Samples");
	if (inHeightSamples.size() < (size_t)inSampleCount * inSampleCount) return R::Fail(EError::InvalidArgument, "zu wenige Samples");
	if (inScale.x == 0.0f || inScale.y == 0.0f || inScale.z == 0.0f) return R::Fail(EError::InvalidArgument, "Scale mit 0");
	Ref<HeightFieldShape> h = new HeightFieldShape();
	h->mHeights.assign(inHeightSamples.begin(), inHeightSamples.begin() + (size_t)inSampleCount * inSampleCount);
	h->mSampleCount = inSampleCount;
	h->mOffset = inOffset;
	h->mScale = inScale;
	h->RecalculateBounds();
	return R(h);
}

void HeightFieldShape::RecalculateBounds()
{
	mLocalBounds = AABox();
	for (uint z = 0; z < mSampleCount; ++z)
		for (uint x = 0; x < mSampleCount; ++x)
			if (!IsHole(x, z)) mLocalBounds.Encapsulate(GetPosition(x, z));
	if (!mLocalBounds.IsValid()) mLocalBounds = AABox(mOffset, mOffset);
}
float HeightFieldShape::GetHeight(uint inX, uint inZ) const
{
	if (inX >= mSampleCount || inZ >= mSampleCount) return cNoCollisionValue;
	return mHeights[(size_t)inZ * mSampleCount + inX];
}
bool HeightFieldShape::IsHole(uint inX, uint inZ) const { return GetHeight(inX, inZ) >= cNoCollisionValue; }
Vec3 HeightFieldShape::GetPosition(uint inX, uint inZ) const
{
	return mOffset + Vec3((float)inX * mScale.x, GetHeight(inX, inZ) * mScale.y, (float)inZ * mScale.z);
}
void HeightFieldShape::SetHeights(uint inX, uint inZ, uint inSizeX, uint inSizeZ, const float *inHeights)
{
	for (uint z = 0; z < inSizeZ; ++z)
		for (uint x = 0; x < inSizeX; ++x)
		{
			uint gx = inX + x, gz = inZ + z;
			if (gx < mSampleCount && gz < mSampleCount) mHeights[(size_t)gz * mSampleCount + gx] = inHeights[z * inSizeX + x];
		}
	RecalculateBounds();
}
void HeightFieldShape::CollectTriangles(const AABox &inBox, std::vector<TriangleHit> &outTriangles) const
{
	if (mSampleCount < 2) return;
	// Direkter Grid-Zugriff statt BVH-Traversal
	float inv_x = 1.0f / mScale.x, inv_z = 1.0f / mScale.z;
	int x0 = (int)Floor((inBox.mMin.x - mOffset.x) * inv_x) - 1;
	int x1 = (int)Ceil((inBox.mMax.x - mOffset.x) * inv_x) + 1;
	int z0 = (int)Floor((inBox.mMin.z - mOffset.z) * inv_z) - 1;
	int z1 = (int)Ceil((inBox.mMax.z - mOffset.z) * inv_z) + 1;
	x0 = Max(0, x0); z0 = Max(0, z0);
	x1 = Min((int)mSampleCount - 1, x1); z1 = Min((int)mSampleCount - 1, z1);
	for (int z = z0; z < z1; ++z)
		for (int x = x0; x < x1; ++x)
		{
			if (IsHole(x, z) || IsHole(x + 1, z) || IsHole(x, z + 1) || IsHole(x + 1, z + 1)) continue;
			Vec3 v00 = GetPosition(x, z), v10 = GetPosition(x + 1, z), v01 = GetPosition(x, z + 1), v11 = GetPosition(x + 1, z + 1);
			uint32 quad = (uint32)(z * (int)mSampleCount + x);
			uint16 mat = quad < mMaterialPerQuad.size() ? mMaterialPerQuad[quad] : 0;
			TriangleHit a; a.mV[0] = v00; a.mV[1] = v01; a.mV[2] = v10; a.mTriangleIndex = quad * 2; a.mMaterialIndex = mat;
			TriangleHit b; b.mV[0] = v10; b.mV[1] = v01; b.mV[2] = v11; b.mTriangleIndex = quad * 2 + 1; b.mMaterialIndex = mat;
			// §14.3: die Diagonale zwischen den beiden Dreiecken ist eine interne Kante
			a.mActiveEdges = 0b101; b.mActiveEdges = 0b110;
			AABox ab; ab.Encapsulate(a.mV[0]); ab.Encapsulate(a.mV[1]); ab.Encapsulate(a.mV[2]);
			AABox bb; bb.Encapsulate(b.mV[0]); bb.Encapsulate(b.mV[1]); bb.Encapsulate(b.mV[2]);
			if (ab.Overlaps(inBox)) outTriangles.push_back(a);
			if (bb.Overlaps(inBox)) outTriangles.push_back(b);
		}
}
MassProperties HeightFieldShape::GetMassProperties() const
{
	MassProperties mp; mp.mMass = 0.0f;
	mp.mInertia = Mat44::sZero();
	mp.mInertia(0,0) = mp.mInertia(1,1) = mp.mInertia(2,2) = 1.0f;
	mp.mInertia.mCol[3] = Vec4(0,0,0,1);
	return mp;
}
const PhysicsMaterial *HeightFieldShape::GetMaterial(const SubShapeID &inSubShapeID) const
{
	if (mMaterials.empty()) return PhysicsMaterial::sDefault();
	SubShapeID rest;
	uint32 tri = inSubShapeID.PopID(GetSubShapeIDBitsRecursive(), rest);
	uint32 quad = tri / 2;
	uint16 mi = quad < mMaterialPerQuad.size() ? mMaterialPerQuad[quad] : 0;
	return mi < mMaterials.size() ? mMaterials[mi].GetPtr() : PhysicsMaterial::sDefault();
}
Vec3 HeightFieldShape::GetSurfaceNormal(const SubShapeID &inSubShapeID, const Vec3 &) const
{
	SubShapeID rest;
	uint32 tri = inSubShapeID.PopID(GetSubShapeIDBitsRecursive(), rest);
	uint32 quad = tri / 2;
	uint x = quad % Max<uint>(1, mSampleCount), z = quad / Max<uint>(1, mSampleCount);
	if (x + 1 >= mSampleCount || z + 1 >= mSampleCount) return Vec3::sAxisY();
	Vec3 v00 = GetPosition(x, z), v10 = GetPosition(x + 1, z), v01 = GetPosition(x, z + 1), v11 = GetPosition(x + 1, z + 1);
	if ((tri & 1) == 0) return (v01 - v00).Cross(v10 - v00).NormalizedOr(Vec3::sAxisY());
	return (v01 - v10).Cross(v11 - v10).NormalizedOr(Vec3::sAxisY());
}
bool HeightFieldShape::CastRay(const RayCast &inRay, const SubShapeIDCreator &inCreator, RayCastResult &ioHit) const
{
	AABox box; box.Encapsulate(inRay.mOrigin); box.Encapsulate(inRay.mOrigin + inRay.mDirection);
	std::vector<TriangleHit> tris;
	CollectTriangles(box, tris);
	bool hit = false;
	uint bits = GetSubShapeIDBitsRecursive();
	for (const TriangleHit &t : tris)
	{
		Vec3 e1 = t.mV[1] - t.mV[0], e2 = t.mV[2] - t.mV[0];
		Vec3 p = inRay.mDirection.Cross(e2);
		float det = e1.Dot(p);
		if (Abs(det) < 1.0e-20f) continue;
		float inv = 1.0f / det;
		Vec3 tv = inRay.mOrigin - t.mV[0];
		float u = tv.Dot(p) * inv;
		if (u < 0.0f || u > 1.0f) continue;
		Vec3 q = tv.Cross(e1);
		float vv = inRay.mDirection.Dot(q) * inv;
		if (vv < 0.0f || u + vv > 1.0f) continue;
		float f = e2.Dot(q) * inv;
		if (f < 0.0f || f > 1.0f || f >= ioHit.mFraction) continue;
		ioHit.mFraction = f;
		ioHit.mSubShapeID2 = inCreator.PushID(t.mTriangleIndex, bits).GetID();
		hit = true;
	}
	return hit;
}
void HeightFieldShape::CastRay(const RayCast &inRay, const RayCastSettings &, const SubShapeIDCreator &inCreator, CollisionCollector<RayCastResult> &ioCollector) const
{
	RayCastResult r; r.mFraction = Min(1.0f + 1.0e-6f, ioCollector.GetEarlyOutFraction());
	if (CastRay(inRay, inCreator, r)) { r.mBodyID = ioCollector.GetContext(); ioCollector.AddHit(r); }
}
void HeightFieldShape::GetTrianglesForDebug(std::vector<Vec3> &outTriangles, const Vec3 &inScale) const
{
	std::vector<TriangleHit> tris;
	CollectTriangles(mLocalBounds, tris);
	for (const TriangleHit &t : tris)
	{
		outTriangles.push_back(t.mV[0] * inScale); outTriangles.push_back(t.mV[1] * inScale); outTriangles.push_back(t.mV[2] * inScale);
	}
}
void HeightFieldShape::SaveBinaryState(StreamOut &inStream) const
{
	Shape::SaveBinaryState(inStream);
	inStream.WriteVector(mHeights);
	uint32 n = mSampleCount; inStream.Write(n);
	inStream.Write(mOffset); inStream.Write(mScale);
}
uint64 HeightFieldShape::GetContentHash() const
{
	uint64 h = Shape::GetContentHash();
	for (float v : mHeights) h = HashFloat(v, h);
	h = HashU32(mSampleCount, h);
	return h;
}
ShapeStats HeightFieldShape::GetStats() const
{
	ShapeStats s;
	s.mSizeBytes = sizeof(*this) + mHeights.size() * sizeof(float) + mMaterialPerQuad.size() * sizeof(uint16);
	s.mNumTriangles = mSampleCount >= 2 ? (mSampleCount - 1) * (mSampleCount - 1) * 2 : 0;
	return s;
}

} // namespace Talos
