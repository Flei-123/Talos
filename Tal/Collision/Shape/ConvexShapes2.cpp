#include "ConvexShapes.h"
#include "../../Geometry/GJK.h"
#include <algorithm>

namespace Talos {

// Ray cast for convex shapes without an analytic special case (tapered capsule)
static bool CastRayGenericConvex(const ConvexShape &inShape, const RayCast &inRay, float &ioFraction)
{
	ConvexShapeSupport support(inShape, Vec3::sOne(), true);
	GJKClosestPoint<ConvexShapeSupport, PointSupport> gjk;
	float lambda = ioFraction;
	if (!gjk.CastRay(inRay.mOrigin, inRay.mDirection, 1.0e-4f, support, lambda)) return false;
	if (lambda < 0.0f || lambda > 1.0f || lambda >= ioFraction) return false;
	ioFraction = lambda;
	return true;
}

// ---------------------------------------------------------------- Capsule
// Height difference of the two side ends up to which both still count as support.
static const float cCapsuleFaceSlop = 0.02f;   // metres
void CapsuleShape::GetSupportingFace(const Vec3 &inDirection, const Vec3 &inScale, SupportingFace &outFace) const
{
	outFace.Clear();
	float sxz = Abs(inScale.x);
	float sy = Abs(inScale.y);
	Vec3 d = inDirection * inScale;
	Vec3 radial(d.x, 0.0f, d.z);
	// The side line is the supporting face only while the direction is nearly
	// perpendicular to the axis, i.e. both of its ends support equally well. On a
	// tilted floor one cap supports alone; handing out the whole side there put
	// the contact at the cap centre and let the capsule sink by its radius.
	const float length = d.Length();
	if (length > 0.0f && Abs(d.y) * 2.0f * mHalfHeight * sy <= cCapsuleFaceSlop * length)
	{
		Vec3 n = radial.NormalizedOr(Vec3::sAxisX());
		outFace.Add(Vec3(n.x * mRadius * sxz, mHalfHeight * sy, n.z * mRadius * sxz));
		outFace.Add(Vec3(n.x * mRadius * sxz, -mHalfHeight * sy, n.z * mRadius * sxz));
	}
}
MassProperties CapsuleShape::GetMassProperties() const
{
	float r = mRadius, h = mHalfHeight;
	float m_cyl = cPi * r * r * 2.0f * h * mDensity;
	float m_hs  = (2.0f / 3.0f) * cPi * r * r * r * mDensity;
	MassProperties mp;
	mp.mMass = m_cyl + 2.0f * m_hs;
	float iyy = 0.5f * m_cyl * r * r + 2.0f * (0.4f * m_hs * r * r);
	float ixx = m_cyl * (3.0f * r * r + 4.0f * h * h) / 12.0f + 2.0f * (0.4f * m_hs * r * r + m_hs * h * h);
	mp.mInertia = Mat44::sZero();
	mp.mInertia(0,0) = ixx; mp.mInertia(1,1) = iyy; mp.mInertia(2,2) = ixx;
	mp.mInertia.mCol[3] = Vec4(0,0,0,1);
	return mp;
}
Vec3 CapsuleShape::GetSurfaceNormal(const SubShapeID &, const Vec3 &inLocalPos) const
{
	float y = Clamp(inLocalPos.y, -mHalfHeight, mHalfHeight);
	return (inLocalPos - Vec3(0, y, 0)).NormalizedOr(Vec3::sAxisY());
}
bool CapsuleShape::IsValidScale(const Vec3 &inScale) const
{
	if (!Shape::IsValidScale(inScale)) return false;
	Vec3 a = inScale.Abs3();
	return Abs(a.x - a.z) <= 1.0e-5f * a.x;   // only uniform XZ scaling
}
Vec3 CapsuleShape::MakeScaleValid(const Vec3 &inScale) const
{
	float xz = Max(Abs(inScale.x), Abs(inScale.z));
	return Vec3(inScale.x < 0.0f ? -xz : xz, inScale.y, inScale.z < 0.0f ? -xz : xz);
}
bool CapsuleShape::CastRay(const RayCast &inRay, const SubShapeIDCreator &inCreator, RayCastResult &ioHit) const
{
	// ray vs capsule = ray vs infinite cylinder (clamped) + two spheres
	const Vec3 &o = inRay.mOrigin, &d = inRay.mDirection;
	float best = ioHit.mFraction;
	bool hit = false;

	// side
	float a = d.x * d.x + d.z * d.z;
	if (a > 1.0e-20f)
	{
		float b = 2.0f * (o.x * d.x + o.z * d.z);
		float c = o.x * o.x + o.z * o.z - mRadius * mRadius;
		float disc = b * b - 4.0f * a * c;
		if (disc >= 0.0f)
		{
			float sq = Sqrt(disc);
			float ts[2] = { (-b - sq) / (2.0f * a), (-b + sq) / (2.0f * a) };
			for (float t : ts)
			{
				if (t < 0.0f || t > best) continue;
				float y = o.y + d.y * t;
				if (y >= -mHalfHeight && y <= mHalfHeight) { best = t; hit = true; break; }
			}
		}
	}
	// end spheres
	for (int s = -1; s <= 1; s += 2)
	{
		Vec3 center(0.0f, (float)s * mHalfHeight, 0.0f);
		Vec3 oc = o - center;
		float aa = d.LengthSq();
		if (aa < 1.0e-20f) continue;
		float bb = 2.0f * oc.Dot(d);
		float cc = oc.LengthSq() - mRadius * mRadius;
		float disc = bb * bb - 4.0f * aa * cc;
		if (disc < 0.0f) continue;
		float sq = Sqrt(disc);
		float ts[2] = { (-bb - sq) / (2.0f * aa), (-bb + sq) / (2.0f * aa) };
		for (float t : ts)
		{
			if (t < 0.0f || t > best) continue;
			float y = o.y + d.y * t;
			if ((s < 0 && y <= -mHalfHeight) || (s > 0 && y >= mHalfHeight)) { best = t; hit = true; break; }
		}
	}
	if (!hit || best > 1.0f) return false;
	ioHit.mFraction = best;
	ioHit.mSubShapeID2 = inCreator.GetID();
	return true;
}
void CapsuleShape::CastRay(const RayCast &inRay, const RayCastSettings &inSettings, const SubShapeIDCreator &inCreator, CollisionCollector<RayCastResult> &ioCollector) const
{
	RayCastResult r; r.mFraction = Min(1.0f + 1.0e-6f, ioCollector.GetEarlyOutFraction());
	if (CastRay(inRay, inCreator, r)) { r.mBodyID = ioCollector.GetContext(); ioCollector.AddHit(r); }
	else if (inSettings.mTreatConvexAsSolid)
	{
		float y = Clamp(inRay.mOrigin.y, -mHalfHeight, mHalfHeight);
		if ((inRay.mOrigin - Vec3(0, y, 0)).LengthSq() <= mRadius * mRadius)
		{
			RayCastResult h; h.mFraction = 0.0f; h.mBodyID = ioCollector.GetContext(); h.mSubShapeID2 = inCreator.GetID();
			ioCollector.AddHit(h);
		}
	}
}
void CapsuleShape::CollidePoint(const Vec3 &inPoint, const SubShapeIDCreator &inCreator, CollisionCollector<CollidePointResult> &ioCollector) const
{
	float y = Clamp(inPoint.y, -mHalfHeight, mHalfHeight);
	if ((inPoint - Vec3(0, y, 0)).LengthSq() <= mRadius * mRadius)
	{
		CollidePointResult r; r.mBodyID = ioCollector.GetContext(); r.mSubShapeID2 = inCreator.GetID();
		ioCollector.AddHit(r);
	}
}
void CapsuleShape::GetTrianglesForDebug(std::vector<Vec3> &outTriangles, const Vec3 &inScale) const
{
	std::vector<Vec3> profile;
	const uint rings = 6;
	for (uint i = 0; i <= rings; ++i)
	{
		float ang = cHalfPi * (float)i / (float)rings;
		float s, c; SinCos(ang, s, c);
		profile.push_back(Vec3(mRadius * c, -mHalfHeight - mRadius * s, 0));
	}
	std::reverse(profile.begin(), profile.end());
	for (uint i = 1; i <= rings; ++i)
	{
		float ang = cHalfPi * (float)i / (float)rings;
		float s, c; SinCos(ang, s, c);
		profile.push_back(Vec3(mRadius * c, mHalfHeight + mRadius * s, 0));
	}
	std::vector<Vec3> verts; std::vector<uint32> idx;
	TessellateProfile(profile, 16, verts, idx);
	for (uint32 i : idx) outTriangles.push_back(verts[i] * inScale);
}
void CapsuleShape::SaveBinaryState(StreamOut &inStream) const
{
	Shape::SaveBinaryState(inStream);
	inStream.Write(mHalfHeight); inStream.Write(mRadius); inStream.Write(mDensity);
}
uint64 CapsuleShape::GetContentHash() const
{
	uint64 h = Shape::GetContentHash();
	h = HashFloat(mHalfHeight, h); h = HashFloat(mRadius, h); h = HashFloat(mDensity, h);
	return h;
}

// ---------------------------------------------------------------- TaperedCapsule
TaperedCapsuleShape::TaperedCapsuleShape(float inHalfHeight, float inTopRadius, float inBottomRadius, float inDensity)
	: ConvexShape(EShapeSubType::TaperedCapsule), mHalfHeight(inHalfHeight), mTopRadius(inTopRadius), mBottomRadius(inBottomRadius)
{
	mDensity = inDensity;
	mTopCenter = Vec3(0.0f, mHalfHeight, 0.0f);
	mBottomCenter = Vec3(0.0f, -mHalfHeight, 0.0f);
	std::vector<Vec3> verts; std::vector<uint32> idx;
	BuildMesh(verts, idx);
	mCachedVolume = ComputeVolumeOfMesh(verts.data(), idx.data(), (uint)idx.size() / 3);
	mCachedMass = ComputeMassPropertiesOfMesh(verts.data(), idx.data(), (uint)idx.size() / 3, mDensity, &mCenterOfMass);
}
Vec3 TaperedCapsuleShape::GetSupportUnscaled(const Vec3 &inDirection) const
{
	float cr = GetConvexRadius();
	Vec3 n = inDirection.NormalizedOr(Vec3::sAxisY());
	Vec3 pt = mTopCenter + n * (mTopRadius - cr);
	Vec3 pb = mBottomCenter + n * (mBottomRadius - cr);
	return pt.Dot(inDirection) >= pb.Dot(inDirection) ? pt : pb;
}
void TaperedCapsuleShape::BuildMesh(std::vector<Vec3> &outVerts, std::vector<uint32> &outIndices) const
{
	std::vector<Vec3> profile;
	const uint rings = 8;
	for (uint i = 0; i <= rings; ++i)
	{
		float ang = cHalfPi * (float)i / (float)rings;
		float s, c; SinCos(ang, s, c);
		profile.push_back(Vec3(mBottomRadius * c, -mHalfHeight - mBottomRadius * s, 0.0f));
	}
	std::reverse(profile.begin(), profile.end());
	for (uint i = 1; i <= rings; ++i)
	{
		float ang = cHalfPi * (float)i / (float)rings;
		float s, c; SinCos(ang, s, c);
		profile.push_back(Vec3(mTopRadius * c, mHalfHeight + mTopRadius * s, 0.0f));
	}
	TessellateProfile(profile, 24, outVerts, outIndices);
}
Vec3 TaperedCapsuleShape::GetSurfaceNormal(const SubShapeID &, const Vec3 &inLocalPos) const
{
	Vec3 dt = inLocalPos - mTopCenter, db = inLocalPos - mBottomCenter;
	float st = dt.Length() - mTopRadius, sb = db.Length() - mBottomRadius;
	return (Abs(st) < Abs(sb) ? dt : db).NormalizedOr(Vec3::sAxisY());
}
bool TaperedCapsuleShape::IsValidScale(const Vec3 &inScale) const
{
	if (!Shape::IsValidScale(inScale)) return false;
	Vec3 a = inScale.Abs3();
	return Abs(a.x - a.y) <= 1.0e-5f * a.x && Abs(a.x - a.z) <= 1.0e-5f * a.x;
}
Vec3 TaperedCapsuleShape::MakeScaleValid(const Vec3 &inScale) const { float s = inScale.Abs3().ReduceMax(); return Vec3::sReplicate(s); }
bool TaperedCapsuleShape::CastRay(const RayCast &inRay, const SubShapeIDCreator &inCreator, RayCastResult &ioHit) const
{
	float f = ioHit.mFraction;
	if (!CastRayGenericConvex(*this, inRay, f)) return false;
	ioHit.mFraction = f; ioHit.mSubShapeID2 = inCreator.GetID();
	return true;
}
void TaperedCapsuleShape::CastRay(const RayCast &inRay, const RayCastSettings &, const SubShapeIDCreator &inCreator, CollisionCollector<RayCastResult> &ioCollector) const
{
	RayCastResult r; r.mFraction = Min(1.0f + 1.0e-6f, ioCollector.GetEarlyOutFraction());
	if (CastRay(inRay, inCreator, r)) { r.mBodyID = ioCollector.GetContext(); ioCollector.AddHit(r); }
}
void TaperedCapsuleShape::CollidePoint(const Vec3 &inPoint, const SubShapeIDCreator &inCreator, CollisionCollector<CollidePointResult> &ioCollector) const
{
	bool inside = (inPoint - mTopCenter).Length() <= mTopRadius || (inPoint - mBottomCenter).Length() <= mBottomRadius;
	if (!inside)
	{
		// cone frustum between the spheres
		float t = Clamp((inPoint.y + mHalfHeight) / (2.0f * mHalfHeight), 0.0f, 1.0f);
		float r = mBottomRadius + (mTopRadius - mBottomRadius) * t;
		if (inPoint.y >= -mHalfHeight && inPoint.y <= mHalfHeight)
			inside = Vec3(inPoint.x, 0, inPoint.z).Length() <= r;
	}
	if (inside)
	{
		CollidePointResult r; r.mBodyID = ioCollector.GetContext(); r.mSubShapeID2 = inCreator.GetID();
		ioCollector.AddHit(r);
	}
}
void TaperedCapsuleShape::GetTrianglesForDebug(std::vector<Vec3> &outTriangles, const Vec3 &inScale) const
{
	std::vector<Vec3> verts; std::vector<uint32> idx;
	BuildMesh(verts, idx);
	for (uint32 i : idx) outTriangles.push_back(verts[i] * inScale);
}
void TaperedCapsuleShape::SaveBinaryState(StreamOut &inStream) const
{
	Shape::SaveBinaryState(inStream);
	inStream.Write(mHalfHeight); inStream.Write(mTopRadius); inStream.Write(mBottomRadius); inStream.Write(mDensity);
}
uint64 TaperedCapsuleShape::GetContentHash() const
{
	uint64 h = Shape::GetContentHash();
	h = HashFloat(mHalfHeight, h); h = HashFloat(mTopRadius, h); h = HashFloat(mBottomRadius, h); h = HashFloat(mDensity, h);
	return h;
}

} // namespace Talos
