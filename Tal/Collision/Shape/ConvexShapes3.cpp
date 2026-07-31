#include "ConvexShapes.h"
#include "../../Geometry/GJK.h"
#include <algorithm>

namespace Talos {

// ---------------------------------------------------------------- Cylinder
CylinderShape::CylinderShape(float inHalfHeight, float inRadius, float inConvexRadius, float inDensity)
	: ConvexShape(EShapeSubType::Cylinder), mHalfHeight(inHalfHeight), mRadius(inRadius), mConvexRadius(inConvexRadius)
{
	mDensity = inDensity;
	float max_radius = 0.1f * Min(mRadius, mHalfHeight) * 2.0f;
	mConvexRadius = Clamp(mConvexRadius, 0.0f, max_radius);
}
void CylinderShape::GetSupportingFace(const Vec3 &inDirection, const Vec3 &inScale, SupportingFace &outFace) const
{
	outFace.Clear();
	float sxz = Abs(inScale.x), sy = Abs(inScale.y);
	Vec3 d = inDirection * inScale;
	Vec3 radial(d.x, 0.0f, d.z);
	float rl = radial.Length();
	// §9.1: Kanten sind der Stabilitaetsfall — Deckflaeche als Polygon zurueckgeben
	if (Abs(d.y) > rl)
	{
		float y = (d.y > 0.0f ? mHalfHeight : -mHalfHeight) * sy;
		const uint segs = 12;
		for (uint i = 0; i < segs; ++i)
		{
			float ang = cTwoPi * (float)i / (float)segs;
			if (d.y < 0.0f) ang = -ang;      // Winding konsistent halten
			float s, c; SinCos(ang, s, c);
			outFace.Add(Vec3(mRadius * c * sxz, y, mRadius * s * sxz));
		}
	}
	else if (rl > 1.0e-12f)
	{
		Vec3 n = radial / rl;
		outFace.Add(Vec3(n.x * mRadius * sxz, mHalfHeight * sy, n.z * mRadius * sxz));
		outFace.Add(Vec3(n.x * mRadius * sxz, -mHalfHeight * sy, n.z * mRadius * sxz));
	}
}
MassProperties CylinderShape::GetMassProperties() const
{
	MassProperties mp;
	mp.mMass = GetVolume() * mDensity;
	float r2 = mRadius * mRadius, h = 2.0f * mHalfHeight;
	mp.mInertia = Mat44::sZero();
	mp.mInertia(0,0) = mp.mMass * (3.0f * r2 + h * h) / 12.0f;
	mp.mInertia(1,1) = 0.5f * mp.mMass * r2;
	mp.mInertia(2,2) = mp.mInertia(0,0);
	mp.mInertia.mCol[3] = Vec4(0,0,0,1);
	return mp;
}
Vec3 CylinderShape::GetSurfaceNormal(const SubShapeID &, const Vec3 &inLocalPos) const
{
	Vec3 radial(inLocalPos.x, 0.0f, inLocalPos.z);
	float rl = radial.Length();
	float dy = mHalfHeight - Abs(inLocalPos.y);
	float dr = mRadius - rl;
	if (dy < dr) return Vec3(0.0f, inLocalPos.y >= 0.0f ? 1.0f : -1.0f, 0.0f);
	return rl > 1.0e-12f ? radial / rl : Vec3::sAxisX();
}
bool CylinderShape::IsValidScale(const Vec3 &inScale) const
{
	if (!Shape::IsValidScale(inScale)) return false;
	Vec3 a = inScale.Abs3();
	return Abs(a.x - a.z) <= 1.0e-5f * a.x;
}
Vec3 CylinderShape::MakeScaleValid(const Vec3 &inScale) const
{
	float xz = Max(Abs(inScale.x), Abs(inScale.z));
	return Vec3(inScale.x < 0.0f ? -xz : xz, inScale.y, inScale.z < 0.0f ? -xz : xz);
}
bool CylinderShape::CastRay(const RayCast &inRay, const SubShapeIDCreator &inCreator, RayCastResult &ioHit) const
{
	const Vec3 &o = inRay.mOrigin, &d = inRay.mDirection;
	float best = ioHit.mFraction;
	bool hit = false;
	// Mantel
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
	// Deckel
	if (Abs(d.y) > 1.0e-20f)
		for (int s = -1; s <= 1; s += 2)
		{
			float y = (float)s * mHalfHeight;
			float t = (y - o.y) / d.y;
			if (t < 0.0f || t > best) continue;
			float px = o.x + d.x * t, pz = o.z + d.z * t;
			if (px * px + pz * pz <= mRadius * mRadius) { best = t; hit = true; }
		}
	if (!hit || best > 1.0f) return false;
	ioHit.mFraction = best; ioHit.mSubShapeID2 = inCreator.GetID();
	return true;
}
void CylinderShape::CastRay(const RayCast &inRay, const RayCastSettings &inSettings, const SubShapeIDCreator &inCreator, CollisionCollector<RayCastResult> &ioCollector) const
{
	RayCastResult r; r.mFraction = Min(1.0f + 1.0e-6f, ioCollector.GetEarlyOutFraction());
	if (CastRay(inRay, inCreator, r)) { r.mBodyID = ioCollector.GetContext(); ioCollector.AddHit(r); }
	else if (inSettings.mTreatConvexAsSolid && Abs(inRay.mOrigin.y) <= mHalfHeight
	         && inRay.mOrigin.x * inRay.mOrigin.x + inRay.mOrigin.z * inRay.mOrigin.z <= mRadius * mRadius)
	{
		RayCastResult h; h.mFraction = 0.0f; h.mBodyID = ioCollector.GetContext(); h.mSubShapeID2 = inCreator.GetID();
		ioCollector.AddHit(h);
	}
}
void CylinderShape::CollidePoint(const Vec3 &inPoint, const SubShapeIDCreator &inCreator, CollisionCollector<CollidePointResult> &ioCollector) const
{
	if (Abs(inPoint.y) <= mHalfHeight && inPoint.x * inPoint.x + inPoint.z * inPoint.z <= mRadius * mRadius)
	{
		CollidePointResult r; r.mBodyID = ioCollector.GetContext(); r.mSubShapeID2 = inCreator.GetID();
		ioCollector.AddHit(r);
	}
}
void CylinderShape::GetTrianglesForDebug(std::vector<Vec3> &outTriangles, const Vec3 &inScale) const
{
	std::vector<Vec3> profile = { Vec3(mRadius, -mHalfHeight, 0), Vec3(mRadius, mHalfHeight, 0) };
	std::vector<Vec3> verts; std::vector<uint32> idx;
	TessellateProfile(profile, 16, verts, idx);
	for (uint32 i : idx) outTriangles.push_back(verts[i] * inScale);
}
void CylinderShape::SaveBinaryState(StreamOut &inStream) const
{
	Shape::SaveBinaryState(inStream);
	inStream.Write(mHalfHeight); inStream.Write(mRadius); inStream.Write(mConvexRadius); inStream.Write(mDensity);
}
uint64 CylinderShape::GetContentHash() const
{
	uint64 h = Shape::GetContentHash();
	h = HashFloat(mHalfHeight, h); h = HashFloat(mRadius, h); h = HashFloat(mConvexRadius, h); h = HashFloat(mDensity, h);
	return h;
}

// ---------------------------------------------------------------- TaperedCylinder
TaperedCylinderShape::TaperedCylinderShape(float inHalfHeight, float inTopRadius, float inBottomRadius, float inConvexRadius, float inDensity)
	: ConvexShape(EShapeSubType::TaperedCylinder), mHalfHeight(inHalfHeight), mTopRadius(inTopRadius),
	  mBottomRadius(inBottomRadius), mConvexRadius(inConvexRadius)
{
	mDensity = inDensity;
	float max_radius = 0.1f * Min(Min(mTopRadius, mBottomRadius), mHalfHeight) * 2.0f;
	mConvexRadius = Clamp(mConvexRadius, 0.0f, max_radius);
	std::vector<Vec3> verts; std::vector<uint32> idx;
	BuildMesh(verts, idx);
	mCachedMass = ComputeMassPropertiesOfMesh(verts.data(), idx.data(), (uint)idx.size() / 3, mDensity, &mCenterOfMass);
}
void TaperedCylinderShape::BuildMesh(std::vector<Vec3> &outVerts, std::vector<uint32> &outIndices) const
{
	std::vector<Vec3> profile = { Vec3(mBottomRadius, -mHalfHeight, 0), Vec3(mTopRadius, mHalfHeight, 0) };
	TessellateProfile(profile, 24, outVerts, outIndices);
}
Vec3 TaperedCylinderShape::GetSupportUnscaled(const Vec3 &inDirection) const
{
	float cr = mConvexRadius;
	float h = mHalfHeight - cr;
	float rt = Max(0.0f, mTopRadius - cr), rb = Max(0.0f, mBottomRadius - cr);
	Vec3 radial(inDirection.x, 0.0f, inDirection.z);
	float len = radial.Length();
	Vec3 n = len > 1.0e-12f ? radial / len : Vec3::sZero();
	Vec3 pt = Vec3(n.x * rt, h, n.z * rt);
	Vec3 pb = Vec3(n.x * rb, -h, n.z * rb);
	return pt.Dot(inDirection) >= pb.Dot(inDirection) ? pt : pb;
}
void TaperedCylinderShape::GetSupportingFace(const Vec3 &inDirection, const Vec3 &inScale, SupportingFace &outFace) const
{
	outFace.Clear();
	Vec3 d = inDirection * inScale;
	Vec3 radial(d.x, 0.0f, d.z);
	float rl = radial.Length();
	float sxz = Abs(inScale.x), sy = Abs(inScale.y);
	if (Abs(d.y) > rl)
	{
		bool top = d.y > 0.0f;
		float y = (top ? mHalfHeight : -mHalfHeight) * sy;
		float r = (top ? mTopRadius : mBottomRadius) * sxz;
		const uint segs = 12;
		for (uint i = 0; i < segs; ++i)
		{
			float ang = cTwoPi * (float)i / (float)segs;
			if (!top) ang = -ang;
			float s, c; SinCos(ang, s, c);
			outFace.Add(Vec3(r * c, y, r * s));
		}
	}
	else if (rl > 1.0e-12f)
	{
		Vec3 n = radial / rl;
		outFace.Add(Vec3(n.x * mTopRadius * sxz, mHalfHeight * sy, n.z * mTopRadius * sxz));
		outFace.Add(Vec3(n.x * mBottomRadius * sxz, -mHalfHeight * sy, n.z * mBottomRadius * sxz));
	}
}
Vec3 TaperedCylinderShape::GetSurfaceNormal(const SubShapeID &, const Vec3 &inLocalPos) const
{
	if (Abs(inLocalPos.y) > mHalfHeight - 1.0e-4f) return Vec3(0.0f, inLocalPos.y >= 0.0f ? 1.0f : -1.0f, 0.0f);
	Vec3 radial(inLocalPos.x, 0.0f, inLocalPos.z);
	Vec3 n = radial.NormalizedOr(Vec3::sAxisX());
	float slope = (mBottomRadius - mTopRadius) / (2.0f * mHalfHeight);
	return (n + Vec3(0.0f, slope, 0.0f)).NormalizedOr(n);
}
bool TaperedCylinderShape::IsValidScale(const Vec3 &inScale) const
{
	if (!Shape::IsValidScale(inScale)) return false;
	Vec3 a = inScale.Abs3();
	return Abs(a.x - a.z) <= 1.0e-5f * a.x;
}
Vec3 TaperedCylinderShape::MakeScaleValid(const Vec3 &inScale) const
{
	float xz = Max(Abs(inScale.x), Abs(inScale.z));
	return Vec3(inScale.x < 0.0f ? -xz : xz, inScale.y, inScale.z < 0.0f ? -xz : xz);
}
bool TaperedCylinderShape::CastRay(const RayCast &inRay, const SubShapeIDCreator &inCreator, RayCastResult &ioHit) const
{
	ConvexShapeSupport support(*this, Vec3::sOne(), true);
	GJKClosestPoint<ConvexShapeSupport, PointSupport> gjk;
	float lambda = ioHit.mFraction;
	if (!gjk.CastRay(inRay.mOrigin, inRay.mDirection, 1.0e-4f, support, lambda)) return false;
	if (lambda < 0.0f || lambda > 1.0f || lambda >= ioHit.mFraction) return false;
	ioHit.mFraction = lambda; ioHit.mSubShapeID2 = inCreator.GetID();
	return true;
}
void TaperedCylinderShape::CastRay(const RayCast &inRay, const RayCastSettings &, const SubShapeIDCreator &inCreator, CollisionCollector<RayCastResult> &ioCollector) const
{
	RayCastResult r; r.mFraction = Min(1.0f + 1.0e-6f, ioCollector.GetEarlyOutFraction());
	if (CastRay(inRay, inCreator, r)) { r.mBodyID = ioCollector.GetContext(); ioCollector.AddHit(r); }
}
void TaperedCylinderShape::CollidePoint(const Vec3 &inPoint, const SubShapeIDCreator &inCreator, CollisionCollector<CollidePointResult> &ioCollector) const
{
	if (Abs(inPoint.y) > mHalfHeight) return;
	float t = (inPoint.y + mHalfHeight) / (2.0f * mHalfHeight);
	float r = mBottomRadius + (mTopRadius - mBottomRadius) * t;
	if (inPoint.x * inPoint.x + inPoint.z * inPoint.z <= r * r)
	{
		CollidePointResult res; res.mBodyID = ioCollector.GetContext(); res.mSubShapeID2 = inCreator.GetID();
		ioCollector.AddHit(res);
	}
}
void TaperedCylinderShape::GetTrianglesForDebug(std::vector<Vec3> &outTriangles, const Vec3 &inScale) const
{
	std::vector<Vec3> verts; std::vector<uint32> idx;
	BuildMesh(verts, idx);
	for (uint32 i : idx) outTriangles.push_back(verts[i] * inScale);
}
void TaperedCylinderShape::SaveBinaryState(StreamOut &inStream) const
{
	Shape::SaveBinaryState(inStream);
	inStream.Write(mHalfHeight); inStream.Write(mTopRadius); inStream.Write(mBottomRadius);
	inStream.Write(mConvexRadius); inStream.Write(mDensity);
}
uint64 TaperedCylinderShape::GetContentHash() const
{
	uint64 h = Shape::GetContentHash();
	h = HashFloat(mHalfHeight, h); h = HashFloat(mTopRadius, h); h = HashFloat(mBottomRadius, h);
	h = HashFloat(mConvexRadius, h); h = HashFloat(mDensity, h);
	return h;
}

// ---------------------------------------------------------------- Triangle
TriangleShape::TriangleShape(const Vec3 &inV1, const Vec3 &inV2, const Vec3 &inV3, float inConvexRadius, float inDensity)
	: ConvexShape(EShapeSubType::Triangle), mConvexRadius(inConvexRadius)
{
	mDensity = inDensity;
	mV[0] = inV1; mV[1] = inV2; mV[2] = inV3;
	mNormal = (inV2 - inV1).Cross(inV3 - inV1).NormalizedOr(Vec3::sAxisY());
	BuildPolyhedron();
}
void TriangleShape::BuildPolyhedron()
{
	mPolyhedron = Polyhedron();
	mPolyhedron.mVertices = { mV[0], mV[1], mV[2] };
	// Zwei Flaechen (Vorder-/Rueckseite), damit SAT und Kantenpaarung funktionieren
	Polyhedron::Face f0; f0.mFirstVertex = 0; f0.mNumVertices = 3;
	mPolyhedron.mFaceVertexIndices = { 0, 1, 2, 0, 2, 1 };
	f0.mPlane = TalPlane::sFromPointAndNormal(mV[0], mNormal);
	Polyhedron::Face f1; f1.mFirstVertex = 3; f1.mNumVertices = 3;
	f1.mPlane = TalPlane::sFromPointAndNormal(mV[0], -mNormal);
	mPolyhedron.mFaces = { f0, f1 };
	mPolyhedron.BuildEdgesFromFaces();
}
void TriangleShape::GetSupportingFace(const Vec3 &inDirection, const Vec3 &inScale, SupportingFace &outFace) const
{
	outFace.Clear();
	Vec3 n = mNormal * inScale;
	bool flip = (inDirection * inScale).Dot(n) < 0.0f;
	if (flip) { outFace.Add(mV[0] * inScale); outFace.Add(mV[2] * inScale); outFace.Add(mV[1] * inScale); }
	else      { outFace.Add(mV[0] * inScale); outFace.Add(mV[1] * inScale); outFace.Add(mV[2] * inScale); }
}
MassProperties TriangleShape::GetMassProperties() const
{
	// Ein Dreieck hat kein Volumen — Masse muss ueberschrieben werden (§11.1 Inertia-Scale)
	MassProperties mp;
	mp.mMass = 0.0f;
	mp.mInertia = Mat44::sZero();
	mp.mInertia(0,0) = mp.mInertia(1,1) = mp.mInertia(2,2) = 1.0f;
	mp.mInertia.mCol[3] = Vec4(0,0,0,1);
	return mp;
}
bool TriangleShape::CastRay(const RayCast &inRay, const SubShapeIDCreator &inCreator, RayCastResult &ioHit) const
{
	// Moeller-Trumbore
	Vec3 e1 = mV[1] - mV[0], e2 = mV[2] - mV[0];
	Vec3 p = inRay.mDirection.Cross(e2);
	float det = e1.Dot(p);
	if (Abs(det) < 1.0e-20f) return false;
	float inv_det = 1.0f / det;
	Vec3 t = inRay.mOrigin - mV[0];
	float u = t.Dot(p) * inv_det;
	if (u < 0.0f || u > 1.0f) return false;
	Vec3 q = t.Cross(e1);
	float v = inRay.mDirection.Dot(q) * inv_det;
	if (v < 0.0f || u + v > 1.0f) return false;
	float f = e2.Dot(q) * inv_det;
	if (f < 0.0f || f > 1.0f || f >= ioHit.mFraction) return false;
	ioHit.mFraction = f; ioHit.mSubShapeID2 = inCreator.GetID();
	return true;
}
void TriangleShape::CastRay(const RayCast &inRay, const RayCastSettings &inSettings, const SubShapeIDCreator &inCreator, CollisionCollector<RayCastResult> &ioCollector) const
{
	if (inSettings.mBackFaceModeTriangles == EBackFaceMode::IgnoreBackFaces && inRay.mDirection.Dot(mNormal) > 0.0f) return;
	RayCastResult r; r.mFraction = Min(1.0f + 1.0e-6f, ioCollector.GetEarlyOutFraction());
	if (CastRay(inRay, inCreator, r)) { r.mBodyID = ioCollector.GetContext(); ioCollector.AddHit(r); }
}
void TriangleShape::CollidePoint(const Vec3 &, const SubShapeIDCreator &, CollisionCollector<CollidePointResult> &) const
{
	// Ein Dreieck hat kein Inneres
}
void TriangleShape::GetTrianglesForDebug(std::vector<Vec3> &outTriangles, const Vec3 &inScale) const
{
	outTriangles.push_back(mV[0] * inScale);
	outTriangles.push_back(mV[1] * inScale);
	outTriangles.push_back(mV[2] * inScale);
}
void TriangleShape::SaveBinaryState(StreamOut &inStream) const
{
	Shape::SaveBinaryState(inStream);
	inStream.Write(mV[0]); inStream.Write(mV[1]); inStream.Write(mV[2]);
	inStream.Write(mConvexRadius); inStream.Write(mActiveEdges);
}
uint64 TriangleShape::GetContentHash() const
{
	uint64 h = Shape::GetContentHash();
	for (uint i = 0; i < 3; ++i) { h = HashFloat(mV[i].x, h); h = HashFloat(mV[i].y, h); h = HashFloat(mV[i].z, h); }
	h = HashFloat(mConvexRadius, h);
	return h;
}

} // namespace Talos
