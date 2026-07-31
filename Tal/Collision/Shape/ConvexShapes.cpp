#include "ConvexShapes.h"
#include "../../Geometry/GJK.h"
#include "../../Renderer/DebugRenderer.h"
#include <algorithm>

namespace Talos {

// ---------------------------------------------------------------- Polyhedron
void Polyhedron::BuildEdgesFromFaces()
{
	mEdges.clear();
	struct Key { uint16 a, b; uint16 face; };
	std::vector<Key> half;
	for (uint f = 0; f < mFaces.size(); ++f)
	{
		const Face &face = mFaces[f];
		for (uint i = 0; i < face.mNumVertices; ++i)
		{
			uint16 v0 = mFaceVertexIndices[face.mFirstVertex + i];
			uint16 v1 = mFaceVertexIndices[face.mFirstVertex + (i + 1) % face.mNumVertices];
			half.push_back({ v0, v1, (uint16)f });
		}
	}
	// Paare (v0,v1) mit (v1,v0) zusammenfuehren — deterministisch ueber die Reihenfolge
	std::vector<bool> used(half.size(), false);
	for (size_t i = 0; i < half.size(); ++i)
	{
		if (used[i]) continue;
		for (size_t j = i + 1; j < half.size(); ++j)
		{
			if (used[j]) continue;
			if (half[j].a == half[i].b && half[j].b == half[i].a)
			{
				used[i] = used[j] = true;
				Edge e; e.mV0 = half[i].a; e.mV1 = half[i].b; e.mF0 = half[i].face; e.mF1 = half[j].face;
				mEdges.push_back(e);
				break;
			}
		}
	}
}

// ---------------------------------------------------------------- Massenberechnung §14.5
// Divergenzsatz ueber Tetraeder (0, a, b, c). Exakt fuer geschlossene Netze.
MassProperties ComputeMassPropertiesOfMesh(const Vec3 *inVertices, const uint32 *inIndices, uint inNumTriangles, float inDensity, Vec3 *outCenterOfMass)
{
	double vol = 0.0;
	double com[3] = { 0, 0, 0 };
	double cov[3][3] = { { 0,0,0 }, { 0,0,0 }, { 0,0,0 } };

	for (uint t = 0; t < inNumTriangles; ++t)
	{
		Vec3 a = inVertices[inIndices[t * 3 + 0]];
		Vec3 b = inVertices[inIndices[t * 3 + 1]];
		Vec3 c = inVertices[inIndices[t * 3 + 2]];
		double det = (double)a.Dot(b.Cross(c));
		double v = det / 6.0;
		vol += v;
		double w[4][3] = { { 0,0,0 }, { a.x, a.y, a.z }, { b.x, b.y, b.z }, { c.x, c.y, c.z } };
		double s[3] = { w[0][0] + w[1][0] + w[2][0] + w[3][0],
		                w[0][1] + w[1][1] + w[2][1] + w[3][1],
		                w[0][2] + w[1][2] + w[2][2] + w[3][2] };
		for (uint i = 0; i < 3; ++i) com[i] += v * 0.25 * s[i];
		for (uint i = 0; i < 3; ++i)
			for (uint j = 0; j < 3; ++j)
			{
				double sum = 0.0;
				for (uint k = 0; k < 4; ++k) sum += w[k][i] * w[k][j];
				cov[i][j] += (v / 20.0) * (sum + s[i] * s[j]);
			}
	}

	MassProperties mp;
	if (vol <= 1.0e-12)
	{
		mp.mMass = 0.0f;
		mp.mInertia = Mat44::sZero();
		mp.mInertia.mCol[3] = Vec4(0,0,0,1);
		if (outCenterOfMass) *outCenterOfMass = Vec3::sZero();
		return mp;
	}
	for (uint i = 0; i < 3; ++i) com[i] /= vol;
	if (outCenterOfMass) *outCenterOfMass = Vec3((float)com[0], (float)com[1], (float)com[2]);
	mp.mMass = (float)(vol * inDensity);

	// Traegheit um den Ursprung
	double trace = cov[0][0] + cov[1][1] + cov[2][2];
	double I[3][3];
	for (uint i = 0; i < 3; ++i)
		for (uint j = 0; j < 3; ++j)
			I[i][j] = (i == j ? trace : 0.0) - cov[i][j];
	// -> zum COM verschieben (Steiner rueckwaerts)
	double m = vol;   // Masse bei Dichte 1
	for (uint i = 0; i < 3; ++i)
		for (uint j = 0; j < 3; ++j)
		{
			double d = (i == j ? (com[0]*com[0] + com[1]*com[1] + com[2]*com[2]) : 0.0) - com[i] * com[j];
			I[i][j] -= m * d;
		}
	mp.mInertia = Mat44::sZero();
	for (uint i = 0; i < 3; ++i)
		for (uint j = 0; j < 3; ++j)
			mp.mInertia(i, j) = (float)(I[i][j] * inDensity);
	mp.mInertia.mCol[3] = Vec4(0, 0, 0, 1);
	return mp;
}

float ComputeVolumeOfMesh(const Vec3 *inVertices, const uint32 *inIndices, uint inNumTriangles)
{
	double vol = 0.0;
	for (uint t = 0; t < inNumTriangles; ++t)
	{
		Vec3 a = inVertices[inIndices[t * 3 + 0]];
		Vec3 b = inVertices[inIndices[t * 3 + 1]];
		Vec3 c = inVertices[inIndices[t * 3 + 2]];
		vol += (double)a.Dot(b.Cross(c)) / 6.0;
	}
	return (float)Abs(vol);
}

// Tessellierung fuer generische Rotationskoerper (tapered shapes)
void TessellateProfile(const std::vector<Vec3> &inProfile, uint inSegments, std::vector<Vec3> &outVerts, std::vector<uint32> &outIndices)
{
	outVerts.clear(); outIndices.clear();
	uint n = (uint)inProfile.size();
	for (uint s = 0; s < inSegments; ++s)
	{
		float ang = cTwoPi * (float)s / (float)inSegments;
		float sn, cs; SinCos(ang, sn, cs);
		for (uint i = 0; i < n; ++i)
			outVerts.push_back(Vec3(inProfile[i].x * cs, inProfile[i].y, inProfile[i].x * sn));
	}
	for (uint s = 0; s < inSegments; ++s)
	{
		uint s2 = (s + 1) % inSegments;
		for (uint i = 0; i + 1 < n; ++i)
		{
			uint32 a = s * n + i, b = s * n + i + 1, c = s2 * n + i + 1, d = s2 * n + i;
			if (inProfile[i].x > 1.0e-6f || inProfile[i + 1].x > 1.0e-6f)
			{
				outIndices.push_back(a); outIndices.push_back(b); outIndices.push_back(c);
				outIndices.push_back(a); outIndices.push_back(c); outIndices.push_back(d);
			}
		}
	}
	// Deckel schliessen, falls das Profil nicht auf der Achse endet
	if (inProfile.front().x > 1.0e-6f)
	{
		uint32 center = (uint32)outVerts.size();
		outVerts.push_back(Vec3(0.0f, inProfile.front().y, 0.0f));
		for (uint s = 0; s < inSegments; ++s)
		{
			uint s2 = (s + 1) % inSegments;
			outIndices.push_back(center); outIndices.push_back(s * n); outIndices.push_back(s2 * n);
		}
	}
	if (inProfile.back().x > 1.0e-6f)
	{
		uint32 center = (uint32)outVerts.size();
		outVerts.push_back(Vec3(0.0f, inProfile.back().y, 0.0f));
		for (uint s = 0; s < inSegments; ++s)
		{
			uint s2 = (s + 1) % inSegments;
			outIndices.push_back(center); outIndices.push_back(s2 * n + (n - 1)); outIndices.push_back(s * n + (n - 1));
		}
	}
}

// ---------------------------------------------------------------- Sphere
MassProperties SphereShape::GetMassProperties() const
{
	MassProperties mp;
	mp.mMass = GetVolume() * mDensity;
	float i = 0.4f * mp.mMass * mRadius * mRadius;
	mp.mInertia = Mat44::sZero();
	mp.mInertia(0,0) = i; mp.mInertia(1,1) = i; mp.mInertia(2,2) = i;
	mp.mInertia.mCol[3] = Vec4(0,0,0,1);
	return mp;
}
bool SphereShape::IsValidScale(const Vec3 &inScale) const
{
	if (!Shape::IsValidScale(inScale)) return false;
	Vec3 a = inScale.Abs3();
	return Abs(a.x - a.y) <= 1.0e-5f * a.x && Abs(a.x - a.z) <= 1.0e-5f * a.x;   // nur uniform
}
bool SphereShape::CastRay(const RayCast &inRay, const SubShapeIDCreator &inCreator, RayCastResult &ioHit) const
{
	// |o + t*d|^2 = r^2
	float a = inRay.mDirection.LengthSq();
	if (a < 1.0e-20f) return false;
	float b = 2.0f * inRay.mOrigin.Dot(inRay.mDirection);
	float c = inRay.mOrigin.LengthSq() - mRadius * mRadius;
	float disc = b * b - 4.0f * a * c;
	if (disc < 0.0f) return false;
	float sq = Sqrt(disc);
	float t0 = (-b - sq) / (2.0f * a);
	float t1 = (-b + sq) / (2.0f * a);
	float t = t0 >= 0.0f ? t0 : t1;
	if (t < 0.0f || t >= ioHit.mFraction) return false;
	ioHit.mFraction = t;
	ioHit.mSubShapeID2 = inCreator.GetID();
	return true;
}
void SphereShape::CastRay(const RayCast &inRay, const RayCastSettings &inSettings, const SubShapeIDCreator &inCreator, CollisionCollector<RayCastResult> &ioCollector) const
{
	float a = inRay.mDirection.LengthSq();
	if (a < 1.0e-20f) return;
	float b = 2.0f * inRay.mOrigin.Dot(inRay.mDirection);
	float c = inRay.mOrigin.LengthSq() - mRadius * mRadius;
	float disc = b * b - 4.0f * a * c;
	if (disc < 0.0f) return;
	float sq = Sqrt(disc);
	float ts[2] = { (-b - sq) / (2.0f * a), (-b + sq) / (2.0f * a) };
	for (uint i = 0; i < 2; ++i)
	{
		if (i == 1 && (inSettings.mBackFaceModeConvex == EBackFaceMode::IgnoreBackFaces || inSettings.mTreatConvexAsSolid)) break;
		float t = ts[i];
		if (t < 0.0f || t > 1.0f) continue;
		RayCastResult r;
		r.mFraction = t; r.mBodyID = ioCollector.GetContext(); r.mSubShapeID2 = inCreator.GetID();
		if (t < ioCollector.GetEarlyOutFraction()) ioCollector.AddHit(r);
	}
	// TreatConvexAsSolid: Start innerhalb -> Treffer bei Fraction 0
	if (inSettings.mTreatConvexAsSolid && c < 0.0f)
	{
		RayCastResult r;
		r.mFraction = 0.0f; r.mBodyID = ioCollector.GetContext(); r.mSubShapeID2 = inCreator.GetID();
		ioCollector.AddHit(r);
	}
}
void SphereShape::CollidePoint(const Vec3 &inPoint, const SubShapeIDCreator &inCreator, CollisionCollector<CollidePointResult> &ioCollector) const
{
	if (inPoint.LengthSq() <= mRadius * mRadius)
	{
		CollidePointResult r; r.mBodyID = ioCollector.GetContext(); r.mSubShapeID2 = inCreator.GetID();
		ioCollector.AddHit(r);
	}
}
void SphereShape::GetTrianglesForDebug(std::vector<Vec3> &outTriangles, const Vec3 &inScale) const
{
	const uint segs = 16, rings = 8;
	auto P = [&](uint i, uint j) {
		float phi = cPi * (float)j / (float)rings;
		float th = cTwoPi * (float)i / (float)segs;
		float sp, cp, st, ct; SinCos(phi, sp, cp); SinCos(th, st, ct);
		return Vec3(mRadius * sp * ct, mRadius * cp, mRadius * sp * st) * inScale;
	};
	for (uint j = 0; j < rings; ++j)
		for (uint i = 0; i < segs; ++i)
		{
			Vec3 a = P(i, j), b = P(i + 1, j), c = P(i + 1, j + 1), d = P(i, j + 1);
			outTriangles.push_back(a); outTriangles.push_back(b); outTriangles.push_back(c);
			outTriangles.push_back(a); outTriangles.push_back(c); outTriangles.push_back(d);
		}
}
void SphereShape::SaveBinaryState(StreamOut &inStream) const
{
	Shape::SaveBinaryState(inStream);
	inStream.Write(mRadius); inStream.Write(mDensity);
}
uint64 SphereShape::GetContentHash() const
{
	uint64 h = Shape::GetContentHash();
	h = HashFloat(mRadius, h); h = HashFloat(mDensity, h);
	return h;
}

// ---------------------------------------------------------------- Box
BoxShape::BoxShape(const Vec3 &inHalfExtent, float inConvexRadius, float inDensity)
	: ConvexShape(EShapeSubType::Box), mHalfExtent(inHalfExtent), mConvexRadius(inConvexRadius)
{
	mDensity = inDensity;
	// §9.1: Radius <= 10 % der kleinsten Dimension
	float max_radius = 0.1f * mHalfExtent.ReduceMin() * 2.0f;
	if (mConvexRadius > max_radius) mConvexRadius = Max(0.0f, max_radius);
	if (mConvexRadius < 0.0f) mConvexRadius = 0.0f;
	BuildPolyhedron();
}
void BoxShape::BuildPolyhedron()
{
	mPolyhedron = Polyhedron();
	const Vec3 &h = mHalfExtent;
	mPolyhedron.mVertices = {
		Vec3(-h.x,-h.y,-h.z), Vec3( h.x,-h.y,-h.z), Vec3( h.x, h.y,-h.z), Vec3(-h.x, h.y,-h.z),
		Vec3(-h.x,-h.y, h.z), Vec3( h.x,-h.y, h.z), Vec3( h.x, h.y, h.z), Vec3(-h.x, h.y, h.z) };
	static const uint16 faces[6][4] = {
		{ 1, 2, 6, 5 },   // +X
		{ 0, 4, 7, 3 },   // -X
		{ 3, 7, 6, 2 },   // +Y
		{ 0, 1, 5, 4 },   // -Y
		{ 4, 5, 6, 7 },   // +Z
		{ 0, 3, 2, 1 } }; // -Z
	for (uint f = 0; f < 6; ++f)
	{
		Polyhedron::Face face;
		face.mFirstVertex = (uint32)mPolyhedron.mFaceVertexIndices.size();
		face.mNumVertices = 4;
		for (uint i = 0; i < 4; ++i) mPolyhedron.mFaceVertexIndices.push_back(faces[f][i]);
		face.mPlane = TalPlane::sFromPointsCCW(mPolyhedron.mVertices[faces[f][0]], mPolyhedron.mVertices[faces[f][1]], mPolyhedron.mVertices[faces[f][2]]);
		mPolyhedron.mFaces.push_back(face);
	}
	mPolyhedron.BuildEdgesFromFaces();
}
void BoxShape::GetSupportingFace(const Vec3 &inDirection, const Vec3 &inScale, SupportingFace &outFace) const
{
	outFace.Clear();
	// Achse mit groesstem |Komponente| bestimmt die Flaeche
	Vec3 d = inDirection * inScale;
	uint axis = d.Abs3().GetHighestComponentIndex();
	bool positive = d[axis] > 0.0f;
	uint face = axis * 2 + (positive ? 0u : 1u);
	const Polyhedron::Face &f = mPolyhedron.mFaces[face];
	for (uint i = 0; i < f.mNumVertices; ++i)
		outFace.Add(mPolyhedron.mVertices[mPolyhedron.mFaceVertexIndices[f.mFirstVertex + i]] * inScale);
}
Polyhedron ScalePolyhedron(const Polyhedron &inPoly, const Vec3 &inScale)
{
	Polyhedron out = inPoly;
	for (uint i = 0; i < out.mVertices.size(); ++i) out.mVertices[i] = inPoly.mVertices[i] * inScale;
	const bool inside_out = IsScaleInsideOut(inScale);
	for (uint f = 0; f < out.mFaces.size(); ++f)
	{
		Polyhedron::Face &face = out.mFaces[f];
		uint16 *fv = &out.mFaceVertexIndices[face.mFirstVertex];
		if (inside_out)
			for (uint i = 0; i < face.mNumVertices / 2; ++i)
			{
				uint16 t = fv[i];
				fv[i] = fv[face.mNumVertices - 1 - i];
				fv[face.mNumVertices - 1 - i] = t;
			}
		face.mPlane = TalPlane::sFromPointsCCW(out.mVertices[fv[0]], out.mVertices[fv[1]], out.mVertices[fv[2]]);
	}
	if (inside_out) out.BuildEdgesFromFaces();
	return out;
}

MassProperties BoxShape::GetMassProperties() const
{
	MassProperties mp;
	mp.SetMassAndInertiaOfSolidBox(mHalfExtent * 2.0f, mDensity);
	return mp;
}
Vec3 BoxShape::GetSurfaceNormal(const SubShapeID &, const Vec3 &inLocalPos) const
{
	Vec3 rel(inLocalPos.x / mHalfExtent.x, inLocalPos.y / mHalfExtent.y, inLocalPos.z / mHalfExtent.z);
	uint axis = rel.Abs3().GetHighestComponentIndex();
	Vec3 n = Vec3::sZero();
	n[axis] = rel[axis] >= 0.0f ? 1.0f : -1.0f;
	return n;
}
bool BoxShape::CastRay(const RayCast &inRay, const SubShapeIDCreator &inCreator, RayCastResult &ioHit) const
{
	AABox box(-mHalfExtent, mHalfExtent);
	float f = box.RayCast(inRay.mOrigin, inRay.mDirection);
	if (f > 1.0f || f >= ioHit.mFraction) return false;
	ioHit.mFraction = f;
	ioHit.mSubShapeID2 = inCreator.GetID();
	return true;
}
void BoxShape::CastRay(const RayCast &inRay, const RayCastSettings &inSettings, const SubShapeIDCreator &inCreator, CollisionCollector<RayCastResult> &ioCollector) const
{
	RayCastResult r;
	r.mFraction = Min(1.0f + 1.0e-6f, ioCollector.GetEarlyOutFraction());
	if (CastRay(inRay, inCreator, r))
	{
		r.mBodyID = ioCollector.GetContext();
		ioCollector.AddHit(r);
	}
	else if (inSettings.mTreatConvexAsSolid && AABox(-mHalfExtent, mHalfExtent).Contains(inRay.mOrigin))
	{
		RayCastResult h; h.mFraction = 0.0f; h.mBodyID = ioCollector.GetContext(); h.mSubShapeID2 = inCreator.GetID();
		ioCollector.AddHit(h);
	}
}
void BoxShape::CollidePoint(const Vec3 &inPoint, const SubShapeIDCreator &inCreator, CollisionCollector<CollidePointResult> &ioCollector) const
{
	if (AABox(-mHalfExtent, mHalfExtent).Contains(inPoint))
	{
		CollidePointResult r; r.mBodyID = ioCollector.GetContext(); r.mSubShapeID2 = inCreator.GetID();
		ioCollector.AddHit(r);
	}
}
void BoxShape::GetTrianglesForDebug(std::vector<Vec3> &outTriangles, const Vec3 &inScale) const
{
	for (const Polyhedron::Face &f : mPolyhedron.mFaces)
		for (uint i = 1; i + 1 < f.mNumVertices; ++i)
		{
			outTriangles.push_back(mPolyhedron.mVertices[mPolyhedron.mFaceVertexIndices[f.mFirstVertex]] * inScale);
			outTriangles.push_back(mPolyhedron.mVertices[mPolyhedron.mFaceVertexIndices[f.mFirstVertex + i]] * inScale);
			outTriangles.push_back(mPolyhedron.mVertices[mPolyhedron.mFaceVertexIndices[f.mFirstVertex + i + 1]] * inScale);
		}
}
void BoxShape::SaveBinaryState(StreamOut &inStream) const
{
	Shape::SaveBinaryState(inStream);
	inStream.Write(mHalfExtent); inStream.Write(mConvexRadius); inStream.Write(mDensity);
}
uint64 BoxShape::GetContentHash() const
{
	uint64 h = Shape::GetContentHash();
	h = HashFloat(mHalfExtent.x, h); h = HashFloat(mHalfExtent.y, h); h = HashFloat(mHalfExtent.z, h);
	h = HashFloat(mConvexRadius, h); h = HashFloat(mDensity, h);
	return h;
}

} // namespace Talos
