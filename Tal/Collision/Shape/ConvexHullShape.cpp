#include "ConvexHullShape.h"
#include "ConvexShapes.h"
#include "../../../TalTools/ConvexHullBuilder.h"
#include <algorithm>

namespace Talos {

Result<Ref<ConvexHullShape>> ConvexHullShape::sCreate(const std::vector<Vec3> &inPoints, float inConvexRadius,
                                                      float inDensity, float inTolerance)
{
	using R = Result<Ref<ConvexHullShape>>;
	Result<ConvexHullResult> hr = ConvexHullBuilder::Build(inPoints, inTolerance);
	if (!hr.IsValid()) return R::Fail(hr.GetError(), hr.GetMessage());
	const ConvexHullResult &h = hr.Get();

	Ref<ConvexHullShape> shape = new ConvexHullShape();
	shape->mDensity = inDensity;
	shape->mPolyhedron.mVertices = h.mVertices;
	shape->mPolyhedron.mFaceVertexIndices = h.mFaceVertexIndices;
	for (const auto &f : h.mFaces)
	{
		Polyhedron::Face pf;
		pf.mFirstVertex = f.mFirstVertex; pf.mNumVertices = f.mNumVertices; pf.mPlane = f.mPlane;
		shape->mPolyhedron.mFaces.push_back(pf);
	}
	shape->mPolyhedron.BuildEdgesFromFaces();

	// Bounds
	for (const Vec3 &v : h.mVertices) shape->mLocalBounds.Encapsulate(v);

	// Triangulation der Flaechen
	for (const auto &f : shape->mPolyhedron.mFaces)
		for (uint i = 1; i + 1 < f.mNumVertices; ++i)
		{
			shape->mTriangles.push_back(shape->mPolyhedron.mFaceVertexIndices[f.mFirstVertex]);
			shape->mTriangles.push_back(shape->mPolyhedron.mFaceVertexIndices[f.mFirstVertex + i]);
			shape->mTriangles.push_back(shape->mPolyhedron.mFaceVertexIndices[f.mFirstVertex + i + 1]);
		}

	// Masse §14.5 (Mirtich)
	shape->mVolume = ComputeVolumeOfMesh(shape->mPolyhedron.mVertices.data(), shape->mTriangles.data(),
	                                     (uint)shape->mTriangles.size() / 3);
	shape->mMassProperties = ComputeMassPropertiesOfMesh(shape->mPolyhedron.mVertices.data(), shape->mTriangles.data(),
	                                                     (uint)shape->mTriangles.size() / 3, inDensity, &shape->mCenterOfMass);

	// Innenradius = kleinster Abstand des COM zu einer Flaeche
	float inner = 1.0e30f;
	for (const auto &f : shape->mPolyhedron.mFaces)
		inner = Min(inner, -f.mPlane.SignedDistance(shape->mCenterOfMass));
	shape->mInnerRadius = Max(0.0f, inner);

	// Shrink-Wrap fuer den Convex Radius (§3.2). Geht das nicht sauber -> Radius 0.
	if (inConvexRadius > 0.0f && inConvexRadius < shape->mInnerRadius * 0.5f)
	{
		std::vector<Vec3> shrunk;
		if (ConvexHullBuilder::ShrinkByConvexRadius(h, inConvexRadius, shrunk))
		{
			shape->mShrunkVertices = shrunk;
			shape->mConvexRadius = inConvexRadius;
		}
	}
	return R(shape);
}

void ConvexHullShape::GetSupportingFace(const Vec3 &inDirection, const Vec3 &inScale, SupportingFace &outFace) const
{
	outFace.Clear();
	if (mPolyhedron.mFaces.empty()) return;
	Vec3 d = inDirection * inScale;
	uint best = 0; float best_dot = -1.0e30f;
	for (uint f = 0; f < mPolyhedron.mFaces.size(); ++f)
	{
		float dot = mPolyhedron.mFaces[f].mPlane.mNormal.Dot(d);
		if (dot > best_dot) { best_dot = dot; best = f; }
	}
	const Polyhedron::Face &face = mPolyhedron.mFaces[best];
	for (uint i = 0; i < face.mNumVertices; ++i)
		outFace.Add(mPolyhedron.mVertices[mPolyhedron.mFaceVertexIndices[face.mFirstVertex + i]] * inScale);
}

Vec3 ConvexHullShape::GetSurfaceNormal(const SubShapeID &, const Vec3 &inLocalPos) const
{
	uint best = 0; float best_d = -1.0e30f;
	for (uint f = 0; f < mPolyhedron.mFaces.size(); ++f)
	{
		float d = mPolyhedron.mFaces[f].mPlane.SignedDistance(inLocalPos);
		if (d > best_d) { best_d = d; best = f; }
	}
	return mPolyhedron.mFaces.empty() ? Vec3::sAxisY() : mPolyhedron.mFaces[best].mPlane.mNormal;
}

bool ConvexHullShape::CastRay(const RayCast &inRay, const SubShapeIDCreator &inCreator, RayCastResult &ioHit) const
{
	// Strahl gegen Halbraum-Schnitt (konvexes Polytop)
	float t_enter = 0.0f, t_exit = 1.0f;
	for (const auto &f : mPolyhedron.mFaces)
	{
		float dn = inRay.mDirection.Dot(f.mPlane.mNormal);
		float dist = f.mPlane.SignedDistance(inRay.mOrigin);
		if (Abs(dn) < 1.0e-20f)
		{
			if (dist > 0.0f) return false;
		}
		else
		{
			float t = -dist / dn;
			if (dn < 0.0f) { if (t > t_enter) t_enter = t; }
			else           { if (t < t_exit)  t_exit = t; }
			if (t_enter > t_exit) return false;
		}
	}
	if (t_enter > 1.0f || t_enter >= ioHit.mFraction) return false;
	ioHit.mFraction = t_enter;
	ioHit.mSubShapeID2 = inCreator.GetID();
	return true;
}
void ConvexHullShape::CastRay(const RayCast &inRay, const RayCastSettings &inSettings, const SubShapeIDCreator &inCreator, CollisionCollector<RayCastResult> &ioCollector) const
{
	RayCastResult r; r.mFraction = Min(1.0f + 1.0e-6f, ioCollector.GetEarlyOutFraction());
	if (CastRay(inRay, inCreator, r)) { r.mBodyID = ioCollector.GetContext(); ioCollector.AddHit(r); }
}
void ConvexHullShape::CollidePoint(const Vec3 &inPoint, const SubShapeIDCreator &inCreator, CollisionCollector<CollidePointResult> &ioCollector) const
{
	for (const auto &f : mPolyhedron.mFaces)
		if (f.mPlane.SignedDistance(inPoint) > 0.0f) return;
	CollidePointResult r; r.mBodyID = ioCollector.GetContext(); r.mSubShapeID2 = inCreator.GetID();
	ioCollector.AddHit(r);
}
void ConvexHullShape::GetTrianglesForDebug(std::vector<Vec3> &outTriangles, const Vec3 &inScale) const
{
	for (uint32 i : mTriangles) outTriangles.push_back(mPolyhedron.mVertices[i] * inScale);
}
void ConvexHullShape::SaveBinaryState(StreamOut &inStream) const
{
	Shape::SaveBinaryState(inStream);
	inStream.WriteVector(mPolyhedron.mVertices);
	inStream.WriteVector(mPolyhedron.mFaceVertexIndices);
	uint32 nf = (uint32)mPolyhedron.mFaces.size();
	inStream.Write(nf);
	for (const auto &f : mPolyhedron.mFaces) { inStream.Write(f.mFirstVertex); inStream.Write(f.mNumVertices); inStream.Write(f.mPlane); }
	inStream.Write(mConvexRadius); inStream.Write(mDensity);
}
uint64 ConvexHullShape::GetContentHash() const
{
	uint64 h = Shape::GetContentHash();
	for (const Vec3 &v : mPolyhedron.mVertices) { h = HashFloat(v.x, h); h = HashFloat(v.y, h); h = HashFloat(v.z, h); }
	h = HashFloat(mConvexRadius, h); h = HashFloat(mDensity, h);
	return h;
}
ShapeStats ConvexHullShape::GetStats() const
{
	ShapeStats s;
	s.mSizeBytes = sizeof(*this) + mPolyhedron.mVertices.size() * sizeof(Vec3)
	             + mPolyhedron.mFaceVertexIndices.size() * sizeof(uint16)
	             + mPolyhedron.mFaces.size() * sizeof(Polyhedron::Face)
	             + mPolyhedron.mEdges.size() * sizeof(Polyhedron::Edge);
	s.mNumTriangles = (uint)mTriangles.size() / 3;
	return s;
}

} // namespace Talos
