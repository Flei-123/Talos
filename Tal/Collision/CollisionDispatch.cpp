#include "CollisionDispatch.h"
#include "Shape/SimpleShapes.h"
#include "Shape/ConvexShapes.h"
#include "../Geometry/SAT.h"
#include "../Geometry/GJK.h"
#include <algorithm>

namespace Talos {

// ---------------------------------------------------------------- Plane vs Convex
static bool CollidePlaneVsConvex(const PlaneShape &inPlane, const Mat44 &inPlaneTransform,
                                 const ConvexShape &inConvex, const Mat44 &inConvexTransform, const Vec3 &inConvexScale,
                                 float inMaxSeparation, ContactManifold &outManifold)
{
	outManifold.Clear();
	Vec3 world_normal = inPlaneTransform.Multiply3x3(inPlane.GetPlane().mNormal).Normalized();
	Vec3 point_on_plane = inPlaneTransform * (inPlane.GetPlane().mNormal * -inPlane.GetPlane().mConstant);
	TalPlane world_plane = TalPlane::sFromPointAndNormal(point_on_plane, world_normal);

	// Stuetzflaeche des konvexen Shapes in Richtung -n
	SupportingFace face;
	inConvex.GetSupportingFace(inConvexTransform.Multiply3x3Transposed(-world_normal), inConvexScale, face);

	std::vector<Vec3> pts; std::vector<float> depths;
	if (face.mNumVertices == 0)
	{
		Vec3 s = inConvex.GetSupport(inConvexTransform.Multiply3x3Transposed(-world_normal), inConvexScale, true);
		pts.push_back(inConvexTransform * s);
		depths.push_back(-world_plane.SignedDistance(pts[0]));
	}
	else
	{
		for (uint i = 0; i < face.mNumVertices; ++i)
		{
			Vec3 p = inConvexTransform * face.mVertices[i];
			pts.push_back(p);
			depths.push_back(-world_plane.SignedDistance(p));
		}
	}
	std::vector<Vec3> keep_pts; std::vector<float> keep_depths; std::vector<uint32> ids;
	for (uint i = 0; i < pts.size(); ++i)
		if (-depths[i] <= inMaxSeparation) { keep_pts.push_back(pts[i]); keep_depths.push_back(depths[i]); ids.push_back(i); }
	if (keep_pts.empty()) return false;

	std::vector<uint> reduced;
	SAT::ReduceContactPoints(keep_pts, keep_depths, world_normal, cMaxContactPoints, reduced);
	std::sort(reduced.begin(), reduced.end());

	outManifold.mWorldSpaceNormal = world_normal;   // zeigt von der Ebene (Shape 1) weg
	outManifold.mNumPoints = 0;
	float deepest = -1.0e30f;
	for (uint idx : reduced)
	{
		if (outManifold.mNumPoints >= cMaxContactPoints) break;
		ManifoldPoint mp;
		mp.mPosition2 = keep_pts[idx];
		mp.mPosition1 = keep_pts[idx] + world_normal * keep_depths[idx];
		mp.mSeparation = -keep_depths[idx];
		mp.mFeatureID = ids[idx];
		deepest = Max(deepest, keep_depths[idx]);
		outManifold.mPoints[outManifold.mNumPoints++] = mp;
	}
	outManifold.mPenetrationDepth = deepest;
	return outManifold.mNumPoints > 0;
}

// ---------------------------------------------------------------- Dispatch
void CollisionDispatch::sCollideShapeVsShape(const Shape *inShape1, const RMat44 &inTransform1, const Vec3 &inScale1,
                                             const Shape *inShape2, const RMat44 &inTransform2, const Vec3 &inScale2,
                                             const SubShapeIDCreator &inCreator1, const SubShapeIDCreator &inCreator2,
                                             float inMaxSeparation, std::vector<ContactManifold> &outManifolds)
{
	if (inShape1 == nullptr || inShape2 == nullptr) return;
	if (inShape1->GetType() == EShapeType::Empty || inShape2->GetType() == EShapeType::Empty) return;

	// Zusammengesetzte/dekorierte Shapes rekursiv aufloesen
	extern bool TalExpandCompound(const Shape *, const RMat44 &, const Vec3 &, const SubShapeIDCreator &,
	                              const Shape *, const RMat44 &, const Vec3 &, const SubShapeIDCreator &,
	                              float, std::vector<ContactManifold> &, bool);
	if (TalExpandCompound(inShape1, inTransform1, inScale1, inCreator1, inShape2, inTransform2, inScale2, inCreator2,
	                      inMaxSeparation, outManifolds, false)) return;
	if (TalExpandCompound(inShape2, inTransform2, inScale2, inCreator2, inShape1, inTransform1, inScale1, inCreator1,
	                      inMaxSeparation, outManifolds, true)) return;

	// Plane
	if (inShape1->GetType() == EShapeType::Plane && inShape2->GetType() == EShapeType::Convex)
	{
		ContactManifold m;
		if (CollidePlaneVsConvex(*(const PlaneShape *)inShape1, inTransform1, *(const ConvexShape *)inShape2, inTransform2, inScale2, inMaxSeparation, m))
		{
			m.mSubShapeID1 = inCreator1.GetID(); m.mSubShapeID2 = inCreator2.GetID();
			outManifolds.push_back(m);
		}
		return;
	}
	if (inShape2->GetType() == EShapeType::Plane && inShape1->GetType() == EShapeType::Convex)
	{
		ContactManifold m;
		if (CollidePlaneVsConvex(*(const PlaneShape *)inShape2, inTransform2, *(const ConvexShape *)inShape1, inTransform1, inScale1, inMaxSeparation, m))
		{
			m.SwapShapes();
			m.mSubShapeID1 = inCreator1.GetID(); m.mSubShapeID2 = inCreator2.GetID();
			outManifolds.push_back(m);
		}
		return;
	}

	// Konvex gegen Konvex
	if (inShape1->GetType() == EShapeType::Convex && inShape2->GetType() == EShapeType::Convex)
	{
		ContactManifold m;
		if (CollideConvexVsConvex(*(const ConvexShape *)inShape1, inTransform1, inScale1,
		                          *(const ConvexShape *)inShape2, inTransform2, inScale2, inMaxSeparation, m))
		{
			m.mSubShapeID1 = inCreator1.GetID(); m.mSubShapeID2 = inCreator2.GetID();
			outManifolds.push_back(m);
		}
		return;
	}
}

void CollisionDispatch::sCollideShapeVsShapeQuery(const Shape *inShape1, const RMat44 &inTransform1, const Vec3 &inScale1,
                                                  const Shape *inShape2, const RMat44 &inTransform2, const Vec3 &inScale2,
                                                  const SubShapeIDCreator &inCreator1, const SubShapeIDCreator &inCreator2,
                                                  const CollideShapeSettings &inSettings, CollisionCollector<CollideShapeResult> &ioCollector)
{
	std::vector<ContactManifold> manifolds;
	sCollideShapeVsShape(inShape1, inTransform1, inScale1, inShape2, inTransform2, inScale2,
	                     inCreator1, inCreator2, inSettings.mMaxSeparationDistance, manifolds);
	for (const ContactManifold &m : manifolds)
		for (uint i = 0; i < m.mNumPoints; ++i)
		{
			CollideShapeResult r;
			r.mContactPointOn1 = m.mPoints[i].mPosition1;
			r.mContactPointOn2 = m.mPoints[i].mPosition2;
			r.mPenetrationAxis = m.mWorldSpaceNormal;
			r.mPenetrationDepth = -m.mPoints[i].mSeparation;
			r.mSubShapeID1 = m.mSubShapeID1;
			r.mSubShapeID2 = m.mSubShapeID2;
			r.mBodyID2 = ioCollector.GetContext();
			if (ioCollector.ShouldEarlyOut()) return;
			ioCollector.AddHit(r);
		}
}

void CollisionDispatch::sCastShapeVsShape(const Shape *inShape1, const RMat44 &inTransform1, const Vec3 &inScale1, const Vec3 &inDirection,
                                          const Shape *inShape2, const RMat44 &inTransform2, const Vec3 &inScale2,
                                          const SubShapeIDCreator &inCreator1, const SubShapeIDCreator &inCreator2,
                                          const ShapeCastSettings &inSettings, CollisionCollector<ShapeCastResult> &ioCollector)
{
	// Konservativer, aber korrekter Weg: konvexer Sweep per GJK-CastShape.
	// Nicht-konvexe Ziele werden ueber die Dispatch-Expansion aufgeloest.
	extern void TalCastConvexVsShape(const Shape *, const RMat44 &, const Vec3 &, const Vec3 &,
	                                 const Shape *, const RMat44 &, const Vec3 &,
	                                 const SubShapeIDCreator &, const SubShapeIDCreator &,
	                                 const ShapeCastSettings &, CollisionCollector<ShapeCastResult> &);
	TalCastConvexVsShape(inShape1, inTransform1, inScale1, inDirection, inShape2, inTransform2, inScale2,
	                     inCreator1, inCreator2, inSettings, ioCollector);
}

} // namespace Talos
