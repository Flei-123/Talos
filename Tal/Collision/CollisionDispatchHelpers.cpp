// Hilfsfunktionen fuer die Dispatch-Matrix — Expansion von Compound/Decorated/Mesh
// und der generische konvexe Sweep (§3.4, §9.2, §9.3)
#include "CollisionDispatch.h"
#include "Shape/SimpleShapes.h"
#include "Shape/ConvexShapes.h"
#include "Shape/CompoundShape.h"
#include "Shape/DecoratedShape.h"
#include "Shape/MeshShape.h"
#include "Shape/HeightFieldShape.h"
#include "../Geometry/GJK.h"
#include <algorithm>

namespace Talos {

// Gibt true zurueck, wenn inShape1 aufgeloest wurde (und damit alles erledigt ist).
bool TalExpandCompound(const Shape *inShape1, const RMat44 &inTransform1, const Vec3 &inScale1, const SubShapeIDCreator &inCreator1,
                       const Shape *inShape2, const RMat44 &inTransform2, const Vec3 &inScale2, const SubShapeIDCreator &inCreator2,
                       float inMaxSeparation, std::vector<ContactManifold> &outManifolds, bool inSwapped)
{
	switch (inShape1->GetSubType())
	{
	case EShapeSubType::StaticCompound:
	case EShapeSubType::MutableCompound:
	{
		const CompoundShape *c = (const CompoundShape *)inShape1;
		uint bits = BitsNeeded(Max<uint32>(1, c->GetNumSubShapes()));
		AABox other_local;
		{
			// Bounds des anderen Shapes im lokalen Raum dieses Compounds
			RMat44 inv = inTransform1.InversedRotationTranslation();
			AABox w = inShape2->GetWorldSpaceBounds(inTransform2, inScale2);
			w.ExpandBy(Vec3::sReplicate(inMaxSeparation));
			other_local = w.Transformed(inv);
			other_local = AABox(other_local.mMin / inScale1, other_local.mMax / inScale1);
			AABox fix(Vec3::sMin(other_local.mMin, other_local.mMax), Vec3::sMax(other_local.mMin, other_local.mMax));
			other_local = fix;
		}
		for (uint i = 0; i < c->GetNumSubShapes(); ++i)
		{
			const CompoundShape::SubShape &ss = c->GetSubShape(i);
			AABox sub_bounds = ss.mShape->GetLocalBounds().Transformed(Mat44::sRotationTranslation(ss.mRotation, ss.mPosition));
			if (!sub_bounds.Overlaps(other_local)) continue;
			RMat44 t = inTransform1;
			Mat44 local = Mat44::sRotationTranslation(ss.mRotation, ss.mPosition * inScale1);
			RMat44 sub_t = t * local;
			std::vector<ContactManifold> sub;
			SubShapeIDCreator c1 = inCreator1.PushID(i, bits);
			if (inSwapped)
			{
				CollisionDispatch::sCollideShapeVsShape(inShape2, inTransform2, inScale2, ss.mShape.GetPtr(), sub_t, inScale1,
				                                        inCreator2, c1, inMaxSeparation, sub);
			}
			else
			{
				CollisionDispatch::sCollideShapeVsShape(ss.mShape.GetPtr(), sub_t, inScale1, inShape2, inTransform2, inScale2,
				                                        c1, inCreator2, inMaxSeparation, sub);
			}
			for (ContactManifold &m : sub) outManifolds.push_back(m);
		}
		return true;
	}
	case EShapeSubType::RotatedTranslated:
	{
		const RotatedTranslatedShape *d = (const RotatedTranslatedShape *)inShape1;
		RMat44 t = inTransform1 * Mat44::sRotationTranslation(d->GetRotation(), d->GetPosition() * inScale1);
		std::vector<ContactManifold> sub;
		if (inSwapped) CollisionDispatch::sCollideShapeVsShape(inShape2, inTransform2, inScale2, d->GetInnerShape(), t, inScale1, inCreator2, inCreator1, inMaxSeparation, sub);
		else CollisionDispatch::sCollideShapeVsShape(d->GetInnerShape(), t, inScale1, inShape2, inTransform2, inScale2, inCreator1, inCreator2, inMaxSeparation, sub);
		for (ContactManifold &m : sub) outManifolds.push_back(m);
		return true;
	}
	case EShapeSubType::Scaled:
	{
		const ScaledShape *d = (const ScaledShape *)inShape1;
		Vec3 s = inScale1 * d->GetScale();
		std::vector<ContactManifold> sub;
		if (inSwapped) CollisionDispatch::sCollideShapeVsShape(inShape2, inTransform2, inScale2, d->GetInnerShape(), inTransform1, s, inCreator2, inCreator1, inMaxSeparation, sub);
		else CollisionDispatch::sCollideShapeVsShape(d->GetInnerShape(), inTransform1, s, inShape2, inTransform2, inScale2, inCreator1, inCreator2, inMaxSeparation, sub);
		for (ContactManifold &m : sub) outManifolds.push_back(m);
		return true;
	}
	case EShapeSubType::OffsetCenterOfMass:
	{
		const OffsetCenterOfMassShape *d = (const OffsetCenterOfMassShape *)inShape1;
		std::vector<ContactManifold> sub;
		if (inSwapped) CollisionDispatch::sCollideShapeVsShape(inShape2, inTransform2, inScale2, d->GetInnerShape(), inTransform1, inScale1, inCreator2, inCreator1, inMaxSeparation, sub);
		else CollisionDispatch::sCollideShapeVsShape(d->GetInnerShape(), inTransform1, inScale1, inShape2, inTransform2, inScale2, inCreator1, inCreator2, inMaxSeparation, sub);
		for (ContactManifold &m : sub) outManifolds.push_back(m);
		return true;
	}
	case EShapeSubType::Mesh:
	case EShapeSubType::HeightField:
	{
		if (inShape2->GetType() != EShapeType::Convex) return false;
		// Dreiecke im ueberlappenden Bereich sammeln (BVH-Traversal) §3.2
		RMat44 inv = inTransform1.InversedRotationTranslation();
		AABox w = inShape2->GetWorldSpaceBounds(inTransform2, inScale2);
		w.ExpandBy(Vec3::sReplicate(inMaxSeparation));
		AABox local = w.Transformed(inv);
		AABox scaled(Vec3::sMin(local.mMin / inScale1, local.mMax / inScale1), Vec3::sMax(local.mMin / inScale1, local.mMax / inScale1));

		std::vector<TriangleHit> tris;
		if (inShape1->GetSubType() == EShapeSubType::Mesh) ((const MeshShape *)inShape1)->CollectTriangles(scaled, tris);
		else ((const HeightFieldShape *)inShape1)->CollectTriangles(scaled, tris);

		uint bits = inShape1->GetSubShapeIDBitsRecursive();
		for (const TriangleHit &t : tris)
		{
			TriangleShape tri(t.mV[0] * inScale1, t.mV[1] * inScale1, t.mV[2] * inScale1);
			tri.mActiveEdges = t.mActiveEdges;
			SubShapeIDCreator c1 = inCreator1.PushID(t.mTriangleIndex, bits);
			ContactManifold m;
			bool hit;
			if (inSwapped)
			{
				hit = CollideConvexVsConvex(*(const ConvexShape *)inShape2, inTransform2, inScale2, tri, inTransform1, Vec3::sOne(), inMaxSeparation, m);
				if (hit) { m.mSubShapeID1 = inCreator2.GetID(); m.mSubShapeID2 = c1.GetID(); }
			}
			else
			{
				hit = CollideConvexVsConvex(tri, inTransform1, Vec3::sOne(), *(const ConvexShape *)inShape2, inTransform2, inScale2, inMaxSeparation, m);
				if (hit) { m.mSubShapeID1 = c1.GetID(); m.mSubShapeID2 = inCreator2.GetID(); }
			}
			if (!hit) continue;
			// §14.3 Active-Edge-Behandlung. Die Normale nur zurueckzudrehen reicht
			// NICHT: der Kontakt eines Nachbardreiecks sitzt dann zwar mit richtiger
			// Normale, aber am falschen ORT (auf der gemeinsamen Kante) und mit zu
			// kleiner TIEFE. Eine Kugel, die senkrecht auf ein ebenes Netz faellt,
			// bekam dadurch zwei Kontakte verschiedener Tiefe an verschiedenen
			// Stellen -> Drehmoment -> sie rollte mit 1,4 m/s davon, obwohl sie
			// senkrecht aufgeschlagen ist (A28; auf einem Box-Boden exakt 0).
			// Deshalb: Kontakt, der von einer INAKTIVEN Kante kommt, wird verworfen.
			// Das Nachbardreieck, zu dem die Flaeche gehoert, liefert ihn richtig.
			Vec3 tri_normal = inTransform1.Multiply3x3((t.mV[1] - t.mV[0]).Cross(t.mV[2] - t.mV[0])).NormalizedOr(Vec3::sAxisY());
			Vec3 n = inSwapped ? -m.mWorldSpaceNormal : m.mWorldSpaceNormal;
			if (t.mActiveEdges != 0b111 && n.Dot(tri_normal) < 0.999f)
			{
				// Liegt der Kontaktpunkt an einer INAKTIVEN Kante? Dann ist er ein
				// Artefakt. Sitzt er an einer AKTIVEN Kante (echter Netzrand oder
				// konvexe Kante), muss er erhalten bleiben — sonst faellt ein Koerper
				// an der Netzkante durch.
				Vec3 local = (inTransform1.InversedRotationTranslation() * m.mPoints[0].mPosition1) / inScale1;
				uint  nearest_edge = 0;
				float nearest_dist2 = cFloatMax;
				for (uint e = 0; e < 3; ++e)
				{
					Vec3 a = t.mV[e], b2 = t.mV[(e + 1) % 3];
					Vec3 ab = b2 - a;
					float len2 = ab.LengthSq();
					float u = len2 > 0.0f ? Clamp((local - a).Dot(ab) / len2, 0.0f, 1.0f) : 0.0f;
					float d2 = (local - (a + ab * u)).LengthSq();
					if (d2 < nearest_dist2) { nearest_dist2 = d2; nearest_edge = e; }
				}
				const bool edge_inactive = (t.mActiveEdges & (1u << nearest_edge)) == 0;
				if (edge_inactive) continue;                  // Artefakt: verwerfen
				Vec3 corrected = tri_normal;                  // echte Kante: Normale glaetten
				if (inSwapped) m.mWorldSpaceNormal = -corrected; else m.mWorldSpaceNormal = corrected;
			}
			outManifolds.push_back(m);
		}
		return true;
	}
	default:
		return false;
	}
}

// ---------------------------------------------------------------- Shape Cast
void TalCastConvexVsShape(const Shape *inShape1, const RMat44 &inTransform1, const Vec3 &inScale1, const Vec3 &inDirection,
                          const Shape *inShape2, const RMat44 &inTransform2, const Vec3 &inScale2,
                          const SubShapeIDCreator &inCreator1, const SubShapeIDCreator &inCreator2,
                          const ShapeCastSettings &inSettings, CollisionCollector<ShapeCastResult> &ioCollector)
{
	if (inShape1 == nullptr || inShape2 == nullptr || inShape1->GetType() != EShapeType::Convex) return;
	const ConvexShape *c1 = (const ConvexShape *)inShape1;

	auto CastAgainstConvex = [&](const ConvexShape &inC2, const RMat44 &inT2, const Vec3 &inS2, const SubShapeID &inID2)
	{
		TransformedConvexSupport s1(*c1, inTransform1, inScale1, true);
		TransformedConvexSupport s2(inC2, inT2, inS2, true);
		GJKClosestPoint<TransformedConvexSupport, TransformedConvexSupport> gjk;
		float lambda = ioCollector.GetEarlyOutFraction();
		if (lambda > 1.0f) lambda = 1.0f;
		Vec3 pa, pb, n;
		if (!gjk.CastShape(s1, s2, inDirection, 1.0e-4f, lambda, pa, pb, n)) return;
		if (lambda < 0.0f || lambda > 1.0f) return;
		ShapeCastResult r;
		r.mFraction = lambda;
		r.mContactPointOn1 = pa;
		r.mContactPointOn2 = pb;
		r.mPenetrationAxis = n.NormalizedOr(-inDirection.NormalizedOr(Vec3::sAxisY()));
		r.mPenetrationDepth = 0.0f;
		r.mSubShapeID1 = inCreator1.GetID();
		r.mSubShapeID2 = inID2;
		r.mBodyID2 = ioCollector.GetContext();
		ioCollector.AddHit(r);
	};

	switch (inShape2->GetSubType())
	{
	case EShapeSubType::StaticCompound:
	case EShapeSubType::MutableCompound:
	{
		const CompoundShape *c = (const CompoundShape *)inShape2;
		uint bits = BitsNeeded(Max<uint32>(1, c->GetNumSubShapes()));
		for (uint i = 0; i < c->GetNumSubShapes(); ++i)
		{
			const CompoundShape::SubShape &ss = c->GetSubShape(i);
			RMat44 t = inTransform2 * Mat44::sRotationTranslation(ss.mRotation, ss.mPosition * inScale2);
			TalCastConvexVsShape(inShape1, inTransform1, inScale1, inDirection, ss.mShape.GetPtr(), t, inScale2,
			                     inCreator1, inCreator2.PushID(i, bits), inSettings, ioCollector);
		}
		return;
	}
	case EShapeSubType::RotatedTranslated:
	{
		const RotatedTranslatedShape *d = (const RotatedTranslatedShape *)inShape2;
		RMat44 t = inTransform2 * Mat44::sRotationTranslation(d->GetRotation(), d->GetPosition() * inScale2);
		TalCastConvexVsShape(inShape1, inTransform1, inScale1, inDirection, d->GetInnerShape(), t, inScale2, inCreator1, inCreator2, inSettings, ioCollector);
		return;
	}
	case EShapeSubType::Scaled:
	{
		const ScaledShape *d = (const ScaledShape *)inShape2;
		TalCastConvexVsShape(inShape1, inTransform1, inScale1, inDirection, d->GetInnerShape(), inTransform2, inScale2 * d->GetScale(), inCreator1, inCreator2, inSettings, ioCollector);
		return;
	}
	case EShapeSubType::OffsetCenterOfMass:
	{
		const OffsetCenterOfMassShape *d = (const OffsetCenterOfMassShape *)inShape2;
		TalCastConvexVsShape(inShape1, inTransform1, inScale1, inDirection, d->GetInnerShape(), inTransform2, inScale2, inCreator1, inCreator2, inSettings, ioCollector);
		return;
	}
	case EShapeSubType::Mesh:
	case EShapeSubType::HeightField:
	{
		RMat44 inv = inTransform2.InversedRotationTranslation();
		AABox w = inShape1->GetWorldSpaceBounds(inTransform1, inScale1);
		AABox swept = w;
		swept.Encapsulate(AABox(w.mMin + inDirection, w.mMax + inDirection));
		AABox local = swept.Transformed(inv);
		AABox scaled(Vec3::sMin(local.mMin / inScale2, local.mMax / inScale2), Vec3::sMax(local.mMin / inScale2, local.mMax / inScale2));
		std::vector<TriangleHit> tris;
		if (inShape2->GetSubType() == EShapeSubType::Mesh) ((const MeshShape *)inShape2)->CollectTriangles(scaled, tris);
		else ((const HeightFieldShape *)inShape2)->CollectTriangles(scaled, tris);
		uint bits = inShape2->GetSubShapeIDBitsRecursive();
		for (const TriangleHit &t : tris)
		{
			TriangleShape tri(t.mV[0] * inScale2, t.mV[1] * inScale2, t.mV[2] * inScale2);
			CastAgainstConvex(tri, inTransform2, Vec3::sOne(), inCreator2.PushID(t.mTriangleIndex, bits).GetID());
		}
		return;
	}
	case EShapeSubType::Plane:
	{
		// Analytisch: Support in Richtung -n gegen die Ebene
		const PlaneShape *p = (const PlaneShape *)inShape2;
		Vec3 n = inTransform2.Multiply3x3(p->GetPlane().mNormal).Normalized();
		Vec3 pt = inTransform2 * (p->GetPlane().mNormal * -p->GetPlane().mConstant);
		TalPlane wp = TalPlane::sFromPointAndNormal(pt, n);
		Vec3 support = inTransform1 * c1->GetSupport(inTransform1.Multiply3x3Transposed(-n), inScale1, true);
		float d0 = wp.SignedDistance(support);
		float dd = inDirection.Dot(n);
		if (dd >= 0.0f) return;
		float lambda = -d0 / dd;
		if (lambda < 0.0f) lambda = 0.0f;
		if (lambda > 1.0f || lambda >= ioCollector.GetEarlyOutFraction()) return;
		ShapeCastResult r;
		r.mFraction = lambda;
		r.mContactPointOn1 = support + inDirection * lambda;
		r.mContactPointOn2 = r.mContactPointOn1;
		r.mPenetrationAxis = -n;
		r.mSubShapeID1 = inCreator1.GetID();
		r.mSubShapeID2 = inCreator2.GetID();
		r.mBodyID2 = ioCollector.GetContext();
		ioCollector.AddHit(r);
		return;
	}
	case EShapeSubType::Empty: return;
	default:
		if (inShape2->GetType() == EShapeType::Convex)
			CastAgainstConvex(*(const ConvexShape *)inShape2, inTransform2, inScale2, inCreator2.GetID());
		return;
	}
}

} // namespace Talos
