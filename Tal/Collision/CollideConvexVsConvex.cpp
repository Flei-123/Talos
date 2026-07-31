#include "ContactManifold.h"
#include "../Geometry/SAT.h"
#include "../Geometry/GJK.h"
#include "../Geometry/EPA.h"
#include "../Geometry/MPR.h"
#include <algorithm>

namespace Talos {

SATStats gSATStats;

namespace {

struct ClipPoint { Vec3 mPos; uint32 mID; };

// §3.3: Toleranzen gegen Splitter-Punkte bei deckungsgleichen Flaechen
static constexpr float cClipTolerance = 1.0e-4f;
static constexpr float cWeldTolerance = 1.0e-3f;

// §3.3/§13.7 Manifold-Flip-Flop: Ein Schnittpunkt, der praktisch AUF einer
// Ecke der Eingangsflaeche liegt, ist geometrisch dieselbe Stelle wie diese Ecke.
// Bekommt er trotzdem eine eigene "geclippt"-ID, wechselt die Feature-ID sobald
// die Flaechen um Bruchteile eines Millimeters gegeneinander driften — und mit
// ihr geht der Warm-Start-Impuls fuer diesen Punkt verloren.
// Gemessen (A7, Samples/DiagManifold): ein 30-Block-Turm stand 5 s voellig still,
// dann kippten in EINEM Tick die IDs von 00001000..1003 auf 80011000/00001000/
// 00001001/80021002, der Warm-Start-Impuls fiel von 568 auf 529 — der Turm fiel um.
// Deshalb: liegt der Schnittpunkt innerhalb der Schweisstoleranz an einer Ecke,
// erbt er DEREN ID. Die Regel "Warm Start ueber Feature-IDs, nicht ueber
// Positionen" (§3.3) bleibt damit unangetastet — die IDs werden nur stabil.
static uint32 StableClipID(const Vec3 &inPoint, const ClipPoint &inPrev, const ClipPoint &inCur,
                           uint32 inPlaneID, uint32 inFallbackID)
{
	const float tol2 = cWeldTolerance * cWeldTolerance;
	if ((inPoint - inPrev.mPos).LengthSq() <= tol2) return inPrev.mID;
	if ((inPoint - inCur.mPos).LengthSq() <= tol2) return inCur.mID;
	return 0x80000000u | (inPlaneID << 16) | (inFallbackID & 0xffffu);
}

// Sutherland-Hodgman mit Feature-ID-Mitfuehrung (§3.3)
void ClipAgainstPlane(const std::vector<ClipPoint> &inPoly, const TalPlane &inPlane, uint32 inPlaneID,
                      std::vector<ClipPoint> &outPoly)
{
	outPoly.clear();
	uint n = (uint)inPoly.size();
	if (n == 0) return;
	ClipPoint prev = inPoly[n - 1];
	float prev_d = inPlane.SignedDistance(prev.mPos);
	for (uint i = 0; i < n; ++i)
	{
		const ClipPoint &cur = inPoly[i];
		float cur_d = inPlane.SignedDistance(cur.mPos);
		if (cur_d <= 0.0f)
		{
			if (prev_d > 0.0f)
			{
				float t = prev_d / (prev_d - cur_d);
				Vec3 p = prev.mPos + (cur.mPos - prev.mPos) * t;
				outPoly.push_back({ p, StableClipID(p, prev, cur, inPlaneID, cur.mID) });
			}
			outPoly.push_back(cur);
		}
		else if (prev_d <= 0.0f)
		{
			float t = prev_d / (prev_d - cur_d);
			Vec3 p = prev.mPos + (cur.mPos - prev.mPos) * t;
			outPoly.push_back({ p, StableClipID(p, prev, cur, inPlaneID, prev.mID) });
		}
		prev = cur; prev_d = cur_d;
	}
}

// Naechste Punkte zweier Strecken
void ClosestPointsSegmentSegment(const Vec3 &p1, const Vec3 &q1, const Vec3 &p2, const Vec3 &q2, Vec3 &outC1, Vec3 &outC2)
{
	Vec3 d1 = q1 - p1, d2 = q2 - p2, r = p1 - p2;
	float a = d1.LengthSq(), e = d2.LengthSq(), f = d2.Dot(r);
	float s, t;
	if (a <= 1.0e-12f && e <= 1.0e-12f) { outC1 = p1; outC2 = p2; return; }
	if (a <= 1.0e-12f) { s = 0.0f; t = Clamp(f / e, 0.0f, 1.0f); }
	else
	{
		float c = d1.Dot(r);
		if (e <= 1.0e-12f) { t = 0.0f; s = Clamp(-c / a, 0.0f, 1.0f); }
		else
		{
			float b = d1.Dot(d2);
			float denom = a * e - b * b;
			s = denom > 1.0e-12f ? Clamp((b * f - c * e) / denom, 0.0f, 1.0f) : 0.0f;
			t = (b * s + f) / e;
			if (t < 0.0f) { t = 0.0f; s = Clamp(-c / a, 0.0f, 1.0f); }
			else if (t > 1.0f) { t = 1.0f; s = Clamp((b - c) / a, 0.0f, 1.0f); }
		}
	}
	outC1 = p1 + d1 * s;
	outC2 = p2 + d2 * t;
}

void TransformFace(const SupportingFace &inFace, const Mat44 &inTransform, std::vector<ClipPoint> &outPoly, uint32 inBase)
{
	outPoly.clear();
	for (uint i = 0; i < inFace.mNumVertices; ++i)
		outPoly.push_back({ inTransform * inFace.mVertices[i], inBase + i });
}

} // anonymous

bool CollideConvexVsConvex(const ConvexShape &inShape1, const Mat44 &inTransform1, const Vec3 &inScale1,
                           const ConvexShape &inShape2, const Mat44 &inTransform2, const Vec3 &inScale2,
                           float inMaxSeparation, ContactManifold &outManifold)
{
	outManifold.Clear();

	// ------------------------------------------------------------------ 1) Achse
	Vec3 normal;              // Welt, von 1 nach 2
	float separation;         // > 0 = getrennt
	Vec3 witness1, witness2;

	const Polyhedron *poly1 = inShape1.GetPolyhedron();
	const Polyhedron *poly2 = inShape2.GetPolyhedron();
	bool use_sat = poly1 != nullptr && poly2 != nullptr && poly1->IsValid() && poly2->IsValid();
	// Achtung: die Polyeder-Daten beschreiben bereits die VOLLE Form (inkl. Convex
	// Radius). Nur der GJK-Pfad arbeitet auf den geschrumpften Shapes und muss die
	// Radien wieder addieren.
	float r1 = use_sat ? 0.0f : inShape1.GetScaledConvexRadius(inScale1);
	float r2 = use_sat ? 0.0f : inShape2.GetScaledConvexRadius(inScale2);

	if (use_sat)
	{
		// --- SAT mit Gauss-Map-Pruning (§3.2), gerechnet im Raum von Shape 1
		Mat44 t2_to_1 = inTransform1.InversedRotationTranslation() * inTransform2;
		// A27: ScalePolyhedron dreht bei gespiegelter Skalierung die Umlaufrichtung
		// mit. Vorher wurden die Ebenen aus der ALTEN Reihenfolge im CCW-Sinn neu
		// gebaut -> Normalen nach innen -> SAT fand nie eine Ueberlappung.
		Polyhedron scaled1 = ScalePolyhedron(*poly1, inScale1);
		Polyhedron scaled2 = ScalePolyhedron(*poly2, inScale2);
		const std::vector<Vec3> &a_verts = scaled1.mVertices;

		std::vector<Vec3> b_verts(scaled2.mVertices.size());
		for (uint i = 0; i < scaled2.mVertices.size(); ++i) b_verts[i] = t2_to_1 * scaled2.mVertices[i];
		std::vector<Vec3> b_normals(scaled2.mFaces.size());
		for (uint i = 0; i < scaled2.mFaces.size(); ++i) b_normals[i] = t2_to_1.Multiply3x3(scaled2.mFaces[i].mPlane.mNormal).Normalized();

		SAT::FaceQuery fa = SAT::QueryFaceDirections(scaled1, b_verts);
		// Flaechen von B: in B's Raum rechnen
		std::vector<Vec3> a_in_b(a_verts.size());
		Mat44 t1_to_2 = inTransform2.InversedRotationTranslation() * inTransform1;
		for (uint i = 0; i < a_verts.size(); ++i) a_in_b[i] = t1_to_2 * a_verts[i];
		SAT::FaceQuery fb = SAT::QueryFaceDirections(scaled2, a_in_b);

		Vec3 centroid_a = Vec3::sZero();
		for (const Vec3 &v : a_verts) centroid_a += v;
		centroid_a = centroid_a / (float)a_verts.size();
		SAT::EdgeQuery eq = SAT::QueryEdgeDirections(scaled1, scaled2, b_verts, b_normals, centroid_a,
		                                             &gSATStats.mEdgePairsTested, &gSATStats.mEdgePairsTotal);

		// §3.3: relative Toleranz + Bias fuer Flaechenachsen gegen Flip-Flop
		const float k_abs = 0.0001f, k_rel = 0.05f;    // Gregorius: 0,1 mm + 5 %
		float best_face = Max(fa.mSeparation, fb.mSeparation);
		bool use_edge = eq.mIndexA >= 0 && eq.mSeparation > best_face + k_abs + k_rel * Abs(eq.mSeparation);
		if (use_edge)
		{
			separation = eq.mSeparation - r1 - r2;
			normal = inTransform1.Multiply3x3(eq.mNormal).Normalized();
			if (separation > inMaxSeparation) return false;
			// Edge-Edge -> genau ein Kontaktpunkt (§3.3 Punkt 6)
			const Polyhedron::Edge &ea = scaled1.mEdges[eq.mIndexA];
			const Polyhedron::Edge &eb = poly2->mEdges[eq.mIndexB];
			Vec3 c1, c2;
			ClosestPointsSegmentSegment(a_verts[ea.mV0], a_verts[ea.mV1], b_verts[eb.mV0], b_verts[eb.mV1], c1, c2);
			outManifold.mWorldSpaceNormal = normal;
			outManifold.mPenetrationDepth = -separation;
			ManifoldPoint mp;
			mp.mPosition1 = inTransform1 * c1 + normal * r1;
			mp.mPosition2 = inTransform1 * c2 - normal * r2;
			mp.mSeparation = separation;
			mp.mFeatureID = 0x40000000u | ((uint32)eq.mIndexA << 12) | (uint32)eq.mIndexB;
			outManifold.mPoints[0] = mp;
			outManifold.mNumPoints = 1;
			return true;
		}
		bool a_is_ref = fa.mSeparation >= fb.mSeparation - k_abs;
		separation = (a_is_ref ? fa.mSeparation : fb.mSeparation) - r1 - r2;
		if (separation > inMaxSeparation) return false;
		normal = a_is_ref ? inTransform1.Multiply3x3(fa.mNormal).Normalized()
		                  : -inTransform2.Multiply3x3(fb.mNormal).Normalized();
	}
	else
	{
		// --- GJK auf den GESCHRUMPFTEN Shapes; EPA nur bei echter tiefer Durchdringung (§3.2)
		TransformedConvexSupport s1(inShape1, inTransform1, inScale1, false);
		TransformedConvexSupport s2(inShape2, inTransform2, inScale2, false);
		GJKClosestPoint<TransformedConvexSupport, TransformedConvexSupport> gjk;
		Vec3 v = inTransform2.GetTranslation() - inTransform1.GetTranslation();
		if (v.IsNearZero()) v = Vec3::sAxisX();
		Vec3 pa, pb;
		float max_dist = inMaxSeparation + r1 + r2;
		float dist_sq = gjk.GetClosestPoints(s1, s2, 1.0e-5f, max_dist * max_dist, v, pa, pb);
		if (dist_sq >= 1.0e29f) return false;
		float dist = Sqrt(dist_sq);
		if (dist > 1.0e-6f)
		{
			normal = (pb - pa) / dist;
			separation = dist - r1 - r2;
			witness1 = pa + normal * r1;
			witness2 = pb - normal * r2;
			if (separation > inMaxSeparation) return false;
		}
		else
		{
			// EPA auf den geschrumpften Shapes
			EPAPenetrationDepth<TransformedConvexSupport, TransformedConvexSupport> epa;
			Vec3 axis;
			Vec3 vv = v;
			if (epa.GetPenetrationDepth(s1, s2, 1.0e-5f, vv, pa, pb, axis) && !axis.IsNearZero())
			{
				float depth = axis.Length();
				normal = axis / depth;
				separation = -depth - r1 - r2;
				witness1 = pa + normal * r1;
				witness2 = pb - normal * r2;
			}
			else
			{
				// MPR-Fallback (§3.2)
				Vec3 n; float d; Vec3 p1, p2;
				if (MPR<TransformedConvexSupport, TransformedConvexSupport>::GetPenetration(
					s1, s2, inTransform1.GetTranslation(), inTransform2.GetTranslation(), 1.0e-5f, n, d, p1, p2))
				{
					normal = n; separation = -d - r1 - r2;
					witness1 = p1 + normal * r1; witness2 = p2 - normal * r2;
				}
				else return false;
			}
		}
	}

	if (!normal.IsNormalized(1.0e-3f)) normal = normal.NormalizedOr(Vec3::sAxisY());
	outManifold.mWorldSpaceNormal = normal;
	outManifold.mPenetrationDepth = -separation;

	// ------------------------------------------------------------------ 2) Manifold per Clipping
	SupportingFace f1, f2;
	inShape1.GetSupportingFace(inTransform1.Multiply3x3Transposed(normal), inScale1, f1);
	inShape2.GetSupportingFace(inTransform2.Multiply3x3Transposed(-normal), inScale2, f2);
	// A27: Auch die Stuetzflaeche kommt bei gespiegelter Skalierung falsch herum
	// zurueck — das Clipping (Sutherland-Hodgman) braucht sie im richtigen Sinn.
	auto flip_face = [](SupportingFace &f) {
		for (uint i = 0; i < f.mNumVertices / 2; ++i)
		{
			Vec3 t = f.mVertices[i];
			f.mVertices[i] = f.mVertices[f.mNumVertices - 1 - i];
			f.mVertices[f.mNumVertices - 1 - i] = t;
		}
	};
	if (IsScaleInsideOut(inScale1)) flip_face(f1);
	if (IsScaleInsideOut(inScale2)) flip_face(f2);

	std::vector<ClipPoint> poly1w, poly2w;
	TransformFace(f1, inTransform1, poly1w, 0x0000);
	TransformFace(f2, inTransform2, poly2w, 0x1000);
	// GetSupportingFace liefert immer die VOLLE Form -> kein zusaetzlicher Radius-Offset.

	auto AddSinglePoint = [&](const Vec3 &p1, const Vec3 &p2, uint32 id)
	{
		ManifoldPoint mp;
		mp.mPosition1 = p1; mp.mPosition2 = p2;
		mp.mSeparation = (p2 - p1).Dot(normal);
		mp.mFeatureID = id;
		outManifold.mPoints[0] = mp;
		outManifold.mNumPoints = 1;
	};

	if (poly1w.size() < 2 || poly2w.size() < 2)
	{
		// Kugel/Punkt-Kontakt
		if (use_sat) { witness1 = poly1w.empty() ? inTransform1.GetTranslation() : poly1w[0].mPos;
		               witness2 = poly2w.empty() ? inTransform2.GetTranslation() : poly2w[0].mPos; }
		AddSinglePoint(witness1, witness2, 1);
		return true;
	}
	if (poly1w.size() == 2 && poly2w.size() == 2)
	{
		Vec3 c1, c2;
		ClosestPointsSegmentSegment(poly1w[0].mPos, poly1w[1].mPos, poly2w[0].mPos, poly2w[1].mPos, c1, c2);
		AddSinglePoint(c1, c2, 2);
		return true;
	}

	// Reference Face = die Flaeche, deren Normale besser mit der Kontaktnormale uebereinstimmt (§3.3)
	bool ref_is_1 = poly1w.size() >= 3;
	if (poly1w.size() >= 3 && poly2w.size() >= 3)
	{
		Vec3 n1 = (poly1w[1].mPos - poly1w[0].mPos).Cross(poly1w[2].mPos - poly1w[0].mPos).NormalizedOr(normal);
		Vec3 n2 = (poly2w[1].mPos - poly2w[0].mPos).Cross(poly2w[2].mPos - poly2w[0].mPos).NormalizedOr(-normal);
		ref_is_1 = Abs(n1.Dot(normal)) >= Abs(n2.Dot(normal)) - 0.001f;
	}
	else if (poly1w.size() < 3) ref_is_1 = false;

	const std::vector<ClipPoint> &ref = ref_is_1 ? poly1w : poly2w;
	std::vector<ClipPoint> inc = ref_is_1 ? poly2w : poly1w;
	Vec3 ref_normal = ref_is_1 ? normal : -normal;
	Vec3 ref_face_n = (ref[1].mPos - ref[0].mPos).Cross(ref[2].mPos - ref[0].mPos).NormalizedOr(ref_normal);
	if (ref_face_n.Dot(ref_normal) < 0.0f) ref_face_n = -ref_face_n;

	// Seitenebenen des Reference Face
	std::vector<ClipPoint> tmp;
	for (uint i = 0; i < ref.size(); ++i)
	{
		Vec3 a = ref[i].mPos, b = ref[(i + 1) % ref.size()].mPos;
		Vec3 edge = b - a;
		Vec3 side_n = edge.Cross(ref_face_n).NormalizedOr(Vec3::sZero());
		if (side_n.IsNearZero()) continue;
		// Die Seitenebene minimal nach aussen versetzen. Bei exakt deckungsgleichen
		// Flaechen (Wuerfel auf Wuerfel) liegen die Punkte sonst GENAU auf der Ebene,
		// und Rundungsrauschen erzeugt Splitter-Punkte -> instabile Feature-IDs.
		TalPlane side = TalPlane::sFromPointAndNormal(a, side_n).Offset(cClipTolerance);
		ClipAgainstPlane(inc, side, i, tmp);
		inc.swap(tmp);
		if (inc.empty()) break;
	}
	// Fast identische Punkte verschweissen — deterministisch, der erste gewinnt
	{
		std::vector<ClipPoint> welded;
		for (const ClipPoint &p : inc)
		{
			bool dup = false;
			for (const ClipPoint &q : welded)
				if ((p.mPos - q.mPos).LengthSq() <= cWeldTolerance * cWeldTolerance) { dup = true; break; }
			if (!dup) welded.push_back(p);
		}
		inc.swap(welded);
	}

	if (inc.empty())
	{
		AddSinglePoint(witness1.IsNearZero() && witness2.IsNearZero() ? ref[0].mPos : witness1,
		               witness1.IsNearZero() && witness2.IsNearZero() ? ref[0].mPos : witness2, 3);
		if (use_sat) { outManifold.mNumPoints = 0; return false; }
		return true;
	}

	// Punkte auf die Referenzebene projizieren und Separation bestimmen
	TalPlane ref_plane = TalPlane::sFromPointAndNormal(ref[0].mPos, ref_face_n);
	std::vector<Vec3> pts; std::vector<float> depths; std::vector<uint32> ids;
	for (const ClipPoint &cp : inc)
	{
		float d = ref_plane.SignedDistance(cp.mPos);       // > 0 = ausserhalb (getrennt)
		if (d > inMaxSeparation) continue;                 // §3.3 Punkt 4
		pts.push_back(cp.mPos); depths.push_back(-d); ids.push_back(cp.mID);
	}
	if (pts.empty())
	{
		outManifold.mNumPoints = 0;
		return false;
	}

	std::vector<uint> keep;
	SAT::ReduceContactPoints(pts, depths, ref_face_n, cMaxContactPoints, keep);
	// Deterministische Reihenfolge (Regel Q2 / §5.1 Nr.8)
	std::sort(keep.begin(), keep.end());

	outManifold.mNumPoints = 0;
	for (uint idx : keep)
	{
		if (outManifold.mNumPoints >= cMaxContactPoints) break;
		ManifoldPoint mp;
		Vec3 on_ref = pts[idx] - ref_face_n * ref_plane.SignedDistance(pts[idx]);
		Vec3 on_inc = pts[idx];
		if (ref_is_1) { mp.mPosition1 = on_ref; mp.mPosition2 = on_inc; }
		else          { mp.mPosition1 = on_inc; mp.mPosition2 = on_ref; }
		mp.mSeparation = (mp.mPosition2 - mp.mPosition1).Dot(normal);
		mp.mFeatureID = ids[idx] | (ref_is_1 ? 0u : 0x20000000u);
		outManifold.mPoints[outManifold.mNumPoints++] = mp;
	}
	if (outManifold.mNumPoints == 0) return false;

	float deepest = 1.0e30f;
	for (uint i = 0; i < outManifold.mNumPoints; ++i) deepest = Min(deepest, outManifold.mPoints[i].mSeparation);
	outManifold.mPenetrationDepth = -deepest;
	return true;
}

} // namespace Talos
