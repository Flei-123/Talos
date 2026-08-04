// Tal/Geometry/SAT.h — SAT mit Gauss-Map-Pruning (Gregorius, GDC 2013/2015) §3.2
// Ohne dieses Pruning ist SAT fuer komplexe Hulls untragbar:
// 32-Punkt-Hull -> 7.921 Edge-Edge-Achsen gegenueber 59 Face-Achsen.
#pragma once
#include <atomic>
#include "../Collision/Shape/ConvexShape.h"

namespace Talos {
namespace SAT {

struct FaceQuery
{
	int   mIndex = -1;
	float mSeparation = -1.0e30f;
	Vec3  mNormal = Vec3::sAxisY();     // im Raum von A
};
struct EdgeQuery
{
	int   mIndexA = -1, mIndexB = -1;
	float mSeparation = -1.0e30f;
	Vec3  mNormal = Vec3::sAxisY();     // im Raum von A, zeigt von A weg
};

// Groesste Distanz einer Flaeche von A zu B (B bereits in A's Raum transformiert)
TAL_INLINE FaceQuery QueryFaceDirections(const Polyhedron &inA, const std::vector<Vec3> &inBVerts)
{
	FaceQuery q;
	for (uint f = 0; f < inA.GetNumFaces(); ++f)
	{
		const TalPlane &plane = inA.mFaces[f].mPlane;
		// Support von B in Richtung -n
		float best = 1.0e30f;
		for (const Vec3 &v : inBVerts) { float d = plane.SignedDistance(v); if (d < best) best = d; }
		if (best > q.mSeparation)
		{
			q.mSeparation = best; q.mIndex = (int)f; q.mNormal = plane.mNormal;
		}
	}
	return q;
}

// Gauss-Map-Test: bilden die Kanten a (aus A) und b (aus B) eine Flaeche auf der
// Minkowski-Differenz? Kostet 2 Skalarprodukt-Vorzeichenvergleiche.
TAL_INLINE bool IsMinkowskiFace(const Vec3 &a, const Vec3 &b, const Vec3 &b_x_a,
                                const Vec3 &c, const Vec3 &d, const Vec3 &d_x_c)
{
	float cba = c.Dot(b_x_a);
	float dba = d.Dot(b_x_a);
	float adc = a.Dot(d_x_c);
	float bdc = b.Dot(d_x_c);
	return cba * dba < 0.0f && adc * bdc < 0.0f && cba * bdc > 0.0f;
}

TAL_INLINE float ProjectEdges(const Vec3 &inPA, const Vec3 &inEA, const Vec3 &inPB, const Vec3 &inEB,
                              const Vec3 &inCentroidA, Vec3 &outNormal)
{
	Vec3 axis = inEA.Cross(inEB);
	float len_sq = axis.LengthSq();
	// Fast parallel -> keine echte Minkowski-Flaeche, wird von den Face-Achsen abgedeckt
	if (len_sq < 1.0e-10f * inEA.LengthSq() * inEB.LengthSq()) return -1.0e30f;
	axis = axis / Sqrt(len_sq);
	if (axis.Dot(inPA - inCentroidA) < 0.0f) axis = -axis;
	outNormal = axis;
	return axis.Dot(inPB - inPA);
}

// Edge-Edge-Achsen mit Gauss-Map-Pruning
TAL_INLINE EdgeQuery QueryEdgeDirections(const Polyhedron &inA, const Polyhedron &inB,
                                         const std::vector<Vec3> &inBVerts, const std::vector<Vec3> &inBFaceNormals,
                                         const Vec3 &inCentroidA,
                                         std::atomic<uint64> *outTested = nullptr, std::atomic<uint64> *outTotal = nullptr)
{
	EdgeQuery q;
	for (uint ia = 0; ia < inA.GetNumEdges(); ++ia)
	{
		const Polyhedron::Edge &ea = inA.mEdges[ia];
		Vec3 pa = inA.mVertices[ea.mV0];
		Vec3 qa = inA.mVertices[ea.mV1];
		Vec3 dir_a = qa - pa;
		Vec3 ua = inA.mFaces[ea.mF0].mPlane.mNormal;
		Vec3 va = inA.mFaces[ea.mF1].mPlane.mNormal;

		for (uint ib = 0; ib < inB.GetNumEdges(); ++ib)
		{
			const Polyhedron::Edge &eb = inB.mEdges[ib];
			Vec3 pb = inBVerts[eb.mV0];
			Vec3 qb = inBVerts[eb.mV1];
			Vec3 dir_b = qb - pb;
			Vec3 ub = inBFaceNormals[eb.mF0];
			Vec3 vb = inBFaceNormals[eb.mF1];
			if (outTotal) outTotal->fetch_add(1, std::memory_order_relaxed);

			// Gauss-Map-Pruning
			if (!IsMinkowskiFace(ua, va, -dir_a, -ub, -vb, -dir_b)) continue;
			if (outTested) outTested->fetch_add(1, std::memory_order_relaxed);

			Vec3 n;
			float sep = ProjectEdges(pa, dir_a, pb, dir_b, inCentroidA, n);
			if (sep > q.mSeparation)
			{
				q.mSeparation = sep; q.mIndexA = (int)ia; q.mIndexB = (int)ib; q.mNormal = n;
			}
		}
	}
	return q;
}

// ---------------------------------------------------------------- Clipping §3.3
// Sutherland-Hodgman gegen die Seitenebenen der Reference Face.
TAL_INLINE void ClipPolygonAgainstPlane(const std::vector<Vec3> &inPoly, const TalPlane &inPlane, std::vector<Vec3> &outPoly)
{
	outPoly.clear();
	uint n = (uint)inPoly.size();
	if (n == 0) return;
	Vec3 prev = inPoly[n - 1];
	float prev_d = inPlane.SignedDistance(prev);
	for (uint i = 0; i < n; ++i)
	{
		Vec3 cur = inPoly[i];
		float cur_d = inPlane.SignedDistance(cur);
		if (cur_d <= 0.0f)
		{
			if (prev_d > 0.0f)
			{
				float t = prev_d / (prev_d - cur_d);
				outPoly.push_back(prev + (cur - prev) * t);
			}
			outPoly.push_back(cur);
		}
		else if (prev_d <= 0.0f)
		{
			float t = prev_d / (prev_d - cur_d);
			outPoly.push_back(prev + (cur - prev) * t);
		}
		prev = cur; prev_d = cur_d;
	}
}

// Max-Area-Reduktion auf maximal 4 Punkte (§3.3 Punkt 5)
// (1) tiefste Penetration, (2) groesster Abstand zu (1),
// (3) groesste Dreiecksflaeche mit (1),(2), (4) maximiert Quad-Flaeche.
TAL_INLINE void ReduceContactPoints(const std::vector<Vec3> &inPoints, const std::vector<float> &inDepths,
                                    const Vec3 &inNormal, uint inMaxPoints,
                                    std::vector<uint> &outIndices)
{
	outIndices.clear();
	uint n = (uint)inPoints.size();
	if (n == 0) return;
	if (n <= inMaxPoints) { for (uint i = 0; i < n; ++i) outIndices.push_back(i); return; }

	// (1) tiefste Penetration; Gleichstand deterministisch ueber den Index
	uint i0 = 0;
	for (uint i = 1; i < n; ++i) if (inDepths[i] > inDepths[i0]) i0 = i;
	outIndices.push_back(i0);
	if (inMaxPoints == 1) return;

	// (2) groesster Abstand zu (1)
	uint i1 = i0; float best = -1.0f;
	for (uint i = 0; i < n; ++i)
	{
		if (i == i0) continue;
		float d = (inPoints[i] - inPoints[i0]).LengthSq();
		if (d > best) { best = d; i1 = i; }
	}
	if (i1 == i0) return;
	outIndices.push_back(i1);
	if (inMaxPoints == 2) return;

	// (3) groesste Dreiecksflaeche auf EINER Seite der Achse (i0,i1)
	// A35: Das Vorzeichen muss erhalten bleiben und Punkt (4) muss von der
	// GEGENSEITE kommen — sonst kann das Quadrat einseitig/außermittig werden.
	// Gemessen an der 12-Eck-Deckflaeche eines Zylinders (gleiche Tiefen):
	// der alte Max-|Flaeche|/Aussenseiter-Kriterium-Mix waehlte {330,150,60,210}
	// Grad (Schwerpunkt 6,5 cm neben der Achse) statt des zentrierten Quadrats
	// {330,150,60,240}. Die Impulse ueber einem außermittigen Polygon erzeugen
	// pro Tick ein Netto-Drehmoment — ein senkrecht fallender Zylinder/Kapsel-
	// Stapel bekam dadurch Rotation aus dem Nichts.
	uint i2 = i0; best = 0.0f;
	for (uint i = 0; i < n; ++i)
	{
		if (i == i0 || i == i1) continue;
		float a = (inPoints[i1] - inPoints[i0]).Cross(inPoints[i] - inPoints[i0]).Dot(inNormal);
		if (a > best) { best = a; i2 = i; }
	}
	if (i2 == i0)
	{
		// eine Seite leer -> nimm einfach die groesste |Flaeche| (altes Verhalten)
		for (uint i = 0; i < n; ++i)
		{
			if (i == i0 || i == i1) continue;
			float a = Abs((inPoints[i1] - inPoints[i0]).Cross(inPoints[i] - inPoints[i0]).Dot(inNormal));
			if (a > best) { best = a; i2 = i; }
		}
		if (i2 == i0) return;
	}
	outIndices.push_back(i2);
	if (inMaxPoints == 3) return;

	// (4) groesste Dreiecksflaeche auf der GEGENSEITE (negatives Vorzeichen)
	uint i3 = i0; best = 0.0f;
	for (uint i = 0; i < n; ++i)
	{
		if (i == i0 || i == i1 || i == i2) continue;
		float a = (inPoints[i1] - inPoints[i0]).Cross(inPoints[i] - inPoints[i0]).Dot(inNormal);
		if (-a > best) { best = -a; i3 = i; }
	}
	if (i3 == i0)
	{
		// Gegenseite leer -> maximiert die Quad-Flaeche: Vorzeichen der
		// Dreiecksflaeche pruefen (§3.3, bisheriges Kriterium)
		for (uint i = 0; i < n; ++i)
		{
			if (i == i0 || i == i1 || i == i2) continue;
			float a0 = (inPoints[i1] - inPoints[i0]).Cross(inPoints[i] - inPoints[i0]).Dot(inNormal);
			float a1 = (inPoints[i2] - inPoints[i1]).Cross(inPoints[i] - inPoints[i1]).Dot(inNormal);
			float a2 = (inPoints[i0] - inPoints[i2]).Cross(inPoints[i] - inPoints[i2]).Dot(inNormal);
			float area = Max(Max(-a0, -a1), -a2);   // negative Flaeche = ausserhalb des Dreiecks
			if (area > best) { best = area; i3 = i; }
		}
	}
	if (i3 != i0) outIndices.push_back(i3);
}

} // namespace SAT
} // namespace Talos
