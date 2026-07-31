// Tal/Geometry/ClosestPoint.h — Signed-Volume-Methode statt Johnson (§3.2)
// Montanari, Petrinic, Barbieri (ACM TOG 36(3), 2017): robuster und schneller
// bei fast-degenerierten Simplices, ohne Toleranz-Tuning-Kaskade.
#pragma once
#include "../Math/Math.h"

namespace Talos {
namespace ClosestPoint {

// Baryzentrische Koordinaten des naechsten Punktes auf der Strecke ab zum Ursprung
TAL_INLINE bool GetBaryCentricCoordinates(const Vec3 &inA, const Vec3 &inB, float &outU, float &outV)
{
	Vec3 ab = inB - inA;
	float denom = ab.LengthSq();
	if (denom < 1.0e-24f) { outU = 1.0f; outV = 0.0f; return false; }   // degeneriert
	float v = -inA.Dot(ab) / denom;
	outV = v; outU = 1.0f - v;
	return true;
}

// Baryzentrische Koordinaten des naechsten Punktes auf dem Dreieck abc zum Ursprung
TAL_INLINE bool GetBaryCentricCoordinates(const Vec3 &inA, const Vec3 &inB, const Vec3 &inC,
                                          float &outU, float &outV, float &outW)
{
	Vec3 ab = inB - inA, ac = inC - inA, ap = -inA;
	float d1 = ab.Dot(ap), d2 = ac.Dot(ap);
	Vec3 bp = -inB;
	float d3 = ab.Dot(bp), d4 = ac.Dot(bp);
	Vec3 cp = -inC;
	float d5 = ab.Dot(cp), d6 = ac.Dot(cp);

	if (d1 <= 0.0f && d2 <= 0.0f) { outU = 1; outV = 0; outW = 0; return true; }
	if (d3 >= 0.0f && d4 <= d3)   { outU = 0; outV = 1; outW = 0; return true; }
	if (d6 >= 0.0f && d5 <= d6)   { outU = 0; outV = 0; outW = 1; return true; }

	float vc = d1 * d4 - d3 * d2;
	if (vc <= 0.0f && d1 >= 0.0f && d3 <= 0.0f)
	{
		float d = d1 - d3;
		if (Abs(d) < 1.0e-24f) return false;
		float v = d1 / d;
		outU = 1.0f - v; outV = v; outW = 0; return true;
	}
	float vb = d5 * d2 - d1 * d6;
	if (vb <= 0.0f && d2 >= 0.0f && d6 <= 0.0f)
	{
		float d = d2 - d6;
		if (Abs(d) < 1.0e-24f) return false;
		float w = d2 / d;
		outU = 1.0f - w; outV = 0; outW = w; return true;
	}
	float va = d3 * d6 - d5 * d4;
	if (va <= 0.0f && (d4 - d3) >= 0.0f && (d5 - d6) >= 0.0f)
	{
		float d = (d4 - d3) + (d5 - d6);
		if (Abs(d) < 1.0e-24f) return false;
		float w = (d4 - d3) / d;
		outU = 0; outV = 1.0f - w; outW = w; return true;
	}
	float denom = va + vb + vc;
	if (Abs(denom) < 1.0e-24f) return false;
	float inv = 1.0f / denom;
	outV = vb * inv; outW = vc * inv; outU = 1.0f - outV - outW;
	return true;
}

TAL_INLINE Vec3 GetClosestPointOnLine(const Vec3 &inA, const Vec3 &inB, uint32 &outSet)
{
	float u, v;
	GetBaryCentricCoordinates(inA, inB, u, v);
	if (v <= 0.0f) { outSet = 0b0001; return inA; }
	if (v >= 1.0f) { outSet = 0b0010; return inB; }
	outSet = 0b0011;
	return inA * u + inB * v;
}

TAL_INLINE Vec3 GetClosestPointOnTriangle(const Vec3 &inA, const Vec3 &inB, const Vec3 &inC, uint32 &outSet)
{
	float u, v, w;
	if (!GetBaryCentricCoordinates(inA, inB, inC, u, v, w))
	{
		// degeneriert -> auf die laengste Kante zurueckfallen
		uint32 s1, s2, s3;
		Vec3 p1 = GetClosestPointOnLine(inA, inB, s1);
		Vec3 p2 = GetClosestPointOnLine(inB, inC, s2);
		Vec3 p3 = GetClosestPointOnLine(inA, inC, s3);
		float d1 = p1.LengthSq(), d2 = p2.LengthSq(), d3 = p3.LengthSq();
		if (d1 <= d2 && d1 <= d3) { outSet = s1; return p1; }
		if (d2 <= d3) { outSet = (s2 & 1 ? 0b0010 : 0) | (s2 & 2 ? 0b0100 : 0); return p2; }
		outSet = (s3 & 1 ? 0b0001 : 0) | (s3 & 2 ? 0b0100 : 0); return p3;
	}
	outSet = 0;
	if (u != 0.0f) outSet |= 0b0001;
	if (v != 0.0f) outSet |= 0b0010;
	if (w != 0.0f) outSet |= 0b0100;
	if (outSet == 0) outSet = 0b0001;
	return inA * u + inB * v + inC * w;
}

// Signed Volume: Vorzeichen des Tetraeder-Volumens (a,b,c,d)
TAL_INLINE float SignedVolume(const Vec3 &a, const Vec3 &b, const Vec3 &c, const Vec3 &d)
{
	return (b - a).Cross(c - a).Dot(d - a);
}

TAL_INLINE Vec3 GetClosestPointOnTetrahedron(const Vec3 &inA, const Vec3 &inB, const Vec3 &inC, const Vec3 &inD, uint32 &outSet)
{
	// Ist der Ursprung innerhalb? -> alle vier Seitenflaechen haben dasselbe Vorzeichen
	float ref = SignedVolume(inA, inB, inC, inD);
	if (Abs(ref) > 1.0e-20f)
	{
		float s = ref > 0.0f ? 1.0f : -1.0f;
		Vec3 O = Vec3::sZero();
		bool inside = (s * SignedVolume(inA, inB, inC, O) >= 0.0f)
		           && (s * SignedVolume(inA, inC, inD, O) >= 0.0f)
		           && (s * SignedVolume(inA, inD, inB, O) >= 0.0f)
		           && (s * SignedVolume(inB, inD, inC, O) >= 0.0f);
		if (inside) { outSet = 0b1111; return Vec3::sZero(); }
	}

	// Sonst: naechster Punkt auf einer der vier Flaechen
	float best = 1.0e30f;
	Vec3 best_p = inA;
	uint32 best_set = 0b0001;
	static const uint32 face_idx[4][3] = { {0,1,2}, {0,2,3}, {0,3,1}, {1,3,2} };
	const Vec3 *v[4] = { &inA, &inB, &inC, &inD };
	for (uint f = 0; f < 4; ++f)
	{
		uint32 s;
		Vec3 p = GetClosestPointOnTriangle(*v[face_idx[f][0]], *v[face_idx[f][1]], *v[face_idx[f][2]], s);
		float d = p.LengthSq();
		if (d < best)
		{
			best = d; best_p = p;
			uint32 set = 0;
			if (s & 0b0001) set |= 1u << face_idx[f][0];
			if (s & 0b0010) set |= 1u << face_idx[f][1];
			if (s & 0b0100) set |= 1u << face_idx[f][2];
			best_set = set;
		}
	}
	outSet = best_set;
	return best_p;
}

// Sammelroutine: naechster Punkt zum Ursprung auf dem Simplex mit inNumPoints Punkten
TAL_INLINE Vec3 GetClosestPointOnSimplex(const Vec3 *inY, uint inNumPoints, uint32 &outSet)
{
	switch (inNumPoints)
	{
	case 1:  outSet = 0b0001; return inY[0];
	case 2:  return GetClosestPointOnLine(inY[0], inY[1], outSet);
	case 3:  return GetClosestPointOnTriangle(inY[0], inY[1], inY[2], outSet);
	default: return GetClosestPointOnTetrahedron(inY[0], inY[1], inY[2], inY[3], outSet);
	}
}

} // namespace ClosestPoint
} // namespace Talos
