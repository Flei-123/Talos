// Tal/Geometry/ClosestPoint.h — Signed-Volume-Methode statt Johnson (§3.2)
// Montanari, Petrinic, Barbieri (ACM TOG 36(3), 2017): robuster und schneller
// bei fast-degenerierten Simplices, ohne Toleranz-Tuning-Kaskade.
#pragma once
#include "../Math/Math.h"

namespace Talos {

// Same arithmetic in double, for callers whose simplex is large: with box
// corners hundreds of metres away, the region tests below cancel away in float
// (a wheel cast onto a 500 m floor was off by 15 cm).
struct PreciseVec3
{
	double x = 0.0, y = 0.0, z = 0.0;
	PreciseVec3() = default;
	PreciseVec3(double inX, double inY, double inZ) : x(inX), y(inY), z(inZ) {}
	explicit PreciseVec3(const Vec3 &v) : x(v.x), y(v.y), z(v.z) {}
	static PreciseVec3 sZero() { return PreciseVec3(); }
	Vec3 ToVec3() const { return Vec3((float)x, (float)y, (float)z); }
	PreciseVec3 operator + (const PreciseVec3 &o) const { return PreciseVec3(x + o.x, y + o.y, z + o.z); }
	PreciseVec3 operator - (const PreciseVec3 &o) const { return PreciseVec3(x - o.x, y - o.y, z - o.z); }
	PreciseVec3 operator - () const { return PreciseVec3(-x, -y, -z); }
	PreciseVec3 operator * (double s) const { return PreciseVec3(x * s, y * s, z * s); }
	double Dot(const PreciseVec3 &o) const { return x * o.x + y * o.y + z * o.z; }
	double LengthSq() const { return Dot(*this); }
	PreciseVec3 Cross(const PreciseVec3 &o) const { return PreciseVec3(y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x); }
};

namespace ClosestPoint {

template <class V> using Scalar = decltype(V().LengthSq());

// Baryzentrische Koordinaten des naechsten Punktes auf der Strecke ab zum Ursprung
template <class V>
TAL_INLINE bool GetBaryCentricCoordinates(const V &inA, const V &inB, Scalar<V> &outU, Scalar<V> &outV)
{
	V ab = inB - inA;
	Scalar<V> denom = ab.LengthSq();
	if (denom < 1.0e-24f) { outU = 1.0f; outV = 0.0f; return false; }   // degeneriert
	Scalar<V> v = -inA.Dot(ab) / denom;
	outV = v; outU = 1.0f - v;
	return true;
}

// Baryzentrische Koordinaten des naechsten Punktes auf dem Dreieck abc zum Ursprung
template <class V>
TAL_INLINE bool GetBaryCentricCoordinates(const V &inA, const V &inB, const V &inC,
                                          Scalar<V> &outU, Scalar<V> &outV, Scalar<V> &outW)
{
	V ab = inB - inA, ac = inC - inA, ap = -inA;
	Scalar<V> d1 = ab.Dot(ap), d2 = ac.Dot(ap);
	V bp = -inB;
	Scalar<V> d3 = ab.Dot(bp), d4 = ac.Dot(bp);
	V cp = -inC;
	Scalar<V> d5 = ab.Dot(cp), d6 = ac.Dot(cp);

	if (d1 <= 0.0f && d2 <= 0.0f) { outU = 1; outV = 0; outW = 0; return true; }
	if (d3 >= 0.0f && d4 <= d3)   { outU = 0; outV = 1; outW = 0; return true; }
	if (d6 >= 0.0f && d5 <= d6)   { outU = 0; outV = 0; outW = 1; return true; }

	Scalar<V> vc = d1 * d4 - d3 * d2;
	if (vc <= 0.0f && d1 >= 0.0f && d3 <= 0.0f)
	{
		Scalar<V> d = d1 - d3;
		if (Abs(d) < 1.0e-24f) return false;
		Scalar<V> v = d1 / d;
		outU = 1.0f - v; outV = v; outW = 0; return true;
	}
	Scalar<V> vb = d5 * d2 - d1 * d6;
	if (vb <= 0.0f && d2 >= 0.0f && d6 <= 0.0f)
	{
		Scalar<V> d = d2 - d6;
		if (Abs(d) < 1.0e-24f) return false;
		Scalar<V> w = d2 / d;
		outU = 1.0f - w; outV = 0; outW = w; return true;
	}
	Scalar<V> va = d3 * d6 - d5 * d4;
	if (va <= 0.0f && (d4 - d3) >= 0.0f && (d5 - d6) >= 0.0f)
	{
		Scalar<V> d = (d4 - d3) + (d5 - d6);
		if (Abs(d) < 1.0e-24f) return false;
		Scalar<V> w = (d4 - d3) / d;
		outU = 0; outV = 1.0f - w; outW = w; return true;
	}
	Scalar<V> denom = va + vb + vc;
	if (Abs(denom) < 1.0e-24f) return false;
	Scalar<V> inv = 1.0f / denom;
	outV = vb * inv; outW = vc * inv; outU = 1.0f - outV - outW;
	return true;
}

template <class V>
TAL_INLINE V GetClosestPointOnLine(const V &inA, const V &inB, uint32 &outSet)
{
	Scalar<V> u, v;
	GetBaryCentricCoordinates(inA, inB, u, v);
	if (v <= 0.0f) { outSet = 0b0001; return inA; }
	if (v >= 1.0f) { outSet = 0b0010; return inB; }
	outSet = 0b0011;
	return inA * u + inB * v;
}

template <class V>
TAL_INLINE V GetClosestPointOnTriangle(const V &inA, const V &inB, const V &inC, uint32 &outSet)
{
	Scalar<V> u, v, w;
	if (!GetBaryCentricCoordinates(inA, inB, inC, u, v, w))
	{
		// degeneriert -> auf die laengste Kante zurueckfallen
		uint32 s1, s2, s3;
		V p1 = GetClosestPointOnLine(inA, inB, s1);
		V p2 = GetClosestPointOnLine(inB, inC, s2);
		V p3 = GetClosestPointOnLine(inA, inC, s3);
		Scalar<V> d1 = p1.LengthSq(), d2 = p2.LengthSq(), d3 = p3.LengthSq();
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
template <class V>
TAL_INLINE Scalar<V> SignedVolume(const V &a, const V &b, const V &c, const V &d)
{
	return (b - a).Cross(c - a).Dot(d - a);
}

template <class V>
TAL_INLINE V GetClosestPointOnTetrahedron(const V &inA, const V &inB, const V &inC, const V &inD, uint32 &outSet)
{
	// Ist der Ursprung innerhalb? -> alle vier Seitenflaechen haben dasselbe Vorzeichen
	Scalar<V> ref = SignedVolume(inA, inB, inC, inD);
	if (Abs(ref) > 1.0e-20f)
	{
		Scalar<V> s = ref > 0.0f ? 1.0f : -1.0f;
		V O = V::sZero();
		bool inside = (s * SignedVolume(inA, inB, inC, O) >= 0.0f)
		           && (s * SignedVolume(inA, inC, inD, O) >= 0.0f)
		           && (s * SignedVolume(inA, inD, inB, O) >= 0.0f)
		           && (s * SignedVolume(inB, inD, inC, O) >= 0.0f);
		if (inside) { outSet = 0b1111; return V::sZero(); }
	}

	// Sonst: naechster Punkt auf einer der vier Flaechen
	Scalar<V> best = 1.0e30f;
	V best_p = inA;
	uint32 best_set = 0b0001;
	static const uint32 face_idx[4][3] = { {0,1,2}, {0,2,3}, {0,3,1}, {1,3,2} };
	const V *v[4] = { &inA, &inB, &inC, &inD };
	for (uint f = 0; f < 4; ++f)
	{
		uint32 s;
		V p = GetClosestPointOnTriangle(*v[face_idx[f][0]], *v[face_idx[f][1]], *v[face_idx[f][2]], s);
		Scalar<V> d = p.LengthSq();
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
template <class V>
TAL_INLINE V GetClosestPointOnSimplex(const V *inY, uint inNumPoints, uint32 &outSet)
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
