// Tal/Math/Vec3.h — Narrow-SIMD-Vektor (§7.1). SSE-Pfad ist bit-identisch zum
// skalaren Pfad: nur +,-,*,/,min,max,sqrt komponentenweise; Reduktionen (Dot,
// Length) laufen bewusst skalar in fester Reihenfolge.
#pragma once
#include "Trig.h"

#if defined(TAL_CPU_X64) && !defined(TAL_MATH_FORCE_SCALAR)
	#include <immintrin.h>
	#define TAL_USE_SSE 1
#endif

namespace Talos {

class TAL_ALIGN(16) Vec3
{
public:
	float x, y, z, w;   // w = Padding, immer 0 gehalten

	Vec3() : x(0), y(0), z(0), w(0) {}
	Vec3(float inX, float inY, float inZ) : x(inX), y(inY), z(inZ), w(0) {}
	explicit Vec3(float inV) : x(inV), y(inV), z(inV), w(0) {}

	static Vec3 sZero()        { return Vec3(0, 0, 0); }
	static Vec3 sOne()         { return Vec3(1, 1, 1); }
	static Vec3 sAxisX()       { return Vec3(1, 0, 0); }
	static Vec3 sAxisY()       { return Vec3(0, 1, 0); }
	static Vec3 sAxisZ()       { return Vec3(0, 0, 1); }
	static Vec3 sReplicate(float v) { return Vec3(v, v, v); }
	static Vec3 sAxis(uint i)  { return Vec3(i == 0 ? 1.0f : 0.0f, i == 1 ? 1.0f : 0.0f, i == 2 ? 1.0f : 0.0f); }

#ifdef TAL_USE_SSE
	TAL_INLINE __m128 Load() const { return _mm_load_ps(&x); }
	static TAL_INLINE Vec3 Store(__m128 v) { Vec3 r; _mm_store_ps(&r.x, v); r.w = 0.0f; return r; }
	Vec3 operator + (const Vec3 &o) const { return Store(_mm_add_ps(Load(), o.Load())); }
	Vec3 operator - (const Vec3 &o) const { return Store(_mm_sub_ps(Load(), o.Load())); }
	Vec3 operator * (const Vec3 &o) const { return Store(_mm_mul_ps(Load(), o.Load())); }
	Vec3 operator * (float s) const       { return Store(_mm_mul_ps(Load(), _mm_set1_ps(s))); }
	Vec3 operator / (float s) const       { return Store(_mm_div_ps(Load(), _mm_set1_ps(s))); }
	Vec3 operator / (const Vec3 &o) const { return Vec3(x / o.x, y / o.y, z / o.z); }
	Vec3 operator - () const              { return Vec3(-x, -y, -z); }
#else
	Vec3 operator + (const Vec3 &o) const { return Vec3(x + o.x, y + o.y, z + o.z); }
	Vec3 operator - (const Vec3 &o) const { return Vec3(x - o.x, y - o.y, z - o.z); }
	Vec3 operator * (const Vec3 &o) const { return Vec3(x * o.x, y * o.y, z * o.z); }
	Vec3 operator * (float s) const       { return Vec3(x * s, y * s, z * s); }
	Vec3 operator / (float s) const       { return Vec3(x / s, y / s, z / s); }
	Vec3 operator / (const Vec3 &o) const { return Vec3(x / o.x, y / o.y, z / o.z); }
	Vec3 operator - () const              { return Vec3(-x, -y, -z); }
#endif

	Vec3 &operator += (const Vec3 &o) { *this = *this + o; return *this; }
	Vec3 &operator -= (const Vec3 &o) { *this = *this - o; return *this; }
	Vec3 &operator *= (float s)       { *this = *this * s; return *this; }
	Vec3 &operator /= (float s)       { *this = *this / s; return *this; }

	bool operator == (const Vec3 &o) const { return x == o.x && y == o.y && z == o.z; }
	bool operator != (const Vec3 &o) const { return !(*this == o); }

	float  operator [] (uint i) const { return (&x)[i]; }
	float &operator [] (uint i)       { return (&x)[i]; }

	// Reduktion: feste Reihenfolge ((x*x')+(y*y'))+(z*z') — NIE horizontale SIMD-Adds (§5.1 Nr.6)
	float Dot(const Vec3 &o) const { return x * o.x + y * o.y + z * o.z; }
	float LengthSq() const         { return x * x + y * y + z * z; }
	float Length() const           { return Sqrt(LengthSq()); }

	Vec3 Cross(const Vec3 &o) const
	{
		return Vec3(y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x);
	}
	Vec3 Normalized() const
	{
		float l = Length();
		return l > 0.0f ? (*this / l) : Vec3::sZero();
	}
	Vec3 NormalizedOr(const Vec3 &inFallback) const
	{
		float l2 = LengthSq();
		if (l2 <= 1.0e-24f) return inFallback;
		return *this / Sqrt(l2);
	}
	bool IsNormalized(float inTol = 1.0e-5f) const { return Abs(LengthSq() - 1.0f) <= inTol; }
	bool IsNearZero(float inTolSq = 1.0e-24f) const { return LengthSq() <= inTolSq; }
	bool IsFiniteV() const { return IsFinite(x) && IsFinite(y) && IsFinite(z); }

	Vec3 Abs3() const { return Vec3(Abs(x), Abs(y), Abs(z)); }
	Vec3 Reciprocal() const { return Vec3(1.0f / x, 1.0f / y, 1.0f / z); }
	float ReduceMin() const { return Min(Min(x, y), z); }
	float ReduceMax() const { return Max(Max(x, y), z); }
	uint GetLowestComponentIndex() const { return x < y ? (x < z ? 0u : 2u) : (y < z ? 1u : 2u); }
	uint GetHighestComponentIndex() const { return x > y ? (x > z ? 0u : 2u) : (y > z ? 1u : 2u); }

	static Vec3 sMin(const Vec3 &a, const Vec3 &b) { return Vec3(Min(a.x, b.x), Min(a.y, b.y), Min(a.z, b.z)); }
	static Vec3 sMax(const Vec3 &a, const Vec3 &b) { return Vec3(Max(a.x, b.x), Max(a.y, b.y), Max(a.z, b.z)); }
	static Vec3 sSelect(const Vec3 &a, const Vec3 &b, bool cx, bool cy, bool cz)
	{
		return Vec3(cx ? b.x : a.x, cy ? b.y : a.y, cz ? b.z : a.z);
	}
	static Vec3 sLerp(const Vec3 &a, const Vec3 &b, float t) { return a + (b - a) * t; }

	// Orthonormale Basis, deterministisch (Duff et al. 2017, branch-arm)
	// Eine beliebige zu *this senkrechte Einheitsrichtung.
	Vec3 GetNormalizedPerpendicular() const { Vec3 a, b; GetNormalizedPerpendiculars(a, b); return a; }
	void GetNormalizedPerpendiculars(Vec3 &outT1, Vec3 &outT2) const
	{
		float sign = z >= 0.0f ? 1.0f : -1.0f;
		float a = -1.0f / (sign + z);
		float b = x * y * a;
		outT1 = Vec3(1.0f + sign * x * x * a, sign * b, -sign * x);
		outT2 = Vec3(b, sign + y * y * a, -y);
	}
};

TAL_INLINE Vec3 operator * (float s, const Vec3 &v) { return v * s; }

// Skalare Referenzimplementierung fuer Property-Tests (§7.5, §18 S15)
namespace ScalarRef {
	TAL_INLINE Vec3 Add(const Vec3 &a, const Vec3 &b) { return Vec3(a.x + b.x, a.y + b.y, a.z + b.z); }
	TAL_INLINE Vec3 Sub(const Vec3 &a, const Vec3 &b) { return Vec3(a.x - b.x, a.y - b.y, a.z - b.z); }
	TAL_INLINE Vec3 Mul(const Vec3 &a, const Vec3 &b) { return Vec3(a.x * b.x, a.y * b.y, a.z * b.z); }
	TAL_INLINE Vec3 Scale(const Vec3 &a, float s)     { return Vec3(a.x * s, a.y * s, a.z * s); }
	TAL_INLINE Vec3 Div(const Vec3 &a, float s)       { return Vec3(a.x / s, a.y / s, a.z / s); }
	TAL_INLINE float Dot(const Vec3 &a, const Vec3 &b){ return a.x * b.x + a.y * b.y + a.z * b.z; }
	TAL_INLINE Vec3 Cross(const Vec3 &a, const Vec3 &b)
	{ return Vec3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x); }
}

} // namespace Talos
