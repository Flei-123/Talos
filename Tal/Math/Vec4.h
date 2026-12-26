// Tal/Math/Vec4.h
#pragma once
#include "Vec3.h"

#if defined(TAL_CPU_X64) && !defined(TAL_MATH_FORCE_SCALAR)
	#include <immintrin.h>
	#define TAL_USE_SSE 1
#endif

namespace Talos {

class TAL_ALIGN(16) Vec4
{
public:
	float x, y, z, w;
	Vec4() : x(0), y(0), z(0), w(0) {}
	Vec4(float inX, float inY, float inZ, float inW) : x(inX), y(inY), z(inZ), w(inW) {}
	Vec4(const Vec3 &v, float inW) : x(v.x), y(v.y), z(v.z), w(inW) {}
	static Vec4 sZero() { return Vec4(0, 0, 0, 0); }
	static Vec4 sReplicate(float v) { return Vec4(v, v, v, v); }
	Vec3 GetXYZ() const { return Vec3(x, y, z); }
	Vec4 operator + (const Vec4 &o) const { return Vec4(x + o.x, y + o.y, z + o.z, w + o.w); }
	Vec4 operator - (const Vec4 &o) const { return Vec4(x - o.x, y - o.y, z - o.z, w - o.w); }
	Vec4 operator * (float s) const       { return Vec4(x * s, y * s, z * s, w * s); }
	Vec4 operator * (const Vec4 &o) const { return Vec4(x * o.x, y * o.y, z * o.z, w * o.w); }
	float Dot(const Vec4 &o) const        { return x * o.x + y * o.y + z * o.z + w * o.w; }
	float  operator [] (uint i) const     { return (&x)[i]; }
	float &operator [] (uint i)           { return (&x)[i]; }
	bool operator == (const Vec4 &o) const{ return x == o.x && y == o.y && z == o.z && w == o.w; }
};

// ---------------------------------------------------------------- Wide SIMD §7.1
// 4 (SSE) bzw. 8 (AVX2) UNABHAENGIGE Arbeitseinheiten, eine Lane = ein Objekt.
// Das ist der eigentliche SIMD-Gewinn. Struct-of-Arrays.
static constexpr uint cSimdWidth = 4;

struct TAL_ALIGN(16) FloatW
{
	float v[cSimdWidth];
	FloatW() { for (uint i = 0; i < cSimdWidth; ++i) v[i] = 0.0f; }
	explicit FloatW(float s) { for (uint i = 0; i < cSimdWidth; ++i) v[i] = s; }
	float &operator[](uint i) { return v[i]; }
	float operator[](uint i) const { return v[i]; }
#ifdef TAL_USE_SSE
	FloatW operator + (const FloatW &o) const { FloatW r; _mm_store_ps(r.v, _mm_add_ps(_mm_load_ps(v), _mm_load_ps(o.v))); return r; }
	FloatW operator - (const FloatW &o) const { FloatW r; _mm_store_ps(r.v, _mm_sub_ps(_mm_load_ps(v), _mm_load_ps(o.v))); return r; }
	FloatW operator * (const FloatW &o) const { FloatW r; _mm_store_ps(r.v, _mm_mul_ps(_mm_load_ps(v), _mm_load_ps(o.v))); return r; }
	FloatW operator / (const FloatW &o) const { FloatW r; _mm_store_ps(r.v, _mm_div_ps(_mm_load_ps(v), _mm_load_ps(o.v))); return r; }
	static FloatW sMin(const FloatW &a, const FloatW &b) { FloatW r; _mm_store_ps(r.v, _mm_min_ps(_mm_load_ps(a.v), _mm_load_ps(b.v))); return r; }
	static FloatW sMax(const FloatW &a, const FloatW &b) { FloatW r; _mm_store_ps(r.v, _mm_max_ps(_mm_load_ps(a.v), _mm_load_ps(b.v))); return r; }
#else
	FloatW operator + (const FloatW &o) const { FloatW r; for (uint i = 0; i < cSimdWidth; ++i) r.v[i] = v[i] + o.v[i]; return r; }
	FloatW operator - (const FloatW &o) const { FloatW r; for (uint i = 0; i < cSimdWidth; ++i) r.v[i] = v[i] - o.v[i]; return r; }
	FloatW operator * (const FloatW &o) const { FloatW r; for (uint i = 0; i < cSimdWidth; ++i) r.v[i] = v[i] * o.v[i]; return r; }
	FloatW operator / (const FloatW &o) const { FloatW r; for (uint i = 0; i < cSimdWidth; ++i) r.v[i] = v[i] / o.v[i]; return r; }
	static FloatW sMin(const FloatW &a, const FloatW &b) { FloatW r; for (uint i = 0; i < cSimdWidth; ++i) r.v[i] = Min(a.v[i], b.v[i]); return r; }
	static FloatW sMax(const FloatW &a, const FloatW &b) { FloatW r; for (uint i = 0; i < cSimdWidth; ++i) r.v[i] = Max(a.v[i], b.v[i]); return r; }
#endif
};

// Wide Vektor: SoA (§7.1)
struct Vec3W
{
	FloatW x, y, z;
	void Set(uint inLane, const Vec3 &v) { x[inLane] = v.x; y[inLane] = v.y; z[inLane] = v.z; }
	Vec3 Get(uint inLane) const { return Vec3(x[inLane], y[inLane], z[inLane]); }
	Vec3W operator + (const Vec3W &o) const { Vec3W r; r.x = x + o.x; r.y = y + o.y; r.z = z + o.z; return r; }
	Vec3W operator - (const Vec3W &o) const { Vec3W r; r.x = x - o.x; r.y = y - o.y; r.z = z - o.z; return r; }
	FloatW Dot(const Vec3W &o) const
	{
		// keine horizontalen Adds, gleiche Reihenfolge wie skalar
		return x * o.x + y * o.y + z * o.z;
	}
	Vec3W Cross(const Vec3W &o) const
	{
		Vec3W r;
		r.x = y * o.z - z * o.y;
		r.y = z * o.x - x * o.z;
		r.z = x * o.y - y * o.x;
		return r;
	}
	Vec3W Scale(const FloatW &s) const { Vec3W r; r.x = x * s; r.y = y * s; r.z = z * s; return r; }
};

} // namespace Talos
