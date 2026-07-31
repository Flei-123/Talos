// Tal/Math/Real.h — Double-Precision-Modus (§13.2, §15.4, §18 S25, Ziel Z9)
#pragma once
#include "Vec3.h"
#include "Mat44.h"

namespace Talos {

#ifdef TAL_DOUBLE_PRECISION

using Real = double;

class TAL_ALIGN(32) DVec3
{
public:
	double x, y, z;
	DVec3() : x(0), y(0), z(0) {}
	DVec3(double inX, double inY, double inZ) : x(inX), y(inY), z(inZ) {}
	DVec3(const Vec3 &v) : x(v.x), y(v.y), z(v.z) {}
	static DVec3 sZero() { return DVec3(0, 0, 0); }
	Vec3 ToVec3() const { return Vec3((float)x, (float)y, (float)z); }
	DVec3 operator + (const DVec3 &o) const { return DVec3(x + o.x, y + o.y, z + o.z); }
	DVec3 operator - (const DVec3 &o) const { return DVec3(x - o.x, y - o.y, z - o.z); }
	DVec3 operator + (const Vec3 &o) const  { return DVec3(x + o.x, y + o.y, z + o.z); }
	DVec3 operator - (const Vec3 &o) const  { return DVec3(x - o.x, y - o.y, z - o.z); }
	DVec3 operator * (double s) const       { return DVec3(x * s, y * s, z * s); }
	DVec3 operator - () const               { return DVec3(-x, -y, -z); }
	DVec3 &operator += (const DVec3 &o)     { x += o.x; y += o.y; z += o.z; return *this; }
	DVec3 &operator += (const Vec3 &o)      { x += o.x; y += o.y; z += o.z; return *this; }
	bool operator == (const DVec3 &o) const { return x == o.x && y == o.y && z == o.z; }
	double Dot(const DVec3 &o) const        { return x * o.x + y * o.y + z * o.z; }
	double LengthSq() const                 { return x * x + y * y + z * z; }
	double Length() const                   { return Sqrt(LengthSq()); }
	double  operator [] (uint i) const      { return (&x)[i]; }
	double &operator [] (uint i)            { return (&x)[i]; }
	static DVec3 sMin(const DVec3 &a, const DVec3 &b) { return DVec3(Min(a.x,b.x), Min(a.y,b.y), Min(a.z,b.z)); }
	static DVec3 sMax(const DVec3 &a, const DVec3 &b) { return DVec3(Max(a.x,b.x), Max(a.y,b.y), Max(a.z,b.z)); }
};
using RVec3 = DVec3;
TAL_INLINE Vec3 ToVec3(const RVec3 &v) { return v.ToVec3(); }
TAL_INLINE RVec3 ToRVec3(const Vec3 &v) { return RVec3(v); }

// RMat44: Rotation float, Translation double
class RMat44
{
public:
	Mat44 mRotation;
	RVec3 mTranslation;
	RMat44() : mTranslation(0,0,0) {}
	static RMat44 sRotationTranslation(const Quat &q, const RVec3 &t) { RMat44 m; m.mRotation = Mat44::sRotation(q); m.mTranslation = t; return m; }
	RVec3 operator * (const Vec3 &v) const { Vec3 r = mRotation.Multiply3x3(v); return mTranslation + r; }
	Vec3 Multiply3x3(const Vec3 &v) const { return mRotation.Multiply3x3(v); }
};

#else

using Real = float;
using RVec3 = Vec3;
using RMat44 = Mat44;
TAL_INLINE Vec3 ToVec3(const RVec3 &v) { return v; }
TAL_INLINE RVec3 ToRVec3(const Vec3 &v) { return v; }

#endif

} // namespace Talos
