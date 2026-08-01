// Tal/Math/Real.h — Double-Precision-Modus (§13.2, §15.4, §18 S25, Ziel Z9)
#pragma once
#include "Vec3.h"
#include "Mat44.h"

namespace Talos {

#ifdef TAL_DOUBLE_PRECISION

using Real = double;

// §13.2/Z9: NUR Positionen sind double — Broadphase-AABBs, Body-Transforms,
// Raycast-Ursprünge, Debug-Renderer. Der Solver und die Narrowphase rechnen
// weiter in float, aber RELATIV zu einem Basis-Offset (Regel N1). Das kostet
// 10-20 % statt der 2x eines durchgängigen double-Pfads.
class TAL_ALIGN(32) DVec3
{
public:
	double x, y, z;
	DVec3() : x(0), y(0), z(0) {}
	DVec3(double inX, double inY, double inZ) : x(inX), y(inY), z(inZ) {}
	DVec3(const Vec3 &v) : x(v.x), y(v.y), z(v.z) {}
	static DVec3 sZero() { return DVec3(0, 0, 0); }
	static DVec3 sReplicate(double v) { return DVec3(v, v, v); }
	Vec3 ToVec3() const { return Vec3((float)x, (float)y, (float)z); }

	DVec3 operator + (const DVec3 &o) const { return DVec3(x + o.x, y + o.y, z + o.z); }
	DVec3 operator - (const DVec3 &o) const { return DVec3(x - o.x, y - o.y, z - o.z); }
	DVec3 operator + (const Vec3 &o) const  { return DVec3(x + o.x, y + o.y, z + o.z); }
	DVec3 operator - (const Vec3 &o) const  { return DVec3(x - o.x, y - o.y, z - o.z); }
	DVec3 operator * (double s) const       { return DVec3(x * s, y * s, z * s); }
	DVec3 operator * (const DVec3 &o) const { return DVec3(x * o.x, y * o.y, z * o.z); }
	DVec3 operator / (double s) const       { return DVec3(x / s, y / s, z / s); }
	DVec3 operator - () const               { return DVec3(-x, -y, -z); }
	DVec3 &operator += (const DVec3 &o)     { x += o.x; y += o.y; z += o.z; return *this; }
	DVec3 &operator += (const Vec3 &o)      { x += o.x; y += o.y; z += o.z; return *this; }
	DVec3 &operator -= (const DVec3 &o)     { x -= o.x; y -= o.y; z -= o.z; return *this; }
	DVec3 &operator -= (const Vec3 &o)      { x -= o.x; y -= o.y; z -= o.z; return *this; }
	DVec3 &operator *= (double s)           { x *= s; y *= s; z *= s; return *this; }
	bool operator == (const DVec3 &o) const { return x == o.x && y == o.y && z == o.z; }
	bool operator != (const DVec3 &o) const { return !(*this == o); }

	double Dot(const DVec3 &o) const        { return x * o.x + y * o.y + z * o.z; }
	DVec3  Cross(const DVec3 &o) const      { return DVec3(y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x); }
	double LengthSq() const                 { return x * x + y * y + z * z; }
	double Length() const                   { return Sqrt(LengthSq()); }
	DVec3  Normalized() const               { double l = Length(); return l > 0.0 ? (*this / l) : sZero(); }
	DVec3  NormalizedOr(const DVec3 &inFallback) const { double l = Length(); return l > 0.0 ? (*this / l) : inFallback; }
	DVec3  Abs3() const                     { return DVec3(Abs(x), Abs(y), Abs(z)); }
	bool   IsNearZero(double inTolSq = 1.0e-24) const { return LengthSq() <= inTolSq; }
	bool   IsFiniteV() const                { return IsFinite(x) && IsFinite(y) && IsFinite(z); }
	double ReduceMin() const                { return Min(Min(x, y), z); }
	double ReduceMax() const                { return Max(Max(x, y), z); }
	double  operator [] (uint i) const      { return (&x)[i]; }
	double &operator [] (uint i)            { return (&x)[i]; }
	static DVec3 sMin(const DVec3 &a, const DVec3 &b) { return DVec3(Min(a.x,b.x), Min(a.y,b.y), Min(a.z,b.z)); }
	static DVec3 sMax(const DVec3 &a, const DVec3 &b) { return DVec3(Max(a.x,b.x), Max(a.y,b.y), Max(a.z,b.z)); }
};
using RVec3 = DVec3;
TAL_INLINE Vec3 ToVec3(const RVec3 &v) { return v.ToVec3(); }
TAL_INLINE RVec3 ToRVec3(const Vec3 &v) { return RVec3(v); }
TAL_INLINE DVec3 operator * (double s, const DVec3 &v) { return v * s; }
TAL_INLINE bool IsFinite(const DVec3 &v) { return v.IsFiniteV(); }

// RMat44: Rotation float (3x3), Translation double. Genau die Aufteilung aus
// §13.2 — die Drehung braucht die zusätzliche Mantisse nicht, die Position schon.
class RMat44
{
public:
	Mat44 mRotation;              // nur der 3x3-Anteil wird benutzt
	RVec3 mTranslation;

	RMat44() : mRotation(Mat44::sIdentity()), mTranslation(0, 0, 0) {}
	RMat44(const Mat44 &inRotation, const RVec3 &inTranslation) : mRotation(inRotation), mTranslation(inTranslation)
	{ mRotation.mCol[3] = Vec4(0, 0, 0, 1); }
	// Ein reiner float-Transform lässt sich verlustfrei hochziehen.
	RMat44(const Mat44 &inMatrix) : mRotation(inMatrix), mTranslation(inMatrix.GetTranslation())
	{ mRotation.mCol[3] = Vec4(0, 0, 0, 1); }

	static RMat44 sIdentity() { return RMat44(); }
	static RMat44 sRotationTranslation(const Quat &q, const RVec3 &t) { return RMat44(Mat44::sRotation(q), t); }
	static RMat44 sTranslation(const RVec3 &t) { return RMat44(Mat44::sIdentity(), t); }
	static RMat44 sRotation(const Quat &q) { return RMat44(Mat44::sRotation(q), RVec3::sZero()); }

	RVec3 operator * (const Vec3 &v) const  { return mTranslation + mRotation.Multiply3x3(v); }
	RVec3 operator * (const DVec3 &v) const { return mTranslation + mRotation.Multiply3x3(v.ToVec3()); }
	RMat44 operator * (const Mat44 &m) const
	{
		// m ist ein float-Transform: erst drehen, dann die (kleine) Translation
		// von m im gedrehten Frame addieren.
		RMat44 r;
		r.mRotation = mRotation.GetRotation() * m.GetRotation();
		r.mRotation.mCol[3] = Vec4(0, 0, 0, 1);
		r.mTranslation = mTranslation + mRotation.Multiply3x3(m.GetTranslation());
		return r;
	}
	RMat44 operator * (const RMat44 &m) const
	{
		RMat44 r;
		r.mRotation = mRotation.GetRotation() * m.mRotation.GetRotation();
		r.mRotation.mCol[3] = Vec4(0, 0, 0, 1);
		r.mTranslation = mTranslation + mRotation.Multiply3x3(m.mTranslation.ToVec3());
		return r;
	}
	Vec3 Multiply3x3(const Vec3 &v) const { return mRotation.Multiply3x3(v); }
	Vec3 Multiply3x3Transposed(const Vec3 &v) const { return mRotation.Multiply3x3Transposed(v); }
	Mat44 GetRotation() const { return mRotation.GetRotation(); }
	Quat  GetQuaternion() const { return mRotation.GetQuaternion(); }
	RVec3 GetTranslation() const { return mTranslation; }
	void  SetTranslation(const RVec3 &t) { mTranslation = t; }
	RMat44 InversedRotationTranslation() const
	{
		Mat44 rt = mRotation.Transposed3x3();
		RMat44 r;
		r.mRotation = rt;
		r.mRotation.mCol[3] = Vec4(0, 0, 0, 1);
		r.mTranslation = RVec3(-rt.Multiply3x3(mTranslation.ToVec3()));
		return r;
	}
	// Der float-Transform RELATIV zu einem Basispunkt (Regel N1). Das ist die
	// Brücke in die Narrowphase: dort wird ausschliesslich in float gerechnet.
	Mat44 ToMat44RelativeTo(const RVec3 &inBase) const
	{
		Mat44 m = mRotation;
		m.SetTranslation((mTranslation - inBase).ToVec3());
		return m;
	}
};

#else

using Real = float;
using RVec3 = Vec3;
using RMat44 = Mat44;
TAL_INLINE Vec3 ToVec3(const RVec3 &v) { return v; }
TAL_INLINE RVec3 ToRVec3(const Vec3 &v) { return v; }

#endif

// §13.2 Regel N1: die Narrowphase rechnet RELATIV zu einem Basispunkt. Im
// float-Modus ist die Basis IMMER null — damit ist der Code in beiden Modi
// derselbe und die float-Ergebnisse bleiben bit-identisch (x - 0 == x).
// RMat44 -> float-Mat44 (Anzeige, Aufzeichnung). Im float-Modus die Identitaet.
TAL_INLINE Mat44 ToMat44(const RMat44 &inTransform)
{
#ifdef TAL_DOUBLE_PRECISION
	return inTransform.ToMat44RelativeTo(Vec3::sZero());
#else
	return inTransform;
#endif
}

TAL_INLINE RVec3 NarrowphaseBase(const RMat44 &inTransform)
{
#ifdef TAL_DOUBLE_PRECISION
	return inTransform.GetTranslation();
#else
	(void)inTransform;
	return RVec3::sZero();
#endif
}

// Welt-Strahl: Ursprung in Weltgenauigkeit, Richtung immer float (Regel N1 —
// die LAENGE eines Strahls braucht keine zusaetzliche Mantisse, seine LAGE schon).
struct RRayCast
{
	RRayCast() = default;
	RRayCast(const RVec3 &inOrigin, const Vec3 &inDirection) : mOrigin(inOrigin), mDirection(inDirection) {}
	RVec3 GetPointOnRay(float inFraction) const { return mOrigin + mDirection * inFraction; }
	RVec3 mOrigin;
	Vec3  mDirection = Vec3::sZero();
};

} // namespace Talos
