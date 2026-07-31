// Tal/Math/Quat.h
#pragma once
#include "Vec3.h"

namespace Talos {

class Mat44;

class TAL_ALIGN(16) Quat
{
public:
	float x, y, z, w;

	Quat() : x(0), y(0), z(0), w(1) {}
	Quat(float inX, float inY, float inZ, float inW) : x(inX), y(inY), z(inZ), w(inW) {}

	static Quat sIdentity() { return Quat(0, 0, 0, 1); }
	static Quat sZero()     { return Quat(0, 0, 0, 0); }

	static Quat sRotation(const Vec3 &inAxis, float inAngle)
	{
		float s, c; SinCos(0.5f * inAngle, s, c);
		return Quat(inAxis.x * s, inAxis.y * s, inAxis.z * s, c);
	}
	static Quat sEulerAngles(const Vec3 &inXYZ)
	{
		float sx, cx, sy, cy, sz, cz;
		SinCos(0.5f * inXYZ.x, sx, cx);
		SinCos(0.5f * inXYZ.y, sy, cy);
		SinCos(0.5f * inXYZ.z, sz, cz);
		return Quat(cz * sx * cy - sz * cx * sy,
		            cz * cx * sy + sz * sx * cy,
		            sz * cx * cy - cz * sx * sy,
		            cz * cx * cy + sz * sx * sy);
	}
	// Kuerzeste Rotation von inFrom nach inTo (beide normalisiert)
	static Quat sFromTo(const Vec3 &inFrom, const Vec3 &inTo);

	Quat operator * (const Quat &o) const
	{
		return Quat(w * o.x + x * o.w + y * o.z - z * o.y,
		            w * o.y - x * o.z + y * o.w + z * o.x,
		            w * o.z + x * o.y - y * o.x + z * o.w,
		            w * o.w - x * o.x - y * o.y - z * o.z);
	}
	Quat operator * (float s) const { return Quat(x * s, y * s, z * s, w * s); }
	Quat operator + (const Quat &o) const { return Quat(x + o.x, y + o.y, z + o.z, w + o.w); }
	Quat operator - (const Quat &o) const { return Quat(x - o.x, y - o.y, z - o.z, w - o.w); }
	Quat operator - () const { return Quat(-x, -y, -z, -w); }
	bool operator == (const Quat &o) const { return x == o.x && y == o.y && z == o.z && w == o.w; }

	Quat Conjugated() const { return Quat(-x, -y, -z, w); }
	Quat Inversed() const   { float l = LengthSq(); return l > 0.0f ? Conjugated() * (1.0f / l) : sIdentity(); }
	float LengthSq() const  { return x * x + y * y + z * z + w * w; }
	float Length() const    { return Sqrt(LengthSq()); }
	float Dot(const Quat &o) const { return x * o.x + y * o.y + z * o.z + w * o.w; }
	Quat Normalized() const { float l = Length(); return l > 0.0f ? *this * (1.0f / l) : sIdentity(); }
	bool IsNormalized(float inTol = 1.0e-5f) const { return Abs(LengthSq() - 1.0f) <= inTol; }
	bool IsFiniteQ() const  { return IsFinite(x) && IsFinite(y) && IsFinite(z) && IsFinite(w); }

	Vec3 operator * (const Vec3 &v) const
	{
		// v' = v + 2*w*(q x v) + 2*(q x (q x v))
		Vec3 q(x, y, z);
		Vec3 t = q.Cross(v) * 2.0f;
		return v + t * w + q.Cross(t);
	}
	Vec3 InverseRotate(const Vec3 &v) const { return Conjugated() * v; }

	Vec3 GetAxisX() const { return *this * Vec3::sAxisX(); }
	Vec3 GetAxisY() const { return *this * Vec3::sAxisY(); }
	Vec3 GetAxisZ() const { return *this * Vec3::sAxisZ(); }

	void GetAxisAngle(Vec3 &outAxis, float &outAngle) const
	{
		Quat q = w < 0.0f ? -(*this) : *this;
		float s = Sqrt(Max(0.0f, 1.0f - q.w * q.w));
		outAngle = 2.0f * ATan2(s, q.w);
		outAxis = s > 1.0e-6f ? Vec3(q.x / s, q.y / s, q.z / s) : Vec3::sAxisX();
	}
	Vec3 GetRotationAngleVector() const { Vec3 a; float ang; GetAxisAngle(a, ang); return a * ang; }

	// Integration der Rotation: q' = q + 0.5 * omega_quat * q * dt, danach normalisieren
	Quat IntegrateAngularVelocity(const Vec3 &inOmega, float inDT) const
	{
		Quat dq = Quat(inOmega.x, inOmega.y, inOmega.z, 0.0f) * (*this);
		Quat r(x + dq.x * 0.5f * inDT, y + dq.y * 0.5f * inDT, z + dq.z * 0.5f * inDT, w + dq.w * 0.5f * inDT);
		return r.Normalized();
	}

	static Quat sSlerp(const Quat &a, const Quat &b, float t)
	{
		float d = a.Dot(b);
		Quat bb = d < 0.0f ? -b : b;
		d = Abs(d);
		if (d > 0.9995f) return (a + (bb - a) * t).Normalized();
		float theta = ACos(Clamp(d, -1.0f, 1.0f));
		float st = Sin(theta);
		float wa = Sin((1.0f - t) * theta) / st;
		float wb = Sin(t * theta) / st;
		return (a * wa + bb * wb).Normalized();
	}

	// Swing/Twist-Zerlegung (§10.1 SwingTwistConstraintPart)
	void DecomposeSwingTwist(const Vec3 &inTwistAxis, Quat &outSwing, Quat &outTwist) const
	{
		Vec3 r(x, y, z);
		float proj = r.Dot(inTwistAxis);
		Vec3 p = inTwistAxis * proj;
		Quat twist(p.x, p.y, p.z, w);
		float len = twist.Length();
		if (len < 1.0e-12f) twist = Quat::sIdentity(); else twist = twist * (1.0f / len);
		if (proj < 0.0f) { /* Twist-Winkel > pi vermeiden */ }
		outTwist = twist;
		outSwing = (*this) * twist.Conjugated();
	}
};

} // namespace Talos
