// Tal/Math/Mat44.h — spaltenweise (column-major), Spalte 3 = Translation
#pragma once
#include "Vec4.h"
#include "Quat.h"

namespace Talos {

class TAL_ALIGN(16) Mat44
{
public:
	Vec4 mCol[4];

	Mat44() { *this = sIdentity(); }
	Mat44(const Vec4 &c0, const Vec4 &c1, const Vec4 &c2, const Vec4 &c3) { mCol[0] = c0; mCol[1] = c1; mCol[2] = c2; mCol[3] = c3; }

	static Mat44 sIdentity()
	{
		return Mat44(Vec4(1,0,0,0), Vec4(0,1,0,0), Vec4(0,0,1,0), Vec4(0,0,0,1));
	}
	static Mat44 sZero() { return Mat44(Vec4::sZero(), Vec4::sZero(), Vec4::sZero(), Vec4::sZero()); }
	static Mat44 sTranslation(const Vec3 &t)
	{
		return Mat44(Vec4(1,0,0,0), Vec4(0,1,0,0), Vec4(0,0,1,0), Vec4(t.x, t.y, t.z, 1));
	}
	static Mat44 sScale(const Vec3 &s)
	{
		return Mat44(Vec4(s.x,0,0,0), Vec4(0,s.y,0,0), Vec4(0,0,s.z,0), Vec4(0,0,0,1));
	}
	static Mat44 sRotation(const Quat &q)
	{
		float x = q.x, y = q.y, z = q.z, w = q.w;
		float x2 = x + x, y2 = y + y, z2 = z + z;
		float xx = x * x2, xy = x * y2, xz = x * z2;
		float yy = y * y2, yz = y * z2, zz = z * z2;
		float wx = w * x2, wy = w * y2, wz = w * z2;
		return Mat44(Vec4(1.0f - (yy + zz), xy + wz, xz - wy, 0),
		             Vec4(xy - wz, 1.0f - (xx + zz), yz + wx, 0),
		             Vec4(xz + wy, yz - wx, 1.0f - (xx + yy), 0),
		             Vec4(0, 0, 0, 1));
	}
	static Mat44 sRotationTranslation(const Quat &q, const Vec3 &t)
	{
		Mat44 m = sRotation(q);
		m.mCol[3] = Vec4(t.x, t.y, t.z, 1);
		return m;
	}
	static Mat44 sCrossProduct(const Vec3 &v)
	{
		return Mat44(Vec4(0, v.z, -v.y, 0), Vec4(-v.z, 0, v.x, 0), Vec4(v.y, -v.x, 0, 0), Vec4(0,0,0,1));
	}
	static Mat44 sOuterProduct(const Vec3 &a, const Vec3 &b)
	{
		return Mat44(Vec4(a.x*b.x, a.y*b.x, a.z*b.x, 0), Vec4(a.x*b.y, a.y*b.y, a.z*b.y, 0),
		             Vec4(a.x*b.z, a.y*b.z, a.z*b.z, 0), Vec4(0,0,0,1));
	}
	static Mat44 sDiagonal(const Vec3 &d) { return sScale(d); }

	float  operator () (uint row, uint col) const { return mCol[col][row]; }
	float &operator () (uint row, uint col)       { return mCol[col][row]; }

	Vec3 GetColumn3(uint i) const { return mCol[i].GetXYZ(); }
	void SetColumn3(uint i, const Vec3 &v) { mCol[i] = Vec4(v, mCol[i].w); }
	Vec3 GetTranslation() const { return mCol[3].GetXYZ(); }
	// §13.2 Regel N1: derselbe Transform, aber relativ zu einem Basispunkt.
	// Mit inBase == 0 ist das die Identitaet — deshalb darf der Aufrufer den
	// Aufruf im float-Modus stehen lassen, ohne dass sich ein Bit aendert.
	Mat44 ToMat44RelativeTo(const Vec3 &inBase) const
	{
		Mat44 m = *this;
		m.SetTranslation(GetTranslation() - inBase);
		return m;
	}
	void SetTranslation(const Vec3 &v) { mCol[3] = Vec4(v, 1.0f); }
	Vec3 GetAxisX() const { return GetColumn3(0); }
	Vec3 GetAxisY() const { return GetColumn3(1); }
	Vec3 GetAxisZ() const { return GetColumn3(2); }

	Vec3 operator * (const Vec3 &v) const
	{
		return Vec3(mCol[0].x * v.x + mCol[1].x * v.y + mCol[2].x * v.z + mCol[3].x,
		            mCol[0].y * v.x + mCol[1].y * v.y + mCol[2].y * v.z + mCol[3].y,
		            mCol[0].z * v.x + mCol[1].z * v.y + mCol[2].z * v.z + mCol[3].z);
	}
	Vec3 Multiply3x3(const Vec3 &v) const
	{
		return Vec3(mCol[0].x * v.x + mCol[1].x * v.y + mCol[2].x * v.z,
		            mCol[0].y * v.x + mCol[1].y * v.y + mCol[2].y * v.z,
		            mCol[0].z * v.x + mCol[1].z * v.y + mCol[2].z * v.z);
	}
	Vec3 Multiply3x3Transposed(const Vec3 &v) const
	{
		return Vec3(mCol[0].GetXYZ().Dot(v), mCol[1].GetXYZ().Dot(v), mCol[2].GetXYZ().Dot(v));
	}
	Mat44 operator * (const Mat44 &o) const
	{
		Mat44 r;
		for (uint c = 0; c < 4; ++c)
		{
			Vec4 res(0,0,0,0);
			for (uint k = 0; k < 4; ++k)
			{
				float s = o.mCol[c][k];
				res = res + mCol[k] * s;
			}
			r.mCol[c] = res;
		}
		return r;
	}
	Mat44 operator * (float s) const
	{
		return Mat44(mCol[0] * s, mCol[1] * s, mCol[2] * s, mCol[3] * s);
	}
	Mat44 operator + (const Mat44 &o) const
	{
		return Mat44(mCol[0] + o.mCol[0], mCol[1] + o.mCol[1], mCol[2] + o.mCol[2], mCol[3] + o.mCol[3]);
	}
	Mat44 operator - (const Mat44 &o) const
	{
		return Mat44(mCol[0] - o.mCol[0], mCol[1] - o.mCol[1], mCol[2] - o.mCol[2], mCol[3] - o.mCol[3]);
	}
	Mat44 Transposed() const
	{
		Mat44 r;
		for (uint c = 0; c < 4; ++c) for (uint rr = 0; rr < 4; ++rr) r.mCol[c][rr] = mCol[rr][c];
		return r;
	}
	Mat44 Transposed3x3() const
	{
		Mat44 r = sIdentity();
		for (uint c = 0; c < 3; ++c) for (uint rr = 0; rr < 3; ++rr) r.mCol[c][rr] = mCol[rr][c];
		return r;
	}
	Mat44 GetRotation() const { return Mat44(mCol[0], mCol[1], mCol[2], Vec4(0,0,0,1)); }
	// Inverse einer Rotation+Translation (orthonormal)
	Mat44 InversedRotationTranslation() const
	{
		Mat44 r = Transposed3x3();
		r.SetTranslation(-r.Multiply3x3(GetTranslation()));
		return r;
	}
	float Determinant3x3() const
	{
		return GetColumn3(0).Dot(GetColumn3(1).Cross(GetColumn3(2)));
	}
	Mat44 Inversed3x3() const
	{
		Vec3 c0 = GetColumn3(0), c1 = GetColumn3(1), c2 = GetColumn3(2);
		Vec3 r0 = c1.Cross(c2), r1 = c2.Cross(c0), r2 = c0.Cross(c1);
		float det = c0.Dot(r0);
		if (det == 0.0f) return sIdentity();
		float inv = 1.0f / det;
		Mat44 m = sIdentity();
		m.mCol[0] = Vec4(r0.x * inv, r1.x * inv, r2.x * inv, 0);
		m.mCol[1] = Vec4(r0.y * inv, r1.y * inv, r2.y * inv, 0);
		m.mCol[2] = Vec4(r0.z * inv, r1.z * inv, r2.z * inv, 0);
		return m;
	}
	Quat GetQuaternion() const
	{
		float tr = mCol[0].x + mCol[1].y + mCol[2].z;
		if (tr > 0.0f)
		{
			float s = Sqrt(tr + 1.0f) * 2.0f;
			return Quat((mCol[1].z - mCol[2].y) / s, (mCol[2].x - mCol[0].z) / s, (mCol[0].y - mCol[1].x) / s, 0.25f * s);
		}
		else if (mCol[0].x > mCol[1].y && mCol[0].x > mCol[2].z)
		{
			float s = Sqrt(1.0f + mCol[0].x - mCol[1].y - mCol[2].z) * 2.0f;
			return Quat(0.25f * s, (mCol[1].x + mCol[0].y) / s, (mCol[2].x + mCol[0].z) / s, (mCol[1].z - mCol[2].y) / s);
		}
		else if (mCol[1].y > mCol[2].z)
		{
			float s = Sqrt(1.0f + mCol[1].y - mCol[0].x - mCol[2].z) * 2.0f;
			return Quat((mCol[1].x + mCol[0].y) / s, 0.25f * s, (mCol[2].y + mCol[1].z) / s, (mCol[2].x - mCol[0].z) / s);
		}
		else
		{
			float s = Sqrt(1.0f + mCol[2].z - mCol[0].x - mCol[1].y) * 2.0f;
			return Quat((mCol[2].x + mCol[0].z) / s, (mCol[2].y + mCol[1].z) / s, 0.25f * s, (mCol[0].y - mCol[1].x) / s);
		}
	}
	bool IsFiniteM() const
	{
		for (uint c = 0; c < 4; ++c) for (uint r = 0; r < 4; ++r) if (!IsFinite(mCol[c][r])) return false;
		return true;
	}
};

TAL_INLINE Quat Quat::sFromTo(const Vec3 &inFrom, const Vec3 &inTo)
{
	float d = inFrom.Dot(inTo);
	Vec3 c = inFrom.Cross(inTo);
	float w = 1.0f + d;
	if (w < 1.0e-6f)
	{
		// 180 Grad — beliebige senkrechte Achse, deterministisch gewaehlt
		Vec3 t1, t2; inFrom.GetNormalizedPerpendiculars(t1, t2);
		return Quat(t1.x, t1.y, t1.z, 0.0f).Normalized();
	}
	return Quat(c.x, c.y, c.z, w).Normalized();
}

} // namespace Talos
