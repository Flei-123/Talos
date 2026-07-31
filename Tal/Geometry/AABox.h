// Tal/Geometry/AABox.h
#pragma once
#include "../Math/Math.h"

namespace Talos {

class AABox
{
public:
	Vec3 mMin, mMax;

	AABox() : mMin(1e30f, 1e30f, 1e30f), mMax(-1e30f, -1e30f, -1e30f) {}
	AABox(const Vec3 &inMin, const Vec3 &inMax) : mMin(inMin), mMax(inMax) {}

	static AABox sInvalid() { return AABox(); }
	static AABox sBiggest() { return AABox(Vec3(-1e30f,-1e30f,-1e30f), Vec3(1e30f,1e30f,1e30f)); }
	static AABox sFromTwoPoints(const Vec3 &a, const Vec3 &b) { return AABox(Vec3::sMin(a,b), Vec3::sMax(a,b)); }

	bool IsValid() const { return mMin.x <= mMax.x && mMin.y <= mMax.y && mMin.z <= mMax.z; }
	void Encapsulate(const Vec3 &p) { mMin = Vec3::sMin(mMin, p); mMax = Vec3::sMax(mMax, p); }
	void Encapsulate(const AABox &b) { mMin = Vec3::sMin(mMin, b.mMin); mMax = Vec3::sMax(mMax, b.mMax); }
	Vec3 GetCenter() const { return (mMin + mMax) * 0.5f; }
	Vec3 GetExtent() const { return (mMax - mMin) * 0.5f; }
	Vec3 GetSize() const   { return mMax - mMin; }
	float GetVolume() const { Vec3 s = GetSize(); return s.x * s.y * s.z; }
	float GetSurfaceArea() const { Vec3 s = GetSize(); return 2.0f * (s.x*s.y + s.y*s.z + s.z*s.x); }
	bool Overlaps(const AABox &o) const
	{
		return mMin.x <= o.mMax.x && mMax.x >= o.mMin.x &&
		       mMin.y <= o.mMax.y && mMax.y >= o.mMin.y &&
		       mMin.z <= o.mMax.z && mMax.z >= o.mMin.z;
	}
	bool Contains(const Vec3 &p) const
	{
		return p.x >= mMin.x && p.x <= mMax.x && p.y >= mMin.y && p.y <= mMax.y && p.z >= mMin.z && p.z <= mMax.z;
	}
	bool Contains(const AABox &o) const
	{
		return o.mMin.x >= mMin.x && o.mMax.x <= mMax.x && o.mMin.y >= mMin.y && o.mMax.y <= mMax.y && o.mMin.z >= mMin.z && o.mMax.z <= mMax.z;
	}
	void ExpandBy(const Vec3 &v) { mMin -= v; mMax += v; }
	AABox Expanded(const Vec3 &v) const { return AABox(mMin - v, mMax + v); }
	Vec3 GetClosestPoint(const Vec3 &p) const { return Vec3::sMin(Vec3::sMax(p, mMin), mMax); }
	float GetSqDistanceTo(const Vec3 &p) const { Vec3 d = GetClosestPoint(p) - p; return d.LengthSq(); }
	AABox Transformed(const Mat44 &m) const
	{
		AABox r;
		Vec3 c = GetCenter(), e = GetExtent();
		Vec3 nc = m * c;
		Vec3 ne(Abs(m(0,0))*e.x + Abs(m(0,1))*e.y + Abs(m(0,2))*e.z,
		        Abs(m(1,0))*e.x + Abs(m(1,1))*e.y + Abs(m(1,2))*e.z,
		        Abs(m(2,0))*e.x + Abs(m(2,1))*e.y + Abs(m(2,2))*e.z);
		r.mMin = nc - ne; r.mMax = nc + ne;
		return r;
	}
	AABox Scaled(const Vec3 &s) const
	{
		Vec3 a = mMin * s, b = mMax * s;
		return AABox(Vec3::sMin(a,b), Vec3::sMax(a,b));
	}
	// Ray vs AABox (Slab). Gibt Fraction oder 1e30 zurueck.
	float RayCast(const Vec3 &inOrigin, const Vec3 &inDirection) const
	{
		float tmin = 0.0f, tmax = 1.0f;
		for (uint i = 0; i < 3; ++i)
		{
			float d = inDirection[i];
			if (Abs(d) < 1.0e-20f)
			{
				if (inOrigin[i] < mMin[i] || inOrigin[i] > mMax[i]) return 1e30f;
			}
			else
			{
				float inv = 1.0f / d;
				float t1 = (mMin[i] - inOrigin[i]) * inv;
				float t2 = (mMax[i] - inOrigin[i]) * inv;
				if (t1 > t2) { float t = t1; t1 = t2; t2 = t; }
				tmin = Max(tmin, t1);
				tmax = Min(tmax, t2);
				if (tmin > tmax) return 1e30f;
			}
		}
		return tmin;
	}
};

} // namespace Talos
