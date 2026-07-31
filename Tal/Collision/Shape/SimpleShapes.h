// Tal/Collision/Shape/SimpleShapes.h — Plane und Empty (§9.3)
#pragma once
#include "ConvexShape.h"

namespace Talos {

// Halbunendlicher Halbraum, statisch (§9.3)
class PlaneShape final : public Shape
{
public:
	explicit PlaneShape(const TalPlane &inPlane = TalPlane(Vec3::sAxisY(), 0.0f), float inHalfExtent = 1000.0f)
		: Shape(EShapeType::Plane, EShapeSubType::Plane), mPlane(inPlane), mHalfExtent(inHalfExtent)
	{
		mPlane.mNormal = mPlane.mNormal.NormalizedOr(Vec3::sAxisY());
	}
	const TalPlane &GetPlane() const { return mPlane; }

	AABox GetLocalBounds() const override
	{
		// Halbraum -> grosse, aber endliche Box (Broadphase braucht endliche Bounds)
		Vec3 n = mPlane.mNormal;
		Vec3 mn = Vec3::sReplicate(-mHalfExtent), mx = Vec3::sReplicate(mHalfExtent);
		for (uint i = 0; i < 3; ++i)
			if (n[i] > 0.999f) mx[i] = -mPlane.mConstant;
			else if (n[i] < -0.999f) mn[i] = mPlane.mConstant;
		return AABox(mn, mx);
	}
	float GetInnerRadius() const override { return mHalfExtent; }
	float GetVolume() const override { return 0.0f; }
	MassProperties GetMassProperties() const override
	{
		MassProperties mp; mp.mMass = 0.0f; mp.mInertia = Mat44::sZero();
		mp.mInertia(0,0) = mp.mInertia(1,1) = mp.mInertia(2,2) = 1.0f;
		mp.mInertia.mCol[3] = Vec4(0,0,0,1);
		return mp;
	}
	Vec3 GetSurfaceNormal(const SubShapeID &, const Vec3 &) const override { return mPlane.mNormal; }
	bool CastRay(const RayCast &inRay, const SubShapeIDCreator &inCreator, RayCastResult &ioHit) const override
	{
		float dn = inRay.mDirection.Dot(mPlane.mNormal);
		float d = mPlane.SignedDistance(inRay.mOrigin);
		if (Abs(dn) < 1.0e-20f) return false;
		float t = -d / dn;
		if (t < 0.0f || t > 1.0f || t >= ioHit.mFraction) return false;
		ioHit.mFraction = t; ioHit.mSubShapeID2 = inCreator.GetID();
		return true;
	}
	void CastRay(const RayCast &inRay, const RayCastSettings &, const SubShapeIDCreator &inCreator, CollisionCollector<RayCastResult> &ioCollector) const override
	{
		RayCastResult r; r.mFraction = Min(1.0f + 1.0e-6f, ioCollector.GetEarlyOutFraction());
		if (CastRay(inRay, inCreator, r)) { r.mBodyID = ioCollector.GetContext(); ioCollector.AddHit(r); }
	}
	void CollidePoint(const Vec3 &inPoint, const SubShapeIDCreator &inCreator, CollisionCollector<CollidePointResult> &ioCollector) const override
	{
		if (mPlane.SignedDistance(inPoint) <= 0.0f)
		{
			CollidePointResult r; r.mBodyID = ioCollector.GetContext(); r.mSubShapeID2 = inCreator.GetID();
			ioCollector.AddHit(r);
		}
	}
	void GetTrianglesForDebug(std::vector<Vec3> &outTriangles, const Vec3 &inScale) const override
	{
		Vec3 t1, t2; mPlane.mNormal.GetNormalizedPerpendiculars(t1, t2);
		Vec3 c = mPlane.mNormal * -mPlane.mConstant;
		float e = Min(mHalfExtent, 100.0f);
		Vec3 a = (c + (t1 + t2) * e) * inScale, b = (c + (t1 - t2) * e) * inScale;
		Vec3 d = (c - (t1 + t2) * e) * inScale, f = (c - (t1 - t2) * e) * inScale;
		outTriangles.push_back(a); outTriangles.push_back(b); outTriangles.push_back(d);
		outTriangles.push_back(a); outTriangles.push_back(d); outTriangles.push_back(f);
	}
	uint64 GetContentHash() const override
	{
		uint64 h = Shape::GetContentHash();
		h = HashFloat(mPlane.mNormal.x, h); h = HashFloat(mPlane.mNormal.y, h);
		h = HashFloat(mPlane.mNormal.z, h); h = HashFloat(mPlane.mConstant, h);
		return h;
	}
private:
	TalPlane mPlane;
	float    mHalfExtent;
};

// §9.3: "Klingt albern, spart aber ueberall Sonderfaelle"
class EmptyShape final : public Shape
{
public:
	explicit EmptyShape(float inMass = 1.0f) : Shape(EShapeType::Empty, EShapeSubType::Empty), mMass(inMass) {}
	AABox GetLocalBounds() const override { return AABox(Vec3::sZero(), Vec3::sZero()); }
	float GetInnerRadius() const override { return 0.0f; }
	float GetVolume() const override { return 0.0f; }
	MassProperties GetMassProperties() const override
	{
		MassProperties mp; mp.mMass = mMass;
		mp.mInertia = Mat44::sZero();
		float i = Max(mMass, 1.0e-6f);
		mp.mInertia(0,0) = mp.mInertia(1,1) = mp.mInertia(2,2) = i;
		mp.mInertia.mCol[3] = Vec4(0,0,0,1);
		return mp;
	}
	Vec3 GetSurfaceNormal(const SubShapeID &, const Vec3 &) const override { return Vec3::sAxisY(); }
	bool CastRay(const RayCast &, const SubShapeIDCreator &, RayCastResult &) const override { return false; }
	void CastRay(const RayCast &, const RayCastSettings &, const SubShapeIDCreator &, CollisionCollector<RayCastResult> &) const override {}
	void CollidePoint(const Vec3 &, const SubShapeIDCreator &, CollisionCollector<CollidePointResult> &) const override {}
	void GetTrianglesForDebug(std::vector<Vec3> &, const Vec3 &) const override {}
private:
	float mMass;
};

} // namespace Talos
