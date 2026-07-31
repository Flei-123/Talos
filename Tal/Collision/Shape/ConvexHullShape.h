// Tal/Collision/Shape/ConvexHullShape.h — §9.1 "Der groesste Convex-Brocken"
#pragma once
#include "ConvexShape.h"

namespace Talos {

class ConvexHullShape final : public ConvexShape
{
public:
	ConvexHullShape() : ConvexShape(EShapeSubType::ConvexHull) {}

	// Fabrik mit Result<T> statt Crash (§9.4)
	static Result<Ref<ConvexHullShape>> sCreate(const std::vector<Vec3> &inPoints, float inConvexRadius = 0.0f,
	                                            float inDensity = 1000.0f, float inTolerance = 1.0e-3f);

	uint  GetNumPoints() const { return (uint)mPolyhedron.mVertices.size(); }
	uint  GetNumFaces() const  { return (uint)mPolyhedron.mFaces.size(); }
	const Vec3 &GetPoint(uint i) const { return mPolyhedron.mVertices[i]; }

	Vec3  GetSupportUnscaled(const Vec3 &inDirection) const override
	{
		const std::vector<Vec3> &v = mShrunkVertices.empty() ? mPolyhedron.mVertices : mShrunkVertices;
		uint best = 0; float best_d = v[0].Dot(inDirection);
		for (uint i = 1; i < v.size(); ++i)
		{
			float d = v[i].Dot(inDirection);
			if (d > best_d) { best_d = d; best = i; }
		}
		return v[best];
	}
	float GetConvexRadius() const override { return mConvexRadius; }
	void  GetSupportingFace(const Vec3 &inDirection, const Vec3 &inScale, SupportingFace &outFace) const override;
	const Polyhedron *GetPolyhedron() const override { return &mPolyhedron; }

	Vec3  GetCenterOfMass() const override { return mCenterOfMass; }
	AABox GetLocalBounds() const override { return mLocalBounds; }
	float GetInnerRadius() const override { return mInnerRadius; }
	float GetVolume() const override { return mVolume; }
	MassProperties GetMassProperties() const override { return mMassProperties; }
	Vec3  GetSurfaceNormal(const SubShapeID &, const Vec3 &inLocalPos) const override;
	bool  CastRay(const RayCast &inRay, const SubShapeIDCreator &inCreator, RayCastResult &ioHit) const override;
	void  CastRay(const RayCast &inRay, const RayCastSettings &inSettings, const SubShapeIDCreator &inCreator, CollisionCollector<RayCastResult> &ioCollector) const override;
	void  CollidePoint(const Vec3 &inPoint, const SubShapeIDCreator &inCreator, CollisionCollector<CollidePointResult> &ioCollector) const override;
	void  GetTrianglesForDebug(std::vector<Vec3> &outTriangles, const Vec3 &inScale) const override;
	void  SaveBinaryState(StreamOut &inStream) const override;
	// §12.3 Cache-Pfad: kompilierter Zustand (Polyeder, Kanten, Shrink-Wrap,
	// Masseneigenschaften) — spart den kompletten QuickHull-Lauf.
	void  SaveCompiledState(StreamOut &inStream) const;
	static Result<Ref<ConvexHullShape>> sRestoreCompiledState(StreamIn &inStream, uint32 inVersion);
	uint64 GetContentHash() const override;
	ShapeStats GetStats() const override;

private:
	Polyhedron        mPolyhedron;
	std::vector<Vec3> mShrunkVertices;      // fuer den Support mit Convex Radius
	std::vector<uint32> mTriangles;         // triangulierte Flaechen (Debug/Masse)
	float             mConvexRadius = 0.0f;
	float             mInnerRadius = 0.0f;
	float             mVolume = 0.0f;
	Vec3              mCenterOfMass = Vec3::sZero();
	AABox             mLocalBounds;
	MassProperties    mMassProperties;
};

} // namespace Talos
