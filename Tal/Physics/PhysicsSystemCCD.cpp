// PhysicsSystemCCD.cpp - swept collision for bodies with EMotionQuality::LinearCast (§3.4).
//
// Speculative contacts solve most cases, but a small fast body can travel further
// than its own thickness in one step and never be seen by the narrow phase.
// Those bodies are swept from their pose before integration to the one after it
// and put back just before the first impact, so the next step finds a contact.
#include "PhysicsSystem.h"
#include "../Collision/CollisionDispatch.h"
#include <algorithm>

namespace Talos {

namespace {

// Keeps the first surface the body runs INTO. A touch at the start of the sweep,
// or a surface it slides along, belongs to the contact solver: stopping there
// pins every fast body to the floor it rests on.
class ImpactCollector final : public CollisionCollector<ShapeCastResult>
{
public:
	ImpactCollector(const Vec3 &inDelta, float inMinApproach) : mDelta(inDelta), mMinApproach(inMinApproach) {}

	void AddHit(const ShapeCastResult &inResult) override
	{
		if (inResult.mFraction <= 0.0f || inResult.mFraction >= mFraction) return;
		Vec3 normal = inResult.mPenetrationAxis.NormalizedOr(Vec3::sZero());
		// Casts report the axis either way round; make it point into the surface.
		if (mDelta.Dot(normal) < 0.0f) normal = -normal;
		if (mDelta.Dot(normal) < mMinApproach) return;
		mFraction = inResult.mFraction;
		mNormal = normal;
		mOther = mCandidate;
		mHit = inResult;
		UpdateEarlyOutFraction(mFraction);
	}

	bool HadImpact() const { return mFraction < 1.0f; }

	float mFraction = 1.0f;
	Vec3  mNormal = Vec3::sZero();
	const Body *mCandidate = nullptr;       // what is being cast against
	const Body *mOther = nullptr;           // what was hit first
	ShapeCastResult mHit;

private:
	Vec3  mDelta;
	float mMinApproach;
};

// The next step finds a body that already lies there quietly: without this, the
// hardest impacts of a scene are the ones nobody hears of.
void ReportImpact(ContactListener &ioListener, const Body &inBody, const ImpactCollector &inImpact)
{
	ContactManifold m;
	m.mWorldSpaceNormal = inImpact.mNormal;
	m.mNumPoints = 1;
	m.mPoints[0].mPosition1 = inImpact.mHit.mContactPointOn1;
	m.mPoints[0].mPosition2 = inImpact.mHit.mContactPointOn2;
	m.mSubShapeID1 = inImpact.mHit.mSubShapeID1;
	m.mSubShapeID2 = inImpact.mHit.mSubShapeID2;
	const Body *first = &inBody, *second = inImpact.mOther;
	if (second->GetID() < first->GetID()) { std::swap(first, second); m.SwapShapes(); }
	ContactSettings settings;               // the sweep has already stopped the body: nothing reads them back
	ioListener.OnContactAdded(*first, *second, m, settings);
}

} // namespace

void PhysicsSystem::DoLinearCastCCD(float inDeltaTime)
{
	mNumCCDCasts = 0; mNumCCDHits = 0;
	if (mCCDBodies.empty()) return;
	float slop = mSettings.mLinearSlop * GetLengthScale();

	for (size_t i = 0; i < mCCDBodies.size(); ++i)
	{
		Body *b = mBodyManager.TryGetBody(mCCDBodies[i]);
		if (b == nullptr || !b->IsDynamic()) continue;
		Vec3 start = ToVec3(mCCDPrevPositions[i]);
		Vec3 delta = ToVec3(b->mPosition) - start;
		float len = delta.Length();

		// Only a path that is long compared to the body's own thickness can tunnel.
		float inner = b->GetShape()->GetInnerRadius() * b->GetScale().ReduceMax();
		float tunnel_distance = mSettings.mLinearCastThreshold * inner;
		if (len <= 0.0f || (inner > 0.0f && len < tunnel_distance)) continue;

		// Linear cast only: the rotation stays the one from the start of the step.
		Quat rot = mCCDPrevRotations[i];
		RMat44 cast_from = RMat44::sRotationTranslation(rot, ToRVec3(start));
		AABox bounds = b->GetShape()->GetWorldSpaceBoundsSafe(RMat44::sRotationTranslation(rot, start), b->GetScale());

		std::vector<BodyID> candidates;
		BroadPhaseLayerFilter bp_all;
		mBroadPhase.CastAABox(bounds, delta, candidates, bp_all);
		std::sort(candidates.begin(), candidates.end());        // deterministic order
		++mNumCCDCasts;

		ShapeCastSettings settings;
		settings.mBackFaceMode = EBackFaceMode::IgnoreBackFaces;
		settings.mReturnDeepestPoint = false;

		ImpactCollector impact(delta, Max(slop, tunnel_distance));
		for (BodyID other_id : candidates)
		{
			if (other_id == b->GetID()) continue;
			const Body *other = mBodyManager.TryGetBody(other_id);
			if (other == nullptr || other->IsSensor()) continue;
			if (mObjectLayerPairFilter != nullptr && !mObjectLayerPairFilter->ShouldCollide(b->GetObjectLayer(), other->GetObjectLayer())) continue;
			if (!b->GetCollisionGroup().CanCollide(other->GetCollisionGroup())) continue;
			// Of two swept bodies only the higher id casts, or both push each other back.
			if (other->IsDynamic() && other->GetMotionProperties() != nullptr
				&& other->GetMotionProperties()->mMotionQuality == EMotionQuality::LinearCast
				&& other->GetID() < b->GetID()) continue;

			impact.mCandidate = other;
			CollisionDispatch::sCastShapeVsShape(b->GetShape(), cast_from, b->GetScale(), delta,
			                                     other->GetShape(), other->GetWorldTransform(), other->GetScale(),
			                                     SubShapeIDCreator(), SubShapeIDCreator(), settings, impact);
		}
		if (!impact.HadImpact()) continue;

		// Stop one slop short of the impact.
		float f = Max(0.0f, impact.mFraction - Min(slop / len, impact.mFraction));
		b->mPosition = ToRVec3(start + delta * f);
		b->CalculateWorldSpaceBounds();
		++mNumCCDHits;

		// Take the approach speed away, or the body tunnels in the next step
		// before the contact can act.
		MotionProperties *mp = b->GetMotionProperties();
		if (mp != nullptr && impact.mNormal != Vec3::sZero())
		{
			float vn = mp->mLinearVelocity.Dot(impact.mNormal);
			if (vn > 0.0f) mp->mLinearVelocity -= impact.mNormal * vn;
		}
		if (mContactListener != nullptr) ReportImpact(*mContactListener, *b, impact);
	}
}

} // namespace Talos
