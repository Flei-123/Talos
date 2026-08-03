#include "BroadPhaseQuadTree.h"
#include "BodyManager.h"
#include "../Core/Profiler.h"
#include <algorithm>

namespace Talos {

// ---------------------------------------------------------------- QuadTree
void QuadTree::Build(const std::vector<BodyID> &inBodyIDs, const std::vector<AABox> &inBounds)
{
	mNodes.clear(); mLeafIDs = inBodyIDs; mLeafBounds = inBounds;
	mRoot = cEmpty;
	mRootBounds = AABox();
	uint32 n = (uint32)mLeafIDs.size();
	if (n == 0) return;
	mOrder.resize(n);
	for (uint32 i = 0; i < n; ++i) mOrder[i] = i;      // Startreihenfolge = BodyID-Reihenfolge
	mNodes.reserve(n / 2 + 4);
	mRoot = BuildRange(0, n, 0);
	for (const AABox &b : mLeafBounds) mRootBounds.Encapsulate(b);
}

uint32 QuadTree::BuildRange(uint32 inBegin, uint32 inEnd, uint inDepth)
{
	uint32 count = inEnd - inBegin;
	if (count == 0) return cEmpty;
	if (count == 1) return cLeafBit | mOrder[inBegin];

	// Bereich in 4 Gruppen teilen: zweimal Median-Split entlang der laengsten Achse.
	// Sortierung ist stabil und hat den Leaf-Index als Tiebreak -> deterministisch.
	auto SplitRange = [this](uint32 b, uint32 e) -> uint32
	{
		AABox box;
		for (uint32 i = b; i < e; ++i) box.Encapsulate(mLeafBounds[mOrder[i]].GetCenter());
		Vec3 size = box.GetSize();
		uint axis = size.GetHighestComponentIndex();
		std::stable_sort(mOrder.begin() + b, mOrder.begin() + e, [this, axis](uint32 l, uint32 r)
		{
			float cl = mLeafBounds[l].GetCenter()[axis], cr = mLeafBounds[r].GetCenter()[axis];
			if (cl != cr) return cl < cr;
			return l < r;                       // Tiebreak: Leaf-Index (= BodyID-Reihenfolge)
		});
		return b + (e - b) / 2;
	};

	uint32 mid = SplitRange(inBegin, inEnd);
	uint32 q1 = SplitRange(inBegin, mid);
	uint32 q3 = SplitRange(mid, inEnd);
	uint32 ranges[4][2] = { { inBegin, q1 }, { q1, mid }, { mid, q3 }, { q3, inEnd } };

	uint32 node_index = (uint32)mNodes.size();
	mNodes.push_back(Node());
	for (uint c = 0; c < 4; ++c)
	{
		uint32 child = BuildRange(ranges[c][0], ranges[c][1], inDepth + 1);
		Node &node = mNodes[node_index];
		node.mChild[c] = child;
		AABox box;
		for (uint32 i = ranges[c][0]; i < ranges[c][1]; ++i) box.Encapsulate(mLeafBounds[mOrder[i]]);
		if (!box.IsValid()) box = AABox(Vec3(1e30f,1e30f,1e30f), Vec3(-1e30f,-1e30f,-1e30f));
		node.mMinX[c] = box.mMin.x; node.mMinY[c] = box.mMin.y; node.mMinZ[c] = box.mMin.z;
		node.mMaxX[c] = box.mMax.x; node.mMaxY[c] = box.mMax.y; node.mMaxZ[c] = box.mMax.z;
	}
	return node_index;
}

// Overlap-Test gegen alle 4 Kinder: 6 Vergleiche -> 4-Bit-Trefferliste (§3.1)
static TAL_INLINE uint OverlapMask(const QuadTree::Node &inNode, const AABox &inBox)
{
	uint mask = 0;
	for (uint i = 0; i < 4; ++i)
	{
		bool hit = inNode.mMinX[i] <= inBox.mMax.x && inNode.mMaxX[i] >= inBox.mMin.x
		        && inNode.mMinY[i] <= inBox.mMax.y && inNode.mMaxY[i] >= inBox.mMin.y
		        && inNode.mMinZ[i] <= inBox.mMax.z && inNode.mMaxZ[i] >= inBox.mMin.z;
		if (hit) mask |= 1u << i;
	}
	return mask;
}

void QuadTree::CollideAABox(const AABox &inBox, std::vector<BodyID> &outBodies) const
{
	if (mRoot == cEmpty) return;
	uint32 stack[128]; uint sp = 0;
	stack[sp++] = mRoot;
	while (sp > 0)
	{
		uint32 n = stack[--sp];
		if (n & cLeafBit)
		{
			uint32 leaf = n & ~cLeafBit;
			if (mLeafBounds[leaf].Overlaps(inBox)) outBodies.push_back(mLeafIDs[leaf]);
			continue;
		}
		const Node &node = mNodes[n];
		uint mask = OverlapMask(node, inBox);
		for (uint i = 0; i < 4; ++i)
			if ((mask & (1u << i)) && node.mChild[i] != cEmpty && sp < 127) stack[sp++] = node.mChild[i];
	}
	// Regel Q2: deterministische Reihenfolge
	std::sort(outBodies.begin(), outBodies.end());
}
void QuadTree::CollideSphere(const Vec3 &inCenter, float inRadius, std::vector<BodyID> &outBodies) const
{
	if (mRoot == cEmpty) return;
	AABox query(inCenter - Vec3::sReplicate(inRadius), inCenter + Vec3::sReplicate(inRadius));
	float r2 = inRadius * inRadius;
	uint32 stack[128]; uint sp = 0;
	stack[sp++] = mRoot;
	while (sp > 0)
	{
		uint32 n = stack[--sp];
		if (n & cLeafBit)
		{
			uint32 leaf = n & ~cLeafBit;
			if (mLeafBounds[leaf].GetSqDistanceTo(inCenter) <= r2) outBodies.push_back(mLeafIDs[leaf]);
			continue;
		}
		const Node &node = mNodes[n];
		uint mask = OverlapMask(node, query);
		for (uint i = 0; i < 4; ++i)
			if ((mask & (1u << i)) && node.mChild[i] != cEmpty && sp < 127) stack[sp++] = node.mChild[i];
	}
	std::sort(outBodies.begin(), outBodies.end());
}
void QuadTree::CollidePoint(const Vec3 &inPoint, std::vector<BodyID> &outBodies) const
{
	CollideAABox(AABox(inPoint, inPoint), outBodies);
}
void QuadTree::CollideOrientedBox(const Mat44 &inTransform, const Vec3 &inHalfExtent, std::vector<BodyID> &outBodies) const
{
	AABox world = AABox(-inHalfExtent, inHalfExtent).Transformed(inTransform);
	CollideAABox(world, outBodies);
}
void QuadTree::CastRay(const Vec3 &inOrigin, const Vec3 &inDirection, std::vector<BodyID> &outBodies) const
{
	if (mRoot == cEmpty) return;
	uint32 stack[128]; uint sp = 0;
	stack[sp++] = mRoot;
	while (sp > 0)
	{
		uint32 n = stack[--sp];
		if (n & cLeafBit)
		{
			uint32 leaf = n & ~cLeafBit;
			if (mLeafBounds[leaf].RayCast(inOrigin, inDirection) <= 1.0f) outBodies.push_back(mLeafIDs[leaf]);
			continue;
		}
		const Node &node = mNodes[n];
		for (uint i = 0; i < 4; ++i)
		{
			if (node.mChild[i] == cEmpty || sp >= 127) continue;
			AABox b(Vec3(node.mMinX[i], node.mMinY[i], node.mMinZ[i]), Vec3(node.mMaxX[i], node.mMaxY[i], node.mMaxZ[i]));
			if (b.IsValid() && b.RayCast(inOrigin, inDirection) <= 1.0f) stack[sp++] = node.mChild[i];
		}
	}
	std::sort(outBodies.begin(), outBodies.end());
}
void QuadTree::CastAABox(const AABox &inBox, const Vec3 &inDirection, std::vector<BodyID> &outBodies) const
{
	AABox swept = inBox;
	swept.Encapsulate(AABox(inBox.mMin + inDirection, inBox.mMax + inDirection));
	CollideAABox(swept, outBodies);
}
void QuadTree::GetNodeBoxes(std::vector<AABox> &outBoxes, std::vector<uint> &outDepths) const
{
	if (mRoot != cEmpty) CollectNodeBoxes(mRoot, 0, outBoxes, outDepths);
}
void QuadTree::CollectNodeBoxes(uint32 inNode, uint inDepth, std::vector<AABox> &outBoxes, std::vector<uint> &outDepths) const
{
	if (inNode & cLeafBit)
	{
		outBoxes.push_back(mLeafBounds[inNode & ~cLeafBit]);
		outDepths.push_back(inDepth);
		return;
	}
	const Node &node = mNodes[inNode];
	for (uint i = 0; i < 4; ++i)
	{
		if (node.mChild[i] == cEmpty) continue;
		AABox b(Vec3(node.mMinX[i], node.mMinY[i], node.mMinZ[i]), Vec3(node.mMaxX[i], node.mMaxY[i], node.mMaxZ[i]));
		if (b.IsValid()) { outBoxes.push_back(b); outDepths.push_back(inDepth); }
		CollectNodeBoxes(node.mChild[i], inDepth + 1, outBoxes, outDepths);
	}
}

// ---------------------------------------------------------------- BroadPhase
void BroadPhase::Init(BodyManager *inBodyManager, const PhysicsSettings *inSettings)
{
	mBodyManager = inBodyManager;
	mSettings = inSettings;
	mStaticDirty = true;
}

void BroadPhase::UpdateStaticTree()
{
	if (!mStaticDirty) return;
	TAL_PROFILE_FUNCTION();
	std::vector<BodyID> ids; std::vector<AABox> bounds;
	for (Body *b : mBodyManager->GetBodiesUnsafe())
	{
		if (b == nullptr || b->GetBroadPhaseLayer() != BroadPhaseLayers::STATIC) continue;
		ids.push_back(b->GetID());
		AABox box = b->GetWorldSpaceBounds();
		box.ExpandBy(Vec3::sReplicate(mSettings->mBroadPhaseFatMargin * 0.5f));
		bounds.push_back(box);
	}
	mStaticTree.Build(ids, bounds);
	mStaticDirty = false;
}

void BroadPhase::UpdateDynamicTree(float inDeltaTime)
{
	TAL_PROFILE_FUNCTION();
	// Regel D1: feste, single-threaded Phase in aufsteigender BodyID-Reihenfolge
	std::vector<BodyID> ids; std::vector<AABox> bounds;
	for (Body *b : mBodyManager->GetBodiesUnsafe())
	{
		if (b == nullptr || b->GetBroadPhaseLayer() != BroadPhaseLayers::DYNAMIC) continue;
		ids.push_back(b->GetID());
		// Fat AABB + Velocity Prediction (§3.1)
		AABox box = b->GetWorldSpaceBounds();
		box.ExpandBy(Vec3::sReplicate(mSettings->mBroadPhaseFatMargin));
		if (b->GetMotionProperties() != nullptr)
		{
			Vec3 v = b->GetLinearVelocity() * (mSettings->mBroadPhaseVelocityPrediction * inDeltaTime);
			AABox moved(box.mMin + v, box.mMax + v);
			box.Encapsulate(moved);
		}
		bounds.push_back(box);
	}
	mDynamicTree.Build(ids, bounds);
}

void BroadPhase::FindCollidingPairs(std::vector<BodyPair> &outPairs) const
{
	TAL_PROFILE_FUNCTION();
	outPairs.clear();
	const std::vector<Body *> &bodies = mBodyManager->GetBodiesUnsafe();
	// Deterministisch: aufsteigend ueber BodyID, jeweils nur Paare mit groesserer ID
	for (Body *b : bodies)
	{
		if (b == nullptr || b->GetBroadPhaseLayer() != BroadPhaseLayers::DYNAMIC) continue;
		if (!b->IsActive() && !b->IsKinematic()) continue;      // schlafende Bodies erzeugen keine Paare (Z5)
		AABox box = b->GetWorldSpaceBounds();
		box.ExpandBy(Vec3::sReplicate(mSettings->mBroadPhaseFatMargin));

		std::vector<BodyID> hits;
		mDynamicTree.CollideAABox(box, hits);
		for (BodyID id : hits)
		{
			if (b->GetID() < id) { outPairs.push_back({ b->GetID(), id }); continue; }
			// Z5-Nachtrag: die ID-Ordnung nimmt an, dass beide Richtungen eines
			// Paares iteriert werden - ein SCHLAFENDER Koerper wird aber nie
			// iteriert (oben uebersprungen). Haette der schlafende Koerper die
			// kleinere ID, ginge das Paar verloren: ein fallender Koerper fiel
			// durch einen eingeschlafenen Stapel hindurch (gemessen: Kiste aus
			// 4 m landete IN der ruhenden, beide bei y=0.4999). Also: ist der
			// getroffene Koerper inaktiv, das Paar trotzdem aufnehmen - ein
			// aktiver Partner findet es auf seiner Seite selbst, und das
			// Dedup unten faengt den Doppelten ab.
			if (id == b->GetID()) continue;     // ein Koerper kollidiert nicht mit sich selbst
			const Body *other = mBodyManager->TryGetBody(id);
			if (other != nullptr && !other->IsActive() && !other->IsStatic())
				outPairs.push_back({ id, b->GetID() });
		}

		hits.clear();
		mStaticTree.CollideAABox(box, hits);
		for (BodyID id : hits) outPairs.push_back({ b->GetID(), id });
	}
	std::sort(outPairs.begin(), outPairs.end());
	outPairs.erase(std::unique(outPairs.begin(), outPairs.end(),
		[](const BodyPair &a, const BodyPair &b) { return a.mBodyA == b.mBodyA && a.mBodyB == b.mBodyB; }), outPairs.end());
}

void BroadPhase::CollideAABox(const AABox &inBox, std::vector<BodyID> &outBodies, const BroadPhaseLayerFilter &inFilter) const
{
	if (inFilter.ShouldCollide(BroadPhaseLayers::STATIC)) mStaticTree.CollideAABox(inBox, outBodies);
	if (inFilter.ShouldCollide(BroadPhaseLayers::DYNAMIC)) mDynamicTree.CollideAABox(inBox, outBodies);
	std::sort(outBodies.begin(), outBodies.end());
}
void BroadPhase::CollideSphere(const Vec3 &inCenter, float inRadius, std::vector<BodyID> &outBodies, const BroadPhaseLayerFilter &inFilter) const
{
	if (inFilter.ShouldCollide(BroadPhaseLayers::STATIC)) mStaticTree.CollideSphere(inCenter, inRadius, outBodies);
	if (inFilter.ShouldCollide(BroadPhaseLayers::DYNAMIC)) mDynamicTree.CollideSphere(inCenter, inRadius, outBodies);
	std::sort(outBodies.begin(), outBodies.end());
}
void BroadPhase::CollidePoint(const Vec3 &inPoint, std::vector<BodyID> &outBodies, const BroadPhaseLayerFilter &inFilter) const
{
	if (inFilter.ShouldCollide(BroadPhaseLayers::STATIC)) mStaticTree.CollidePoint(inPoint, outBodies);
	if (inFilter.ShouldCollide(BroadPhaseLayers::DYNAMIC)) mDynamicTree.CollidePoint(inPoint, outBodies);
	std::sort(outBodies.begin(), outBodies.end());
}
void BroadPhase::CollideOrientedBox(const Mat44 &inTransform, const Vec3 &inHalfExtent, std::vector<BodyID> &outBodies, const BroadPhaseLayerFilter &inFilter) const
{
	if (inFilter.ShouldCollide(BroadPhaseLayers::STATIC)) mStaticTree.CollideOrientedBox(inTransform, inHalfExtent, outBodies);
	if (inFilter.ShouldCollide(BroadPhaseLayers::DYNAMIC)) mDynamicTree.CollideOrientedBox(inTransform, inHalfExtent, outBodies);
	std::sort(outBodies.begin(), outBodies.end());
}
void BroadPhase::CastRay(const Vec3 &inOrigin, const Vec3 &inDirection, std::vector<BodyID> &outBodies, const BroadPhaseLayerFilter &inFilter) const
{
	if (inFilter.ShouldCollide(BroadPhaseLayers::STATIC)) mStaticTree.CastRay(inOrigin, inDirection, outBodies);
	if (inFilter.ShouldCollide(BroadPhaseLayers::DYNAMIC)) mDynamicTree.CastRay(inOrigin, inDirection, outBodies);
	std::sort(outBodies.begin(), outBodies.end());
}
void BroadPhase::CastAABox(const AABox &inBox, const Vec3 &inDirection, std::vector<BodyID> &outBodies, const BroadPhaseLayerFilter &inFilter) const
{
	if (inFilter.ShouldCollide(BroadPhaseLayers::STATIC)) mStaticTree.CastAABox(inBox, inDirection, outBodies);
	if (inFilter.ShouldCollide(BroadPhaseLayers::DYNAMIC)) mDynamicTree.CastAABox(inBox, inDirection, outBodies);
	std::sort(outBodies.begin(), outBodies.end());
}

} // namespace Talos
