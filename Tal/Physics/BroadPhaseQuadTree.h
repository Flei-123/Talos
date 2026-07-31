// Tal/Physics/BroadPhaseQuadTree.h — 4-wide QuadTree in SoA (§3.1)
// Ein QuadTree statt Binaerbaum, weil 4 Kinder-AABBs exakt in ein 128-Bit-SSE-
// Registerset passen. Die Baumform wurde der SIMD-Breite angepasst.
//
// Regel D1: Die Broadphase wird am Tick-Anfang in einer festen, single-threaded
// Phase aktualisiert (Body-Reihenfolge = aufsteigende BodyID). Erst danach starten
// parallele Queries gegen den dann eingefrorenen Baum.
#pragma once
#include "Body.h"
#include "../Collision/Collectors.h"
#include <vector>

namespace Talos {

class BodyManager;

class QuadTree
{
public:
	struct TAL_ALIGN(64) Node
	{
		float  mMinX[4], mMinY[4], mMinZ[4];
		float  mMaxX[4], mMaxY[4], mMaxZ[4];
		uint32 mChild[4];      // cEmpty | (cLeafBit | leafIndex) | nodeIndex
	};
	static constexpr uint32 cEmpty   = 0xffffffffu;
	static constexpr uint32 cLeafBit = 0x80000000u;

	// Deterministischer Neuaufbau aus der (nach BodyID sortierten) Liste
	void Build(const std::vector<BodyID> &inBodyIDs, const std::vector<AABox> &inBounds);
	void Clear() { mNodes.clear(); mLeafIDs.clear(); mLeafBounds.clear(); mRoot = cEmpty; }
	bool IsEmpty() const { return mRoot == cEmpty; }
	uint GetNumNodes() const { return (uint)mNodes.size(); }
	uint GetNumLeaves() const { return (uint)mLeafIDs.size(); }
	const AABox &GetRootBounds() const { return mRootBounds; }

	// --- Queries (§11.4 Broadphase-Queries). Ergebnisse in Leaf-Reihenfolge = BodyID-Reihenfolge.
	void CollideAABox(const AABox &inBox, std::vector<BodyID> &outBodies) const;
	void CollideSphere(const Vec3 &inCenter, float inRadius, std::vector<BodyID> &outBodies) const;
	void CollidePoint(const Vec3 &inPoint, std::vector<BodyID> &outBodies) const;
	void CollideOrientedBox(const Mat44 &inTransform, const Vec3 &inHalfExtent, std::vector<BodyID> &outBodies) const;
	void CastRay(const Vec3 &inOrigin, const Vec3 &inDirection, std::vector<BodyID> &outBodies) const;
	void CastAABox(const AABox &inBox, const Vec3 &inDirection, std::vector<BodyID> &outBodies) const;

	// Debug-Draw des Baums (§12.1)
	void GetNodeBoxes(std::vector<AABox> &outBoxes, std::vector<uint> &outDepths) const;

private:
	uint32 BuildRange(uint32 inBegin, uint32 inEnd, uint inDepth);
	void   CollectNodeBoxes(uint32 inNode, uint inDepth, std::vector<AABox> &outBoxes, std::vector<uint> &outDepths) const;

	std::vector<Node>   mNodes;
	std::vector<BodyID> mLeafIDs;
	std::vector<AABox>  mLeafBounds;
	std::vector<uint32> mOrder;          // Permutation der Leaf-Indizes
	uint32              mRoot = cEmpty;
	AABox               mRootBounds;
};

// ---------------------------------------------------------------- BroadPhase
// §3.1: Genau zwei Layer zum Start — STATIC und DYNAMIC.
class BroadPhase
{
public:
	void Init(BodyManager *inBodyManager, const PhysicsSettings *inSettings);

	// Regel D1: single-threaded, feste Reihenfolge
	void UpdateStaticTree();
	void UpdateDynamicTree(float inDeltaTime);
	void MarkStaticDirty() { mStaticDirty = true; }

	// Alle sich ueberlappenden Paare (deterministisch: aufsteigend nach BodyID-Paar)
	struct BodyPair
	{
		BodyID mBodyA, mBodyB;
		bool operator < (const BodyPair &o) const { return mBodyA != o.mBodyA ? mBodyA < o.mBodyA : mBodyB < o.mBodyB; }
	};
	void FindCollidingPairs(std::vector<BodyPair> &outPairs) const;

	const QuadTree &GetStaticTree() const  { return mStaticTree; }
	const QuadTree &GetDynamicTree() const { return mDynamicTree; }

	void CollideAABox(const AABox &inBox, std::vector<BodyID> &outBodies, const BroadPhaseLayerFilter &inFilter) const;
	void CollideSphere(const Vec3 &inCenter, float inRadius, std::vector<BodyID> &outBodies, const BroadPhaseLayerFilter &inFilter) const;
	void CollidePoint(const Vec3 &inPoint, std::vector<BodyID> &outBodies, const BroadPhaseLayerFilter &inFilter) const;
	void CollideOrientedBox(const Mat44 &inTransform, const Vec3 &inHalfExtent, std::vector<BodyID> &outBodies, const BroadPhaseLayerFilter &inFilter) const;
	void CastRay(const Vec3 &inOrigin, const Vec3 &inDirection, std::vector<BodyID> &outBodies, const BroadPhaseLayerFilter &inFilter) const;
	void CastAABox(const AABox &inBox, const Vec3 &inDirection, std::vector<BodyID> &outBodies, const BroadPhaseLayerFilter &inFilter) const;

private:
	BodyManager *mBodyManager = nullptr;
	const PhysicsSettings *mSettings = nullptr;
	QuadTree     mStaticTree, mDynamicTree;
	bool         mStaticDirty = true;
};

} // namespace Talos
