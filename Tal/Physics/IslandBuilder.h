// Tal/Physics/IslandBuilder.h — lock-free Union-Find mit Atomic-Min (§6.3)
// Atomic-Min statt "wer zuerst kommt" ist der ganze Trick: Min ist kommutativ ->
// die Island-Zuordnung ist unabhaengig davon, welcher Thread wann linkt.
#pragma once
#include "BodyID.h"
#include "../Core/Core.h"
#include "../Math/Trig.h"
#include <atomic>
#include <vector>

namespace Talos {

class IslandBuilder
{
public:
	void Prepare(uint inNumActiveBodies);
	// Verbindet zwei aktive Bodies (Index in der Active-Liste)
	void LinkBodies(uint32 inFirst, uint32 inSecond);
	void LinkConstraint(uint32 inConstraintIndex, uint32 inFirst, uint32 inSecond);
	void LinkContact(uint32 inContactIndex, uint32 inFirst, uint32 inSecond);
	// Single-threaded: Root-Aufloesung, Listen, Sortierung nach Groesse
	void Finalize();

	uint  GetNumIslands() const { return (uint)mIslandStarts.empty() ? 0u : (uint)mIslandStarts.size() - 1; }
	uint32 GetIslandOfBody(uint32 inActiveIndex) const { return mIslandIndex[inActiveIndex]; }
	void  GetBodiesInIsland(uint inIsland, const uint32 *&outBegin, const uint32 *&outEnd) const;
	void  GetContactsInIsland(uint inIsland, const uint32 *&outBegin, const uint32 *&outEnd) const;
	void  GetConstraintsInIsland(uint inIsland, const uint32 *&outBegin, const uint32 *&outEnd) const;
	// Islands sind absteigend nach (Constraints + Contacts) sortiert (Load-Balancing §6.3)
	const std::vector<uint32> &GetIslandOrder() const { return mIslandOrder; }

private:
	uint32 GetRoot(uint32 inIndex) const;

	std::vector<std::atomic<uint32>> mBodyLinks;      // atomare Parent-Indices
	std::vector<uint32> mIslandIndex;
	std::vector<uint32> mBodiesSorted;
	std::vector<uint32> mIslandStarts;
	std::vector<uint32> mIslandOrder;

	struct Link { uint32 mIndex, mBodyA, mBodyB; };
	std::vector<Link>   mContactLinks, mConstraintLinks;
	std::vector<uint32> mContactsSorted, mContactStarts;
	std::vector<uint32> mConstraintsSorted, mConstraintStarts;
	uint mNumActiveBodies = 0;
};

} // namespace Talos
