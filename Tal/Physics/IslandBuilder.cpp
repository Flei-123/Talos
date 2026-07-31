#include "IslandBuilder.h"
#include <algorithm>

namespace Talos {

void IslandBuilder::Prepare(uint inNumActiveBodies)
{
	mNumActiveBodies = inNumActiveBodies;
	mBodyLinks = std::vector<std::atomic<uint32>>(inNumActiveBodies);
	for (uint32 i = 0; i < inNumActiveBodies; ++i) mBodyLinks[i].store(i, std::memory_order_relaxed);
	mContactLinks.clear(); mConstraintLinks.clear();
	mIslandIndex.assign(inNumActiveBodies, cInvalidIndex);
}

void IslandBuilder::LinkBodies(uint32 inFirst, uint32 inSecond)
{
	if (inFirst == cInvalidIndex || inSecond == cInvalidIndex) return;
	if (inFirst >= mNumActiveBodies || inSecond >= mNumActiveBodies) return;
	// Pfadkompression zum KLEINSTEN Index (Atomic-Min) — kommutativ, also
	// reihenfolgeunabhaengig (§6.3)
	uint32 a = inFirst, b = inSecond;
	for (;;)
	{
		a = GetRoot(a);
		b = GetRoot(b);
		if (a == b) return;
		uint32 lo = Min(a, b), hi = Max(a, b);
		uint32 expected = hi;
		if (mBodyLinks[hi].compare_exchange_weak(expected, lo, std::memory_order_relaxed))
			return;
	}
}
uint32 IslandBuilder::GetRoot(uint32 inIndex) const
{
	uint32 i = inIndex;
	for (uint guard = 0; guard < 64; ++guard)
	{
		uint32 p = mBodyLinks[i].load(std::memory_order_relaxed);
		if (p == i) break;
		i = p;
	}
	return i;
}
void IslandBuilder::LinkContact(uint32 inContactIndex, uint32 inFirst, uint32 inSecond)
{
	mContactLinks.push_back({ inContactIndex, inFirst, inSecond });
	LinkBodies(inFirst, inSecond);
}
void IslandBuilder::LinkConstraint(uint32 inConstraintIndex, uint32 inFirst, uint32 inSecond)
{
	mConstraintLinks.push_back({ inConstraintIndex, inFirst, inSecond });
	LinkBodies(inFirst, inSecond);
}

void IslandBuilder::Finalize()
{
	// Root-Aufloesung
	std::vector<uint32> root_to_island(mNumActiveBodies, cInvalidIndex);
	uint32 num_islands = 0;
	for (uint32 i = 0; i < mNumActiveBodies; ++i)
	{
		uint32 r = GetRoot(i);
		if (root_to_island[r] == cInvalidIndex) root_to_island[r] = num_islands++;
		mIslandIndex[i] = root_to_island[r];
	}
	// Bodies nach Island gruppieren, innerhalb aufsteigend (Determinismus)
	std::vector<uint32> counts(num_islands + 1, 0);
	for (uint32 i = 0; i < mNumActiveBodies; ++i) ++counts[mIslandIndex[i] + 1];
	mIslandStarts.assign(num_islands + 1, 0);
	for (uint32 i = 0; i < num_islands; ++i) mIslandStarts[i + 1] = mIslandStarts[i] + counts[i + 1];
	mBodiesSorted.resize(mNumActiveBodies);
	std::vector<uint32> cursor = mIslandStarts;
	for (uint32 i = 0; i < mNumActiveBodies; ++i) mBodiesSorted[cursor[mIslandIndex[i]]++] = i;

	auto GroupLinks = [&](const std::vector<Link> &inLinks, std::vector<uint32> &outSorted, std::vector<uint32> &outStarts)
	{
		std::vector<uint32> c(num_islands + 1, 0);
		std::vector<uint32> island_of(inLinks.size(), cInvalidIndex);
		for (size_t i = 0; i < inLinks.size(); ++i)
		{
			uint32 b = inLinks[i].mBodyA != cInvalidIndex ? inLinks[i].mBodyA : inLinks[i].mBodyB;
			if (b == cInvalidIndex || b >= mNumActiveBodies) continue;
			island_of[i] = mIslandIndex[b];
			++c[island_of[i] + 1];
		}
		outStarts.assign(num_islands + 1, 0);
		for (uint32 i = 0; i < num_islands; ++i) outStarts[i + 1] = outStarts[i] + c[i + 1];
		outSorted.resize(outStarts[num_islands]);
		std::vector<uint32> cur = outStarts;
		for (size_t i = 0; i < inLinks.size(); ++i)
			if (island_of[i] != cInvalidIndex) outSorted[cur[island_of[i]]++] = inLinks[i].mIndex;
	};
	GroupLinks(mContactLinks, mContactsSorted, mContactStarts);
	GroupLinks(mConstraintLinks, mConstraintsSorted, mConstraintStarts);

	// Sortierung absteigend nach (Constraints + Contacts) — Load-Balancing-Heuristik (§6.3)
	mIslandOrder.resize(num_islands);
	for (uint32 i = 0; i < num_islands; ++i) mIslandOrder[i] = i;
	std::stable_sort(mIslandOrder.begin(), mIslandOrder.end(), [&](uint32 a, uint32 b)
	{
		uint32 sa = (mContactStarts[a+1] - mContactStarts[a]) + (mConstraintStarts[a+1] - mConstraintStarts[a]);
		uint32 sb = (mContactStarts[b+1] - mContactStarts[b]) + (mConstraintStarts[b+1] - mConstraintStarts[b]);
		if (sa != sb) return sa > sb;
		return a < b;
	});
}

void IslandBuilder::GetBodiesInIsland(uint inIsland, const uint32 *&outBegin, const uint32 *&outEnd) const
{
	outBegin = mBodiesSorted.data() + mIslandStarts[inIsland];
	outEnd   = mBodiesSorted.data() + mIslandStarts[inIsland + 1];
}
void IslandBuilder::GetContactsInIsland(uint inIsland, const uint32 *&outBegin, const uint32 *&outEnd) const
{
	outBegin = mContactsSorted.data() + mContactStarts[inIsland];
	outEnd   = mContactsSorted.data() + mContactStarts[inIsland + 1];
}
void IslandBuilder::GetConstraintsInIsland(uint inIsland, const uint32 *&outBegin, const uint32 *&outEnd) const
{
	outBegin = mConstraintsSorted.data() + mConstraintStarts[inIsland];
	outEnd   = mConstraintsSorted.data() + mConstraintStarts[inIsland + 1];
}

} // namespace Talos
