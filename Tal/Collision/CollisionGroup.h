// Tal/Collision/CollisionGroup.h — GroupID + SubGroupID + Tabelle (§11.2)
// Ragdoll-Selbstkollision braucht das.
#pragma once
#include "../Core/Ref.h"
#include <vector>

namespace Talos {

class CollisionGroup;

class GroupFilter : public RefTarget
{
public:
	virtual bool CanCollide(const CollisionGroup &inGroup1, const CollisionGroup &inGroup2) const = 0;
};

class CollisionGroup
{
public:
	using GroupID = uint32;
	using SubGroupID = uint32;
	static constexpr GroupID cInvalidGroup = 0xffffffffu;
	static constexpr SubGroupID cInvalidSubGroup = 0xffffffffu;

	CollisionGroup() = default;
	CollisionGroup(const GroupFilter *inFilter, GroupID inGroup, SubGroupID inSubGroup)
		: mGroupFilter(const_cast<GroupFilter *>(inFilter)), mGroupID(inGroup), mSubGroupID(inSubGroup) {}

	bool CanCollide(const CollisionGroup &inOther) const
	{
		if (mGroupFilter != nullptr) return mGroupFilter->CanCollide(*this, inOther);
		if (inOther.mGroupFilter != nullptr) return inOther.mGroupFilter->CanCollide(inOther, *this);
		return true;
	}

	Ref<GroupFilter> mGroupFilter;
	GroupID    mGroupID = cInvalidGroup;
	SubGroupID mSubGroupID = cInvalidSubGroup;
};

// Tabellenbasierter Filter: gleiche GroupID -> Tabelle der erlaubten SubGroup-Paare
class GroupFilterTable : public GroupFilter
{
public:
	explicit GroupFilterTable(uint32 inNumSubGroups = 0) : mNumSubGroups(inNumSubGroups)
	{
		uint32 bits = inNumSubGroups * (inNumSubGroups + 1) / 2;
		mTable.assign((bits + 7) / 8, 0);
	}
	void DisableCollision(uint32 inA, uint32 inB)
	{
		uint32 idx = GetBit(inA, inB);
		mTable[idx >> 3] |= (uint8)(1u << (idx & 7));
	}
	void EnableCollision(uint32 inA, uint32 inB)
	{
		uint32 idx = GetBit(inA, inB);
		mTable[idx >> 3] &= (uint8)~(1u << (idx & 7));
	}
	bool CanCollide(const CollisionGroup &a, const CollisionGroup &b) const override
	{
		if (a.mGroupID != b.mGroupID) return true;                  // andere Gruppe -> immer kollidieren
		if (a.mSubGroupID >= mNumSubGroups || b.mSubGroupID >= mNumSubGroups) return true;
		uint32 idx = GetBit(a.mSubGroupID, b.mSubGroupID);
		return (mTable[idx >> 3] & (1u << (idx & 7))) == 0;
	}
private:
	uint32 GetBit(uint32 a, uint32 b) const
	{
		if (a > b) { uint32 t = a; a = b; b = t; }
		return b * (b + 1) / 2 + a;
	}
	uint32 mNumSubGroups;
	std::vector<uint8> mTable;
};

} // namespace Talos
