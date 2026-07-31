// Tal/Core/Memory.h — Allokator-Hooks, Frame-Arena, FixedSizeFreeList (§6.6, §15.3)
#pragma once
#include "Core.h"
#include "Assert.h"
#include <atomic>
#include <vector>

namespace Talos {

// ---------------------------------------------------------------- Allokator-Hooks §15.3
using AllocateFunction        = void *(*)(size_t inSize);
using FreeFunction            = void  (*)(void *inBlock);
using AlignedAllocateFunction = void *(*)(size_t inSize, size_t inAlignment);
using AlignedFreeFunction     = void  (*)(void *inBlock);

extern AllocateFunction        Allocate;
extern FreeFunction            Free;
extern AlignedAllocateFunction AlignedAllocate;
extern AlignedFreeFunction     AlignedFree;

void RegisterDefaultAllocator();
void RegisterCustomAllocator(AllocateFunction, FreeFunction, AlignedAllocateFunction, AlignedFreeFunction);

// Regel P1 (§6.6): kein malloc im Tick. Im CHECKED-Build asserted.
extern bool gDisallowAllocations;      // wird von PhysicsSystem::Update gesetzt
struct DisallowAllocationsScope
{
	DisallowAllocationsScope()  { mPrev = gDisallowAllocations; gDisallowAllocations = true; }
	~DisallowAllocationsScope() { gDisallowAllocations = mPrev; }
	bool mPrev;
};

// ---------------------------------------------------------------- Frame-Arena §6.6
// Bump-Allocator, Free() in exakt umgekehrter Reihenfolge (LIFO).
// Ueberlauf = klarer Fehler statt stiller Reallokation (§15.3).
class TempAllocator
{
public:
	virtual ~TempAllocator() = default;
	virtual void *Allocate(uint inSize) = 0;
	virtual void  Free(void *inAddress, uint inSize) = 0;
	virtual bool  HadOverflow() const { return false; }
};

class TempAllocatorImpl final : public TempAllocator
{
public:
	explicit TempAllocatorImpl(uint inSize)
		: mBase((uint8 *)Talos::AlignedAllocate(inSize, 64)), mSize(inSize) {}
	~TempAllocatorImpl() override { Talos::AlignedFree(mBase); }

	void *Allocate(uint inSize) override
	{
		if (inSize == 0) return nullptr;
		uint aligned = (inSize + 15) & ~15u;
		if (mTop + aligned > mSize) { mOverflow = true; return Talos::Allocate(inSize); } // Fallback, aber gemeldet
		void *r = mBase + mTop;
		mTop += aligned;
		if (mTop > mHighWater) mHighWater = mTop;
		return r;
	}
	void Free(void *inAddress, uint inSize) override
	{
		if (inAddress == nullptr) return;
		uint aligned = (inSize + 15) & ~15u;
		if ((uint8 *)inAddress >= mBase && (uint8 *)inAddress < mBase + mSize)
		{
			TAL_ASSERT(mBase + mTop - aligned == (uint8 *)inAddress, "Frame-Arena: Free nicht in LIFO-Reihenfolge");
			mTop -= aligned;
		}
		else Talos::Free(inAddress);
	}
	bool HadOverflow() const override { return mOverflow; }
	void ResetOverflow()              { mOverflow = false; }
	uint GetHighWater() const         { return mHighWater; }
	uint GetTop() const               { return mTop; }
	bool IsEmpty() const              { return mTop == 0; }

private:
	uint8 *mBase;
	uint   mSize;
	uint   mTop = 0;
	uint   mHighWater = 0;
	bool   mOverflow = false;
};

// Nicht-arena Fallback (fuer Tests)
class TempAllocatorMalloc final : public TempAllocator
{
public:
	void *Allocate(uint inSize) override { return inSize ? Talos::Allocate(inSize) : nullptr; }
	void  Free(void *inAddress, uint) override { if (inAddress) Talos::Free(inAddress); }
};

// RAII-Helfer
template <typename T>
class StackArray
{
public:
	StackArray(TempAllocator &inAlloc, uint inCount)
		: mAlloc(inAlloc), mCount(inCount), mData((T *)inAlloc.Allocate(inCount * sizeof(T)))
	{
		for (uint i = 0; i < mCount; ++i) new (mData + i) T();
	}
	~StackArray()
	{
		for (uint i = mCount; i > 0; --i) mData[i - 1].~T();
		mAlloc.Free(mData, mCount * sizeof(T));
	}
	StackArray(const StackArray &) = delete;
	T &operator[](uint i)             { TAL_ASSERT(i < mCount); return mData[i]; }
	const T &operator[](uint i) const { TAL_ASSERT(i < mCount); return mData[i]; }
	T *data()                         { return mData; }
	uint size() const                 { return mCount; }
private:
	TempAllocator &mAlloc;
	uint mCount;
	T *mData;
};

// ---------------------------------------------------------------- FixedSizeFreeList §6.6
// Lock-free mit ABA-Schutz per Tag-Counter. Index ist stabil.
template <typename T>
class FixedSizeFreeList
{
public:
	static constexpr uint32 cInvalidObjectIndex = 0xffffffffu;

	~FixedSizeFreeList()
	{
		if (mStorage != nullptr)
		{
			for (uint32 i = 0; i < mNumPages * mPageSize; ++i)
				if (mStorage[i].mNextFreeObject.load(std::memory_order_relaxed) == cLockedTag)
					mStorage[i].mObject.~T();
			AlignedFree(mStorage);
		}
	}

	void Init(uint inMaxObjects, uint inPageSize)
	{
		mPageSize = inPageSize;
		mNumPages = (inMaxObjects + inPageSize - 1) / inPageSize;
		if (mNumPages == 0) mNumPages = 1;
		uint32 total = mNumPages * mPageSize;
		mStorage = (Slot *)AlignedAllocate(sizeof(Slot) * total, 64);
		for (uint32 i = 0; i < total; ++i)
			new (&mStorage[i].mNextFreeObject) std::atomic<uint64>(i + 1);
		mNumObjects = total;
		mFirstFree.store(0, std::memory_order_relaxed);
		mNumFreeObjects.store(total, std::memory_order_relaxed);
		mAllocTag.store(1, std::memory_order_relaxed);
	}

	uint32 GetCapacity() const { return mNumObjects; }
	uint32 GetNumFree() const  { return (uint32)mNumFreeObjects.load(std::memory_order_relaxed); }

	template <typename... Args>
	uint32 ConstructObject(Args &&... inArgs)
	{
		for (;;)
		{
			uint64 first = mFirstFree.load(std::memory_order_acquire);
			uint32 idx = (uint32)first;
			if (idx == cInvalidObjectIndex || idx >= mNumObjects) return cInvalidObjectIndex;
			uint64 next = mStorage[idx].mNextFreeObject.load(std::memory_order_acquire);
			uint64 newHead = (next & 0xffffffffu) | (((first >> 32) + 1) << 32); // Tag-Counter gegen ABA
			if (mFirstFree.compare_exchange_weak(first, newHead, std::memory_order_release))
			{
				new (&mStorage[idx].mObject) T(std::forward<Args>(inArgs)...);
				mStorage[idx].mNextFreeObject.store(cLockedTag, std::memory_order_release);
				mNumFreeObjects.fetch_sub(1, std::memory_order_relaxed);
				return idx;
			}
		}
	}

	void DestructObject(uint32 inIndex)
	{
		TAL_ASSERT(inIndex < mNumObjects);
		mStorage[inIndex].mObject.~T();
		for (;;)
		{
			uint64 first = mFirstFree.load(std::memory_order_acquire);
			mStorage[inIndex].mNextFreeObject.store(first & 0xffffffffu, std::memory_order_release);
			uint64 newHead = (uint64)inIndex | (((first >> 32) + 1) << 32);
			if (mFirstFree.compare_exchange_weak(first, newHead, std::memory_order_release))
			{
				mNumFreeObjects.fetch_add(1, std::memory_order_relaxed);
				return;
			}
		}
	}

	bool IsAllocated(uint32 inIndex) const
	{
		return inIndex < mNumObjects && mStorage[inIndex].mNextFreeObject.load(std::memory_order_relaxed) == cLockedTag;
	}
	T &Get(uint32 inIndex)             { TAL_ASSERT(inIndex < mNumObjects); return mStorage[inIndex].mObject; }
	const T &Get(uint32 inIndex) const { TAL_ASSERT(inIndex < mNumObjects); return mStorage[inIndex].mObject; }

	// Determinismus: Freelist-Zustand serialisieren (§5.5 Nr.7)
	void SaveFreeListState(std::vector<uint64> &outState) const
	{
		outState.clear();
		outState.push_back(mFirstFree.load(std::memory_order_relaxed));
		for (uint32 i = 0; i < mNumObjects; ++i)
			outState.push_back(mStorage[i].mNextFreeObject.load(std::memory_order_relaxed));
	}
	void RestoreFreeListState(const std::vector<uint64> &inState)
	{
		if (inState.empty()) return;
		mFirstFree.store(inState[0], std::memory_order_relaxed);
		uint32 n = (uint32)inState.size() - 1;
		if (n > mNumObjects) n = mNumObjects;
		uint32 free_count = 0;
		for (uint32 i = 0; i < n; ++i)
		{
			mStorage[i].mNextFreeObject.store(inState[i + 1], std::memory_order_relaxed);
			if (inState[i + 1] != cLockedTag) ++free_count;
		}
		mNumFreeObjects.store(free_count, std::memory_order_relaxed);
	}

private:
	static constexpr uint64 cLockedTag = 0xdeadbeefdeadbeefull;
	struct Slot
	{
		std::atomic<uint64> mNextFreeObject;
		union { T mObject; };
		Slot() {}
		~Slot() {}
	};
	Slot   *mStorage = nullptr;
	uint32  mPageSize = 0;
	uint32  mNumPages = 0;
	uint32  mNumObjects = 0;
	std::atomic<uint64> mFirstFree { 0 };
	std::atomic<uint64> mNumFreeObjects { 0 };
	std::atomic<uint64> mAllocTag { 0 };
};

} // namespace Talos
