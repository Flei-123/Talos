// Tal/Core/Ref.h — intrusives RefCounting (§9.4 Shape-Basisklasse)
#pragma once
#include "Core.h"
#include <atomic>

namespace Talos {

class RefTarget
{
public:
	virtual ~RefTarget() = default;
	void AddRef() const  { mRefCount.fetch_add(1, std::memory_order_relaxed); }
	void Release() const { if (mRefCount.fetch_sub(1, std::memory_order_acq_rel) == 1) delete this; }
	uint32 GetRefCount() const { return mRefCount.load(std::memory_order_relaxed); }
private:
	mutable std::atomic<uint32> mRefCount { 0 };
};

template <typename T>
class Ref
{
public:
	Ref() = default;
	Ref(T *inPtr) : mPtr(inPtr) { if (mPtr) mPtr->AddRef(); }
	Ref(const Ref &o) : mPtr(o.mPtr) { if (mPtr) mPtr->AddRef(); }
	Ref(Ref &&o) noexcept : mPtr(o.mPtr) { o.mPtr = nullptr; }
	template <typename U> Ref(const Ref<U> &o) : mPtr(o.GetPtr()) { if (mPtr) mPtr->AddRef(); }
	~Ref() { if (mPtr) mPtr->Release(); }

	Ref &operator = (T *inPtr)
	{
		if (mPtr != inPtr) { if (inPtr) inPtr->AddRef(); if (mPtr) mPtr->Release(); mPtr = inPtr; }
		return *this;
	}
	Ref &operator = (const Ref &o) { return *this = o.mPtr; }
	Ref &operator = (Ref &&o) noexcept
	{
		if (this != &o) { if (mPtr) mPtr->Release(); mPtr = o.mPtr; o.mPtr = nullptr; }
		return *this;
	}
	T *operator -> () const { return mPtr; }
	T &operator *  () const { return *mPtr; }
	operator T *   () const { return mPtr; }
	T *GetPtr() const       { return mPtr; }
	bool operator == (const Ref &o) const { return mPtr == o.mPtr; }
private:
	T *mPtr = nullptr;
};

template <typename T> using RefConst = Ref<const T>;

} // namespace Talos
