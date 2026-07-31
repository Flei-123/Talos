// Tal/Collision/Collectors.h — §11.4: ClosestHit / AnyHit / AllHits / Sorted
// Regel Q2: Ergebnisse deterministisch sortiert (nach BodyID, dann SubShapeID).
#pragma once
#include "CollisionTypes.h"
#include <algorithm>
#include <vector>

namespace Talos {

class Body;
class TransformedShape;

template <typename ResultType>
class CollisionCollector
{
public:
	virtual ~CollisionCollector() = default;

	virtual void AddHit(const ResultType &inResult) = 0;
	virtual void Reset() { mEarlyOutFraction = cInitialEarlyOut; mShouldEarlyOut = false; }

	void   ForceEarlyOut()               { mShouldEarlyOut = true; }
	bool   ShouldEarlyOut() const        { return mShouldEarlyOut; }
	float  GetEarlyOutFraction() const   { return mEarlyOutFraction; }
	void   UpdateEarlyOutFraction(float f) { mEarlyOutFraction = f; }
	void   ResetEarlyOutFraction(float f = cInitialEarlyOut) { mEarlyOutFraction = f; }

	// Kontext, den die Welt setzt
	void   SetContext(BodyID inBody) { mContextBody = inBody; }
	BodyID GetContext() const        { return mContextBody; }

	static constexpr float cInitialEarlyOut = 1.0e30f;

protected:
	float  mEarlyOutFraction = cInitialEarlyOut;
	bool   mShouldEarlyOut = false;
	BodyID mContextBody;
};

template <typename ResultType>
class AnyHitCollisionCollector final : public CollisionCollector<ResultType>
{
public:
	void AddHit(const ResultType &inResult) override
	{
		mHit = inResult; mHadHit = true;
		this->UpdateEarlyOutFraction(-1.0e30f);
		this->ForceEarlyOut();
	}
	void Reset() override { CollisionCollector<ResultType>::Reset(); mHadHit = false; }
	bool HadHit() const { return mHadHit; }
	ResultType mHit;
private:
	bool mHadHit = false;
};

template <typename ResultType>
class ClosestHitCollisionCollector final : public CollisionCollector<ResultType>
{
public:
	void AddHit(const ResultType &inResult) override
	{
		float f = inResult.GetEarlyOutFraction();
		// Bei Gleichstand deterministisch nach BodyID/SubShapeID entscheiden (Regel Q2)
		if (!mHadHit || f < mHit.GetEarlyOutFraction() || (f == mHit.GetEarlyOutFraction() && inResult < mHit))
		{
			mHit = inResult; mHadHit = true;
			this->UpdateEarlyOutFraction(f);
		}
	}
	void Reset() override { CollisionCollector<ResultType>::Reset(); mHadHit = false; }
	bool HadHit() const { return mHadHit; }
	ResultType mHit;
private:
	bool mHadHit = false;
};

template <typename ResultType>
class AllHitCollisionCollector final : public CollisionCollector<ResultType>
{
public:
	void AddHit(const ResultType &inResult) override { mHits.push_back(inResult); }
	void Reset() override { CollisionCollector<ResultType>::Reset(); mHits.clear(); }
	bool HadHit() const { return !mHits.empty(); }
	// Regel Q2 — stabile, wertbasierte Sortierung
	void Sort() { std::stable_sort(mHits.begin(), mHits.end(), [](const ResultType &a, const ResultType &b) { return a < b; }); }
	std::vector<ResultType> mHits;
};

// §11.4 Sorted: haelt die Treffer JEDERZEIT sortiert (Regel Q2), ohne dass der
// Aufrufer daran denken muss. Einfuegen ist O(log n) Suche + O(n) Verschieben —
// fuer Query-Ergebnismengen die richtige Groessenordnung.
template <typename ResultType>
class SortedCollisionCollector final : public CollisionCollector<ResultType>
{
public:
	void AddHit(const ResultType &inResult) override
	{
		auto it = std::lower_bound(mHits.begin(), mHits.end(), inResult,
			[](const ResultType &a, const ResultType &b) { return a < b; });
		mHits.insert(it, inResult);
	}
	void Reset() override { CollisionCollector<ResultType>::Reset(); mHits.clear(); }
	bool HadHit() const { return !mHits.empty(); }
	const ResultType &GetClosest() const { return mHits.front(); }
	std::vector<ResultType> mHits;
};

// ---------------------------------------------------------------- Filter §11.4
class BroadPhaseLayerFilter
{
public:
	virtual ~BroadPhaseLayerFilter() = default;
	virtual bool ShouldCollide(BroadPhaseLayer inLayer) const { return true; }
};
class ObjectLayerFilter
{
public:
	virtual ~ObjectLayerFilter() = default;
	virtual bool ShouldCollide(ObjectLayer inLayer) const { return true; }
};
class BodyFilter
{
public:
	virtual ~BodyFilter() = default;
	virtual bool ShouldCollide(const BodyID &inBodyID) const { return true; }
	virtual bool ShouldCollideLocked(const Body &inBody) const { return true; }
};
class ShapeFilter
{
public:
	virtual ~ShapeFilter() = default;
	virtual bool ShouldCollide(const Shape *inShape2, const SubShapeID &inSubShapeIDOfShape2) const { return true; }
};

class IgnoreSingleBodyFilter final : public BodyFilter
{
public:
	explicit IgnoreSingleBodyFilter(const BodyID &inBodyID) : mBodyID(inBodyID) {}
	bool ShouldCollide(const BodyID &inBodyID) const override { return inBodyID != mBodyID; }
private:
	BodyID mBodyID;
};

class SpecifiedObjectLayerFilter final : public ObjectLayerFilter
{
public:
	explicit SpecifiedObjectLayerFilter(ObjectLayer inLayer) : mLayer(inLayer) {}
	bool ShouldCollide(ObjectLayer inLayer) const override { return inLayer == mLayer; }
private:
	ObjectLayer mLayer;
};

class SpecifiedBroadPhaseLayerFilter final : public BroadPhaseLayerFilter
{
public:
	explicit SpecifiedBroadPhaseLayerFilter(BroadPhaseLayer inLayer) : mLayer(inLayer) {}
	bool ShouldCollide(BroadPhaseLayer inLayer) const override { return inLayer == mLayer; }
private:
	BroadPhaseLayer mLayer;
};

} // namespace Talos
