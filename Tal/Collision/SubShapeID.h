// Tal/Collision/SubShapeID.h — Bit-Pfad durch die Shape-Hierarchie (§9.2)
// Ein Kontakt muss bis zum konkreten Dreieck rueckverfolgbar sein.
#pragma once
#include "../Core/Core.h"
#include "../Core/Assert.h"

namespace Talos {

class SubShapeID
{
public:
	using Type = uint32;
	static constexpr uint  cMaxBits = 32;
	static constexpr Type  cEmpty = ~Type(0);

	SubShapeID() = default;
	explicit SubShapeID(Type inValue) : mValue(inValue) {}

	bool IsEmpty() const { return mValue == cEmpty; }
	Type GetValue() const { return mValue; }
	void SetValue(Type v) { mValue = v; }
	bool operator == (const SubShapeID &o) const { return mValue == o.mValue; }
	bool operator != (const SubShapeID &o) const { return mValue != o.mValue; }
	bool operator <  (const SubShapeID &o) const { return mValue <  o.mValue; }

	// Untersten inBits abtrennen (von der Wurzel her gelesen) und Rest zurueckgeben
	Type PopID(uint inBits, SubShapeID &outRemainder) const
	{
		Type mask = GetMask(inBits);
		Type id = mValue & mask;
		outRemainder.mValue = (mValue >> inBits) | (cEmpty << (cMaxBits - inBits));
		return id;
	}
	static Type GetMask(uint inBits) { return inBits >= cMaxBits ? cEmpty : ((Type(1) << inBits) - 1); }

private:
	Type mValue = cEmpty;
};

// Baut die ID von der Wurzel zum Blatt auf.
class SubShapeIDCreator
{
public:
	SubShapeIDCreator PushID(uint32 inValue, uint inBits) const
	{
		TAL_ASSERT(mCurrentBit + inBits <= SubShapeID::cMaxBits, "SubShapeID: Hierarchie zu tief");
		SubShapeIDCreator r = *this;
		uint32 v = r.mID.GetValue();
		v &= ~(SubShapeID::GetMask(inBits) << mCurrentBit);
		v |= (inValue & SubShapeID::GetMask(inBits)) << mCurrentBit;
		r.mID.SetValue(v);
		r.mCurrentBit += inBits;
		return r;
	}
	const SubShapeID &GetID() const { return mID; }
	uint GetNumBitsWritten() const { return mCurrentBit; }
private:
	SubShapeID mID { 0 };
	uint       mCurrentBit = 0;
};

// Anzahl Bits fuer inCount Werte
TAL_INLINE uint BitsNeeded(uint32 inCount)
{
	uint bits = 0;
	uint32 n = inCount > 0 ? inCount - 1 : 0;
	while (n > 0) { ++bits; n >>= 1; }
	return bits == 0 ? 1 : bits;
}

} // namespace Talos
