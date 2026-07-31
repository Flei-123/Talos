// Tal/Core/Hash.h — FNV-1a State-Hash + eigene Hashfunktion (§5.1 Nr.8, §5.4)
// std::hash ist implementierungsdefiniert -> verboten im Sim-Pfad.
#pragma once
#include "Core.h"

namespace Talos {

static constexpr uint64 cFNVOffsetBasis = 0xcbf29ce484222325ull;
static constexpr uint64 cFNVPrime       = 0x100000001b3ull;

TAL_INLINE uint64 HashBytes(const void *inData, size_t inSize, uint64 inSeed = cFNVOffsetBasis)
{
	const uint8 *p = (const uint8 *)inData;
	uint64 h = inSeed;
	for (size_t i = 0; i < inSize; ++i) { h ^= (uint64)p[i]; h *= cFNVPrime; }
	return h;
}

// Bitmuster-Hash fuer float/double — NICHT der Wert, sondern die Bits (§5.4)
TAL_INLINE uint64 HashFloat(float inValue, uint64 inSeed)
{
	uint32 bits; std::memcpy(&bits, &inValue, 4);
	if (bits == 0x80000000u) bits = 0; // -0.0 == +0.0 normalisieren
	return HashBytes(&bits, 4, inSeed);
}
TAL_INLINE uint64 HashDouble(double inValue, uint64 inSeed)
{
	uint64 bits; std::memcpy(&bits, &inValue, 8);
	if (bits == 0x8000000000000000ull) bits = 0;
	return HashBytes(&bits, 8, inSeed);
}
TAL_INLINE uint64 HashCombine(uint64 inSeed, uint64 inValue)
{
	return HashBytes(&inValue, 8, inSeed);
}
TAL_INLINE uint64 HashU32(uint32 inValue, uint64 inSeed) { return HashBytes(&inValue, 4, inSeed); }

// Eigene Integer-Hash fuer Hashtabellen (nicht std::hash!)
TAL_INLINE uint64 Hash64(uint64 x)
{
	x ^= x >> 33; x *= 0xff51afd7ed558ccdull;
	x ^= x >> 33; x *= 0xc4ceb9fe1a85ec53ull;
	x ^= x >> 33;
	return x;
}

// ---------------------------------------------------------------- RNG §5.5 Nr.5
// Counter-based (Philox-artig) -> Zustand = Tick-Counter, nichts zu serialisieren.
class CounterRNG
{
public:
	explicit CounterRNG(uint64 inKey = 0x9e3779b97f4a7c15ull) : mKey(inKey) {}
	void SetCounter(uint64 inCounter) { mCounter = inCounter; }
	uint64 GetCounter() const         { return mCounter; }
	uint32 NextU32()
	{
		uint64 h = Hash64(mCounter++ ^ mKey);
		return (uint32)(h >> 32);
	}
	// [0,1) deterministisch aus 24 Mantissenbits
	float NextFloat() { return (float)(NextU32() >> 8) * (1.0f / 16777216.0f); }
	float NextFloat(float inMin, float inMax) { return inMin + (inMax - inMin) * NextFloat(); }
private:
	uint64 mKey;
	uint64 mCounter = 0;
};

} // namespace Talos
