// Tal/Physics/BodyID.h — Index + Generation-Counter, NIE Zeiger (§6.6, §11.1)
#pragma once
#include "../Core/Core.h"

namespace Talos {

class BodyID
{
public:
	static constexpr uint32 cInvalidBodyID = 0xffffffffu;
	static constexpr uint32 cBroadPhaseBit = 0x00800000u;
	static constexpr uint32 cMaxBodyIndex  = 0x007fffffu;   // 23 bit -> 8M Bodies
	static constexpr uint32 cMaxSequenceNumber = 0xffu;     // 8 bit Generation

	BodyID() : mID(cInvalidBodyID) {}
	explicit BodyID(uint32 inID) : mID(inID) {}
	BodyID(uint32 inIndex, uint8 inSequenceNumber) : mID(inIndex | ((uint32)inSequenceNumber << 24)) {}

	uint32 GetIndex() const          { return mID & cMaxBodyIndex; }
	uint8  GetSequenceNumber() const { return (uint8)(mID >> 24); }
	uint32 GetIndexAndSequenceNumber() const { return mID; }
	bool   IsInvalid() const         { return mID == cInvalidBodyID; }

	bool operator == (const BodyID &o) const { return mID == o.mID; }
	bool operator != (const BodyID &o) const { return mID != o.mID; }
	bool operator <  (const BodyID &o) const { return mID <  o.mID; }
	bool operator >  (const BodyID &o) const { return mID >  o.mID; }
private:
	uint32 mID;
};

// ---------------------------------------------------------------- Layer §11.2
#if TAL_OBJECT_LAYER_BITS == 32
	using ObjectLayer = uint32;
	static constexpr ObjectLayer cObjectLayerInvalid = 0xffffffffu;
#else
	using ObjectLayer = uint16;
	static constexpr ObjectLayer cObjectLayerInvalid = 0xffffu;
#endif

class BroadPhaseLayer
{
public:
	using Type = uint8;
	BroadPhaseLayer() = default;
	explicit BroadPhaseLayer(Type inValue) : mValue(inValue) {}
	Type GetValue() const { return mValue; }
	bool operator == (const BroadPhaseLayer &o) const { return mValue == o.mValue; }
	bool operator != (const BroadPhaseLayer &o) const { return mValue != o.mValue; }
private:
	Type mValue = 0;
};

// §3.1: "Genau zwei BroadPhase-Layer zum Start — STATIC und DYNAMIC"
namespace BroadPhaseLayers {
	static const BroadPhaseLayer STATIC { 0 };
	static const BroadPhaseLayer DYNAMIC { 1 };
	static constexpr uint cNumLayers = 2;
}


} // namespace Talos
