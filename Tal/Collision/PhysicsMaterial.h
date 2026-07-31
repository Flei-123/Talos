// Tal/Collision/PhysicsMaterial.h — §11.2, §4.5 Material-Paar-Tabelle
#pragma once
#include "../Core/Ref.h"
#include "../Math/Math.h"
#include <vector>
#include <string>

namespace Talos {

// §4.1 Reibungsparameter pro Material-Paar
struct FrictionPair
{
	float mStaticFriction  = 0.6f;   // mu_static  — Losbrech-Schwelle
	float mKineticFriction = 0.4f;   // mu_kinetic — meist 0.4..0.7 * mu_static
	float mBreakVelocity   = 0.05f;  // v_break    — Hysterese-Obergrenze
	float mStickVelocity   = 0.02f;  // v_stick    — Wieder-Haften (< v_break)
	float mRollingFriction = 0.0f;   // mu_rolling — Jolt hat das gar nicht
	float mSpinFriction    = 0.0f;   // mu_spin    — Bohrreibung um die Normale
	float mRestitution     = 0.0f;
};

class PhysicsMaterial : public RefTarget
{
public:
	PhysicsMaterial() = default;
	explicit PhysicsMaterial(const char *inName) : mName(inName) {}

	std::string  mName = "default";
	uint16       mMaterialID = 0;
	FrictionPair mFriction;
	uint32       mDebugColor = 0xffcccccc;
	uint64       mUserData = 0;

	static const PhysicsMaterial *sDefault();
};

// §4.5 Kombinationsregel: Tabelle nach (MaterialID_a, MaterialID_b) mit a<=b,
// Fallback auf sqrt(f1*f2).
class MaterialPairTable
{
public:
	void SetPair(uint16 inA, uint16 inB, const FrictionPair &inPair)
	{
		if (inA > inB) { uint16 t = inA; inA = inB; inB = t; }
		mEntries.push_back({ inA, inB, inPair });
	}
	void Clear() { mEntries.clear(); }

	FrictionPair Combine(const PhysicsMaterial *inA, const PhysicsMaterial *inB) const;

private:
	struct Entry { uint16 mA, mB; FrictionPair mPair; };
	std::vector<Entry> mEntries;
};

} // namespace Talos
