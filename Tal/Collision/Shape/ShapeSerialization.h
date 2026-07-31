// Tal/Collision/Shape/ShapeSerialization.h — §12.3 Serialisierung
//
// Zwei-Ebenen-Modell:
//     ShapeSettings (Autoring, mutierbar)  --Create()-->  Shape (immutable, BVH gebaut)
//
// Regel S1: Das Binaerformat der KOMPILIERTEN Shapes ist eine Cache-Repraesentation,
// kein Archiv. Passt die Version nicht, wird aus den Settings neu gebacken.
// Cache-Key = Content-Hash.
//
// Backward-Compatibility (§12.3):
//   - Header mit Magic + Version + Endianness + sizeof(Real)
//   - Binaer NICHT als memcpy von Structs, sondern Feld fuer Feld
//   - Version-Gate pro Feld beim Lesen
//   - Shape-Graphen mit Dedup-Map, damit geteilte Sub-Shapes nicht vervielfacht werden
#pragma once
#include "ConvexShape.h"
#include "Shape.h"
#include <map>
#include <unordered_map>

namespace Talos {

// §12.3: explizite Feld-Primitive. Vec3/Quat/AABox werden KOMPONENTENWEISE
// geschrieben, nie als Struct-Blob — sizeof(Vec3) ist im SIMD-Build 16 Byte, im
// skalaren 12. Ein memcpy-Format waere zwischen beiden Builds unlesbar.
TAL_INLINE void WriteVec3(StreamOut &s, const Vec3 &v) { s.Write(v.x); s.Write(v.y); s.Write(v.z); }
TAL_INLINE void WriteQuat(StreamOut &s, const Quat &q) { s.Write(q.x); s.Write(q.y); s.Write(q.z); s.Write(q.w); }
TAL_INLINE void WriteAABox(StreamOut &s, const AABox &b) { WriteVec3(s, b.mMin); WriteVec3(s, b.mMax); }
TAL_INLINE Vec3 ReadVec3(StreamIn &s) { float x = s.Read<float>(), y = s.Read<float>(), z = s.Read<float>(); return Vec3(x, y, z); }
TAL_INLINE Quat ReadQuat(StreamIn &s) { float x = s.Read<float>(), y = s.Read<float>(), z = s.Read<float>(), w = s.Read<float>(); return Quat(x, y, z, w); }
TAL_INLINE AABox ReadAABox(StreamIn &s) { Vec3 mn = ReadVec3(s); Vec3 mx = ReadVec3(s); return AABox(mn, mx); }
TAL_INLINE void WriteVec3Array(StreamOut &s, const std::vector<Vec3> &v)
{
	uint32 n = (uint32)v.size(); s.Write(n);
	for (const Vec3 &e : v) WriteVec3(s, e);
}
TAL_INLINE bool ReadVec3Array(StreamIn &s, std::vector<Vec3> &out, uint32 inMax = (1u << 24))
{
	uint32 n = s.Read<uint32>();
	if (s.IsFailed() || n > inMax) return false;
	out.resize(n);
	for (uint32 i = 0; i < n; ++i) out[i] = ReadVec3(s);
	return !s.IsFailed();
}
TAL_INLINE void WritePlane(StreamOut &s, const TalPlane &p) { WriteVec3(s, p.mNormal); s.Write(p.mConstant); }
TAL_INLINE TalPlane ReadPlane(StreamIn &s) { Vec3 n = ReadVec3(s); float c = s.Read<float>(); return TalPlane(n, c); }
TAL_INLINE void WriteMassProperties(StreamOut &s, const MassProperties &m)
{
	s.Write(m.mMass);
	for (uint r = 0; r < 3; ++r) for (uint c = 0; c < 3; ++c) s.Write(m.mInertia(r, c));
}
TAL_INLINE MassProperties ReadMassProperties(StreamIn &s)
{
	MassProperties m;
	s.Read(m.mMass);
	for (uint r = 0; r < 3; ++r) for (uint c = 0; c < 3; ++c) m.mInertia(r, c) = s.Read<float>();
	return m;
}
void WriteMaterials(StreamOut &s, const std::vector<Ref<PhysicsMaterial>> &inMaterials);
bool ReadMaterials(StreamIn &s, std::vector<Ref<PhysicsMaterial>> &outMaterials);

// Formatversion des kompilierten Shape-Caches. Bei JEDER Layout-Aenderung erhoehen.
//   1 = Ausgangsformat
//   2 = + Shape::mDebugColor
static constexpr uint32 cShapeFormatVersion = 2;
static constexpr uint32 cShapeFormatMagic   = 0x53484c54u;   // "TLHS"

struct AssetHeader
{
	uint32 mMagic = cShapeFormatMagic;
	uint32 mVersion = cShapeFormatVersion;
	uint8  mLittleEndian = 1;
	uint8  mSizeOfReal = (uint8)sizeof(Real);
	uint16 mReserved = 0;

	void Write(StreamOut &inStream) const
	{
		inStream.Write(mMagic); inStream.Write(mVersion);
		inStream.Write(mLittleEndian); inStream.Write(mSizeOfReal); inStream.Write(mReserved);
	}
	bool Read(StreamIn &inStream)
	{
		inStream.Read(mMagic); inStream.Read(mVersion);
		inStream.Read(mLittleEndian); inStream.Read(mSizeOfReal); inStream.Read(mReserved);
		if (inStream.IsFailed()) return false;
		if (mMagic != cShapeFormatMagic) return false;
		if (mLittleEndian != 1) return false;                 // andere Endianness = neu backen
		if (mSizeOfReal != (uint8)sizeof(Real)) return false; // float/double gemischt = neu backen
		return mVersion >= 1 && mVersion <= cShapeFormatVersion;
	}
};

// Kontext fuer den Shape-Graphen: sorgt dafuer, dass ein mehrfach referenziertes
// Sub-Shape nur EINMAL im Stream landet (§12.3 Dedup-Map).
class ShapeSaveContext
{
public:
	// Gibt true zurueck, wenn das Shape neu ist und geschrieben werden muss.
	bool BeginShape(const Shape *inShape, uint32 &outID)
	{
		auto it = mIDs.find(inShape);
		if (it != mIDs.end()) { outID = it->second; return false; }
		outID = (uint32)mIDs.size();
		mIDs[inShape] = outID;
		return true;
	}
	uint GetNumUniqueShapes() const { return (uint)mIDs.size(); }
private:
	std::unordered_map<const Shape *, uint32> mIDs;
};

class ShapeRestoreContext
{
public:
	void Add(uint32 inID, const Shape *inShape) { mShapes[inID] = ShapeRefC(inShape); }
	const Shape *Get(uint32 inID) const { auto it = mShapes.find(inID); return it == mShapes.end() ? nullptr : it->second.GetPtr(); }
private:
	std::map<uint32, ShapeRefC> mShapes;
};

// §12.3: kompletten Shape-Graphen speichern/laden.
void SaveShapeWithChildren(StreamOut &inStream, const Shape *inShape);
Result<ShapeRefC> RestoreShapeWithChildren(StreamIn &inStream);

// Regel S1: Cache aus kompilierten Shapes, Schluessel = Content-Hash der Settings.
// Passt die Version nicht oder fehlt der Eintrag, muss der Aufrufer neu backen.
class ShapeCache
{
public:
	struct Stats { uint mHits = 0, mMisses = 0, mVersionRejects = 0; };

	// Speichert das kompilierte Shape unter dem Content-Hash.
	void Store(uint64 inContentHash, const Shape *inShape);
	// Liefert nullptr, wenn nichts passt (Miss oder Versionsbruch).
	const Shape *Lookup(uint64 inContentHash) const;
	// Serialisierung des gesamten Caches (Datei).
	void SaveBinary(StreamOut &inStream) const;
	bool LoadBinary(StreamIn &inStream);
	void Clear() { mEntries.clear(); }
	uint GetNumEntries() const { return (uint)mEntries.size(); }
	const Stats &GetStats() const { return mStats; }
	void ResetStats() { mStats = Stats(); }

private:
	std::map<uint64, ShapeRefC> mEntries;
	mutable Stats mStats;
};

} // namespace Talos
