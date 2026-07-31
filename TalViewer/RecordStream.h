// TalViewer/RecordStream.h — §12.4 / §18 S16: Aufzeichnungsformat des Viewers.
//
// Ein Stream ist eine Folge von CHUNKS. Datei und TCP-Socket benutzen dasselbe
// Format; der einzige Unterschied ist, dass eine Datei am Ende eine
// Frame-Index-Tabelle bekommt (Sprung zu Frame N ohne Vorlauf) und ein Socket
// nicht. Der Index ist deshalb OPTIONAL — fehlt er, baut die Session ihn beim
// Laden selbst auf (§12.4: "nie auf eine Datei verlassen, die abgebrochen sein
// kann"; ein mitten im Schreiben abgestuerzter Recorder muss trotzdem
// abspielbar sein — genau dann braucht man die Aufzeichnung am dringendsten).
//
// Aufbau:
//   Header                     "TALR", Version, Endianness-Probe, sizeof(Real)
//   [ Chunk ]*                 Geometry | FrameBegin | Cmd* | FrameEnd
//   [ IndexChunk ]             Offsets aller FrameBegin (nur Datei)
//   [ TrailerChunk ]           Magic + Offset des IndexChunk + Frame-Anzahl
//
// Geometrien werden per Content-Hash DEDUPLIZIERT: ein Shape geht einmal ueber
// die Leitung, danach nur noch (GeomID, Matrix, Farbe). Das ist der Unterschied
// zwischen "Aufzeichnung laeuft mit" und "Aufzeichnung ist teurer als die
// Simulation" — siehe §12.1 zu persistenten Batches.
#pragma once
#include "../Tal/Core/Stream.h"
#include "../Tal/Math/Math.h"
#include "../Tal/Core/Color.h"
#include "../Tal/Geometry/AABox.h"
#include "../Tal/Renderer/DebugRenderer.h"
#include <string>
#include <vector>

namespace Talos {

static constexpr uint32 cRecordMagic   = 0x524c4154u;   // 'TALR' little endian
static constexpr uint32 cRecordVersion = 1;
static constexpr uint32 cRecordTrailer = 0x4c494154u;   // 'TAIL'

enum class ERecordChunk : uint8
{
	Geometry   = 1,   // uint32 id, Vertex/Index-Listen
	FrameBegin = 2,   // uint32 index, float time, Kamera
	Line       = 3,
	Triangle   = 4,
	Text       = 5,
	GeomInst   = 6,   // Instanz einer Geometry
	Tag        = 7,   // uint32 bodyIndex, uint32 islandIndex — gilt bis zum naechsten Tag
	FrameEnd   = 8,
	Index      = 9,   // uint32 count, uint64 offset[count]
	End        = 10,
};

struct RecordHeader
{
	uint32 mMagic = cRecordMagic;
	uint32 mVersion = cRecordVersion;
	uint32 mEndianProbe = 0x01020304u;
	uint32 mRealSize = (uint32)sizeof(Real);
};

// Kamerazustand pro Frame — §12.4 "Freikamera": aufgezeichnet wird die Kamera
// der Aufnahme, der Viewer darf sie ueberschreiben.
struct RecordCamera
{
	Vec3  mPosition = Vec3(0, 5, 20);
	Vec3  mTarget = Vec3::sZero();
	Vec3  mUp = Vec3::sAxisY();
	float mFovY = 0.9f;
};

// --- dekodierte Frame-Daten (das, womit der Viewer arbeitet)
struct RecLine     { Vec3 mFrom, mTo; Color mColor; uint32 mBody, mIsland; };
struct RecTriangle { Vec3 mV1, mV2, mV3; Color mColor; uint32 mBody, mIsland; };
struct RecText     { Vec3 mPosition; std::string mText; Color mColor; float mHeight; uint32 mBody, mIsland; };
struct RecInstance { uint32 mGeomID; Mat44 mMatrix; Color mColor; AABox mBounds; uint8 mDrawMode; uint32 mBody, mIsland; };

struct RecGeometry
{
	uint32 mID = 0;
	std::vector<DebugVertex> mVertices;
	std::vector<uint32> mIndices;
};

struct RecFrame
{
	uint32 mIndex = 0;
	float  mTime = 0.0f;
	RecordCamera mCamera;
	std::vector<RecLine> mLines;
	std::vector<RecTriangle> mTriangles;
	std::vector<RecText> mTexts;
	std::vector<RecInstance> mInstances;

	size_t NumCommands() const { return mLines.size() + mTriangles.size() + mTexts.size() + mInstances.size(); }

	// Inhalts-Hash eines Frames. Damit prueft die Abnahme, dass Rueckwaerts-
	// Abspielen und Scrubbing WIRKLICH dieselben Frames liefern wie das
	// Vorwaertsabspielen — ein Bild "sieht gleich aus" ist kein Nachweis.
	uint64 Hash() const
	{
		uint64 h = cFNVOffsetBasis;
		h = HashU32(mIndex, h);
		h = HashFloat(mTime, h);
		auto hv = [&](const Vec3 &v) { h = HashFloat(v.x, h); h = HashFloat(v.y, h); h = HashFloat(v.z, h); };
		for (const RecLine &l : mLines)     { hv(l.mFrom); hv(l.mTo); h = HashU32(l.mColor.GetUInt32(), h); h = HashU32(l.mBody, h); }
		for (const RecTriangle &t : mTriangles) { hv(t.mV1); hv(t.mV2); hv(t.mV3); h = HashU32(t.mColor.GetUInt32(), h); h = HashU32(t.mBody, h); }
		for (const RecText &t : mTexts)    { hv(t.mPosition); h = HashBytes(t.mText.data(), t.mText.size(), h); h = HashU32(t.mBody, h); }
		for (const RecInstance &i : mInstances)
		{
			h = HashU32(i.mGeomID, h);
			for (uint c = 0; c < 4; ++c) for (uint r = 0; r < 4; ++r) h = HashFloat(i.mMatrix.mCol[c][r], h);
			h = HashU32(i.mColor.GetUInt32(), h); h = HashU32(i.mBody, h);
		}
		return h;
	}
};

// Filter fuer Shape-Isolation / Island-Filter (§12.4).
struct RecordFilter
{
	uint32 mBody = cInvalidIndex;      // nur dieser Koerper
	uint32 mIsland = cInvalidIndex;    // nur dieses Island
	bool mKeepUntagged = false;        // Broadphase/Constraints ohne Etikett mitnehmen

	bool IsActive() const { return mBody != cInvalidIndex || mIsland != cInvalidIndex; }
	bool Accept(uint32 inBody, uint32 inIsland) const
	{
		if (!IsActive()) return true;
		if (inBody == cInvalidIndex && inIsland == cInvalidIndex) return mKeepUntagged;
		if (mBody != cInvalidIndex && inBody != mBody) return false;
		if (mIsland != cInvalidIndex && inIsland != mIsland) return false;
		return true;
	}
};

RecFrame ApplyFilter(const RecFrame &inFrame, const RecordFilter &inFilter);

} // namespace Talos
