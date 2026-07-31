// TalViewer/Session.cpp — §12.4 / S16
#include "Session.h"
#include <cstdio>
#include <cstring>

namespace Talos {

// Kleiner Lesekopf ueber den Speicherblock. Jede Leseoperation prueft die
// Grenze (§13.9): eine abgebrochene Aufnahme ist der Normalfall, nicht die
// Ausnahme — sie darf den Viewer nicht zum Absturz bringen.
namespace {
struct Cursor
{
	const uint8 *mData; size_t mSize; size_t mPos = 0; bool mBad = false;
	Cursor(const uint8 *d, size_t s, size_t p = 0) : mData(d), mSize(s), mPos(p) {}
	bool Ok() const { return !mBad; }
	template <typename T> T Get()
	{
		T v {};
		if (mPos + sizeof(T) > mSize) { mBad = true; return v; }
		std::memcpy(&v, mData + mPos, sizeof(T));
		mPos += sizeof(T);
		return v;
	}
	Vec3 GetVec() { float x = Get<float>(), y = Get<float>(), z = Get<float>(); return Vec3(x, y, z); }
	Color GetColor() { return Color(Get<uint32>()); }
	std::string GetString()
	{
		uint32 len = Get<uint32>();
		if (mBad || mPos + len > mSize || len > (1u << 24)) { mBad = true; return std::string(); }
		std::string s((const char *)(mData + mPos), len);
		mPos += len;
		return s;
	}
};
} // namespace

bool RecordSession::LoadFile(const char *inPath, std::string &outError)
{
	std::FILE *f = std::fopen(inPath, "rb");
	if (f == nullptr) { outError = "Datei nicht lesbar"; return false; }
	std::fseek(f, 0, SEEK_END);
	long size = std::ftell(f);
	std::fseek(f, 0, SEEK_SET);
	if (size <= 0) { std::fclose(f); outError = "Datei leer"; return false; }
	mData.resize((size_t)size);
	size_t got = std::fread(mData.data(), 1, mData.size(), f);
	std::fclose(f);
	if (got != mData.size()) { outError = "Datei unvollstaendig gelesen"; return false; }
	return Parse(outError);
}

bool RecordSession::LoadMemory(const std::vector<uint8> &inData, std::string &outError)
{
	mData = inData;
	return Parse(outError);
}

bool RecordSession::Parse(std::string &outError)
{
	mFrameOffsets.clear();
	mGeometries.clear();
	mDuration = 0.0f;
	mHadIndex = false;

	Cursor c(mData.data(), mData.size());
	uint32 magic = c.Get<uint32>(), version = c.Get<uint32>(), endian = c.Get<uint32>(), realsize = c.Get<uint32>();
	if (!c.Ok() || magic != cRecordMagic) { outError = "kein TALOS-Aufzeichnungsstream"; return false; }
	if (version != cRecordVersion) { outError = "Version passt nicht"; return false; }
	if (endian != 0x01020304u) { outError = "andere Byte-Reihenfolge"; return false; }
	if (realsize != (uint32)sizeof(Real)) { outError = "andere Real-Groesse"; return false; }

	// Ein Durchlauf: Geometrien einsammeln, Frame-Offsets bauen, Dauer merken.
	// Das ist auch dann korrekt, wenn der Trailer fehlt.
	while (c.Ok() && c.mPos < mData.size())
	{
		size_t chunk_start = c.mPos;
		uint8 type = c.Get<uint8>();
		if (!c.Ok()) break;
		switch ((ERecordChunk)type)
		{
		case ERecordChunk::Geometry:
		{
			RecGeometry g;
			g.mID = c.Get<uint32>();
			uint32 nv = c.Get<uint32>();
			if (!c.Ok() || nv > (1u << 24)) { c.mBad = true; break; }
			g.mVertices.resize(nv);
			for (uint32 i = 0; i < nv && c.Ok(); ++i)
			{
				g.mVertices[i].mPosition = c.GetVec();
				g.mVertices[i].mNormal = c.GetVec();
				g.mVertices[i].mColor = c.GetColor();
			}
			uint32 ni = c.Get<uint32>();
			if (!c.Ok() || ni > (1u << 26)) { c.mBad = true; break; }
			g.mIndices.resize(ni);
			for (uint32 i = 0; i < ni && c.Ok(); ++i) g.mIndices[i] = c.Get<uint32>();
			if (c.Ok()) mGeometries[g.mID] = std::move(g);
			break;
		}
		case ERecordChunk::FrameBegin:
		{
			mFrameOffsets.push_back((uint64)chunk_start);
			c.Get<uint32>();                       // Frame-Index
			float t = c.Get<float>();
			c.GetVec(); c.GetVec(); c.GetVec(); c.Get<float>();   // Kamera
			if (c.Ok()) mDuration = Max(mDuration, t);
			break;
		}
		case ERecordChunk::Line:     c.GetVec(); c.GetVec(); c.Get<uint32>(); break;
		case ERecordChunk::Triangle: c.GetVec(); c.GetVec(); c.GetVec(); c.Get<uint32>(); break;
		case ERecordChunk::Text:     c.GetVec(); c.Get<uint32>(); c.Get<float>(); c.GetString(); break;
		case ERecordChunk::GeomInst:
			c.Get<uint32>();
			for (uint i = 0; i < 16; ++i) c.Get<float>();
			c.Get<uint32>(); c.GetVec(); c.GetVec(); c.Get<uint8>();
			break;
		case ERecordChunk::Tag:      c.Get<uint32>(); c.Get<uint32>(); break;
		case ERecordChunk::FrameEnd: break;
		case ERecordChunk::Index:
		{
			mHadIndex = true;
			uint32 n = c.Get<uint32>();
			if (!c.Ok() || n > (1u << 24)) { c.mBad = true; break; }
			for (uint32 i = 0; i < n && c.Ok(); ++i) c.Get<uint64>();
			break;
		}
		case ERecordChunk::End:
			c.Get<uint32>(); c.Get<uint64>(); c.Get<uint32>();
			c.mPos = mData.size();
			break;
		default:
			// Unbekannter Chunk: hier ist der Stream abgeschnitten oder beschaedigt.
			// Was bis hierher gelesen wurde, bleibt gueltig und abspielbar.
			c.mPos = mData.size();
			break;
		}
	}

	if (mFrameOffsets.empty()) { outError = "keine Frames im Stream"; return false; }
	outError.clear();
	return true;
}

bool RecordSession::ReadFrameAt(uint64 inOffset, RecFrame &outFrame) const
{
	outFrame = RecFrame();
	Cursor c(mData.data(), mData.size(), (size_t)inOffset);
	if (c.Get<uint8>() != (uint8)ERecordChunk::FrameBegin) return false;
	outFrame.mIndex = c.Get<uint32>();
	outFrame.mTime = c.Get<float>();
	outFrame.mCamera.mPosition = c.GetVec();
	outFrame.mCamera.mTarget = c.GetVec();
	outFrame.mCamera.mUp = c.GetVec();
	outFrame.mCamera.mFovY = c.Get<float>();

	uint32 tag_body = cInvalidIndex, tag_island = cInvalidIndex;
	while (c.Ok() && c.mPos < mData.size())
	{
		uint8 type = c.Get<uint8>();
		if (!c.Ok()) break;
		if ((ERecordChunk)type == ERecordChunk::FrameEnd) return true;
		switch ((ERecordChunk)type)
		{
		case ERecordChunk::Tag:
			tag_body = c.Get<uint32>();
			tag_island = c.Get<uint32>();
			break;
		case ERecordChunk::Line:
		{
			RecLine l;
			l.mFrom = c.GetVec(); l.mTo = c.GetVec(); l.mColor = c.GetColor();
			l.mBody = tag_body; l.mIsland = tag_island;
			if (c.Ok()) outFrame.mLines.push_back(l);
			break;
		}
		case ERecordChunk::Triangle:
		{
			RecTriangle t;
			t.mV1 = c.GetVec(); t.mV2 = c.GetVec(); t.mV3 = c.GetVec(); t.mColor = c.GetColor();
			t.mBody = tag_body; t.mIsland = tag_island;
			if (c.Ok()) outFrame.mTriangles.push_back(t);
			break;
		}
		case ERecordChunk::Text:
		{
			RecText t;
			t.mPosition = c.GetVec(); t.mColor = c.GetColor(); t.mHeight = c.Get<float>();
			t.mText = c.GetString();
			t.mBody = tag_body; t.mIsland = tag_island;
			if (c.Ok()) outFrame.mTexts.push_back(t);
			break;
		}
		case ERecordChunk::GeomInst:
		{
			RecInstance i;
			i.mGeomID = c.Get<uint32>();
			for (uint col = 0; col < 4; ++col)
				for (uint row = 0; row < 4; ++row) i.mMatrix.mCol[col][row] = c.Get<float>();
			i.mColor = c.GetColor();
			Vec3 mn = c.GetVec(), mx = c.GetVec();
			i.mBounds = AABox(mn, mx);
			i.mDrawMode = c.Get<uint8>();
			i.mBody = tag_body; i.mIsland = tag_island;
			if (c.Ok()) outFrame.mInstances.push_back(i);
			break;
		}
		case ERecordChunk::Geometry:
		{
			// Geometrien duerfen mitten im Frame stehen (sie entstehen beim ersten
			// Zeichnen). Hier nur ueberspringen — geladen sind sie schon aus Parse().
			c.Get<uint32>();
			uint32 nv = c.Get<uint32>();
			for (uint32 i = 0; i < nv && c.Ok(); ++i) { c.GetVec(); c.GetVec(); c.Get<uint32>(); }
			uint32 ni = c.Get<uint32>();
			for (uint32 i = 0; i < ni && c.Ok(); ++i) c.Get<uint32>();
			break;
		}
		default:
			return true;   // abgeschnittener Frame: was da ist, gilt
		}
	}
	// Kein FrameEnd: Aufnahme bricht hier ab. Der Frame bleibt trotzdem nutzbar.
	return true;
}

bool RecordSession::GetFrame(uint32 inIndex, RecFrame &outFrame) const
{
	if (inIndex >= mFrameOffsets.size()) return false;
	return ReadFrameAt(mFrameOffsets[inIndex], outFrame);
}

const RecGeometry *RecordSession::GetGeometry(uint32 inID) const
{
	auto it = mGeometries.find(inID);
	return it == mGeometries.end() ? nullptr : &it->second;
}

std::vector<uint64> RecordSession::FrameHashes() const
{
	std::vector<uint64> out;
	out.reserve(mFrameOffsets.size());
	RecFrame f;
	for (uint32 i = 0; i < mFrameOffsets.size(); ++i)
		if (GetFrame(i, f)) out.push_back(f.Hash());
	return out;
}

RecFrame ApplyFilter(const RecFrame &inFrame, const RecordFilter &inFilter)
{
	if (!inFilter.IsActive()) return inFrame;
	RecFrame out;
	out.mIndex = inFrame.mIndex;
	out.mTime = inFrame.mTime;
	out.mCamera = inFrame.mCamera;
	for (const RecLine &l : inFrame.mLines)         if (inFilter.Accept(l.mBody, l.mIsland)) out.mLines.push_back(l);
	for (const RecTriangle &t : inFrame.mTriangles) if (inFilter.Accept(t.mBody, t.mIsland)) out.mTriangles.push_back(t);
	for (const RecText &t : inFrame.mTexts)         if (inFilter.Accept(t.mBody, t.mIsland)) out.mTexts.push_back(t);
	for (const RecInstance &i : inFrame.mInstances) if (inFilter.Accept(i.mBody, i.mIsland)) out.mInstances.push_back(i);
	return out;
}

} // namespace Talos
