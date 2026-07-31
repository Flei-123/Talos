// TalViewer/Session.h — §12.4 / S16: geladene Aufzeichnung mit Zeitleiste.
//
// Kann: Frame N direkt holen (Scrubbing), vorwaerts und RUECKWAERTS abspielen,
// Einzelschritt, nach BodyID/Island filtern (Shape-Isolation).
//
// Der Zufallszugriff geht ueber die Offset-Tabelle. Fehlt sie (abgebrochene
// Aufnahme oder TCP-Mitschnitt), wird sie beim Laden durch einen Durchlauf
// rekonstruiert — Rueckwaertsabspielen darf nicht daran scheitern, dass der
// Recorder nicht sauber beendet wurde.
#pragma once
#include "RecordStream.h"
#include <map>
#include <string>
#include <vector>

namespace Talos {

class RecordSession
{
public:
	bool LoadFile(const char *inPath, std::string &outError);
	bool LoadMemory(const std::vector<uint8> &inData, std::string &outError);

	uint32 GetNumFrames() const { return (uint32)mFrameOffsets.size(); }
	uint32 GetNumGeometries() const { return (uint32)mGeometries.size(); }
	float  GetDuration() const { return mDuration; }
	bool   HadIndex() const { return mHadIndex; }
	size_t GetSizeBytes() const { return mData.size(); }

	// Scrubbing: beliebiger Frame, ohne die davor abzuspielen.
	bool GetFrame(uint32 inIndex, RecFrame &outFrame) const;
	const RecGeometry *GetGeometry(uint32 inID) const;

	// Alle Frame-Hashes in Aufnahmereihenfolge (Grundlage der S16-Abnahme).
	std::vector<uint64> FrameHashes() const;

private:
	bool Parse(std::string &outError);
	bool ReadFrameAt(uint64 inOffset, RecFrame &outFrame) const;

	std::vector<uint8> mData;
	std::vector<uint64> mFrameOffsets;
	std::map<uint32, RecGeometry> mGeometries;
	float mDuration = 0.0f;
	bool  mHadIndex = false;
};

// Zeitleiste: Position, Richtung, Einzelschritt. Bewusst getrennt von der
// Session — dieselbe Aufzeichnung kann von mehreren Zeitleisten gelesen werden.
class Timeline
{
public:
	explicit Timeline(const RecordSession &inSession) : mSession(inSession) {}

	uint32 GetPosition() const { return mPos; }
	void   Seek(uint32 inFrame) { mPos = mSession.GetNumFrames() == 0 ? 0 : Min(inFrame, mSession.GetNumFrames() - 1); }
	void   SetReverse(bool inReverse) { mReverse = inReverse; }
	bool   IsReverse() const { return mReverse; }

	// Einzelschritt in der aktuellen Richtung. false = Ende erreicht.
	bool Step(RecFrame &outFrame)
	{
		if (mSession.GetNumFrames() == 0) return false;
		if (mFinished) return false;
		if (!mSession.GetFrame(mPos, outFrame)) return false;
		if (mReverse) { if (mPos == 0) mFinished = true; else --mPos; }
		else          { if (mPos + 1 >= mSession.GetNumFrames()) mFinished = true; else ++mPos; }
		return true;
	}
	void Restart(bool inReverse)
	{
		mReverse = inReverse;
		mFinished = false;
		mPos = inReverse && mSession.GetNumFrames() > 0 ? mSession.GetNumFrames() - 1 : 0;
	}

private:
	const RecordSession &mSession;
	uint32 mPos = 0;
	bool   mReverse = false;
	bool   mFinished = false;
};

} // namespace Talos
