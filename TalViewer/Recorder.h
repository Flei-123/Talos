// TalViewer/Recorder.h — §12.4 / S16: DebugRenderer, der in einen Stream schreibt.
//
// Ziel-Senken: Datei (StreamOutFile) oder TCP-Socket (TcpSink). Der Recorder
// kennt den Unterschied nicht — er schreibt in einen StreamOut.
#pragma once
#include "RecordStream.h"
#include <map>
#include <memory>

namespace Talos {

// TCP-Senke fuer Live-Streaming (§12.4 "Datei ODER TCP-Socket").
// Blockierend, kleiner Sendepuffer — der Recorder soll die Simulation nicht
// ausbremsen, deshalb wird pro Frame EINMAL geflusht, nicht pro Zeichenbefehl.
class TcpSink final : public StreamOut
{
public:
	TcpSink() = default;
	~TcpSink() override;
	bool Connect(const char *inHost, uint16 inPort);
	void Close();
	bool IsConnected() const { return mSocket >= 0; }
	void WriteBytes(const void *inData, size_t inBytes) override;
	bool IsFailed() const override { return mFailed; }
	void Flush();
private:
	int  mSocket = -1;
	bool mFailed = false;
	std::vector<uint8> mBuffer;
};

// Gegenstueck: nimmt EINE Verbindung an und liefert einen StreamIn.
class TcpSource final : public StreamIn
{
public:
	TcpSource() = default;
	~TcpSource() override;
	bool Listen(uint16 inPort);           // bindet und wartet auf einen Client
	uint16 GetBoundPort() const { return mBoundPort; }
	bool Accept(int inTimeoutMs = -1);
	void Close();
	void ReadBytes(void *outData, size_t inBytes) override;
	// Blockweise lesen: liefert, was gerade da ist (0 = Gegenstelle zu).
	// Byteweises Lesen ueber recv() kostet einen Syscall pro Byte — der erste
	// Mitschnitt schaffte damit 33 von 60 Frames, bevor der Zuschauer aufgab.
	size_t ReadSome(void *outData, size_t inMaxBytes);
	bool IsEOF() const override { return mEOF; }
private:
	int  mListen = -1, mSocket = -1;
	uint16 mBoundPort = 0;
	bool mEOF = false;
};

class DebugRendererRecorder final : public DebugRenderer
{
public:
	explicit DebugRendererRecorder(StreamOut &inStream);

	// Frame-Klammer. Alles zwischen Begin und End gehoert zu diesem Frame.
	void BeginFrame(float inTime, const RecordCamera &inCamera = RecordCamera());
	void EndFrame();
	// Schreibt die Index-Tabelle + Trailer. Nur bei Datei-Senken sinnvoll;
	// die Offsets stammen aus dem mitgezaehlten Schreibzaehler.
	void Finish();

	uint32 GetNumFrames() const { return mNumFrames; }
	uint64 GetBytesWritten() const { return mBytes; }
	uint32 GetNumGeometries() const { return (uint32)mGeomIDs.size(); }

	void SetDrawTag(uint32 inBodyIndex, uint32 inIslandIndex) override;
	void DrawLine(const RVec3 &inFrom, const RVec3 &inTo, Color inColor) override;
	void DrawTriangle(const RVec3 &inV1, const RVec3 &inV2, const RVec3 &inV3, Color inColor, ECastShadow inCastShadow) override;
	void DrawText3D(const RVec3 &inPosition, const std::string &inString, Color inColor, float inHeight) override;
	TriangleBatchRef CreateTriangleBatch(const std::vector<DebugVertex> &inVertices, const std::vector<uint32> &inIndices) override;
	void DrawGeometry(const RMat44 &inModelMatrix, const AABox &inWorldSpaceBounds, float inLODScaleSq,
	                  Color inModelColor, const TriangleBatchRef &inGeometry, ECullMode inCullMode,
	                  ECastShadow inCastShadow, EDrawMode inDrawMode) override;

private:
	class RecBatch final : public TriangleBatch
	{
	public:
		uint32 mID = 0;
		std::vector<DebugVertex> mVertices;
		std::vector<uint32> mIndices;
	};

	void WriteChunk(ERecordChunk inType) { Put((uint8)inType); }
	template <typename T> void Put(const T &inValue) { mStream.Write(inValue); mBytes += sizeof(T); }
	void PutVec(const Vec3 &inV) { Put(inV.x); Put(inV.y); Put(inV.z); }
	void PutString(const std::string &inS) { mStream.WriteString(inS); mBytes += 4 + inS.size(); }
	void EnsureTag();
	uint32 EmitGeometry(const std::vector<DebugVertex> &inVertices, const std::vector<uint32> &inIndices);

	StreamOut &mStream;
	uint64 mBytes = 0;
	uint32 mNumFrames = 0;
	bool   mInFrame = false;
	uint32 mTagBody = cInvalidIndex, mTagIsland = cInvalidIndex;
	uint32 mWrittenTagBody = cInvalidIndex, mWrittenTagIsland = cInvalidIndex;
	std::vector<uint64> mFrameOffsets;
	std::map<uint64, uint32> mGeomIDs;      // Content-Hash -> ID (Dedup, §12.4)
	uint32 mNextGeomID = 1;
};

} // namespace Talos
