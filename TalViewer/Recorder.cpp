// TalViewer/Recorder.cpp — §12.4 / S16
#include "Recorder.h"
#include <cstring>
#include <cerrno>
#include <unistd.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <sys/select.h>
#include <arpa/inet.h>

namespace Talos {

// ================================================================ TcpSink
TcpSink::~TcpSink() { Close(); }

bool TcpSink::Connect(const char *inHost, uint16 inPort)
{
	Close();
	char port[16];
	std::snprintf(port, sizeof(port), "%u", (unsigned)inPort);
	addrinfo hints {};
	hints.ai_family = AF_UNSPEC;
	hints.ai_socktype = SOCK_STREAM;
	addrinfo *res = nullptr;
	if (getaddrinfo(inHost, port, &hints, &res) != 0) { mFailed = true; return false; }
	for (addrinfo *a = res; a != nullptr; a = a->ai_next)
	{
		int s = socket(a->ai_family, a->ai_socktype, a->ai_protocol);
		if (s < 0) continue;
		if (connect(s, a->ai_addr, a->ai_addrlen) == 0) { mSocket = s; break; }
		close(s);
	}
	freeaddrinfo(res);
	if (mSocket < 0) { mFailed = true; return false; }
	int one = 1;
	setsockopt(mSocket, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
	mFailed = false;
	return true;
}

void TcpSink::Close()
{
	if (mSocket >= 0) { Flush(); ::close(mSocket); mSocket = -1; }
	mBuffer.clear();
}

void TcpSink::WriteBytes(const void *inData, size_t inBytes)
{
	const uint8 *p = (const uint8 *)inData;
	mBuffer.insert(mBuffer.end(), p, p + inBytes);
	// 256 KiB Puffer: gross genug, dass ein Frame selten mehrfach sendet, klein
	// genug, dass ein Live-Zuschauer nicht sekundenlang nichts sieht.
	if (mBuffer.size() >= 256 * 1024) Flush();
}

void TcpSink::Flush()
{
	if (mSocket < 0 || mBuffer.empty()) return;
	size_t sent = 0;
	while (sent < mBuffer.size())
	{
		ssize_t n = send(mSocket, mBuffer.data() + sent, mBuffer.size() - sent, MSG_NOSIGNAL);
		if (n <= 0)
		{
			if (n < 0 && (errno == EINTR)) continue;
			mFailed = true;
			break;
		}
		sent += (size_t)n;
	}
	mBuffer.clear();
}

// ================================================================ TcpSource
TcpSource::~TcpSource() { Close(); }

bool TcpSource::Listen(uint16 inPort)
{
	Close();
	mListen = socket(AF_INET, SOCK_STREAM, 0);
	if (mListen < 0) return false;
	int one = 1;
	setsockopt(mListen, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
	sockaddr_in addr {};
	addr.sin_family = AF_INET;
	addr.sin_addr.s_addr = htonl(INADDR_ANY);
	addr.sin_port = htons(inPort);
	if (bind(mListen, (sockaddr *)&addr, sizeof(addr)) != 0) { ::close(mListen); mListen = -1; return false; }
	if (listen(mListen, 1) != 0) { ::close(mListen); mListen = -1; return false; }
	// Port 0 = freien Port vom System waehlen lassen (Tests brauchen das, sonst
	// kollidieren parallele Laeufe auf einem festen Port).
	socklen_t len = sizeof(addr);
	if (getsockname(mListen, (sockaddr *)&addr, &len) == 0) mBoundPort = ntohs(addr.sin_port);
	return true;
}

bool TcpSource::Accept(int inTimeoutMs)
{
	if (mListen < 0) return false;
	if (inTimeoutMs >= 0)
	{
		fd_set set;
		FD_ZERO(&set);
		FD_SET(mListen, &set);
		timeval tv { inTimeoutMs / 1000, (inTimeoutMs % 1000) * 1000 };
		if (select(mListen + 1, &set, nullptr, nullptr, &tv) <= 0) return false;
	}
	mSocket = accept(mListen, nullptr, nullptr);
	return mSocket >= 0;
}

void TcpSource::Close()
{
	if (mSocket >= 0) { ::close(mSocket); mSocket = -1; }
	if (mListen >= 0) { ::close(mListen); mListen = -1; }
}

void TcpSource::ReadBytes(void *outData, size_t inBytes)
{
	uint8 *p = (uint8 *)outData;
	size_t got = 0;
	while (got < inBytes)
	{
		ssize_t n = recv(mSocket, p + got, inBytes - got, 0);
		if (n == 0) { mEOF = true; SetFailed(); std::memset(p + got, 0, inBytes - got); return; }
		if (n < 0)
		{
			if (errno == EINTR) continue;
			mEOF = true; SetFailed(); std::memset(p + got, 0, inBytes - got); return;
		}
		got += (size_t)n;
	}
}

size_t TcpSource::ReadSome(void *outData, size_t inMaxBytes)
{
	if (mSocket < 0) { mEOF = true; return 0; }
	while (true)
	{
		ssize_t n = recv(mSocket, outData, inMaxBytes, 0);
		if (n > 0) return (size_t)n;
		if (n < 0 && errno == EINTR) continue;
		mEOF = true;
		return 0;
	}
}

// ================================================================ Recorder
DebugRendererRecorder::DebugRendererRecorder(StreamOut &inStream) : mStream(inStream)
{
	RecordHeader h;
	Put(h.mMagic); Put(h.mVersion); Put(h.mEndianProbe); Put(h.mRealSize);
}

void DebugRendererRecorder::BeginFrame(float inTime, const RecordCamera &inCamera)
{
	if (mInFrame) EndFrame();
	mFrameOffsets.push_back(mBytes);
	WriteChunk(ERecordChunk::FrameBegin);
	Put(mNumFrames);
	Put(inTime);
	PutVec(inCamera.mPosition); PutVec(inCamera.mTarget); PutVec(inCamera.mUp); Put(inCamera.mFovY);
	mInFrame = true;
	// Etikett gilt nur INNERHALB eines Frames — sonst erbt Frame N+1 still das
	// letzte Tag von Frame N und der Filter liefert falsche Ergebnisse.
	mTagBody = mTagIsland = cInvalidIndex;
	mWrittenTagBody = mWrittenTagIsland = cInvalidIndex;
}

void DebugRendererRecorder::EndFrame()
{
	if (!mInFrame) return;
	WriteChunk(ERecordChunk::FrameEnd);
	mInFrame = false;
	++mNumFrames;
}

void DebugRendererRecorder::Finish()
{
	if (mInFrame) EndFrame();
	uint64 index_offset = mBytes;
	WriteChunk(ERecordChunk::Index);
	Put((uint32)mFrameOffsets.size());
	for (uint64 o : mFrameOffsets) Put(o);
	WriteChunk(ERecordChunk::End);
	Put(cRecordTrailer);
	Put(index_offset);
	Put((uint32)mFrameOffsets.size());
}

void DebugRendererRecorder::SetDrawTag(uint32 inBodyIndex, uint32 inIslandIndex)
{
	mTagBody = inBodyIndex;
	mTagIsland = inIslandIndex;
}

void DebugRendererRecorder::EnsureTag()
{
	// Nur schreiben, wenn sich das Etikett wirklich geaendert hat — sonst steht
	// vor jedem einzelnen Linien-Chunk ein Tag-Chunk (9 Bytes je Linie).
	if (mTagBody == mWrittenTagBody && mTagIsland == mWrittenTagIsland) return;
	WriteChunk(ERecordChunk::Tag);
	Put(mTagBody); Put(mTagIsland);
	mWrittenTagBody = mTagBody;
	mWrittenTagIsland = mTagIsland;
}

void DebugRendererRecorder::DrawLine(const RVec3 &inFrom, const RVec3 &inTo, Color inColor)
{
	if (!mInFrame) return;
	EnsureTag();
	WriteChunk(ERecordChunk::Line);
	PutVec(ToVec3(inFrom)); PutVec(ToVec3(inTo)); Put(inColor.GetUInt32());
}

void DebugRendererRecorder::DrawTriangle(const RVec3 &inV1, const RVec3 &inV2, const RVec3 &inV3, Color inColor, ECastShadow)
{
	if (!mInFrame) return;
	EnsureTag();
	WriteChunk(ERecordChunk::Triangle);
	PutVec(ToVec3(inV1)); PutVec(ToVec3(inV2)); PutVec(ToVec3(inV3)); Put(inColor.GetUInt32());
}

void DebugRendererRecorder::DrawText3D(const RVec3 &inPosition, const std::string &inString, Color inColor, float inHeight)
{
	if (!mInFrame) return;
	EnsureTag();
	WriteChunk(ERecordChunk::Text);
	PutVec(ToVec3(inPosition)); Put(inColor.GetUInt32()); Put(inHeight);
	PutString(inString);
}

uint32 DebugRendererRecorder::EmitGeometry(const std::vector<DebugVertex> &inVertices, const std::vector<uint32> &inIndices)
{
	// Content-Hash wie bei den Shapes (Regel S1): gleiche Geometrie = gleiche ID,
	// egal wer sie erzeugt hat.
	uint64 h = cFNVOffsetBasis;
	for (const DebugVertex &v : inVertices)
	{
		h = HashFloat(v.mPosition.x, h); h = HashFloat(v.mPosition.y, h); h = HashFloat(v.mPosition.z, h);
		h = HashFloat(v.mNormal.x, h); h = HashFloat(v.mNormal.y, h); h = HashFloat(v.mNormal.z, h);
		h = HashU32(v.mColor.GetUInt32(), h);
	}
	for (uint32 i : inIndices) h = HashU32(i, h);

	auto it = mGeomIDs.find(h);
	if (it != mGeomIDs.end()) return it->second;

	uint32 id = mNextGeomID++;
	mGeomIDs[h] = id;
	WriteChunk(ERecordChunk::Geometry);
	Put(id);
	Put((uint32)inVertices.size());
	for (const DebugVertex &v : inVertices)
	{
		PutVec(v.mPosition); PutVec(v.mNormal); Put(v.mColor.GetUInt32());
	}
	Put((uint32)inIndices.size());
	for (uint32 i : inIndices) Put(i);
	return id;
}

TriangleBatchRef DebugRendererRecorder::CreateTriangleBatch(const std::vector<DebugVertex> &inVertices, const std::vector<uint32> &inIndices)
{
	RecBatch *b = new RecBatch();
	b->mVertices = inVertices;
	b->mIndices = inIndices;
	b->mID = 0;                       // erst beim ersten Zeichnen in den Stream
	return TriangleBatchRef(b);
}

void DebugRendererRecorder::DrawGeometry(const RMat44 &inModelMatrix, const AABox &inWorldSpaceBounds, float,
                                         Color inModelColor, const TriangleBatchRef &inGeometry, ECullMode,
                                         ECastShadow, EDrawMode inDrawMode)
{
	if (!mInFrame || inGeometry.GetPtr() == nullptr) return;
	RecBatch *b = dynamic_cast<RecBatch *>(inGeometry.GetPtr());
	if (b == nullptr) return;
	EnsureTag();
	if (b->mID == 0) b->mID = EmitGeometry(b->mVertices, b->mIndices);
	WriteChunk(ERecordChunk::GeomInst);
	Put(b->mID);
	// Der Viewer zeichnet in float — im Double-Modus wird die Modellmatrix hier
	// heruntergerechnet. Fuer die Darstellung reicht das; wer bei 1000 km
	// Wackeln im BILD sieht, braucht Floating Origin (§13.2), nicht mehr Bits
	// in der Aufzeichnung.
	{
		Mat44 m = ToMat44(inModelMatrix);
		for (uint c = 0; c < 4; ++c)
			for (uint r = 0; r < 4; ++r) Put((float)m.mCol[c][r]);
	}
	Put(inModelColor.GetUInt32());
	PutVec(inWorldSpaceBounds.mMin); PutVec(inWorldSpaceBounds.mMax);
	Put((uint8)inDrawMode);
}

} // namespace Talos
