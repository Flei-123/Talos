// Tal/Core/Stream.h — Serialisierung (§12.3): versioniert, Content-Hash, nie Crash
#pragma once
#include "Core.h"
#include "Hash.h"
#include <vector>
#include <string>
#include <cstdio>

namespace Talos {

class StreamOut
{
public:
	virtual ~StreamOut() = default;
	virtual void WriteBytes(const void *inData, size_t inBytes) = 0;
	virtual bool IsFailed() const { return false; }

	template <typename T> void Write(const T &inValue)
	{
		static_assert(std::is_trivially_copyable<T>::value, "Nur trivial kopierbare Typen direkt schreiben");
		WriteBytes(&inValue, sizeof(T));
	}
	void WriteString(const std::string &inValue)
	{
		uint32 len = (uint32)inValue.size();
		Write(len);
		if (len) WriteBytes(inValue.data(), len);
	}
	template <typename T> void WriteVector(const std::vector<T> &inValue)
	{
		uint32 len = (uint32)inValue.size();
		Write(len);
		if (len) WriteBytes(inValue.data(), len * sizeof(T));
	}
};

class StreamIn
{
public:
	virtual ~StreamIn() = default;
	virtual void ReadBytes(void *outData, size_t inBytes) = 0;
	virtual bool IsEOF() const = 0;
	bool IsFailed() const { return mFailed; }
	void SetFailed()      { mFailed = true; }

	template <typename T> void Read(T &outValue)
	{
		static_assert(std::is_trivially_copyable<T>::value, "Nur trivial kopierbare Typen direkt lesen");
		ReadBytes(&outValue, sizeof(T));
	}
	template <typename T> T Read() { T v {}; Read(v); return v; }
	void ReadString(std::string &outValue)
	{
		uint32 len = 0; Read(len);
		if (len > (1u << 24)) { SetFailed(); return; }             // §13.9 Validierung
		outValue.resize(len);
		if (len) ReadBytes(&outValue[0], len);
	}
	template <typename T> void ReadVector(std::vector<T> &outValue, uint32 inMaxCount = (1u << 26))
	{
		uint32 len = 0; Read(len);
		if (len > inMaxCount) { SetFailed(); outValue.clear(); return; }
		outValue.resize(len);
		if (len) ReadBytes(outValue.data(), len * sizeof(T));
	}
protected:
	bool mFailed = false;
};

class StreamOutBuffer final : public StreamOut
{
public:
	void WriteBytes(const void *inData, size_t inBytes) override
	{
		const uint8 *p = (const uint8 *)inData;
		mData.insert(mData.end(), p, p + inBytes);
	}
	std::vector<uint8> mData;
};

class StreamInBuffer final : public StreamIn
{
public:
	StreamInBuffer(const uint8 *inData, size_t inSize) : mData(inData), mSize(inSize) {}
	explicit StreamInBuffer(const std::vector<uint8> &inData) : mData(inData.data()), mSize(inData.size()) {}
	void ReadBytes(void *outData, size_t inBytes) override
	{
		if (mPos + inBytes > mSize) { SetFailed(); std::memset(outData, 0, inBytes); mPos = mSize; return; }
		std::memcpy(outData, mData + mPos, inBytes);
		mPos += inBytes;
	}
	bool IsEOF() const override { return mPos >= mSize; }
private:
	const uint8 *mData; size_t mSize; size_t mPos = 0;
};

class StreamOutFile final : public StreamOut
{
public:
	explicit StreamOutFile(const char *inPath) { mFile = std::fopen(inPath, "wb"); }
	~StreamOutFile() override { if (mFile) std::fclose(mFile); }
	void WriteBytes(const void *inData, size_t inBytes) override
	{
		if (mFile == nullptr) { mFailed = true; return; }
		if (std::fwrite(inData, 1, inBytes, mFile) != inBytes) mFailed = true;
	}
	bool IsFailed() const override { return mFailed || mFile == nullptr; }
private:
	std::FILE *mFile = nullptr;
	bool mFailed = false;
};

class StreamInFile final : public StreamIn
{
public:
	explicit StreamInFile(const char *inPath) { mFile = std::fopen(inPath, "rb"); if (!mFile) SetFailed(); }
	~StreamInFile() override { if (mFile) std::fclose(mFile); }
	void ReadBytes(void *outData, size_t inBytes) override
	{
		if (mFile == nullptr || std::fread(outData, 1, inBytes, mFile) != inBytes) { SetFailed(); std::memset(outData, 0, inBytes); }
	}
	bool IsEOF() const override { return mFile == nullptr || std::feof(mFile) != 0; }
private:
	std::FILE *mFile = nullptr;
};

} // namespace Talos
