// Tls/Core/DetLog.h — Divergenz-Detektion ab Zeile 1 (§5.4)
#pragma once
#include "Core.h"
#include <cstdio>

namespace Tls {

class DetLog
{
public:
	static void Open(const char *inPath);
	static void Close();
	static bool IsOpen() { return sFile != nullptr; }
	static void Log(const char *inTag, uint32 inIndex, const float *inValues, uint inNumValues);
	static void LogU64(const char *inTag, uint32 inIndex, uint64 inValue);
	static void SetTick(uint32 inTick) { sTick = inTick; }
private:
	static std::FILE *sFile;
	static uint32     sTick;
};

} // namespace Tls

#ifdef TLS_ENABLE_DETERMINISM_LOG
	#define TLS_DET_LOG(tag, idx, ...) do { if (::Tls::DetLog::IsOpen()) { const float _v[] = { __VA_ARGS__ }; ::Tls::DetLog::Log(tag, (::Tls::uint32)(idx), _v, (::Tls::uint)(sizeof(_v)/sizeof(float))); } } while (false)
	#define TLS_DET_LOG_U64(tag, idx, v) do { if (::Tls::DetLog::IsOpen()) ::Tls::DetLog::LogU64(tag, (::Tls::uint32)(idx), (::Tls::uint64)(v)); } while (false)
#else
	#define TLS_DET_LOG(tag, idx, ...) ((void)0)
	#define TLS_DET_LOG_U64(tag, idx, v) ((void)0)
#endif
