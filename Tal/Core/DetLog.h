// Tal/Core/DetLog.h — Divergenz-Detektion ab Zeile 1 (§5.4)
#pragma once
#include "Core.h"
#include <cstdio>

namespace Talos {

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

} // namespace Talos

#ifdef TAL_ENABLE_DETERMINISM_LOG
	#define TAL_DET_LOG(tag, idx, ...) do { if (::Talos::DetLog::IsOpen()) { const float _v[] = { __VA_ARGS__ }; ::Talos::DetLog::Log(tag, (::Talos::uint32)(idx), _v, (::Talos::uint)(sizeof(_v)/sizeof(float))); } } while (false)
	#define TAL_DET_LOG_U64(tag, idx, v) do { if (::Talos::DetLog::IsOpen()) ::Talos::DetLog::LogU64(tag, (::Talos::uint32)(idx), (::Talos::uint64)(v)); } while (false)
#else
	#define TAL_DET_LOG(tag, idx, ...) ((void)0)
	#define TAL_DET_LOG_U64(tag, idx, v) ((void)0)
#endif
