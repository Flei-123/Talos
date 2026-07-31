// Tls/Core/Profiler.h — §12.2, Chrome-Trace-Export
#pragma once
#include "Core.h"
#include <vector>
#include <chrono>

namespace Tls {

struct ProfileSample
{
	const char *mName;
	uint64      mStartNS;
	uint64      mEndNS;
	uint32      mThread;
	uint32      mDepth;
};

class Profiler
{
public:
	static void  Start();
	static void  Stop();
	static bool  IsRunning() { return sRunning; }
	static void  Begin(const char *inName);
	static void  End();
	static void  NextFrame();
	static bool  DumpChromeTrace(const char *inPath);
	static const std::vector<ProfileSample> &GetSamples();
	static void  Clear();
	static uint64 NowNS();
private:
	static bool sRunning;
};

struct ProfileScope
{
	explicit ProfileScope(const char *inName) { Profiler::Begin(inName); }
	~ProfileScope() { Profiler::End(); }
};

} // namespace Tls

#ifdef TLS_PROFILE
	#define TLS_PROFILE_CAT2(a,b) a##b
	#define TLS_PROFILE_CAT(a,b) TLS_PROFILE_CAT2(a,b)
	#define TLS_PROFILE_FUNCTION() ::Tls::ProfileScope TLS_PROFILE_CAT(_prof_, __LINE__)(__func__)
	#define TLS_PROFILE_SCOPE(name) ::Tls::ProfileScope TLS_PROFILE_CAT(_prof_, __LINE__)(name)
#else
	#define TLS_PROFILE_FUNCTION() ((void)0)
	#define TLS_PROFILE_SCOPE(name) ((void)0)
#endif
