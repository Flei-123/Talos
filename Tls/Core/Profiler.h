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

	// §12.2 Counter. Werden pro Frame gesetzt/aufaddiert und mit NextFrame()
	// in die Historie uebernommen. Fester Satz nach §12.2 plus freie Slots.
	enum ECounter : uint
	{
		Counter_ActiveBodies, Counter_Manifolds, Counter_ContactPoints,
		Counter_SolverIterations, Counter_CCDHits, Counter_Allocations,
		Counter_Islands, Counter_LargestIsland, Counter_Num
	};
	static const char *CounterName(ECounter inCounter);
	static void   SetCounter(ECounter inCounter, uint64 inValue);
	static void   AddCounter(ECounter inCounter, uint64 inValue);
	static uint64 GetCounter(ECounter inCounter);
	// §6.6: Island-Groessenhistogramm (Bucket i = Islands mit 2^i .. 2^(i+1)-1 Bodies)
	static void   AddIslandSize(uint inSize);
	static const std::vector<uint32> &GetIslandHistogram();
	static void   ResetCounters();

private:
	static bool sRunning;
};

// §12.2/§6.6: zaehlt Allokationen. Der Zaehler laeuft IMMER mit (auch ohne
// aktiven Profiler), damit "null malloc im Tick" ueberhaupt pruefbar ist.
uint64 GetAllocationCount();
void   ResetAllocationCount();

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
