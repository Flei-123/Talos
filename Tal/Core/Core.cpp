#include "Core.h"
#include <atomic>
#include "Assert.h"
#include "Memory.h"
#include "DetLog.h"
#include "Profiler.h"
#include "JobSystem.h"
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#if defined(_WIN32)
#include <malloc.h>
#endif
#include <algorithm>

namespace Talos {

// ---------------------------------------------------------------- Error
const char *ErrorString(EError inError)
{
	switch (inError)
	{
	case EError::None:               return "kein Fehler";
	case EError::InvalidArgument:    return "ungueltiges Argument";
	case EError::OutOfMemory:        return "Speicher erschoepft";
	case EError::DegenerateGeometry: return "degenerierte Geometrie";
	case EError::NotConvex:          return "Form ist nicht konvex";
	case EError::TooManyPoints:      return "zu viele Punkte";
	case EError::IterationLimit:     return "Iterationslimit erreicht";
	case EError::Unsupported:        return "nicht unterstuetzt";
	case EError::VersionMismatch:    return "Versionskonflikt";
	case EError::CorruptData:        return "beschaedigte Daten";
	case EError::OutOfRange:         return "ausserhalb des gueltigen Bereichs";
	}
	return "unbekannt";
}

static bool DefaultAssertFailed(const char *inExpression, const char *inMessage, const char *inFile, uint inLine)
{
	std::fprintf(stderr, "[TALOS ASSERT] %s:%u : (%s) %s\n", inFile, inLine, inExpression, inMessage ? inMessage : "");
	std::fflush(stderr);
	return true;
}
AssertFailedFunction gAssertFailed = DefaultAssertFailed;

static void DefaultErrorCallback(EError inError, const char *inMessage)
{
	std::fprintf(stderr, "[TALOS ERROR] %s: %s\n", ErrorString(inError), inMessage ? inMessage : "");
}
ErrorFunction gErrorCallback = DefaultErrorCallback;
void ReportError(EError inError, const char *inMessage) { if (gErrorCallback) gErrorCallback(inError, inMessage); }

// ---------------------------------------------------------------- Allokator
bool gDisallowAllocations = false;

// §12.2 Counter "Allokationen (muss 0 sein, §6.6)". Relaxed reicht: es ist eine
// Diagnosezahl, keine Synchronisation.
static std::atomic<uint64> sAllocCount { 0 };
uint64 GetAllocationCount() { return sAllocCount.load(std::memory_order_relaxed); }
void   ResetAllocationCount() { sAllocCount.store(0, std::memory_order_relaxed); }

static void *DefaultAllocate(size_t inSize)
{
	TAL_ASSERT(!gDisallowAllocations, "Regel P1 (§6.6): kein malloc im Tick");
	sAllocCount.fetch_add(1, std::memory_order_relaxed);
	return std::malloc(inSize);
}
static void DefaultFree(void *inBlock) { std::free(inBlock); }
static void *DefaultAlignedAllocate(size_t inSize, size_t inAlignment)
{
	TAL_ASSERT(!gDisallowAllocations, "Regel P1 (§6.6): kein malloc im Tick");
	sAllocCount.fetch_add(1, std::memory_order_relaxed);
	size_t sz = ((inSize + inAlignment - 1) / inAlignment) * inAlignment;
#if defined(_WIN32)
	// posix_memalign gibt es auf Windows nicht, und _aligned_malloc-Speicher
	// darf NICHT mit free() zurueckgegeben werden - er traegt einen Offset vor
	// dem Zeiger. Beides zusammen, sonst ist der erste Aligned-Free ein
	// Heap-Corruption-Absturz irgendwo spaeter.
	return _aligned_malloc(sz, inAlignment < sizeof(void *) ? sizeof(void *) : inAlignment);
#else
	void *p = nullptr;
	if (posix_memalign(&p, inAlignment < sizeof(void *) ? sizeof(void *) : inAlignment, sz) != 0) return nullptr;
	return p;
#endif
}
static void DefaultAlignedFree(void *inBlock)
{
#if defined(_WIN32)
	_aligned_free(inBlock);
#else
	std::free(inBlock);
#endif
}

AllocateFunction        Allocate        = DefaultAllocate;
FreeFunction            Free            = DefaultFree;
AlignedAllocateFunction AlignedAllocate = DefaultAlignedAllocate;
AlignedFreeFunction     AlignedFree     = DefaultAlignedFree;

void RegisterDefaultAllocator()
{
	Allocate = DefaultAllocate; Free = DefaultFree;
	AlignedAllocate = DefaultAlignedAllocate; AlignedFree = DefaultAlignedFree;
}
void RegisterCustomAllocator(AllocateFunction a, FreeFunction f, AlignedAllocateFunction aa, AlignedFreeFunction af)
{
	Allocate = a; Free = f; AlignedAllocate = aa; AlignedFree = af;
}

// ---------------------------------------------------------------- DetLog §5.4
std::FILE *DetLog::sFile = nullptr;
uint32     DetLog::sTick = 0;

void DetLog::Open(const char *inPath)
{
	Close();
	sFile = std::fopen(inPath, "w");
}
void DetLog::Close() { if (sFile) { std::fclose(sFile); sFile = nullptr; } }

void DetLog::Log(const char *inTag, uint32 inIndex, const float *inValues, uint inNumValues)
{
	if (!sFile) return;
	std::fprintf(sFile, "t=%u %s %u", sTick, inTag, inIndex);
	for (uint i = 0; i < inNumValues; ++i)
	{
		uint32 bits; std::memcpy(&bits, inValues + i, 4);
		std::fprintf(sFile, " %08x", bits);   // Bitmuster, nicht %f — sonst sieht man die Divergenz nicht
	}
	std::fputc('\n', sFile);
}
void DetLog::LogU64(const char *inTag, uint32 inIndex, uint64 inValue)
{
	if (!sFile) return;
	std::fprintf(sFile, "t=%u %s %u %016llx\n", sTick, inTag, inIndex, (unsigned long long)inValue);
}

// ---------------------------------------------------------------- Profiler §12.2
bool Profiler::sRunning = false;
static std::vector<ProfileSample> sSamples;
static thread_local std::vector<ProfileSample> sStack;
static std::mutex sProfMutex;
static uint64 sProfStart = 0;
static std::atomic<uint32> sThreadCounter { 0 };
static thread_local uint32 sThreadId = 0xffffffffu;

uint64 Profiler::NowNS()
{
	return (uint64)std::chrono::duration_cast<std::chrono::nanoseconds>(
		std::chrono::steady_clock::now().time_since_epoch()).count();
}
void Profiler::Start() { Clear(); sProfStart = NowNS(); sRunning = true; }
void Profiler::Stop()  { sRunning = false; }
void Profiler::Clear() { std::lock_guard<std::mutex> l(sProfMutex); sSamples.clear(); }
const std::vector<ProfileSample> &Profiler::GetSamples() { return sSamples; }

void Profiler::Begin(const char *inName)
{
	if (!sRunning) return;
	if (sThreadId == 0xffffffffu) sThreadId = sThreadCounter.fetch_add(1);
	ProfileSample s; s.mName = inName; s.mStartNS = NowNS(); s.mEndNS = 0;
	s.mThread = sThreadId; s.mDepth = (uint32)sStack.size();
	sStack.push_back(s);
}
void Profiler::End()
{
	if (!sRunning || sStack.empty()) return;
	ProfileSample s = sStack.back(); sStack.pop_back();
	s.mEndNS = NowNS();
	std::lock_guard<std::mutex> l(sProfMutex);
	sSamples.push_back(s);
}
void Profiler::NextFrame() {}

// ---------------------------------------------------------------- §12.2 Counter
static std::atomic<uint64> sCounters[Profiler::Counter_Num];
static std::mutex sHistMutex;
static std::vector<uint32> sIslandHistogram;

const char *Profiler::CounterName(ECounter inCounter)
{
	static const char *names[] = { "ActiveBodies", "Manifolds", "ContactPoints",
		"SolverIterations", "CCDHits", "Allocations", "Islands", "LargestIsland" };
	return (uint)inCounter < Counter_Num ? names[(uint)inCounter] : "?";
}
void Profiler::SetCounter(ECounter c, uint64 v) { if ((uint)c < Counter_Num) sCounters[(uint)c].store(v, std::memory_order_relaxed); }
void Profiler::AddCounter(ECounter c, uint64 v) { if ((uint)c < Counter_Num) sCounters[(uint)c].fetch_add(v, std::memory_order_relaxed); }
uint64 Profiler::GetCounter(ECounter c) { return (uint)c < Counter_Num ? sCounters[(uint)c].load(std::memory_order_relaxed) : 0; }
void Profiler::AddIslandSize(uint inSize)
{
	uint bucket = 0;
	while ((1u << (bucket + 1)) <= inSize && bucket < 31) ++bucket;
	std::lock_guard<std::mutex> l(sHistMutex);
	if (sIslandHistogram.size() <= bucket) sIslandHistogram.resize(bucket + 1, 0);
	++sIslandHistogram[bucket];
}
const std::vector<uint32> &Profiler::GetIslandHistogram() { return sIslandHistogram; }
void Profiler::ResetCounters()
{
	for (uint i = 0; i < Counter_Num; ++i) sCounters[i].store(0, std::memory_order_relaxed);
	std::lock_guard<std::mutex> l(sHistMutex);
	sIslandHistogram.clear();
}

bool Profiler::DumpChromeTrace(const char *inPath)
{
	std::FILE *f = std::fopen(inPath, "w");
	if (!f) return false;
	std::fputs("{\"traceEvents\":[\n", f);
	std::lock_guard<std::mutex> l(sProfMutex);
	// deterministische Ausgabereihenfolge
	std::vector<ProfileSample> sorted = sSamples;
	std::stable_sort(sorted.begin(), sorted.end(), [](const ProfileSample &a, const ProfileSample &b) {
		if (a.mStartNS != b.mStartNS) return a.mStartNS < b.mStartNS;
		return a.mThread < b.mThread;
	});
	bool first = true;
	for (const ProfileSample &s : sorted)
	{
		if (!first) std::fputs(",\n", f);
		first = false;
		std::fprintf(f, "{\"name\":\"%s\",\"cat\":\"talos\",\"ph\":\"X\",\"pid\":1,\"tid\":%u,\"ts\":%.3f,\"dur\":%.3f}",
			s.mName, s.mThread, (double)(s.mStartNS - sProfStart) / 1000.0, (double)(s.mEndNS - s.mStartNS) / 1000.0);
	}
	std::fputs("\n]}\n", f);
	std::fclose(f);
	return true;
}

// ---------------------------------------------------------------- JobSystem §6.1
void JobSystem::ParallelFor(uint32 inCount, uint32 inGrainSize, const std::function<void(uint32, uint32)> &inFn)
{
	if (inCount == 0) return;
	uint32 grain = inGrainSize > 0 ? inGrainSize : 1;
	uint32 num_batches = (inCount + grain - 1) / grain;
	uint32 max_conc = (uint32)GetMaxConcurrency();
	if (num_batches <= 1 || max_conc <= 1) { inFn(0, inCount); return; }

	// §6.4: EIN Job pro Worker, Arbeit per Atomic-Batch-Claim.
	uint32 num_workers = max_conc < num_batches ? max_conc : num_batches;
	std::atomic<uint32> next_batch { 0 };
	auto worker = [&]()
	{
		for (;;)
		{
			uint32 b = next_batch.fetch_add(1, std::memory_order_relaxed);
			if (b >= num_batches) break;
			uint32 begin = b * grain;
			uint32 end = begin + grain; if (end > inCount) end = inCount;
			inFn(begin, end);
		}
	};

	std::vector<JobHandle> jobs;
	jobs.reserve(num_workers - 1);
	for (uint32 i = 1; i < num_workers; ++i) jobs.push_back(CreateJob("ParallelFor", worker, 0));
	worker();                                  // der aufrufende Thread arbeitet mit
	WaitFor(jobs);
	for (JobHandle j : jobs) Destroy(j);
}

void JobSystem::ParallelRegion(uint32 inNumWorkers, const std::function<void(uint32)> &inFn)
{
	uint32 max_conc = (uint32)GetMaxConcurrency();
	uint32 n = inNumWorkers < max_conc ? inNumWorkers : max_conc;
	if (n <= 1) { inFn(0); return; }
	std::vector<JobHandle> jobs;
	jobs.reserve(n - 1);
	for (uint32 i = 1; i < n; ++i) jobs.push_back(CreateJob("Region", [&inFn, i]() { inFn(i); }, 0));
	inFn(0);
	WaitFor(jobs);
	for (JobHandle j : jobs) Destroy(j);
}

JobSystemThreadPool::JobSystemThreadPool(uint inNumThreads) : mNumThreads(inNumThreads)
{
	mThreads.reserve(inNumThreads);
	for (uint i = 0; i < inNumThreads; ++i) mThreads.emplace_back([this]() { ThreadMain(); });
}
JobSystemThreadPool::~JobSystemThreadPool()
{
	{
		// Under the lock, or a worker between its check and its wait misses the wakeup.
		std::lock_guard<std::mutex> lock(mMutex);
		mQuit = true;
	}
	mCV.notify_all();
	for (std::thread &t : mThreads) if (t.joinable()) t.join();
}
void JobSystemThreadPool::ThreadMain()
{
	for (;;)
	{
		{
			// No timeout: polling made idle workers cost more CPU than the simulation.
			std::unique_lock<std::mutex> lock(mMutex);
			mCV.wait(lock, [this]() { return mQuit || !mQueue.empty(); });
			if (mQuit) return;
		}
		TryRunOne();
	}
}
bool JobSystemThreadPool::TryRunOne()
{
	Job *job = nullptr;
	{
		std::lock_guard<std::mutex> lock(mMutex);
		if (!mQueue.empty()) { job = mQueue.back(); mQueue.pop_back(); }
	}
	if (job == nullptr) return false;
	if (!job->mExecuted.exchange(true)) { job->mFunction(); job->mFinished.store(true, std::memory_order_release); }
	mNumPending.fetch_sub(1, std::memory_order_release);
	return true;
}
JobSystem::JobHandle JobSystemThreadPool::CreateJob(const char *inName, const JobFunction &inFn, uint32 inNumDependencies)
{
	Job *j = new Job(inName, inFn, inNumDependencies);
	if (inNumDependencies == 0) QueueJob(j);
	return j;
}
void JobSystemThreadPool::AddDependency(JobHandle inJob, uint32 inCount) { inJob->mNumDependencies += (int32)inCount; }
void JobSystemThreadPool::RemoveDependency(JobHandle inJob, uint32 inCount)
{
	if ((inJob->mNumDependencies -= (int32)inCount) <= 0) QueueJob(inJob);
}
void JobSystemThreadPool::QueueJob(JobHandle inJob)
{
	if (inJob->mExecuted.load(std::memory_order_acquire)) return;
	mNumPending.fetch_add(1, std::memory_order_acquire);
	{
		std::lock_guard<std::mutex> lock(mMutex);
		mQueue.push_back(inJob);
	}
	mCV.notify_one();
}
void JobSystemThreadPool::WaitFor(const std::vector<JobHandle> &inJobs)
{
	for (;;)
	{
		bool all_done = true;
		for (JobHandle j : inJobs) if (!j->mFinished.load(std::memory_order_acquire)) { all_done = false; break; }
		if (all_done) break;
		if (!TryRunOne()) std::this_thread::yield();
	}
}
void JobSystemThreadPool::Destroy(JobHandle inJob) { delete inJob; }


// ---------------------------------------------------------------- Error-Callback §13.9
static ErrorCallback gCategoryCallback = nullptr;
static void         *gErrorUser = nullptr;
static std::atomic<uint32> gErrorCounts[3] = { {0}, {0}, {0} };

const char *ErrorCategoryString(EErrorCategory inCategory)
{
	switch (inCategory)
	{
	case EErrorCategory::InvalidParameter:   return "InvalidParameter";
	case EErrorCategory::DebugWarning:       return "DebugWarning";
	case EErrorCategory::PerformanceWarning: return "PerformanceWarning";
	}
	return "Unknown";
}

void SetErrorCallback(ErrorCallback inCallback, void *inUser) { gCategoryCallback = inCallback; gErrorUser = inUser; }
ErrorCallback GetErrorCallback() { return gCategoryCallback; }

uint32 GetErrorCount(EErrorCategory inCategory)
{
	return gErrorCounts[(uint)inCategory].load(std::memory_order_relaxed);
}
void ResetErrorCounts()
{
	for (uint i = 0; i < 3; ++i) gErrorCounts[i].store(0, std::memory_order_relaxed);
}

void ReportError(EErrorCategory inCategory, const char *inFormat, ...)
{
	gErrorCounts[(uint)inCategory].fetch_add(1, std::memory_order_relaxed);
	if (gCategoryCallback == nullptr)
	{
#ifdef TAL_ENABLE_ASSERTS
		char buf[512];
		va_list args;
		va_start(args, inFormat);
		std::vsnprintf(buf, sizeof(buf), inFormat, args);
		va_end(args);
		std::fprintf(stderr, "[talos:%s] %s\n", ErrorCategoryString(inCategory), buf);
#endif
		return;
	}
	char buf[512];
	va_list args;
	va_start(args, inFormat);
	std::vsnprintf(buf, sizeof(buf), inFormat, args);
	va_end(args);
	gCategoryCallback(inCategory, buf, gErrorUser);
}

} // namespace Talos
