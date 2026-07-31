// Tal/Core/JobSystem.h — expliziter DAG mit Dependency-Countern (§6.1)
// Kein std::async, keine Condition-Variable im Hot Path.
#pragma once
#include "Core.h"
#include "Assert.h"
#include <atomic>
#include <thread>
#include <vector>
#include <functional>
#include <condition_variable>
#include <mutex>

namespace Talos {

class JobSystem
{
public:
	using JobFunction = std::function<void()>;

	class Job
	{
	public:
		Job(const char *inName, JobFunction inFn, uint32 inNumDependencies)
			: mName(inName), mFunction(std::move(inFn)), mNumDependencies((int32)inNumDependencies) {}
		const char *mName;
		JobFunction mFunction;
		std::atomic<int32> mNumDependencies;
		std::atomic<uint32> mBarrierRef { 0 };
		std::atomic<uint32> mRefCount { 0 };
		std::atomic<bool>   mExecuted { false };   // Claim
		std::atomic<bool>   mFinished { false };   // wirklich durchgelaufen
	};

	using JobHandle = Job *;

	virtual ~JobSystem() = default;
	virtual uint  GetMaxConcurrency() const = 0;
	virtual JobHandle CreateJob(const char *inName, const JobFunction &inFn, uint32 inNumDependencies = 0) = 0;
	virtual void  AddDependency(JobHandle inJob, uint32 inCount = 1) = 0;
	virtual void  RemoveDependency(JobHandle inJob, uint32 inCount = 1) = 0;
	virtual void  QueueJob(JobHandle inJob) = 0;
	virtual void  WaitFor(const std::vector<JobHandle> &inJobs) = 0;
	virtual void  Destroy(JobHandle inJob) = 0;

	// Bequemer Helfer: parallel-for mit deterministischer Aufteilung.
	// Die Aufteilung haengt NUR von (inCount, inGrainSize) ab, nie von Timing.
	//
	// §6.4 Batch-Claim: Es wird EIN Job pro Worker erzeugt, nicht einer pro Batch.
	// Jeder Worker holt sich seine Arbeit per fetch_add aus einem gemeinsamen
	// Atomic. Vorher kostete ein ParallelFor ueber 1000 Elemente 63 Job-Allokationen
	// plus 63 Mutex-Runden — dadurch war Multithreading gemessen LANGSAMER als
	// seriell (0.87x). Das Ergebnis bleibt bit-identisch, weil die Elemente
	// innerhalb einer Graph-Farbe disjunkte Bodies beruehren (§6.2).
	void ParallelFor(uint32 inCount, uint32 inGrainSize, const std::function<void(uint32, uint32)> &inFn);

	// §6.4 Parallel-Region: startet inNumWorkers-1 Jobs und laesst den Aufrufer
	// mitarbeiten. Innerhalb der Region holen sich die Worker ihre Arbeit selbst —
	// so kostet ein ganzer Solver-Durchlauf EINEN Dispatch statt einen pro Farbtopf.
	// Gemessen: mit Dispatch pro Farbtopf war Multithreading 0.86x (also langsamer
	// als seriell), nur die Narrowphase parallel schon 1.06x.
	void ParallelRegion(uint32 inNumWorkers, const std::function<void(uint32)> &inFn);
};

// ---------------------------------------------------------------- Single-Thread
class JobSystemSingleThreaded final : public JobSystem
{
public:
	uint GetMaxConcurrency() const override { return 1; }
	JobHandle CreateJob(const char *inName, const JobFunction &inFn, uint32 inNumDependencies) override
	{
		Job *j = new Job(inName, inFn, inNumDependencies);
		if (inNumDependencies == 0) { j->mExecuted = true; j->mFunction(); j->mFinished = true; }
		return j;
	}
	void AddDependency(JobHandle inJob, uint32 inCount) override { inJob->mNumDependencies += (int32)inCount; }
	void RemoveDependency(JobHandle inJob, uint32 inCount) override
	{
		if ((inJob->mNumDependencies -= (int32)inCount) <= 0 && !inJob->mExecuted.exchange(true)) { inJob->mFunction(); inJob->mFinished = true; }
	}
	void QueueJob(JobHandle inJob) override
	{
		if (inJob->mNumDependencies.load() <= 0 && !inJob->mExecuted.exchange(true)) { inJob->mFunction(); inJob->mFinished = true; }
	}
	void WaitFor(const std::vector<JobHandle> &) override {}
	void Destroy(JobHandle inJob) override { delete inJob; }
};

// ---------------------------------------------------------------- Thread-Pool
class JobSystemThreadPool final : public JobSystem
{
public:
	explicit JobSystemThreadPool(uint inNumThreads);
	~JobSystemThreadPool() override;

	uint GetMaxConcurrency() const override { return mNumThreads + 1; }
	JobHandle CreateJob(const char *inName, const JobFunction &inFn, uint32 inNumDependencies) override;
	void AddDependency(JobHandle inJob, uint32 inCount) override;
	void RemoveDependency(JobHandle inJob, uint32 inCount) override;
	void QueueJob(JobHandle inJob) override;
	void WaitFor(const std::vector<JobHandle> &inJobs) override;
	void Destroy(JobHandle inJob) override;

private:
	void ThreadMain();
	bool TryRunOne();

	uint                      mNumThreads;
	std::vector<std::thread>  mThreads;
	std::vector<Job *>        mQueue;
	std::mutex                mMutex;
	std::condition_variable   mCV;
	std::atomic<bool>         mQuit { false };
	std::atomic<uint32>       mNumPending { 0 };
};

} // namespace Talos
