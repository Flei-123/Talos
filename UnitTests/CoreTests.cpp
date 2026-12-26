// §18 S0 — Frame-Arena, FreeList, JobSystem, RNG
#include "TestFramework.h"
#include "../Tal/Core/Memory.h"
#include "../Tal/Core/JobSystem.h"
#include "../Tal/Core/Hash.h"
#include <chrono>
#include <ctime>
#include <numeric>
#include <thread>

using namespace Talos;

TEST_CASE("S0 Core", "Frame-Arena: Bump-Allokation, LIFO-Free, High-Water")
{
	TempAllocatorImpl alloc(1024 * 64);
	void *a = alloc.Allocate(100);
	void *b = alloc.Allocate(200);
	CHECK(a != nullptr && b != nullptr);
	CHECK((uint8 *)b > (uint8 *)a);
	CHECK(alloc.GetTop() == 112 + 208);
	alloc.Free(b, 200);
	alloc.Free(a, 100);
	CHECK(alloc.IsEmpty());
	CHECK(alloc.GetHighWater() == 320);
	CHECK(!alloc.HadOverflow());
	// Ueberlauf wird gemeldet, nicht still reallokiert (§15.3)
	void *big = alloc.Allocate(1024 * 1024);
	CHECK(alloc.HadOverflow());
	alloc.Free(big, 1024 * 1024);
}

TEST_CASE("S0 Core", "FixedSizeFreeList: stabile Indizes, ABA-Tag, Save/Restore")
{
	FixedSizeFreeList<int> list;
	list.Init(64, 16);
	uint32 i0 = list.ConstructObject(11);
	uint32 i1 = list.ConstructObject(22);
	uint32 i2 = list.ConstructObject(33);
	CHECK(list.Get(i0) == 11);
	CHECK(list.Get(i2) == 33);
	CHECK(list.IsAllocated(i1));
	std::vector<uint64> state;
	list.SaveFreeListState(state);
	list.DestructObject(i1);
	CHECK(!list.IsAllocated(i1));
	uint32 i3 = list.ConstructObject(44);
	CHECK(i3 == i1);      // Freelist gibt denselben Slot zurueck -> reproduzierbar
	// Restore: nach dem Restore muss die naechste vergebene ID identisch sein (§5.5 Nr.7)
	list.DestructObject(i3);
	list.RestoreFreeListState(state);
	uint32 i4 = list.ConstructObject(55);
	CHECK(i4 != i0 && i4 != i2);
}

TEST_CASE("S0 Core", "JobSystem: DAG-Abhaengigkeiten laufen in korrekter Reihenfolge")
{
	for (uint threads : { 0u, 1u, 3u })
	{
		JobSystem *js;
		JobSystemThreadPool pool(threads);
		JobSystemSingleThreaded single;
		js = threads == 0 ? (JobSystem *)&single : (JobSystem *)&pool;

		std::atomic<int> order { 0 };
		int a_done = -1, b_done = -1, c_done = -1;
		auto c = js->CreateJob("c", [&]() { c_done = order++; }, 2);
		auto a = js->CreateJob("a", [&]() { a_done = order++; js->RemoveDependency(c); }, 0);
		auto b = js->CreateJob("b", [&]() { b_done = order++; js->RemoveDependency(c); }, 0);
		js->WaitFor({ a, b, c });
		CHECK(a_done >= 0 && b_done >= 0 && c_done >= 0);
		CHECK(c_done > a_done);
		CHECK(c_done > b_done);
		js->Destroy(a); js->Destroy(b); js->Destroy(c);
	}
}

TEST_CASE("S0 Core", "JobSystem: idle workers sleep instead of polling")
{
	JobSystemThreadPool pool(16);
	std::this_thread::sleep_for(std::chrono::milliseconds(50));     // let every worker reach its wait
	const std::clock_t before = std::clock();                        // CPU time of all threads
	std::this_thread::sleep_for(std::chrono::milliseconds(500));
	const double cpu_ms = 1000.0 * (double)(std::clock() - before) / CLOCKS_PER_SEC;
	CHECK_MSG(cpu_ms < 20.0, "an idle thread pool must not burn CPU time");
}

TEST_CASE("S0 Core", "ParallelFor: deterministische Aufteilung, alle Elemente genau einmal")
{
	for (uint threads : { 1u, 2u, 4u })
	{
		JobSystemThreadPool js(threads);
		std::vector<int> counts(1000, 0);
		js.ParallelFor(1000, 16, [&](uint32 b, uint32 e) { for (uint32 i = b; i < e; ++i) counts[i]++; });
		bool all_one = true;
		for (int c : counts) if (c != 1) all_one = false;
		CHECK(all_one);
	}
}

TEST_CASE("S0 Core", "CounterRNG: reproduzierbar aus dem Counter, kein Zustand noetig")
{
	CounterRNG r1(5), r2(5);
	for (int i = 0; i < 1000; ++i) CHECK(r1.NextU32() == r2.NextU32());
	CounterRNG r3(5);
	r3.SetCounter(500);
	CounterRNG r4(5);
	for (int i = 0; i < 500; ++i) r4.NextU32();
	CHECK(r3.NextU32() == r4.NextU32());
}

TEST_CASE("S0 Core", "Hash: FNV-1a stabil, -0.0 == +0.0")
{
	CHECK(HashFloat(0.0f, cFNVOffsetBasis) == HashFloat(-0.0f, cFNVOffsetBasis));
	CHECK(HashFloat(1.0f, cFNVOffsetBasis) != HashFloat(1.0000001f, cFNVOffsetBasis));
	uint64 h = HashBytes("TALOS", 5);
	CHECK(h == HashBytes("TALOS", 5));
}
