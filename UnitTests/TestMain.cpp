#include "TestFramework.h"
#include "../Tls/Core/Core.h"
#include <cstdlib>
#include <unistd.h>

std::vector<TestCase> &GetTests() { static std::vector<TestCase> t; return t; }
int gChecks = 0, gFailures = 0;
static std::vector<std::string> sFailureLog;

void ReportFailure(const char *inFile, int inLine, const char *inExpr, const char *inExtra)
{
	++gFailures;
	char buf[1024];
	std::snprintf(buf, sizeof(buf), "  %s:%d  %s%s%s", inFile, inLine, inExpr, inExtra ? "  --> " : "", inExtra ? inExtra : "");
	sFailureLog.push_back(buf);
}

// Resident Set Size in KiB (Linux). 0 wenn nicht ermittelbar.
static size_t GetRSSkB()
{
	FILE *f = std::fopen("/proc/self/statm", "r");
	if (f == nullptr) return 0;
	unsigned long size = 0, resident = 0;
	if (std::fscanf(f, "%lu %lu", &size, &resident) != 2) resident = 0;
	std::fclose(f);
	return (size_t)resident * (size_t)(sysconf(_SC_PAGESIZE) / 1024);
}

int main(int argc, char **argv)
{
	const char *filter = argc > 1 ? argv[1] : nullptr;
	const bool show_rss = std::getenv("TLS_TEST_RSS") != nullptr;
	int num_run = 0, num_failed_cases = 0;
	const char *last_suite = nullptr;
	size_t rss_start = GetRSSkB(), rss_peak = rss_start;
	for (const TestCase &t : GetTests())
	{
		if (filter && std::strstr(t.mSuite, filter) == nullptr && std::strstr(t.mName, filter) == nullptr) continue;
		if (last_suite == nullptr || std::strcmp(last_suite, t.mSuite) != 0)
		{
			std::printf("\n=== %s ===\n", t.mSuite);
			last_suite = t.mSuite;
		}
		int before = gFailures;
		size_t log_before = sFailureLog.size();
		size_t rss_before = GetRSSkB();
		std::printf("  %-58s", t.mName);
		std::fflush(stdout);
		t.mFn();
		++num_run;
		size_t rss_after = GetRSSkB();
		if (rss_after > rss_peak) rss_peak = rss_after;
		if (gFailures > before)
		{
			++num_failed_cases;
			std::printf(" FEHLER (%d)\n", gFailures - before);
			for (size_t i = log_before; i < sFailureLog.size(); ++i) std::printf("%s\n", sFailureLog[i].c_str());
		}
		else std::printf(" ok\n");
		if (show_rss)
			std::printf("        [RSS %zu kB, delta %+lld kB]\n", rss_after, (long long)rss_after - (long long)rss_before);
		std::fflush(stdout);
	}
	std::printf("\n-------------------------------------------------------------\n");
	std::printf("TALOS Tests: %d Faelle, %d Assertions, %d Fehler in %d Faellen\n", num_run, gChecks, gFailures, num_failed_cases);
	std::printf("Speicher: Start %zu kB, Ende %zu kB, Spitze %zu kB\n", rss_start, GetRSSkB(), rss_peak);
	return gFailures == 0 ? 0 : 1;
}
