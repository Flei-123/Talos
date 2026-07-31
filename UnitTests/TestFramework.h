// UnitTests/TestFramework.h — minimales doctest-Aequivalent (§15.5)
#pragma once
#include <cstdio>
#include <cstring>
#include <vector>
#include <string>
#include <functional>
#include <cmath>

struct TestCase { const char *mSuite; const char *mName; std::function<void()> mFn; };
std::vector<TestCase> &GetTests();
extern int gChecks, gFailures;
void ReportFailure(const char *inFile, int inLine, const char *inExpr, const char *inExtra);

#define TAL_TEST_CAT2(a,b) a##b
#define TAL_TEST_CAT(a,b) TAL_TEST_CAT2(a,b)

// WICHTIG: Die Registrierungs-Struct MUSS in einem anonymen Namespace liegen.
// Vorher stand sie im globalen Namensraum und hiess nur nach __LINE__ (z.B.
// "_test_reg_62"). Zwei TEST_CASE in VERSCHIEDENEN Dateien auf DERSELBEN Zeile
// erzeugten damit zwei Klassen gleichen Namens mit unterschiedlichem, implizit
// inline definiertem Konstruktor -> ODR-Verletzung. Der Linker behielt genau
// einen Konstruktor, also wurde ein Test doppelt registriert und der andere
// NIE ausgefuehrt (betraf: Trigonometrie, Freier Fall, ParallelFor, Swing/Twist).
// Der anonyme Namespace gibt der Klasse interne Bindung -> keine Kollision mehr.
#define TEST_CASE(suite, name)                                                        \
	namespace {                                                                       \
		struct TAL_TEST_CAT(_test_reg_, __LINE__) {                                   \
			static void Run();                                                        \
			TAL_TEST_CAT(_test_reg_, __LINE__)() { GetTests().push_back({suite, name, &Run}); } \
		} TAL_TEST_CAT(_test_reg_inst_, __LINE__);                                    \
	}                                                                                 \
	void TAL_TEST_CAT(_test_reg_, __LINE__)::Run()

#define CHECK(expr) do { ++gChecks; if (!(expr)) ReportFailure(__FILE__, __LINE__, #expr, nullptr); } while (false)
#define CHECK_MSG(expr, msg) do { ++gChecks; if (!(expr)) ReportFailure(__FILE__, __LINE__, #expr, msg); } while (false)
#define CHECK_NEAR(a, b, tol) do { ++gChecks; double _tal_x = (double)(a), _tal_y = (double)(b); if (!(std::fabs(_tal_x - _tal_y) <= (double)(tol))) { char _buf[256]; std::snprintf(_buf, sizeof(_buf), "%.9g vs %.9g (tol %.3g)", _tal_x, _tal_y, (double)(tol)); ReportFailure(__FILE__, __LINE__, #a " ~= " #b, _buf); } } while (false)
#define REQUIRE(expr) do { ++gChecks; if (!(expr)) { ReportFailure(__FILE__, __LINE__, #expr, "REQUIRE"); return; } } while (false)
