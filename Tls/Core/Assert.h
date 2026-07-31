// Tls/Core/Assert.h — Assert-Hook (§15.3, CHECKED-Build)
#pragma once
#include "Core.h"

namespace Tls {

// Rueckgabe true => Debugger-Break ausloesen
using AssertFailedFunction = bool (*)(const char *inExpression, const char *inMessage, const char *inFile, uint inLine);
extern AssertFailedFunction gAssertFailed;

// Error-Callback (§18 S25) — nie Crash, sondern Meldung
using ErrorFunction = void (*)(EError inError, const char *inMessage);
extern ErrorFunction gErrorCallback;
void ReportError(EError inError, const char *inMessage);

} // namespace Tls

#ifdef TLS_ENABLE_ASSERTS
	#define TLS_BREAKPOINT __builtin_trap()
	#define TLS_ASSERT(...)  do { if (!(TLS_FIRST_ARG(__VA_ARGS__))) if (::Tls::gAssertFailed(TLS_STR(TLS_FIRST_ARG(__VA_ARGS__)), TLS_MSG(__VA_ARGS__), __FILE__, (::Tls::uint)__LINE__)) TLS_BREAKPOINT; } while (false)
	#define TLS_IF_ASSERTS(...) __VA_ARGS__
#else
	#define TLS_ASSERT(...) ((void)0)
	#define TLS_IF_ASSERTS(...)
#endif

#define TLS_STR2(x) #x
#define TLS_STR(x) TLS_STR2(x)
#define TLS_FIRST_ARG_HELPER(a, ...) a
#define TLS_FIRST_ARG(...) TLS_FIRST_ARG_HELPER(__VA_ARGS__, 0)
#define TLS_MSG_HELPER(a, b, ...) b
#define TLS_MSG(...) TLS_MSG_HELPER(__VA_ARGS__, nullptr, nullptr)
