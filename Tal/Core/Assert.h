// Tal/Core/Assert.h — Assert-Hook (§15.3, CHECKED-Build)
#pragma once
#include "Core.h"

namespace Talos {

// Rueckgabe true => Debugger-Break ausloesen
using AssertFailedFunction = bool (*)(const char *inExpression, const char *inMessage, const char *inFile, uint inLine);
extern AssertFailedFunction gAssertFailed;

// Error-Callback (§18 S25) — nie Crash, sondern Meldung
using ErrorFunction = void (*)(EError inError, const char *inMessage);
extern ErrorFunction gErrorCallback;
void ReportError(EError inError, const char *inMessage);

} // namespace Talos

#ifdef TAL_ENABLE_ASSERTS
	#define TAL_BREAKPOINT __builtin_trap()
	#define TAL_ASSERT(...)  do { if (!(TAL_FIRST_ARG(__VA_ARGS__))) if (::Talos::gAssertFailed(TAL_STR(TAL_FIRST_ARG(__VA_ARGS__)), TAL_MSG(__VA_ARGS__), __FILE__, (::Talos::uint)__LINE__)) TAL_BREAKPOINT; } while (false)
	#define TAL_IF_ASSERTS(...) __VA_ARGS__
#else
	#define TAL_ASSERT(...) ((void)0)
	#define TAL_IF_ASSERTS(...)
#endif

#define TAL_STR2(x) #x
#define TAL_STR(x) TAL_STR2(x)
#define TAL_FIRST_ARG_HELPER(a, ...) a
#define TAL_FIRST_ARG(...) TAL_FIRST_ARG_HELPER(__VA_ARGS__, 0)
#define TAL_MSG_HELPER(a, b, ...) b
#define TAL_MSG(...) TAL_MSG_HELPER(__VA_ARGS__, nullptr, nullptr)
