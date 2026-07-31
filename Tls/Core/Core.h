// TALOS — Physik-Subsystem von DAIDALOS. MIT-Lizenz.
// Tls/Core/Core.h — Konfiguration, Grundtypen, Makros. §15.4
#pragma once

#include <cstdint>
#include <cstddef>
#include <cstring>
#include <cmath>
#include <utility>

// ---------------------------------------------------------------- Version §15.1
#define TLS_VERSION_MAJOR 0
#define TLS_VERSION_MINOR 3
#define TLS_VERSION_PATCH 0
#define TLS_VERSION ((TLS_VERSION_MAJOR << 16) | (TLS_VERSION_MINOR << 8) | TLS_VERSION_PATCH)

// ---------------------------------------------------------------- Compile-Flags §15.4
// TLS_DOUBLE_PRECISION           -> tls_rvec3 = double  (§13.2, Z9)
// TLS_CROSS_PLATFORM_DETERMINISTIC -> ~8% Kosten (§5.2)
// TLS_OBJECT_LAYER_BITS          -> 16 oder 32
// TLS_ENABLE_ASSERTS             -> CHECKED-Build
// TLS_DEBUG_RENDERER             -> §12.1
// TLS_PROFILE                    -> §12.2
// TLS_ENABLE_DETERMINISM_LOG     -> §5.4

#ifndef TLS_OBJECT_LAYER_BITS
	#define TLS_OBJECT_LAYER_BITS 16
#endif

// ---------------------------------------------------------------- Plattform
#if defined(_MSC_VER)
	#define TLS_COMPILER_MSVC 1
	#define TLS_INLINE __forceinline
	#define TLS_NOINLINE __declspec(noinline)
#else
	#define TLS_INLINE inline __attribute__((always_inline))
	#define TLS_NOINLINE __attribute__((noinline))
#endif

#if defined(__x86_64__) || defined(_M_X64)
	#define TLS_CPU_X64 1
#elif defined(__aarch64__) || defined(_M_ARM64)
	#define TLS_CPU_ARM64 1
#else
	#error "TALOS: nur 64-bit Targets (§1.3 / §5.1 Nr.3)"
#endif

#if !defined(__LP64__) && !defined(_WIN64) && !defined(_M_X64) && !defined(__aarch64__)
	#error "TALOS: 32-bit gestrichen — x87-Spilling macht Determinismus unmoeglich (§5.1)"
#endif

// -ffast-math ist verboten (§5.1 Nr.4) — hart pruefen.
#if defined(__FAST_MATH__)
	#error "TALOS: -ffast-math/-Ofast zerstoert Determinismus (§5.1 Nr.4). Verboten."
#endif

#define TLS_UNUSED(x) (void)(x)
#define TLS_ALIGN(n) alignas(n)

namespace Tls {

using uint  = unsigned int;
using uint8 = std::uint8_t;
using uint16= std::uint16_t;
using uint32= std::uint32_t;
using uint64= std::uint64_t;
using int8  = std::int8_t;
using int16 = std::int16_t;
using int32 = std::int32_t;
using int64 = std::int64_t;

static constexpr uint32 cInvalidIndex = 0xffffffffu;

// ---------------------------------------------------------------- Result<T> §9.4
// "Result-Objekte, Validierungsschicht, nie Crash" (§0.1, §13.9)
enum class EError : uint32
{
	None = 0,
	InvalidArgument,
	OutOfMemory,
	DegenerateGeometry,
	NotConvex,
	TooManyPoints,
	IterationLimit,
	Unsupported,
	VersionMismatch,
	CorruptData,
	OutOfRange,
};

const char *ErrorString(EError inError);

template <typename T>
class Result
{
public:
	Result() = default;
	Result(const T &inValue) : mValue(inValue), mError(EError::None) {}
	Result(T &&inValue) : mValue(std::move(inValue)), mError(EError::None) {}

	static Result Fail(EError inError, const char *inMsg = nullptr)
	{
		Result r; r.mError = inError; r.mMessage = inMsg ? inMsg : ErrorString(inError); return r;
	}

	bool IsValid() const                    { return mError == EError::None; }
	explicit operator bool() const          { return IsValid(); }
	EError GetError() const                 { return mError; }
	const char *GetMessage() const          { return mMessage; }
	const T &Get() const                    { return mValue; }
	T &Get()                                { return mValue; }

private:
	T       mValue {};
	EError  mError = EError::None;
	const char *mMessage = "";
};

} // namespace Tls
