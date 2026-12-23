// TALOS — Physik-Subsystem von DAIDALOS. MIT-Lizenz.
// Tal/Core/Core.h — Konfiguration, Grundtypen, Makros. §15.4
#pragma once

#include <cstdint>
#include <cstddef>
#include <cstring>
#include <cmath>
#include <utility>

// ---------------------------------------------------------------- Version §15.1
// INTERNE Version des Kerns (Asset-Format, Serialisierung). Die OEFFENTLICHE
// Version steht in TalC/talos.h als TAL_VERSION_* — sie ist die ABI-Zusage an
// Anwender. Beide gleich zu benennen war eine Falle: der Praeprozessor nahm
// stillschweigend die zuerst gesehene Definition.
#define TAL_ENGINE_VERSION_MAJOR 0
#define TAL_ENGINE_VERSION_MINOR 3
#define TAL_ENGINE_VERSION_PATCH 0
#define TAL_ENGINE_VERSION ((TAL_ENGINE_VERSION_MAJOR << 16) | (TAL_ENGINE_VERSION_MINOR << 8) | TAL_ENGINE_VERSION_PATCH)

// ---------------------------------------------------------------- Compile-Flags §15.4
// TAL_DOUBLE_PRECISION           -> tal_rvec3 = double  (§13.2, Z9)
// TAL_CROSS_PLATFORM_DETERMINISTIC -> ~8% Kosten (§5.2)
// TAL_OBJECT_LAYER_BITS          -> 16 oder 32
// TAL_ENABLE_ASSERTS             -> CHECKED-Build
// TAL_DEBUG_RENDERER             -> §12.1
// TAL_PROFILE                    -> §12.2
// TAL_ENABLE_DETERMINISM_LOG     -> §5.4

#ifndef TAL_OBJECT_LAYER_BITS
	#define TAL_OBJECT_LAYER_BITS 16
#endif

// ---------------------------------------------------------------- Plattform
#if defined(_MSC_VER)
	#define TAL_COMPILER_MSVC 1
	#define TAL_INLINE __forceinline
	#define TAL_NOINLINE __declspec(noinline)
#else
	#define TAL_INLINE inline __attribute__((always_inline))
	#define TAL_NOINLINE __attribute__((noinline))
#endif

#if defined(__x86_64__) || defined(_M_X64)
	#define TAL_CPU_X64 1
#elif defined(__aarch64__) || defined(_M_ARM64)
	#define TAL_CPU_ARM64 1
#elif defined(__wasm__)
	// Scalar math path. WebAssembly floats are strict IEEE single/double with no
	// extended precision, so the reason for refusing 32-bit x86 does not apply.
	#define TAL_CPU_WASM 1
#else
	#error "TALOS: nur 64-bit Targets (§1.3 / §5.1 Nr.3)"
#endif

#if !defined(__LP64__) && !defined(_WIN64) && !defined(_M_X64) && !defined(__aarch64__) && !defined(__wasm__)
	#error "TALOS: 32-bit gestrichen — x87-Spilling macht Determinismus unmoeglich (§5.1)"
#endif

// -ffast-math ist verboten (§5.1 Nr.4) — hart pruefen.
#if defined(__FAST_MATH__)
	#error "TALOS: -ffast-math/-Ofast zerstoert Determinismus (§5.1 Nr.4). Verboten."
#endif

#define TAL_UNUSED(x) (void)(x)
#define TAL_ALIGN(n) alignas(n)

namespace Talos {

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

// ---------------------------------------------------------------- Error-Callback §13.9
// Drei Kategorien, weil die Anwendung sie unterschiedlich behandeln WILL:
// ein ungueltiger Parameter ist ein Programmierfehler (im CHECKED-Build ein
// Abbruch wert), eine Performance-Warnung dagegen nur ein Hinweis. Ein
// gemeinsamer "Log-Kanal" zwingt jeden Anwender, den Text zu parsen.
enum class EErrorCategory : uint8
{
	InvalidParameter,      // Aufrufer hat Unsinn uebergeben -> Aufruf wirkungslos
	DebugWarning,          // etwas ist verdaechtig, die Simulation laeuft weiter
	PerformanceWarning,    // teuer, aber korrekt
};

const char *ErrorCategoryString(EErrorCategory inCategory);

using ErrorCallback = void (*)(EErrorCategory inCategory, const char *inMessage, void *inUser);
void SetErrorCallback(ErrorCallback inCallback, void *inUser);
ErrorCallback GetErrorCallback();
// printf-artig. Ohne gesetzten Callback passiert NICHTS (keine stderr-Flut in
// einem Spiel), ausser im CHECKED-Build — dort landet es auf stderr.
void ReportError(EErrorCategory inCategory, const char *inFormat, ...);
// Zaehler je Kategorie, damit Tests und CI messen koennen statt zu raten.
uint32 GetErrorCount(EErrorCategory inCategory);
void   ResetErrorCounts();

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

} // namespace Talos
