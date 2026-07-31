// Tal/Math/Trig.h — eigene Trigonometrie (§5.1 Nr.2, §18 S0)
// libm ist im Sim-Pfad VERBOTEN: sin/cos/exp/atan2/pow sind in IEEE-754 nicht
// korrekt gerundet vorgeschrieben; glibc/MSVC/Apple liefern verschiedene ULPs.
// Alles hier ist Polynom-Approximation aus reinen +,-,*,/ und sqrt (IEEE-exakt).
#pragma once
#include "../Core/Core.h"

namespace Talos {

static constexpr float cPi        = 3.14159265358979323846f;
static constexpr float cFloatMax  = 3.402823466e+38f;   // FLT_MAX ohne <cfloat>
static constexpr float cTwoPi     = 6.28318530717958647692f;
static constexpr float cHalfPi    = 1.57079632679489661923f;
static constexpr float cQuarterPi = 0.78539816339744830962f;
static constexpr float cDegToRad  = 0.01745329251994329577f;
static constexpr float cRadToDeg  = 57.29577951308232087680f;

// IEEE-754 vorgeschrieben korrekt gerundet -> plattformgleich. Erlaubt.
TAL_INLINE float Sqrt(float x)  { return __builtin_sqrtf(x); }
TAL_INLINE double Sqrt(double x){ return __builtin_sqrt(x); }

TAL_INLINE float  Abs(float x)  { return x < 0.0f ? -x : x; }
TAL_INLINE double Abs(double x) { return x < 0.0 ? -x : x; }
TAL_INLINE int    Abs(int x)    { return x < 0 ? -x : x; }
template <typename T> TAL_INLINE T Min(T a, T b) { return a < b ? a : b; }
template <typename T> TAL_INLINE T Max(T a, T b) { return a > b ? a : b; }
template <typename T> TAL_INLINE T Clamp(T v, T lo, T hi) { return v < lo ? lo : (v > hi ? hi : v); }
template <typename T> TAL_INLINE T Square(T v) { return v * v; }
template <typename T> TAL_INLINE T Sign(T v) { return v < T(0) ? T(-1) : T(1); }
TAL_INLINE bool IsFinite(float x) { uint32 b; std::memcpy(&b, &x, 4); return (b & 0x7f800000u) != 0x7f800000u; }
TAL_INLINE bool IsNaN(float x)    { uint32 b; std::memcpy(&b, &x, 4); return (b & 0x7f800000u) == 0x7f800000u && (b & 0x007fffffu) != 0; }
TAL_INLINE float Floor(float x)   { float t = (float)(int64)x; return (t > x) ? t - 1.0f : t; }
TAL_INLINE float Ceil(float x)    { float t = (float)(int64)x; return (t < x) ? t + 1.0f : t; }
TAL_INLINE float Round(float x)   { return Floor(x + 0.5f); }
TAL_INLINE float Fmod(float x, float y) { return y == 0.0f ? 0.0f : x - y * (float)(int64)(x / y); }

// ---------------------------------------------------------------- sin/cos
// Range-Reduktion mit Cody-Waite in double, dann Taylor-Minimax auf [-pi/4, pi/4].
void SinCos(float inX, float &outSin, float &outCos);
float Sin(float x);
float Cos(float x);
float Tan(float x);

// ---------------------------------------------------------------- atan
float ATan(float x);
float ATan2(float y, float x);
float ASin(float x);
float ACos(float x);

// ---------------------------------------------------------------- exp/log/pow
float Exp(float x);
float Log(float x);
float Pow(float base, float exponent);

TAL_INLINE float DegToRad(float d) { return d * cDegToRad; }
TAL_INLINE float RadToDeg(float r) { return r * cRadToDeg; }

} // namespace Talos
