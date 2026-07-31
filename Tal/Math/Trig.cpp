#include "Trig.h"

namespace Talos {

// Cody-Waite Aufspaltung von pi/2 in drei double-Teile -> exakte Range-Reduktion
static const double cPiOver2_1 = 1.57079632673412561417e+00;
static const double cPiOver2_2 = 6.07710050650619224932e-11;
static const double cPiOver2_3 = 2.02226624879595063154e-21;


// Saubere, explizite Implementierung (kein Horner-Ratespiel):
static TAL_INLINE double SinPoly(double r)
{
	const double s1 = -1.66666666666666666667e-01; // -1/3!
	const double s2 =  8.33333333333333333333e-03; //  1/5!
	const double s3 = -1.98412698412698412698e-04; // -1/7!
	const double s4 =  2.75573192239858906526e-06; //  1/9!
	const double s5 = -2.50521083854417187751e-08; // -1/11!
	double r2 = r * r;
	double r3 = r2 * r;
	double p = s5;
	p = p * r2; p = p + s4;
	p = p * r2; p = p + s3;
	p = p * r2; p = p + s2;
	p = p * r2; p = p + s1;
	return r + r3 * p;
}
static TAL_INLINE double CosPoly(double r)
{
	const double c1 = -5.00000000000000000000e-01; // -1/2!
	const double c2 =  4.16666666666666666667e-02; //  1/4!
	const double c3 = -1.38888888888888888889e-03; // -1/6!
	const double c4 =  2.48015873015873015873e-05; //  1/8!
	const double c5 = -2.75573192239858906526e-07; // -1/10!
	double r2 = r * r;
	double p = c5;
	p = p * r2; p = p + c4;
	p = p * r2; p = p + c3;
	p = p * r2; p = p + c2;
	p = p * r2; p = p + c1;
	return 1.0 + r2 * p;
}

void SinCos(float inX, float &outSin, float &outCos)
{
	double x = (double)inX;
	if (!IsFinite(inX)) { outSin = 0.0f; outCos = 1.0f; return; }
	// k = round(x / (pi/2))
	double fk = x * 0.63661977236758134308 /* 2/pi */;
	fk = (fk >= 0.0) ? (double)(int64)(fk + 0.5) : (double)(int64)(fk - 0.5);
	double r = x;
	r = r - fk * cPiOver2_1;
	r = r - fk * cPiOver2_2;
	r = r - fk * cPiOver2_3;
	int64 k = (int64)fk;
	uint32 q = (uint32)(((uint64)(k & 3)) & 3u);
	double s = SinPoly(r), c = CosPoly(r);
	switch (q)
	{
	case 0: outSin = (float)s;  outCos = (float)c;  break;
	case 1: outSin = (float)c;  outCos = (float)-s; break;
	case 2: outSin = (float)-s; outCos = (float)-c; break;
	default:outSin = (float)-c; outCos = (float)s;  break;
	}
}
float Sin(float x) { float s, c; SinCos(x, s, c); return s; }
float Cos(float x) { float s, c; SinCos(x, s, c); return c; }
float Tan(float x)
{
	float s, c; SinCos(x, s, c);
	if (c == 0.0f) return s >= 0.0f ? 3.402823466e+38f : -3.402823466e+38f;
	return s / c;
}

// ---------------------------------------------------------------- atan
// Reduktion: |x|>1 -> pi/2 - atan(1/x); dann |x|>tan(pi/12) -> pi/6 + atan((x*sqrt3-1)/(sqrt3+x))
static TAL_INLINE double ATanPoly(double t)
{
	// |t| <= tan(pi/12) = 0.26794919; Taylor bis t^13
	double t2 = t * t;
	const double a1 = -3.33333333333333333333e-01;
	const double a2 =  2.00000000000000000000e-01;
	const double a3 = -1.42857142857142857143e-01;
	const double a4 =  1.11111111111111111111e-01;
	const double a5 = -9.09090909090909090909e-02;
	const double a6 =  7.69230769230769230769e-02;
	double p = a6;
	p = p * t2; p = p + a5;
	p = p * t2; p = p + a4;
	p = p * t2; p = p + a3;
	p = p * t2; p = p + a2;
	p = p * t2; p = p + a1;
	return t + t * t2 * p;
}
float ATan(float inX)
{
	if (!IsFinite(inX)) return inX > 0.0f ? cHalfPi : -cHalfPi;
	double x = (double)inX;
	double sign = 1.0;
	if (x < 0.0) { x = -x; sign = -1.0; }
	bool inv = false;
	if (x > 1.0) { x = 1.0 / x; inv = true; }
	const double sqrt3 = 1.73205080756887729353;
	const double pi6 = 0.52359877559829887308;
	const double pi2 = 1.57079632679489661923;
	double add = 0.0;
	if (x > 0.26794919243112270647)
	{
		double num = x * sqrt3 - 1.0;
		double den = sqrt3 + x;
		x = num / den;
		add = pi6;
	}
	double r = ATanPoly(x) + add;
	if (inv) r = pi2 - r;
	return (float)(sign * r);
}
float ATan2(float y, float x)
{
	if (x == 0.0f)
	{
		if (y > 0.0f) return cHalfPi;
		if (y < 0.0f) return -cHalfPi;
		return 0.0f;
	}
	float a = ATan(y / x);
	if (x > 0.0f) return a;
	return (y >= 0.0f) ? a + cPi : a - cPi;
}
float ASin(float x)
{
	x = Clamp(x, -1.0f, 1.0f);
	float c = Sqrt(1.0f - x * x);
	return ATan2(x, c);
}
float ACos(float x)
{
	x = Clamp(x, -1.0f, 1.0f);
	float s = Sqrt(1.0f - x * x);
	return ATan2(s, x);
}

// ---------------------------------------------------------------- exp/log
float Exp(float inX)
{
	if (inX > 88.0f)  return 3.402823466e+38f;
	if (inX < -88.0f) return 0.0f;
	double x = (double)inX;
	const double log2e = 1.44269504088896340736;
	double fk = x * log2e;
	fk = (fk >= 0.0) ? (double)(int64)(fk + 0.5) : (double)(int64)(fk - 0.5);
	const double ln2_hi = 6.93147180369123816490e-01;
	const double ln2_lo = 1.90821492927058770002e-10;
	double r = x - fk * ln2_hi;
	r = r - fk * ln2_lo;
	// exp(r), |r| <= 0.35
	double p = 1.0;
	double term = 1.0;
	for (int i = 1; i <= 9; ++i) { term = term * r / (double)i; p = p + term; }
	int64 k = (int64)fk;
	// 2^k per Exponenten-Bitmuster
	uint64 bits = (uint64)(1023 + k) << 52;
	double two_k; std::memcpy(&two_k, &bits, 8);
	return (float)(p * two_k);
}
float Log(float inX)
{
	if (inX <= 0.0f) return inX == 0.0f ? -3.402823466e+38f : 0.0f / 0.0f;
	uint32 b; std::memcpy(&b, &inX, 4);
	int e = (int)((b >> 23) & 0xff) - 127;
	b = (b & 0x007fffffu) | 0x3f800000u;      // Mantisse in [1,2)
	float m; std::memcpy(&m, &b, 4);
	if (m > 1.41421356f) { m = m * 0.5f; e += 1; }
	double t = ((double)m - 1.0) / ((double)m + 1.0);
	double t2 = t * t;
	double s = 0.0;
	// ln(m) = 2*(t + t^3/3 + t^5/5 + ...)
	double tp = t;
	for (int i = 0; i < 8; ++i) { s = s + tp / (double)(2 * i + 1); tp = tp * t2; }
	const double ln2 = 0.69314718055994530942;
	return (float)(2.0 * s + (double)e * ln2);
}
float Pow(float base, float exponent)
{
	if (base <= 0.0f) return 0.0f;
	return Exp(exponent * Log(base));
}

} // namespace Talos
