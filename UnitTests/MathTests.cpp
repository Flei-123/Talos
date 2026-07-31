// §18 S0 — Abnahme: SIMD-Pfad = skalarer Pfad bitgenau, 10^6 Zufalls-Mathoperationen
#include "TestFramework.h"
#include "../Tal/Math/Math.h"
#include "../Tal/Core/Hash.h"
#include "../Tal/Geometry/AABox.h"
#include <cmath>

using namespace Talos;

static Vec3 RandVec(CounterRNG &r) { return Vec3(r.NextFloat(-100.0f, 100.0f), r.NextFloat(-100.0f, 100.0f), r.NextFloat(-100.0f, 100.0f)); }
static bool BitEqual(float a, float b) { uint32 x, y; std::memcpy(&x,&a,4); std::memcpy(&y,&b,4); return x == y; }
static bool BitEqual(const Vec3 &a, const Vec3 &b) { return BitEqual(a.x,b.x) && BitEqual(a.y,b.y) && BitEqual(a.z,b.z); }

TEST_CASE("S0 Math", "eigene Trigonometrie gegen libm (nur Test, nicht Sim)")
{
	CounterRNG rng(12345);
	double max_sin = 0, max_cos = 0, max_atan2 = 0, max_exp = 0, max_log = 0;
	for (int i = 0; i < 200000; ++i)
	{
		float a = rng.NextFloat(-30.0f, 30.0f);
		float s, c; SinCos(a, s, c);
		max_sin = std::max(max_sin, std::fabs((double)s - std::sin((double)a)));
		max_cos = std::max(max_cos, std::fabs((double)c - std::cos((double)a)));
		float y = rng.NextFloat(-50.0f, 50.0f), x = rng.NextFloat(-50.0f, 50.0f);
		if (std::fabs(x) > 1e-6f)
			max_atan2 = std::max(max_atan2, std::fabs((double)ATan2(y, x) - std::atan2((double)y, (double)x)));
		float e = rng.NextFloat(-10.0f, 10.0f);
		double ref_e = std::exp((double)e);
		max_exp = std::max(max_exp, std::fabs((double)Exp(e) - ref_e) / ref_e);
		float l = rng.NextFloat(0.001f, 1000.0f);
		max_log = std::max(max_log, std::fabs((double)Log(l) - std::log((double)l)));
	}
	CHECK_MSG(max_sin < 1e-6, "Sin-Fehler");
	CHECK_MSG(max_cos < 1e-6, "Cos-Fehler");
	CHECK_MSG(max_atan2 < 1e-6, "ATan2-Fehler");
	CHECK_MSG(max_exp < 1e-6, "Exp-Relativfehler");
	CHECK_MSG(max_log < 1e-6, "Log-Fehler");
	std::printf("\n      sin=%.2e cos=%.2e atan2=%.2e exp(rel)=%.2e log=%.2e ", max_sin, max_cos, max_atan2, max_exp, max_log);
}

TEST_CASE("S0 Math", "SIMD-Pfad == skalarer Referenzpfad, bitgenau (10^6 Ops)")
{
	CounterRNG rng(777);
	int ops = 0;
	for (int i = 0; i < 200000; ++i)
	{
		Vec3 a = RandVec(rng), b = RandVec(rng);
		float s = rng.NextFloat(-10.0f, 10.0f);
		if (Abs(s) < 1e-3f) s = 1.0f;
		CHECK(BitEqual(a + b, ScalarRef::Add(a, b)));
		CHECK(BitEqual(a - b, ScalarRef::Sub(a, b)));
		CHECK(BitEqual(a * b, ScalarRef::Mul(a, b)));
		CHECK(BitEqual(a * s, ScalarRef::Scale(a, s)));
		CHECK(BitEqual(a / s, ScalarRef::Div(a, s)));
		CHECK(BitEqual(a.Dot(b), ScalarRef::Dot(a, b)));
		CHECK(BitEqual(a.Cross(b), ScalarRef::Cross(a, b)));
		ops += 7;
	}
	CHECK(ops >= 1000000);
}

TEST_CASE("S0 Math", "Quaternion: Rotation, Inverse, Achsen, Integration")
{
	CounterRNG rng(4242);
	for (int i = 0; i < 20000; ++i)
	{
		Vec3 axis = RandVec(rng).NormalizedOr(Vec3::sAxisY());
		float ang = rng.NextFloat(-3.0f, 3.0f);
		Quat q = Quat::sRotation(axis, ang);
		CHECK_NEAR(q.Length(), 1.0f, 1e-5);
		Vec3 v = RandVec(rng);
		Vec3 rv = q * v;
		CHECK_NEAR(rv.Length(), v.Length(), 1e-2 * Max(1.0f, v.Length()));
		Vec3 back = q.InverseRotate(rv);
		CHECK_NEAR((back - v).Length(), 0.0f, 1e-2 * Max(1.0f, v.Length()));
		// Matrix-Konsistenz
		Mat44 m = Mat44::sRotation(q);
		Vec3 mv = m.Multiply3x3(v);
		CHECK_NEAR((mv - rv).Length(), 0.0f, 1e-2 * Max(1.0f, v.Length()));
		Quat q2 = m.GetQuaternion();
		float d = Abs(q2.Dot(q));
		CHECK_NEAR(d, 1.0f, 1e-4);
	}
}

TEST_CASE("S0 Math", "Swing/Twist-Zerlegung rekonstruiert das Original")
{
	CounterRNG rng(99);
	for (int i = 0; i < 5000; ++i)
	{
		Vec3 axis = Vec3::sAxisX();
		Quat q = Quat::sRotation(RandVec(rng).NormalizedOr(Vec3::sAxisY()), rng.NextFloat(-2.0f, 2.0f));
		Quat sw, tw;
		q.DecomposeSwingTwist(axis, sw, tw);
		Quat rec = sw * tw;
		CHECK_NEAR(Abs(rec.Dot(q)), 1.0f, 1e-4);
		// Twist-Achse muss parallel zu axis sein
		Vec3 t(tw.x, tw.y, tw.z);
		CHECK_NEAR(t.Cross(axis).Length(), 0.0f, 1e-5);
	}
}

TEST_CASE("S0 Math", "Mat44: Inverse, Determinante, Transponierte")
{
	CounterRNG rng(31337);
	for (int i = 0; i < 20000; ++i)
	{
		Quat q = Quat::sRotation(RandVec(rng).NormalizedOr(Vec3::sAxisY()), rng.NextFloat(-3.0f, 3.0f));
		Vec3 t = RandVec(rng);
		Mat44 m = Mat44::sRotationTranslation(q, t);
		CHECK_NEAR(m.Determinant3x3(), 1.0f, 1e-3);
		Mat44 inv = m.InversedRotationTranslation();
		Vec3 v = RandVec(rng);
		Vec3 r = inv * (m * v);
		CHECK_NEAR((r - v).Length(), 0.0f, 1e-2 * Max(1.0f, v.Length()));
		Mat44 id = m * inv;
		CHECK_NEAR(id.GetTranslation().Length(), 0.0f, 1e-2);
	}
}

TEST_CASE("S0 Math", "AABox: Overlap, Raycast, Transform")
{
	AABox a(Vec3(-1,-1,-1), Vec3(1,1,1));
	CHECK(a.Contains(Vec3(0,0,0)));
	CHECK(!a.Contains(Vec3(2,0,0)));
	CHECK(a.Overlaps(AABox(Vec3(0.5f,0.5f,0.5f), Vec3(2,2,2))));
	CHECK(!a.Overlaps(AABox(Vec3(1.5f,0,0), Vec3(2,2,2))));
	float f = a.RayCast(Vec3(-5,0,0), Vec3(10,0,0));
	CHECK_NEAR(f, 0.4f, 1e-5);
	CHECK(a.RayCast(Vec3(-5,5,0), Vec3(10,0,0)) > 1e29f);
	CHECK_NEAR(a.GetVolume(), 8.0f, 1e-5);
	CHECK_NEAR(a.GetSurfaceArea(), 24.0f, 1e-5);
}

TEST_CASE("S0 Math", "Determinismus: State-Hash ueber 10^6 Operationen reproduzierbar")
{
	auto run = []() {
		CounterRNG rng(0xabcdef);
		uint64 h = cFNVOffsetBasis;
		Vec3 acc = Vec3::sZero();
		Quat q = Quat::sIdentity();
		for (int i = 0; i < 250000; ++i)
		{
			Vec3 v = RandVec(rng);
			acc = acc + v * 0.001f;
			q = q.IntegrateAngularVelocity(v * 0.0001f, 1.0f / 60.0f);
			if ((i & 1023) == 0) acc = acc * 0.5f;
			h = HashFloat(acc.x, h); h = HashFloat(acc.y, h); h = HashFloat(acc.z, h);
			h = HashFloat(q.x, h); h = HashFloat(q.w, h);
		}
		return h;
	};
	uint64 h1 = run(), h2 = run(), h3 = run();
	CHECK(h1 == h2);
	CHECK(h2 == h3);
	std::printf("\n      Hash = %016llx ", (unsigned long long)h1);
}
