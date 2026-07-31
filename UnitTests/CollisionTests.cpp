// §18 S3/S6 — Narrowphase, Manifold, GJK/EPA/SAT
#include "TestFramework.h"
#include "../Tls/Collision/ContactManifold.h"
#include "../Tls/Collision/Shape/ConvexShapes.h"
#include "../Tls/Collision/Shape/ConvexHullShape.h"
#include "../TlsTools/ConvexHullBuilder.h"
#include "../Tls/Core/Hash.h"

using namespace Tls;

static Mat44 T(const Vec3 &p) { return Mat44::sTranslation(p); }
static Mat44 TR(const Vec3 &p, const Quat &q) { return Mat44::sRotationTranslation(q, p); }

TEST_CASE("S3 Narrowphase", "Sphere vs Sphere: Normale, Tiefe, ein Kontaktpunkt")
{
	SphereShape a(1.0f), b(1.0f);
	ContactManifold m;
	CHECK(CollideConvexVsConvex(a, T(Vec3::sZero()), Vec3::sOne(), b, T(Vec3(1.5f, 0, 0)), Vec3::sOne(), 0.0f, m));
	CHECK(m.mNumPoints == 1);
	CHECK_NEAR(m.mWorldSpaceNormal.x, 1.0f, 1e-4);
	CHECK_NEAR(m.mPenetrationDepth, 0.5f, 1e-3);
	// getrennt
	ContactManifold m2;
	CHECK(!CollideConvexVsConvex(a, T(Vec3::sZero()), Vec3::sOne(), b, T(Vec3(3.0f, 0, 0)), Vec3::sOne(), 0.0f, m2));
	// spekulativ innerhalb der Distanz
	ContactManifold m3;
	CHECK(CollideConvexVsConvex(a, T(Vec3::sZero()), Vec3::sOne(), b, T(Vec3(2.1f, 0, 0)), Vec3::sOne(), 0.2f, m3));
	CHECK_NEAR(m3.mPoints[0].mSeparation, 0.1f, 1e-3);
}

TEST_CASE("S3 Narrowphase", "Box auf Box: 4 Kontaktpunkte (Wuerfel kippelt nicht)")
{
	BoxShape ground(Vec3(5, 0.5f, 5), 0.05f);
	BoxShape box(Vec3(0.5f, 0.5f, 0.5f), 0.05f);
	ContactManifold m;
	bool hit = CollideConvexVsConvex(ground, T(Vec3(0, 0, 0)), Vec3::sOne(), box, T(Vec3(0, 0.99f, 0)), Vec3::sOne(), 0.02f, m);
	REQUIRE(hit);
	CHECK_MSG(m.mNumPoints == 4, "ein ruhender Wuerfel braucht 4 Punkte (§3.3)");
	CHECK_NEAR(m.mWorldSpaceNormal.y, 1.0f, 1e-3);
	for (uint i = 0; i < m.mNumPoints; ++i) CHECK_NEAR(m.mPoints[i].mSeparation, -0.01f, 0.02);
	// Feature-IDs muessen eindeutig sein (Warm Starting §3.3)
	for (uint i = 0; i < m.mNumPoints; ++i)
		for (uint j = i + 1; j < m.mNumPoints; ++j)
			CHECK(m.mPoints[i].mFeatureID != m.mPoints[j].mFeatureID);
}

TEST_CASE("S3 Narrowphase", "Box-Box Feature-IDs sind ueber Frames stabil")
{
	BoxShape ground(Vec3(5, 0.5f, 5), 0.05f);
	BoxShape box(Vec3(0.5f, 0.5f, 0.5f), 0.05f);
	uint32 ids[4] = { 0,0,0,0 };
	for (int frame = 0; frame < 10; ++frame)
	{
		ContactManifold m;
		float y = 0.99f - 0.0001f * frame;
		REQUIRE(CollideConvexVsConvex(ground, T(Vec3::sZero()), Vec3::sOne(), box, T(Vec3(0, y, 0)), Vec3::sOne(), 0.02f, m));
		REQUIRE(m.mNumPoints == 4);
		if (frame == 0) for (uint i = 0; i < 4; ++i) ids[i] = m.mPoints[i].mFeatureID;
		else for (uint i = 0; i < 4; ++i) CHECK(ids[i] == m.mPoints[i].mFeatureID);
	}
}

TEST_CASE("S3 Narrowphase", "Sphere vs Box: Kontaktpunkt auf der Oberflaeche")
{
	BoxShape box(Vec3(1, 1, 1), 0.05f);
	SphereShape s(0.5f);
	ContactManifold m;
	REQUIRE(CollideConvexVsConvex(box, T(Vec3::sZero()), Vec3::sOne(), s, T(Vec3(0, 1.4f, 0)), Vec3::sOne(), 0.0f, m));
	CHECK(m.mNumPoints == 1);
	CHECK_NEAR(m.mWorldSpaceNormal.y, 1.0f, 1e-3);
	CHECK_NEAR(m.mPenetrationDepth, 0.1f, 1e-2);
}

TEST_CASE("S3 Narrowphase", "Capsule vs Box: Kantenkontakt liefert 2 Punkte")
{
	BoxShape ground(Vec3(5, 0.5f, 5), 0.05f);
	CapsuleShape cap(1.0f, 0.25f);
	// Kapsel liegend (Achse entlang X) auf dem Boden
	Quat rot = Quat::sRotation(Vec3::sAxisZ(), cHalfPi);
	ContactManifold m;
	REQUIRE(CollideConvexVsConvex(ground, T(Vec3::sZero()), Vec3::sOne(), cap, TR(Vec3(0, 0.74f, 0), rot), Vec3::sOne(), 0.02f, m));
	CHECK_MSG(m.mNumPoints >= 2, "liegende Kapsel braucht 2 Kontaktpunkte");
	CHECK_NEAR(m.mWorldSpaceNormal.y, 1.0f, 1e-2);
}

TEST_CASE("S6 ConvexHull", "QuickHull: Wuerfelpunktwolke ergibt 8 Ecken und 6 Flaechen")
{
	std::vector<Vec3> pts;
	for (int i = 0; i < 8; ++i) pts.push_back(Vec3((i & 1) ? 1.0f : -1.0f, (i & 2) ? 1.0f : -1.0f, (i & 4) ? 1.0f : -1.0f));
	// Innenpunkte, die verworfen werden muessen
	CounterRNG rng(7);
	for (int i = 0; i < 200; ++i) pts.push_back(Vec3(rng.NextFloat(-0.5f, 0.5f), rng.NextFloat(-0.5f, 0.5f), rng.NextFloat(-0.5f, 0.5f)));
	auto r = ConvexHullShape::sCreate(pts, 0.0f, 1000.0f);
	REQUIRE(r.IsValid());
	Ref<ConvexHullShape> hull = r.Get();
	CHECK_MSG(hull->GetNumPoints() == 8, "Innenpunkte muessen verworfen werden");
	CHECK_MSG(hull->GetNumFaces() == 6, "koplanare Dreiecke muessen verschmolzen werden (§14.1)");
	CHECK_NEAR(hull->GetVolume(), 8.0f, 1e-3);
	MassProperties mp = hull->GetMassProperties();
	CHECK_NEAR(mp.mMass, 8000.0f, 1.0);
	// Referenz: Box 2x2x2, m=8000 -> I = m/12*(4+4) = 5333.33
	CHECK_NEAR(mp.mInertia(0,0), 8000.0f / 12.0f * 8.0f, 1e-5 * 5333.0);
	CHECK_NEAR(mp.mInertia(0,1), 0.0f, 1e-3);
}

TEST_CASE("S6 ConvexHull", "Hull vs Hull kollidiert wie Box vs Box")
{
	std::vector<Vec3> pts;
	for (int i = 0; i < 8; ++i) pts.push_back(Vec3((i & 1) ? 0.5f : -0.5f, (i & 2) ? 0.5f : -0.5f, (i & 4) ? 0.5f : -0.5f));
	auto r = ConvexHullShape::sCreate(pts);
	REQUIRE(r.IsValid());
	Ref<ConvexHullShape> h = r.Get();
	ContactManifold m;
	REQUIRE(CollideConvexVsConvex(*h, T(Vec3::sZero()), Vec3::sOne(), *h, T(Vec3(0, 0.9f, 0)), Vec3::sOne(), 0.01f, m));
	CHECK(m.mNumPoints == 4);
	CHECK_NEAR(m.mWorldSpaceNormal.y, 1.0f, 1e-3);
	CHECK_NEAR(m.mPenetrationDepth, 0.1f, 1e-3);
}

TEST_CASE("S6 ConvexHull", "Gauss-Map-Pruning eliminiert die Mehrheit der Edge-Paare (§3.2)")
{
	CounterRNG rng(11);
	std::vector<Vec3> pts;
	for (int i = 0; i < 32; ++i)
	{
		Vec3 v(rng.NextFloat(-1,1), rng.NextFloat(-1,1), rng.NextFloat(-1,1));
		pts.push_back(v.NormalizedOr(Vec3::sAxisY()));
	}
	auto r = ConvexHullShape::sCreate(pts);
	REQUIRE(r.IsValid());
	Ref<ConvexHullShape> h = r.Get();
	gSATStats = SATStats();
	ContactManifold m;
	CollideConvexVsConvex(*h, T(Vec3::sZero()), Vec3::sOne(), *h, T(Vec3(0, 1.5f, 0)), Vec3::sOne(), 0.05f, m);
	CHECK(gSATStats.mEdgePairsTotal > 1000);
	double ratio = (double)gSATStats.mEdgePairsTested / (double)gSATStats.mEdgePairsTotal;
	CHECK_MSG(ratio < 0.25, "Pruning muss die ueberwiegende Mehrheit eliminieren");
	std::printf("\n      Edge-Paare: %llu von %llu getestet (%.1f %%) ",
		(unsigned long long)gSATStats.mEdgePairsTested, (unsigned long long)gSATStats.mEdgePairsTotal, 100.0 * ratio);
}

TEST_CASE("S6 ConvexHull", "Fuzzing: degenerierte Punktwolken -> kein Crash, kein Haenger (Z7)")
{
	CounterRNG rng(1234);
	uint num_ok = 0, num_fail = 0;
	for (int i = 0; i < 20000; ++i)
	{
		std::vector<Vec3> pts;
		uint n = 1 + (rng.NextU32() % 24);
		uint mode = rng.NextU32() % 6;
		for (uint j = 0; j < n; ++j)
		{
			switch (mode)
			{
			case 0: pts.push_back(Vec3(rng.NextFloat(-1,1), rng.NextFloat(-1,1), rng.NextFloat(-1,1))); break;
			case 1: pts.push_back(Vec3(rng.NextFloat(-1,1), 0.0f, rng.NextFloat(-1,1))); break;      // koplanar
			case 2: pts.push_back(Vec3(rng.NextFloat(-1,1), 0.0f, 0.0f)); break;                     // kollinear
			case 3: pts.push_back(Vec3(1.0f, 2.0f, 3.0f)); break;                                    // identisch
			case 4: pts.push_back(Vec3(rng.NextFloat(-1e-7f,1e-7f), rng.NextFloat(-1e-7f,1e-7f), rng.NextFloat(-1e-7f,1e-7f))); break;
			default: pts.push_back(Vec3(rng.NextFloat(-1e6f,1e6f), rng.NextFloat(-1e6f,1e6f), rng.NextFloat(-1e6f,1e6f))); break;
			}
		}
		auto r = ConvexHullBuilder::Build(pts, 1.0e-3f);
		if (r.IsValid()) ++num_ok; else ++num_fail;
	}
	CHECK(num_ok + num_fail == 20000);
	std::printf("\n      %u Hulls gebaut, %u sauber abgelehnt ", num_ok, num_fail);
}

TEST_CASE("S6 GJK", "GJK-Distanz gegen analytische Referenz (Kugel/Kugel)")
{
	CounterRNG rng(99);
	SphereShape a(0.7f), b(1.3f);
	for (int i = 0; i < 2000; ++i)
	{
		Vec3 p(rng.NextFloat(-10,10), rng.NextFloat(-10,10), rng.NextFloat(-10,10));
		float d = p.Length() - 2.0f;
		ContactManifold m;
		bool hit = CollideConvexVsConvex(a, T(Vec3::sZero()), Vec3::sOne(), b, T(p), Vec3::sOne(), 100.0f, m);
		REQUIRE(hit);
		CHECK_NEAR(m.mPoints[0].mSeparation, d, 1e-3 * Max(1.0f, Abs(d)));
	}
}

TEST_CASE("S6 GJK", "Cylinder vs Box: EPA-Pfad liefert plausible Tiefe")
{
	CylinderShape cyl(0.5f, 0.5f, 0.05f);
	BoxShape box(Vec3(2, 0.5f, 2), 0.05f);
	ContactManifold m;
	REQUIRE(CollideConvexVsConvex(box, T(Vec3::sZero()), Vec3::sOne(), cyl, T(Vec3(0, 0.9f, 0)), Vec3::sOne(), 0.02f, m));
	CHECK_NEAR(m.mWorldSpaceNormal.y, 1.0f, 1e-2);
	CHECK_NEAR(m.mPenetrationDepth, 0.1f, 0.02);
	CHECK_MSG(m.mNumPoints >= 3, "Zylinder auf ebener Flaeche braucht mehrere Punkte");
}

TEST_CASE("S6 Masse", "Massenberechnung gegen analytische Referenz auf 1e-5 (§18 S10)")
{
	// Kugel
	SphereShape s(1.5f, 2000.0f);
	MassProperties sm = s.GetMassProperties();
	float ref_m = (4.0f/3.0f) * cPi * 1.5f * 1.5f * 1.5f * 2000.0f;
	CHECK_NEAR(sm.mMass, ref_m, 1e-5 * ref_m);
	CHECK_NEAR(sm.mInertia(0,0), 0.4f * ref_m * 1.5f * 1.5f, 1e-5 * 0.4f * ref_m * 2.25f);
	// Zylinder gegen tessellierten TaperedCylinder mit gleichen Radien
	CylinderShape c(1.0f, 0.5f, 0.0f, 1000.0f);
	TaperedCylinderShape tc(1.0f, 0.5f, 0.5f, 0.0f, 1000.0f);
	MassProperties cm = c.GetMassProperties(), tcm = tc.GetMassProperties();
	CHECK_NEAR(tcm.mMass, cm.mMass, 0.02 * cm.mMass);
	CHECK_NEAR(tcm.mInertia(1,1), cm.mInertia(1,1), 0.03 * cm.mInertia(1,1));
	// Kapsel-Volumen
	CapsuleShape cap(1.0f, 0.5f);
	CHECK_NEAR(cap.GetVolume(), cPi * 0.25f * (2.0f + (4.0f/3.0f) * 0.5f), 1e-5);
}
