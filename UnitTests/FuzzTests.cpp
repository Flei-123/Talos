// UnitTests/FuzzTests.cpp — Regressionstests zu dem, was das Fuzzing in S15
// gefunden hat (Samples/Fuzz.cpp ist der vollstaendige Fuzzer, hier stehen die
// eingefrorenen Faelle plus ein kurzer Fuzz-Lauf, der in die CI passt).
#include "TestWorld.h"
#include "../Tal/Physics/Constraints/BasicConstraints.h"
#include "../Tal/Collision/Shape/ConvexHullShape.h"
#include "../Tal/Collision/Shape/CompoundShape.h"
#include "../Tal/Collision/Shape/DecoratedShape.h"

// ---------------------------------------------------------------------------
// A22: Zwischen den Substeps wurden die Ankerpunkte eines Gelenks nachgezogen,
// die effektive Massenmatrix aber nicht — der Impuls wurde mit NEUEN Hebelarmen
// aufgebracht und mit der ALTEN Masse skaliert. Ergebnis: Divergenz.
// Minimalfall aus der Fuzz-Minimierung: zwei Koerper, EIN Point-Gelenk, kein
// Boden, keine Kontakte, transversale Anfangsgeschwindigkeit.
TEST_CASE("S15 Fuzz", "Gelenk mit grossem Hebelarm divergiert nicht (A22)")
{
	for (float dist : { 1.5f, 4.0f, 8.0f, 20.0f })
	{
		World w(16);
		w.mSystem.GetPhysicsSettings().mAllowSleeping = false;
		BodyID a = w.AddBox(Vec3(0.5f, 0.5f, 0.5f), RVec3(-dist * 0.5f, 10, 0));
		BodyID b = w.AddBox(Vec3(0.5f, 0.5f, 0.5f), RVec3(dist * 0.5f, 10, 0));
		Body *ba = w.mSystem.TryGetBody(a), *bb = w.mSystem.TryGetBody(b);
		REQUIRE(ba != nullptr && bb != nullptr);
		ba->SetLinearVelocity(Vec3(0.0f, 190.0f, 0.0f));      // QUER zur Verbindungslinie

		PointConstraintSettings ps;
		ps.mSpace = EConstraintSpace::WorldSpace;
		ps.mPoint1 = ps.mPoint2 = (ba->GetPosition() + bb->GetPosition()) * 0.5f;
		w.mSystem.AddConstraint(new PointConstraint(*ba, *bb, ps));

		float max_v = 0.0f;
		for (uint t = 0; t < 120; ++t)
		{
			w.Step(1);
			max_v = Max(max_v, Max(ba->GetLinearVelocity().Length(), bb->GetLinearVelocity().Length()));
		}
		float end_dist = (ba->GetPosition() - bb->GetPosition()).Length();
		// Vor dem Fix: max|v| bis 1,6e11 und Endabstand ueber 4 Millionen Meter.
		CHECK_MSG(max_v < 600.0f, "Gelenk divergiert");
		CHECK_NEAR(end_dist, dist, 0.05f);
		CHECK(ba->GetPosition().IsFiniteV() && bb->GetPosition().IsFiniteV());
	}
}

// ---------------------------------------------------------------------------
// A23: ClampVelocities() lief nur in Schritt (a) jedes Substeps, also VOR dem
// Solver. Alles, was Solver, Positions-Pass und Restitution danach eintrugen,
// ging ungebremst in die Integration — gemessen bis 18.000 rad/s.
TEST_CASE("S15 Fuzz", "Geschwindigkeits-Clamp gilt am Tick-Ende (A23)")
{
	World w(256);
	w.AddGround();
	PhysicsSettings &st = w.mSystem.GetPhysicsSettings();
	st.mAllowSleeping = false;
	CounterRNG rng(0x15c1a3);
	std::vector<BodyID> ids;
	for (int i = 0; i < 60; ++i)
	{
		BodyCreationSettings b(new BoxShape(Vec3(0.2f, 0.2f, 0.2f)),
			RVec3(rng.NextFloat(-3, 3), 1.0f + i * 0.35f, rng.NextFloat(-3, 3)),
			Quat::sRotation(Vec3(rng.NextFloat(-1,1), rng.NextFloat(-1,1), rng.NextFloat(-1,1)).NormalizedOr(Vec3::sAxisY()),
			                rng.NextFloat(-3.1f, 3.1f)),
			EMotionType::Dynamic, LAYER_MOVING);
		b.mRestitution = 0.95f;
		b.mFriction = 1.2f;
		b.mLinearDamping = 0.0f; b.mAngularDamping = 0.0f;
		b.mAllowSleeping = false;
		b.mLinearVelocity = Vec3(rng.NextFloat(-60, 60), rng.NextFloat(-120, 0), rng.NextFloat(-60, 60));
		b.mAngularVelocity = Vec3(rng.NextFloat(-30, 30), rng.NextFloat(-30, 30), rng.NextFloat(-30, 30));
		ids.push_back(w.mSystem.CreateAndAddBody(b));
	}
	for (uint t = 0; t < 180; ++t)
	{
		w.Step(1);
		for (BodyID id : ids)
		{
			const Body *b = w.mSystem.TryGetBody(id);
			if (b == nullptr || b->GetMotionProperties() == nullptr) continue;
			const MotionProperties *mp = b->GetMotionProperties();
			CHECK(b->GetLinearVelocity().Length() <= mp->mMaxLinearVelocity * 1.01f);
			CHECK(b->GetAngularVelocity().Length() <= mp->mMaxAngularVelocity * 1.01f);
		}
	}
}

// ---------------------------------------------------------------------------
// Kurzer Fuzz-Lauf fuer die CI. Der vollstaendige Fuzzer (Samples/Fuzz.cpp) hat
// Minimierung und Dump und laeuft mit Hunderten Seeds; hier geht es nur darum,
// dass eine Handvoll Zufallsszenen keine Invariante bricht.
TEST_CASE("S15 Fuzz", "12 Zufallsszenen: endlich, normalisiert, geclampt, deterministisch")
{
	auto run = [](uint64 seed, uint ticks, uint64 &out_hash) -> const char *
	{
		CounterRNG rng(0x9e3779b97f4a7c15ull ^ (seed * 0xff51afd7ed558ccdull));
		auto f = [&](float lo, float hi) { return rng.NextFloat(lo, hi); };
		auto dir = [&]() {
			float z = f(-1, 1), a = f(0, 2.0f * cPi), r = Sqrt(Max(0.0f, 1.0f - z * z));
			return Vec3(r * Cos(a), r * Sin(a), z);
		};

		World w(256);
		PhysicsSettings &st = w.mSystem.GetPhysicsSettings();
		st.mNumSubSteps = 1 + (rng.NextU32() % 8);
		st.mAllowSleeping = f(0, 1) < 0.5f;
		st.mContactHertz = f(20.0f, 90.0f);
		w.AddGround(f(0.0f, 1.2f));

		std::vector<BodyID> ids;
		for (uint i = 0; i < 24; ++i)
		{
			Ref<Shape> shape;
			switch (rng.NextU32() % 6)
			{
			case 0: shape = new SphereShape(f(0.1f, 1.0f)); break;
			case 1: shape = new BoxShape(Vec3(f(0.1f, 1.0f), f(0.1f, 1.0f), f(0.1f, 1.0f))); break;
			case 2: shape = new CapsuleShape(f(0.1f, 0.8f), f(0.1f, 0.4f)); break;
			case 3: shape = new CylinderShape(f(0.1f, 0.8f), f(0.1f, 0.6f)); break;
			case 4:
			{
				std::vector<Vec3> pts;
				for (uint k = 0; k < 10; ++k) pts.push_back(dir() * f(0.1f, 0.7f));
				Result<Ref<ConvexHullShape>> res = ConvexHullShape::sCreate(pts);
				shape = res.IsValid() ? Ref<Shape>(res.Get().GetPtr()) : Ref<Shape>(new SphereShape(0.3f));
				break;
			}
			default:
			{
				std::vector<CompoundShape::SubShape> subs;
				for (uint k = 0; k < 2; ++k)
				{
					CompoundShape::SubShape sub;
					sub.mShape = new BoxShape(Vec3(f(0.1f, 0.5f), f(0.1f, 0.5f), f(0.1f, 0.5f)));
					sub.mPosition = dir() * f(0.0f, 0.8f);
					sub.mRotation = Quat::sRotation(dir(), f(-cPi, cPi));
					subs.push_back(sub);
				}
				Result<Ref<StaticCompoundShape>> res = StaticCompoundShape::sCreate(subs);
				shape = res.IsValid() ? Ref<Shape>(res.Get().GetPtr()) : Ref<Shape>(new BoxShape(Vec3(0.3f, 0.3f, 0.3f)));
				break;
			}
			}
			// Gitterplatzierung: ueberlappende Startlagen waeren ungueltige Eingabe.
			BodyCreationSettings b(shape,
				RVec3(((float)(i % 5) - 2.0f) * 4.0f, 2.0f + (float)(i / 5) * 4.0f, ((float)(i % 3) - 1.0f) * 4.0f),
				Quat::sRotation(dir(), f(-cPi, cPi)), EMotionType::Dynamic, LAYER_MOVING);
			b.mFriction = f(0.0f, 1.2f);
			b.mRestitution = f(0.0f, 0.95f);
			b.mLinearVelocity = dir() * f(0.0f, 40.0f);
			b.mAngularVelocity = dir() * f(0.0f, 20.0f);
			b.mApplyGyroscopicForce = f(0, 1) < 0.3f;
			ids.push_back(w.mSystem.CreateAndAddBody(b));
		}
		// Ein paar Gelenke zwischen benachbarten Koerpern
		for (uint i = 0; i + 1 < ids.size(); i += 6)
		{
			Body *ba = w.mSystem.TryGetBody(ids[i]), *bb = w.mSystem.TryGetBody(ids[i + 1]);
			if (ba == nullptr || bb == nullptr) continue;
			PointConstraintSettings ps;
			ps.mSpace = EConstraintSpace::WorldSpace;
			ps.mPoint1 = ps.mPoint2 = (ba->GetPosition() + bb->GetPosition()) * 0.5f;
			w.mSystem.AddConstraint(new PointConstraint(*ba, *bb, ps));
		}

		for (uint t = 0; t < ticks; ++t)
		{
			w.Step(1);
			for (BodyID id : ids)
			{
				const Body *b = w.mSystem.TryGetBody(id);
				if (b == nullptr) continue;
				const RVec3 &p = b->GetPosition();
				if (!IsFinite((float)p.x) || !IsFinite((float)p.y) || !IsFinite((float)p.z)) return "Position nicht endlich";
				if (Abs((float)p.x) > 1.0e5f || Abs((float)p.y) > 1.0e5f || Abs((float)p.z) > 1.0e5f) return "aus der Sandbox geflogen";
				if (Abs(b->GetRotation().LengthSq() - 1.0f) > 1.0e-3f) return "Rotation nicht normalisiert";
				const MotionProperties *mp = b->GetMotionProperties();
				if (mp == nullptr) continue;
				if (!b->GetLinearVelocity().IsFiniteV() || !b->GetAngularVelocity().IsFiniteV()) return "Geschwindigkeit nicht endlich";
				if (b->GetLinearVelocity().Length() > mp->mMaxLinearVelocity * 1.01f) return "linearer Clamp verletzt";
				if (b->GetAngularVelocity().Length() > mp->mMaxAngularVelocity * 1.01f) return "Winkel-Clamp verletzt";
				if (!IsFinite(mp->mInvMass) || mp->mInvMass < 0.0f) return "inverse Masse ungueltig";
			}
		}
		out_hash = w.mSystem.GetStateHash();
		return nullptr;
	};

	for (uint64 seed = 0; seed < 12; ++seed)
	{
		uint64 h1 = 0, h2 = 0;
		const char *err = run(seed, 90, h1);
		CHECK_MSG(err == nullptr, err != nullptr ? err : "");
		if (err != nullptr) continue;
		run(seed, 90, h2);
		CHECK_MSG(h1 == h2, "Z1: derselbe Seed liefert zwei verschiedene State-Hashes");
	}
}

// ---------------------------------------------------------------------------
// A30: Ein Koerperpaar mit MEHREREN Manifolds (Compound gegen Compound) darf
// nicht im Jacobi-Modus geloest werden — die Ueberschaetzung summiert sich ueber
// die Manifolds und der Stapel faellt auseinander.
TEST_CASE("S17 Kollision", "Compound-Stapel steht wie ein Box-Stapel (A30)")
{
	for (int variant = 0; variant < 2; ++variant)
	{
		World w(64);
		w.AddGround();
		std::vector<BodyID> ids;
		for (int i = 0; i < 5; ++i)
		{
			Ref<Shape> shape;
			if (variant == 0)
				shape = new BoxShape(Vec3(0.7f, 0.15f, 0.5f));
			else
			{
				std::vector<CompoundShape::SubShape> subs(2);
				subs[0].mShape = new BoxShape(Vec3(0.3f, 0.15f, 0.5f));
				subs[0].mPosition = Vec3(-0.4f, 0, 0);
				subs[1].mShape = new BoxShape(Vec3(0.3f, 0.15f, 0.5f));
				subs[1].mPosition = Vec3(0.4f, 0, 0);
				Result<Ref<StaticCompoundShape>> r = StaticCompoundShape::sCreate(subs);
				REQUIRE(r.IsValid());
				shape = Ref<Shape>(r.Get().GetPtr());
			}
			BodyCreationSettings s(shape.GetPtr(), RVec3(0, 0.15f + i * 0.32f, 0), Quat::sIdentity(),
			                       EMotionType::Dynamic, LAYER_MOVING);
			s.mFriction = 0.6f;
			ids.push_back(w.mSystem.CreateAndAddBody(s));
		}
		w.Step(300);
		// Vor dem Fix: Compound-Variante endete auf 0.151/0.452/0.151/0.451/0.752
		float top = (float)w.mSystem.TryGetBody(ids[4])->GetPosition().y;
		CHECK_MSG(top > 1.25f, variant == 0 ? "Box-Stapel eingestuerzt" : "Compound-Stapel eingestuerzt (A30)");
		for (uint i = 1; i < ids.size(); ++i)
		{
			float lower = (float)w.mSystem.TryGetBody(ids[i - 1])->GetPosition().y;
			float upper = (float)w.mSystem.TryGetBody(ids[i])->GetPosition().y;
			CHECK(upper - lower > 0.25f);
		}
	}
}

// ---------------------------------------------------------------------------
// A31: Der Kontakt-Cache muss die LOKALE LAGE jedes Punktes mitspeichern, sonst
// scheitert nach dem Restore die geometrische Rueckfall-Zuordnung (§3.3), der
// Warm-Start-Impuls geht verloren und Rollback ist nicht mehr bit-identisch.
// Der Fehler trat erst ab ~200 Koerpern auf — mit weniger Kontakten braucht
// kein Punkt die Rueckfall-Zuordnung.
TEST_CASE("S17 Kollision", "Rollback bleibt bit-identisch bei 300 Koerpern (A31)")
{
	World w(512);
	w.AddGround();
	CounterRNG rng(99);
	for (int i = 0; i < 300; ++i)
		w.AddBox(Vec3(0.22f, 0.22f, 0.22f), RVec3(rng.NextFloat(-4, 4), 1.0f + (i / 25) * 0.6f, rng.NextFloat(-4, 4)));

	w.Step(120);
	StreamOutBuffer snap;
	w.mSystem.SaveState(snap);
	w.Step(120);
	uint64 expected = w.mSystem.GetStateHash();

	StreamInBuffer in(snap.mData);
	REQUIRE(w.mSystem.RestoreState(in));
	w.Step(120);
	CHECK_MSG(w.mSystem.GetStateHash() == expected, "Rollback-Hash weicht ab (A31)");
}
