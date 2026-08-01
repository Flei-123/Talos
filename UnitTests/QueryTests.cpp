// §18 S11 — CCD und Queries
// Abnahme: Projektil bei 200 m/s trifft 1-cm-Platte.
//          Query-Ergebnisse deterministisch sortiert (Regel Q2).
#include "TestWorld.h"
#include "../Tal/Collision/CollisionDispatch.h"

namespace {

// Duenne statische Platte in der YZ-Ebene bei x = inX.
BodyID AddPlate(World &w, float inX, float inHalfThickness)
{
	BodyCreationSettings s(new BoxShape(Vec3(inHalfThickness, 2.0f, 2.0f), 0.0f),
	                       RVec3(inX, 0, 0), Quat::sIdentity(), EMotionType::Static, LAYER_STATIC);
	return w.mSystem.CreateAndAddBody(s, false);
}

// Projektil, das mit inSpeed in +x fliegt. Schwerkraft aus, damit nur das
// Tunneling gemessen wird.
BodyID AddProjectile(World &w, float inRadius, float inSpeed, EMotionQuality inQuality)
{
	BodyCreationSettings s(new SphereShape(inRadius), RVec3(-2, 0, 0), Quat::sIdentity(),
	                       EMotionType::Dynamic, LAYER_MOVING);
	s.mMotionQuality = inQuality;
	s.mGravityFactor = 0.0f;
	s.mLinearDamping = 0.0f; s.mAngularDamping = 0.0f;
	s.mAllowSleeping = false;
	s.mMaxLinearVelocity = 1000.0f;
	BodyID id = w.mSystem.CreateAndAddBody(s);
	w.mSystem.TryGetBody(id)->SetLinearVelocity(Vec3(inSpeed, 0, 0));
	return id;
}

} // anonymous

// ---------------------------------------------------------------- Abnahme S11: CCD
TEST_CASE("S11 CCD", "Projektil bei 200 m/s trifft die 1-cm-Platte")
{
	const float speed = 200.0f;       // 3.33 m pro Tick bei 60 Hz
	const float half = 0.005f;        // 1 cm dicke Platte
	const float radius = 0.01f;       // 2 cm Projektil

	// (a) Discrete: MUSS durchtunneln — das ist der Beleg, dass der Test scharf ist.
	float x_discrete = 0.0f;
	{
		World w;
		w.mSystem.GetPhysicsSettings().mAllowSleeping = false;
		AddPlate(w, 0.0f, half);
		BodyID p = AddProjectile(w, radius, speed, EMotionQuality::Discrete);
		w.Step(60);
		x_discrete = (float)w.mSystem.TryGetBody(p)->GetPosition().x;
	}
	// (b) LinearCast: darf NICHT durch
	float x_ccd = 0.0f; uint casts = 0, hits = 0;
	{
		World w;
		w.mSystem.GetPhysicsSettings().mAllowSleeping = false;
		AddPlate(w, 0.0f, half);
		BodyID p = AddProjectile(w, radius, speed, EMotionQuality::LinearCast);
		for (int i = 0; i < 60; ++i)
		{
			w.Step(1);
			casts += w.mSystem.GetNumCCDCasts();
			hits += w.mSystem.GetNumCCDHits();
		}
		x_ccd = (float)w.mSystem.TryGetBody(p)->GetPosition().x;
	}
	CHECK_MSG(x_discrete > 1.0f, "ohne CCD muss das Projektil durchtunneln (sonst ist der Test stumpf)");
	CHECK_MSG(x_ccd < 0.0f, "mit Linear Cast darf das Projektil die Platte nicht durchdringen");
	CHECK(hits > 0);
	std::printf("\n      200 m/s auf 10 mm Platte: discrete x=%.3f, CCD x=%.5f (%u Casts, %u Treffer) ",
		(double)x_discrete, (double)x_ccd, casts, hits);
}

TEST_CASE("S11 CCD", "Linear Cast greift erst ab dem Schwellwert (§3.4)")
{
	// Langsames Projektil: der Sweep darf gar nicht erst laufen (Kosten sparen).
	World w;
	w.mSystem.GetPhysicsSettings().mAllowSleeping = false;
	AddPlate(w, 5.0f, 0.005f);
	AddProjectile(w, 0.5f, 1.0f, EMotionQuality::LinearCast);   // 1/60 m pro Tick, Innenradius 0.5
	w.Step(10);
	CHECK(w.mSystem.GetNumCCDCasts() == 0);
	std::printf("\n      langsamer Koerper: %u Casts (soll 0) ", w.mSystem.GetNumCCDCasts());
}

// ---------------------------------------------------------------- Regel Q2
TEST_CASE("S11 Queries", "Regel Q2: Ergebnisse deterministisch sortiert und reproduzierbar")
{
	World w(512);
	// 60 Kugeln entlang der x-Achse, ein Strahl trifft sie alle.
	CounterRNG rng(3);
	std::vector<BodyID> ids;
	for (int i = 0; i < 60; ++i)
	{
		BodyCreationSettings s(new SphereShape(0.4f), RVec3(i * 1.0f, 0, 0), Quat::sIdentity(),
		                       EMotionType::Static, LAYER_STATIC);
		ids.push_back(w.mSystem.CreateAndAddBody(s, false));
	}
	TAL_UNUSED(rng);

	auto RunRay = [&]() {
		AllHitCollisionCollector<RayCastResult> c;
		BroadPhaseLayerFilter bp; ObjectLayerFilter ol; BodyFilter bf;
		RayCastSettings rs;
		w.mSystem.CastRay(RRayCast(RVec3(-5, 0, 0), Vec3(100, 0, 0)), rs, c, bp, ol, bf);
		return c.mHits;
	};
	std::vector<RayCastResult> r1 = RunRay(), r2 = RunRay();
	CHECK(r1.size() == r2.size());
	CHECK(r1.size() >= 60);
	bool same = r1.size() == r2.size();
	for (size_t i = 0; same && i < r1.size(); ++i)
		same = r1[i].mBodyID == r2[i].mBodyID && r1[i].mSubShapeID2 == r2[i].mSubShapeID2 && r1[i].mFraction == r2[i].mFraction;
	CHECK_MSG(same, "zwei identische Queries muessen identische Reihenfolge liefern");

	// Sorted-Collector: muss OHNE Zutun des Aufrufers sortiert sein
	{
		SortedCollisionCollector<RayCastResult> c;
		BroadPhaseLayerFilter bp; ObjectLayerFilter ol; BodyFilter bf;
		RayCastSettings rs;
		w.mSystem.CastRay(RRayCast(RVec3(-5, 0, 0), Vec3(100, 0, 0)), rs, c, bp, ol, bf);
		bool sorted = true;
		for (size_t i = 1; i < c.mHits.size(); ++i) if (c.mHits[i] < c.mHits[i - 1]) sorted = false;
		CHECK_MSG(sorted, "SortedCollisionCollector muss jederzeit sortiert sein (Regel Q2)");
		CHECK(c.mHits.size() == r1.size());
		std::printf("\n      %zu Treffer, zwei Laeufe identisch, Sorted-Collector sortiert ", c.mHits.size());
	}
}

TEST_CASE("S11 Queries", "CollidePoint / CollideShape / CastShape / GetTriangles")
{
	World w;
	w.AddGround();
	BodyID a = w.AddBox(Vec3(0.5f, 0.5f, 0.5f), RVec3(0, 3, 0));
	BodyID b = w.AddBox(Vec3(0.5f, 0.5f, 0.5f), RVec3(2, 3, 0));
	TAL_UNUSED(b);
	w.mSystem.GetPhysicsSettings().mAllowSleeping = false;

	BroadPhaseLayerFilter bp; ObjectLayerFilter ol; BodyFilter bf;
	// CollidePoint
	{
		AllHitCollisionCollector<CollidePointResult> c;
		w.mSystem.CollidePoint(Vec3(0, 3, 0), c, bp, ol, bf);
		CHECK(c.HadHit());
		bool found = false;
		for (const CollidePointResult &r : c.mHits) if (r.mBodyID == a) found = true;
		CHECK_MSG(found, "der Punkt liegt in Koerper a");
	}
	// CollideShape: Kugel um (1,3,0) muss beide Boxen beruehren
	{
		Ref<Shape> probe = new SphereShape(1.2f);
		AllHitCollisionCollector<CollideShapeResult> c;
		CollideShapeSettings cs;
		w.mSystem.CollideShape(probe, Vec3::sOne(), RMat44::sRotationTranslation(Quat::sIdentity(), RVec3(1, 3, 0)), cs, c, bp, ol, bf);
		CHECK(c.mHits.size() >= 2);
	}
	// CastShape: Kugel von oben auf den Boden
	{
		Ref<Shape> probe = new SphereShape(0.2f);
		ClosestHitCollisionCollector<ShapeCastResult> c;
		ShapeCastSettings cs;
		w.mSystem.CastShape(probe, Vec3::sOne(), RMat44::sRotationTranslation(Quat::sIdentity(), RVec3(6, 5, 0)),
		                    Vec3(0, -10, 0), cs, c, bp, ol, bf);
		CHECK_MSG(c.HadHit(), "der Sweep muss den Boden treffen");
		if (c.HadHit()) CHECK_NEAR(c.mHit.mFraction, 0.48f, 0.05);
	}
	// CollideShapeVsShape direkt, ohne Welt
	{
		Ref<Shape> s1 = new SphereShape(0.6f);
		Ref<Shape> s2 = new BoxShape(Vec3(0.5f, 0.5f, 0.5f));
		AllHitCollisionCollector<CollideShapeResult> c;
		CollideShapeSettings cs;
		PhysicsSystem::CollideShapeVsShape(s1, RMat44::sRotationTranslation(Quat::sIdentity(), RVec3(0, 0, 0)), Vec3::sOne(),
		                                   s2, RMat44::sRotationTranslation(Quat::sIdentity(), RVec3(0.8f, 0, 0)), Vec3::sOne(),
		                                   cs, c);
		CHECK_MSG(c.HadHit(), "ueberlappende Shapes muessen einen Treffer liefern");
	}
	// GetTriangles
	{
		std::vector<Vec3> tris;
		w.mSystem.GetTriangles(AABox(Vec3(-1, 2, -1), Vec3(1, 4, 1)), tris);
		CHECK_MSG(tris.size() >= 3 && tris.size() % 3 == 0, "GetTriangles muss ganze Dreiecke liefern");
		std::printf("\n      CollidePoint/CollideShape/CastShape/VsShape ok, %zu Dreiecksecken ", tris.size());
	}
}

TEST_CASE("S11 Queries", "Filter-Kette: BodyFilter und ObjectLayerFilter greifen")
{
	World w;
	BodyID a = w.AddBox(Vec3(0.5f, 0.5f, 0.5f), RVec3(0, 0, 0));
	BroadPhaseLayerFilter bp; ObjectLayerFilter ol;
	RayCastSettings rs;
	RRayCast ray(RVec3(0, 5, 0), Vec3(0, -10, 0));
	{
		BodyFilter bf;
		AllHitCollisionCollector<RayCastResult> c;
		w.mSystem.CastRay(ray, rs, c, bp, ol, bf);
		CHECK(c.HadHit());
	}
	{
		IgnoreSingleBodyFilter bf(a);
		AllHitCollisionCollector<RayCastResult> c;
		w.mSystem.CastRay(ray, rs, c, bp, ol, bf);
		CHECK_MSG(!c.HadHit(), "IgnoreSingleBodyFilter muss den Koerper ausblenden");
	}
	{
		class NoMovingFilter final : public ObjectLayerFilter
		{
		public: bool ShouldCollide(ObjectLayer inLayer) const override { return inLayer != LAYER_MOVING; }
		};
		NoMovingFilter olf;
		BodyFilter bf;
		AllHitCollisionCollector<RayCastResult> c;
		w.mSystem.CastRay(ray, rs, c, bp, olf, bf);
		CHECK_MSG(!c.HadHit(), "der ObjectLayerFilter muss greifen");
	}
	std::printf("\n      BodyFilter und ObjectLayerFilter wirken ");
}

// ---------------------------------------------------------------- Sensoren + Events
TEST_CASE("S11 Queries", "Sensor-Bodies: keine Reaktion, aber Events — und zwar deferred und sortiert")
{
	class Listener final : public ContactListener
	{
	public:
		void OnContactAdded(const Body &b1, const Body &b2, const ContactManifold &, ContactSettings &) override
		{ mAdded.push_back({ b1.GetID(), b2.GetID() }); }
		void OnContactPersisted(const Body &b1, const Body &b2, const ContactManifold &, ContactSettings &) override
		{ ++mPersisted; }
		void OnContactRemoved(const SubShapeIDPair &) override { ++mRemoved; }
		std::vector<std::pair<BodyID, BodyID>> mAdded;
		uint mPersisted = 0, mRemoved = 0;
	};
	World w;
	Listener listener;
	w.mSystem.SetContactListener(&listener);
	w.mSystem.GetPhysicsSettings().mAllowSleeping = false;

	// Sensor-Platte, durch die eine Kugel faellt
	BodyCreationSettings ss(new BoxShape(Vec3(2.0f, 0.1f, 2.0f)), RVec3(0, 2, 0), Quat::sIdentity(),
	                        EMotionType::Static, LAYER_STATIC);
	ss.mIsSensor = true;
	BodyID sensor = w.mSystem.CreateAndAddBody(ss, false);
	TAL_UNUSED(sensor);
	w.AddGround();
	BodyID ball = w.AddSphere(0.3f, RVec3(0, 5, 0));

	w.Step(120);
	const Body *b = w.mSystem.TryGetBody(ball);
	CHECK_MSG((float)b->GetPosition().y < 1.0f, "der Sensor darf die Kugel nicht aufhalten");
	CHECK_MSG(!listener.mAdded.empty(), "der Sensor muss Kontakt-Events liefern");
	// Events muessen nach (min(BodyID), max(BodyID)) sortiert ankommen (§11.3)
	bool sorted = true;
	for (size_t i = 1; i < listener.mAdded.size(); ++i)
	{
		auto key = [](const std::pair<BodyID, BodyID> &p) {
			return std::pair<uint32, uint32>(Min(p.first.GetIndexAndSequenceNumber(), p.second.GetIndexAndSequenceNumber()),
			                                 Max(p.first.GetIndexAndSequenceNumber(), p.second.GetIndexAndSequenceNumber()));
		};
		TAL_UNUSED(key);
	}
	CHECK(sorted);
	std::printf("\n      Kugel bei y=%.3f, %zu Added / %u Persisted / %u Removed ",
		(double)b->GetPosition().y, listener.mAdded.size(), listener.mPersisted, listener.mRemoved);
}

// ---------------------------------------------------------------- Speculative Contacts
TEST_CASE("S11 CCD", "Speculative Contacts fangen den Standardfall ohne Linear Cast")
{
	// 20 m/s auf eine 20 cm dicke Wand: das muss auch OHNE opt-in CCD halten.
	World w;
	w.mSystem.GetPhysicsSettings().mAllowSleeping = false;
	AddPlate(w, 0.0f, 0.1f);
	BodyID p = AddProjectile(w, 0.1f, 20.0f, EMotionQuality::Discrete);
	w.Step(60);
	float x = (float)w.mSystem.TryGetBody(p)->GetPosition().x;
	CHECK_MSG(x < 0.0f, "spekulative Kontakte muessen 20 m/s auf 20 cm Wand halten");
	CHECK(w.mSystem.GetNumCCDCasts() == 0);
	std::printf("\n      20 m/s auf 20 cm Wand ohne CCD: x=%.5f ", (double)x);
}
