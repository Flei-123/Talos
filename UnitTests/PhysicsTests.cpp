// §18 S1/S4/S5 + Ziele Z1..Z6
#include "TestWorld.h"

// World/Layer-Helfer liegen jetzt in TestWorld.h (auch von ConstraintTests.cpp genutzt)

TEST_CASE("S1 Bodies", "Freier Fall entspricht der analytischen Loesung")
{
	World w;
	BodyID id = w.AddSphere(0.5f, RVec3(0, 100, 0));
	w.mSystem.GetPhysicsSettings().mAllowSleeping = false;
	float dt = 1.0f / 60.0f;
	uint n = 60;
	w.Step(n, dt);
	// Semi-implizites Euler mit Substeps: v = g*t, y = y0 - sum
	const Body *b = w.mSystem.TryGetBody(id);
	float t = n * dt;
	float expected_v = -9.81f * t;
	CHECK_NEAR(b->GetLinearVelocity().y, expected_v, 0.01);
	CHECK_NEAR((float)b->GetPosition().y, 100.0f - 0.5f * 9.81f * t * t, 0.2);
}

TEST_CASE("S1 Bodies", "1000 fallende Kugeln: bit-identisch ueber 3 Laeufe (Z1)")
{
	auto Run = []() {
		World w(2048);
		CounterRNG rng(42);
		for (int i = 0; i < 1000; ++i)
			w.AddSphere(0.3f, RVec3(rng.NextFloat(-20, 20), rng.NextFloat(5, 40), rng.NextFloat(-20, 20)));
		w.AddGround();
		w.Step(120);
		return w.mSystem.GetStateHash();
	};
	uint64 h1 = Run(), h2 = Run(), h3 = Run();
	CHECK(h1 == h2);
	CHECK(h2 == h3);
	std::printf("\n      Hash nach 120 Ticks = %016llx ", (unsigned long long)h1);
}

TEST_CASE("S1 Bodies", "Rollback ueber 20 Ticks reproduziert exakt (Z2)")
{
	World w(512);
	w.AddGround();
	CounterRNG rng(7);
	for (int i = 0; i < 60; ++i)
		w.AddBox(Vec3(0.3f, 0.3f, 0.3f), RVec3(rng.NextFloat(-3, 3), 1.0f + i * 0.8f, rng.NextFloat(-3, 3)));
	w.Step(40);

	StreamOutBuffer snap;
	auto t0 = std::chrono::steady_clock::now();
	w.mSystem.SaveState(snap);
	auto t1 = std::chrono::steady_clock::now();
	uint64 h_at_save = w.mSystem.GetStateHash();

	w.Step(20);
	uint64 h_after = w.mSystem.GetStateHash();

	StreamInBuffer in(snap.mData);
	auto t2 = std::chrono::steady_clock::now();
	CHECK(w.mSystem.RestoreState(in));
	auto t3 = std::chrono::steady_clock::now();
	CHECK_MSG(w.mSystem.GetStateHash() == h_at_save, "RestoreState muss den Zustand exakt wiederherstellen");

	w.Step(20);
	CHECK_MSG(w.mSystem.GetStateHash() == h_after, "Rollback + Replay muss bit-identisch sein");

	double save_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
	double restore_ms = std::chrono::duration<double, std::milli>(t3 - t2).count();
	std::printf("\n      Save %.3f ms, Restore %.3f ms, %zu Bytes ", save_ms, restore_ms, snap.mData.size());
}

TEST_CASE("S3 Solver", "Wuerfel auf dem Boden kommt zur Ruhe und kippelt nicht")
{
	World w;
	w.AddGround();
	BodyID id = w.AddBox(Vec3(0.5f, 0.5f, 0.5f), RVec3(0, 0.55f, 0));
	w.Step(120);
	const Body *b = w.mSystem.TryGetBody(id);
	CHECK_NEAR((float)b->GetPosition().y, 0.5f, 0.02);
	CHECK_NEAR(b->GetRotation().GetAxisY().y, 1.0f, 0.01);
	CHECK(b->GetLinearVelocity().Length() < 0.05f);
}

TEST_CASE("S4 Solver", "30-Block-Turm steht nach 60 s (3600 Ticks)")
{
	World w;
	w.AddGround();
	std::vector<BodyID> ids;
	for (int i = 0; i < 30; ++i) ids.push_back(w.AddBox(Vec3(0.5f, 0.25f, 0.5f), RVec3(0, 0.25f + i * 0.5f, 0)));
	w.Step(3600);
	uint fallen = 0;
	for (uint i = 0; i < ids.size(); ++i)
	{
		const Body *b = w.mSystem.TryGetBody(ids[i]);
		float expected = 0.25f + i * 0.5f;
		if (Abs((float)b->GetPosition().y - expected) > 0.15f) ++fallen;
		if (Vec3((float)b->GetPosition().x, 0, (float)b->GetPosition().z).Length() > 0.3f) ++fallen;
	}
	CHECK_MSG(fallen == 0, "kein Block darf umfallen oder wegdriften");
	const Body *top = w.mSystem.TryGetBody(ids.back());
	std::printf("\n      Spitze bei y=%.4f (soll %.4f) ", (double)top->GetPosition().y, 0.25 + 29 * 0.5);
}

TEST_CASE("S4 Solver", "Fallender Koerper landet AUF eingeschlafenem (Z5-Regression)")
{
	// Der Bug: FindCollidingPairs ueberspringt schlafende Bodies als Quelle und
	// ordnet Paare per ID — ein spaet erstellter (hohe ID) fallender Koerper
	// fand das Paar mit einem frueh erstellten (niedrige ID) EINGESCHLAFENEN
	// Koerper nie und fiel hindurch. Hier muss B auf dem schlafenden A liegen
	// bleiben (Mitte ~1.5), nicht in ihm (Mitte ~0.5).
	World w;
	w.AddGround();
	BodyID a = w.AddBox(Vec3(0.5f, 0.5f, 0.5f), RVec3(0, 0.5f, 0));
	BodyID b = w.AddBox(Vec3(0.5f, 0.5f, 0.5f), RVec3(0, 4.0f, 0));
	w.Step(600);
	const Body *ba = w.mSystem.TryGetBody(a);
	const Body *bb = w.mSystem.TryGetBody(b);
	CHECK_NEAR((float)ba->GetPosition().y, 0.5f, 0.05f);
	CHECK_NEAR((float)bb->GetPosition().y, 1.5f, 0.05f);
}

TEST_CASE("S4 Solver", "Massenverhaeltnis 100:1 bleibt stabil")
{
	World w;
	w.AddGround();
	BodyCreationSettings light(new BoxShape(Vec3(0.5f, 0.25f, 0.5f)), RVec3(0, 0.25f, 0), Quat::sIdentity(), EMotionType::Dynamic, LAYER_MOVING);
	light.mOverrideMass = 1.0f;
	light.mLinearDamping = 0.0f;
	BodyID a = w.mSystem.CreateAndAddBody(light);
	BodyCreationSettings heavy(new BoxShape(Vec3(0.5f, 0.25f, 0.5f)), RVec3(0, 0.75f, 0), Quat::sIdentity(), EMotionType::Dynamic, LAYER_MOVING);
	heavy.mOverrideMass = 100.0f;
	heavy.mLinearDamping = 0.0f;
	BodyID b = w.mSystem.CreateAndAddBody(heavy);
	w.Step(600);
	const Body *ba = w.mSystem.TryGetBody(a);
	const Body *bb = w.mSystem.TryGetBody(b);
	CHECK_NEAR((float)ba->GetPosition().y, 0.25f, 0.03);
	CHECK_NEAR((float)bb->GetPosition().y, 0.75f, 0.03);
}

TEST_CASE("S4 Solver", "100-Wuerfel-Pyramide steht")
{
	World w;
	w.AddGround();
	std::vector<BodyID> ids;
	int rows = 10;
	for (int y = 0; y < rows; ++y)
		for (int x = 0; x < rows - y; ++x)
			ids.push_back(w.AddBox(Vec3(0.5f, 0.5f, 0.5f), RVec3((x - (rows - y) * 0.5f) * 1.02f, 0.5f + y * 1.0f, 0)));
	w.Step(600);
	uint moved = 0;
	for (BodyID id : ids)
	{
		const Body *b = w.mSystem.TryGetBody(id);
		if (b->GetLinearVelocity().Length() > 0.1f) ++moved;
	}
	CHECK_MSG(moved == 0, "die Pyramide muss zur Ruhe kommen");
	std::printf("\n      %zu Koerper, %u noch in Bewegung ", ids.size(), moved);
}

// ---------------------------------------------------------------- §4 Reibung
static bool BoxSlidesOnSlope(float inAngleDeg, float inStaticFriction, float inKineticFriction, float *outDistance = nullptr)
{
	World w;
	float ang = DegToRad(inAngleDeg);
	Quat rot = Quat::sRotation(Vec3::sAxisZ(), ang);
	// Rampe
	BodyCreationSettings ground(new BoxShape(Vec3(50.0f, 0.5f, 50.0f)), RVec3(0, -0.5f, 0), rot, EMotionType::Static, LAYER_STATIC);
	Ref<PhysicsMaterial> mat = new PhysicsMaterial("ramp");
	mat->mMaterialID = 1;
	mat->mFriction.mStaticFriction = inStaticFriction;
	mat->mFriction.mKineticFriction = inKineticFriction;
	((BoxShape *)ground.mShape.GetPtr())->SetMaterial(mat);
	w.mSystem.CreateAndAddBody(ground, false);

	Vec3 up = rot * Vec3::sAxisY();
	// Die Rampe steht bei (0,-0.5,0) mit Halbdicke 0.5 und ist um den URSPRUNG gedreht;
	// ihre Oberflaeche liegt damit bei (0,-0.5,0) + 0.5*up. Die Kiste (Halbmass 0.5)
	// gehoert auf (0,-0.5,0) + 1.0*up. Vorher stand sie auf 0.5*up und damit je nach
	// Winkel bis zu 0.107 m TIEF IN der Rampe — der gemessene "Rutschweg" war in
	// Wahrheit das Herausdruecken entlang der Normalen.
	BodyCreationSettings box(new BoxShape(Vec3(0.5f, 0.5f, 0.5f)), RVec3(Vec3(0, -0.5f, 0) + up), rot, EMotionType::Dynamic, LAYER_MOVING);
	Ref<PhysicsMaterial> mat2 = new PhysicsMaterial("box");
	mat2->mMaterialID = 1;
	mat2->mFriction = mat->mFriction;
	((BoxShape *)box.mShape.GetPtr())->SetMaterial(mat2);
	box.mLinearDamping = 0.0f;        // §4.2 Test-Falle: Damping verfaelscht jeden Reibungstest
	box.mAngularDamping = 0.0f;
	box.mAllowSleeping = false;
	BodyID id = w.mSystem.CreateAndAddBody(box);
	w.mSystem.GetPhysicsSettings().mAllowSleeping = false;

	RVec3 start = w.mSystem.TryGetBody(id)->GetPosition();
	w.Step(180);   // 3 s
	RVec3 end = w.mSystem.TryGetBody(id)->GetPosition();
	float dist = (ToVec3(end) - ToVec3(start)).Length();
	if (outDistance) *outDistance = dist;
	return dist > 0.05f;
}

TEST_CASE("S5 Reibung", "Kiste haelt bis atan(mu) und rutscht darueber (Z6, mu=0.2/0.5/0.8)")
{
	const float mus[] = { 0.2f, 0.5f, 0.8f };
	for (float mu : mus)
	{
		float critical = RadToDeg(ATan(mu));
		bool holds_below = !BoxSlidesOnSlope(critical - 0.5f, mu, mu);
		bool slides_above = BoxSlidesOnSlope(critical + 0.5f, mu, mu);
		CHECK_MSG(holds_below, "muss unterhalb von atan(mu) halten");
		CHECK_MSG(slides_above, "muss oberhalb von atan(mu) rutschen");
		std::printf("\n      mu=%.1f: atan(mu)=%.3f Grad, haelt bei %.2f, rutscht bei %.2f ",
			mu, critical, critical - 0.5f, critical + 0.5f);
	}
}

TEST_CASE("S5 Reibung", "Getrennte Haft-/Gleitreibung: haelt bis atan(mu_static), nicht atan(mu_kinetic)")
{
	// mu_static = 0.8 (38.66 Grad), mu_kinetic = 0.35 (19.29 Grad)
	float st = 0.8f, kin = 0.35f;
	float crit_static = RadToDeg(ATan(st));
	float crit_kin = RadToDeg(ATan(kin));
	CHECK_MSG(!BoxSlidesOnSlope(crit_kin + 2.0f, st, kin), "zwischen atan(mu_k) und atan(mu_s) muss sie HALTEN");
	CHECK_MSG(!BoxSlidesOnSlope(crit_static - 0.5f, st, kin), "knapp unter atan(mu_s) muss sie halten");
	CHECK_MSG(BoxSlidesOnSlope(crit_static + 0.5f, st, kin), "ueber atan(mu_s) muss sie rutschen");
	std::printf("\n      atan(0.8)=%.2f Grad, atan(0.35)=%.2f Grad ", crit_static, crit_kin);
}

// Regression zu §4.1: der GEMESSENE kritische Winkel muss atan(mu) treffen.
// Vorher lag er bis 0.81 Grad zu tief (mu_eff = 0.777 statt 0.800), weil
// (a) der Reibungskegel pro Tangentialachse statt als Kreis geklammert wurde und
// (b) t1/t2 unterschiedliche effektive Massen hatten, wodurch die vier Punkte
// eines Manifolds in verschiedene Richtungen rieben.
TEST_CASE("S5 Reibung", "Gemessener kritischer Winkel == atan(mu) auf 0.2 Grad")
{
	const float mus[] = { 0.1f, 0.2f, 0.3f, 0.5f, 0.8f, 1.0f };
	float worst = 0.0f;
	for (float mu : mus)
	{
		float lo = 0.0f, hi = 60.0f;
		for (int it = 0; it < 16; ++it)      // Bisektion auf ~0.001 Grad
		{
			float mid = 0.5f * (lo + hi);
			if (BoxSlidesOnSlope(mid, mu, mu)) hi = mid; else lo = mid;
		}
		float measured = 0.5f * (lo + hi);
		float expected = RadToDeg(ATan(mu));
		CHECK_NEAR(measured, expected, 0.2);
		worst = Max(worst, Abs(measured - expected));
	}
	std::printf("\n      groesster Fehler ueber mu=0.1..1.0: %.3f Grad ", (double)worst);
}

TEST_CASE("S5 Reibung", "Wieder-Haften nach dem Abbremsen (Hysterese)")
{
	World w;
	w.AddGround(1.0f);
	BodyID id = w.AddBox(Vec3(0.5f, 0.5f, 0.5f), RVec3(0, 0.5f, 0), 1.0f);
	Body *b = w.mSystem.TryGetBody(id);
	b->SetLinearVelocity(Vec3(5.0f, 0, 0));
	w.Step(120);
	b = w.mSystem.TryGetBody(id);
	float v = b->GetLinearVelocity().Length();
	CHECK_MSG(v < 0.05f, "die Kiste muss durch Reibung zum Stillstand kommen");
	RVec3 p1 = b->GetPosition();
	w.Step(120);
	RVec3 p2 = w.mSystem.TryGetBody(id)->GetPosition();
	CHECK_MSG((ToVec3(p2) - ToVec3(p1)).Length() < 0.005f, "danach muss sie haften bleiben");
}

TEST_CASE("S5 Reibung", "Rollreibung bremst eine rollende Kugel (Jolt hat das nicht)")
{
	World w;
	Ref<PhysicsMaterial> mat = new PhysicsMaterial("rolling");
	mat->mFriction.mStaticFriction = 0.8f;
	mat->mFriction.mKineticFriction = 0.8f;
	mat->mFriction.mRollingFriction = 0.2f;
	BodyCreationSettings gs(new BoxShape(Vec3(50.0f, 0.5f, 50.0f)), RVec3(0, -0.5f, 0), Quat::sIdentity(), EMotionType::Static, LAYER_STATIC);
	((BoxShape *)gs.mShape.GetPtr())->SetMaterial(mat);
	w.mSystem.CreateAndAddBody(gs, false);

	BodyCreationSettings ss(new SphereShape(0.5f), RVec3(0, 0.5f, 0), Quat::sIdentity(), EMotionType::Dynamic, LAYER_MOVING);
	((SphereShape *)ss.mShape.GetPtr())->SetMaterial(mat);
	ss.mLinearDamping = 0.0f; ss.mAngularDamping = 0.0f; ss.mAllowSleeping = false;
	BodyID id = w.mSystem.CreateAndAddBody(ss);
	w.mSystem.TryGetBody(id)->SetLinearVelocity(Vec3(4.0f, 0, 0));
	w.mSystem.TryGetBody(id)->SetAngularVelocity(Vec3(0, 0, -8.0f));
	w.mSystem.GetPhysicsSettings().mAllowSleeping = false;
	w.Step(300);
	float v = w.mSystem.TryGetBody(id)->GetLinearVelocity().Length();
	CHECK_MSG(v < 3.0f, "Rollreibung muss die Kugel messbar abbremsen");
	std::printf("\n      Restgeschwindigkeit nach 5 s: %.3f m/s (Start 4.0) ", v);
}

TEST_CASE("S1 Sleeping", "Ruhende Welt kostet nichts (Z5)")
{
	World w(4096);
	w.AddGround();
	for (int i = 0; i < 200; ++i) w.AddBox(Vec3(0.5f, 0.5f, 0.5f), RVec3((i % 20) * 1.5f - 15.0f, 0.5f, (i / 20) * 1.5f - 7.0f));
	w.Step(240);
	CHECK_MSG(w.mSystem.GetBodyManager().GetNumActiveBodies() == 0, "alle Bodies muessen schlafen");
	auto t0 = std::chrono::steady_clock::now();
	w.Step(60);
	auto t1 = std::chrono::steady_clock::now();
	double ms = std::chrono::duration<double, std::milli>(t1 - t0).count() / 60.0;
	// Ein unoptimierter Build (-O0) misst hier ~1.4 ms/Tick — das sagt nichts ueber
	// den Solver aus. Budget deshalb nur im optimierten Build scharf stellen.
	// Unter Sanitizern (TSan/ASan/UBSan) ist die Zeitmessung selbst verfaelscht
	// (5-10x Overhead) — dort ist das Budget bedeutungslos und wird nicht geprueft.
#if defined(__SANITIZE_ADDRESS__) || defined(__SANITIZE_THREAD__)
	const bool sanitizer = true;
#elif defined(__has_feature)
#	if __has_feature(address_sanitizer) || __has_feature(thread_sanitizer)
	const bool sanitizer = true;
#	else
	const bool sanitizer = false;
#	endif
#else
	const bool sanitizer = false;
#endif
#ifdef __OPTIMIZE__
	const double budget = sanitizer ? 1e9 : 0.5;
#else
	const double budget = sanitizer ? 1e9 : 4.0;
#endif
	std::printf("\n      200 schlafende Bodies: %.4f ms/Tick %s", ms, sanitizer ? "(Sanitizer-Build, Budget ausgesetzt) " : "(Budget 0.5) ");
	if (!sanitizer) CHECK(ms < budget);
}

TEST_CASE("S4 Solver", "Restitution: Ball springt, aber nie hoeher als der Startpunkt")
{
	World w;
	BodyCreationSettings gs(new BoxShape(Vec3(50.0f, 0.5f, 50.0f)), RVec3(0, -0.5f, 0), Quat::sIdentity(), EMotionType::Static, LAYER_STATIC);
	gs.mRestitution = 0.8f;
	w.mSystem.CreateAndAddBody(gs, false);
	BodyCreationSettings bs(new SphereShape(0.5f), RVec3(0, 5.0f, 0), Quat::sIdentity(), EMotionType::Dynamic, LAYER_MOVING);
	bs.mRestitution = 0.8f;
	bs.mLinearDamping = 0.0f;
	bs.mAllowSleeping = false;
	BodyID id = w.mSystem.CreateAndAddBody(bs);
	w.mSystem.GetPhysicsSettings().mAllowSleeping = false;
	float max_y = 0.0f;
	bool bounced = false;
	for (int i = 0; i < 600; ++i)
	{
		w.Step(1);
		const Body *b = w.mSystem.TryGetBody(id);
		float y = (float)b->GetPosition().y;
		if (b->GetLinearVelocity().y > 0.1f) bounced = true;
		if (bounced) max_y = Max(max_y, y);
	}
	CHECK_MSG(bounced, "der Ball muss abprallen");
	CHECK_MSG(max_y < 5.0f, "er darf nie hoeher springen als der Startpunkt (§2.3 Restitution separat)");
	std::printf("\n      maximale Sprunghoehe %.3f m (Start 5.0, e=0.8 -> erwartet ~3.2) ", max_y);
}

// A7 (Docs/ABWEICHUNGEN.md): Ein Turm, der still steht, muss auch im Warm-Start
// still bleiben. Jeder Feature-ID-Fehlschlag ist ein verlorener akkumulierter
// Impuls — gemessen sprang die Geschwindigkeit im Tick des ersten Fehlschlags
// von 0.0013 auf 0.075 m/s (Samples/DiagManifold).
TEST_CASE("S3 Narrowphase", "Warm-Start: ruhender Stapel verliert keine Feature-IDs")
{
	World w;
	w.mSystem.GetPhysicsSettings().mAllowSleeping = false;
	w.AddGround();
	for (int i = 0; i < 10; ++i) w.AddBox(Vec3(0.5f, 0.25f, 0.5f), RVec3(0, 0.25f + i * 0.5f, 0));
	w.Step(180);                                  // einschwingen

	uint misses = 0, matches = 0, recovered = 0, worst_tick = 0;
	for (int t = 0; t < 600; ++t)
	{
		w.Step(1);
		uint m = w.mSystem.GetNumWarmStartMisses();
		if (m > worst_tick) worst_tick = m;
		misses += m;
		matches += w.mSystem.GetNumWarmStartMatches();
		recovered += w.mSystem.GetNumWarmStartRecovered();
	}
	float miss_rate = matches + misses > 0 ? (float)misses / (float)(matches + misses) : 0.0f;
	CHECK_MSG(miss_rate < 0.01f, "ein ruhender Stapel darf praktisch keine Feature-IDs verlieren");
	// Und was doch verloren geht, muss die geometrische Rueckfall-Zuordnung auffangen
	if (misses > 0) CHECK_MSG(recovered * 2 >= misses, "die Rueckfall-Zuordnung muss den Grossteil auffangen");
	std::printf("\n      10 Bloecke, 600 Ticks: %u Treffer, %u Fehlschlaege (%.3f %%), %u gerettet, max %u/Tick ",
		matches, misses, 100.0 * miss_rate, recovered, worst_tick);
}

// A6 / §11.1: Gyroskopische Kraefte (Dzhanibekov). Freier Koerper, Traegheits-
// momente 1/2/3, Anfangsdrall knapp neben der MITTLEREN Achse. Die Rotation um
// die mittlere Hauptachse ist instabil -> periodisches Umklappen.
// Gleichzeitig muessen Drehimpuls und Rotationsenergie erhalten bleiben.
TEST_CASE("S1 Bodies", "Dzhanibekov: Umklappen um die mittlere Achse, Drehimpuls erhalten")
{
	auto Run = [](bool inGyro, int &outFlips, float &outEnergyErr, float &outMomentumErr)
	{
		World w(16);
		w.mSystem.SetGravity(Vec3::sZero());
		w.mSystem.GetPhysicsSettings().mAllowSleeping = false;
		w.mSystem.GetPhysicsSettings().mApplyGyroscopicForce = inGyro;
		BodyCreationSettings s(new BoxShape(Vec3(0.5f, 0.5f, 0.5f)), RVec3(0, 0, 0), Quat::sIdentity(),
		                       EMotionType::Dynamic, LAYER_MOVING);
		s.mLinearDamping = 0.0f; s.mAngularDamping = 0.0f; s.mAllowSleeping = false;
		s.mApplyGyroscopicForce = inGyro;
		s.mMaxAngularVelocity = 1000.0f;
		BodyID id = w.mSystem.CreateAndAddBody(s);
		Body *b = w.mSystem.TryGetBody(id);
		MotionProperties *mp = b->GetMotionProperties();
		mp->mInvMass = 1.0f;
		mp->mInvInertiaDiagonal = Vec3(1.0f, 0.5f, 1.0f / 3.0f);      // I = 1 / 2 / 3
		mp->mInertiaRotation = Quat::sIdentity();
		b->SetAngularVelocity(Vec3(0.02f, 5.0f, 0.02f));

		Vec3 inertia(1.0f, 2.0f, 3.0f);
		auto Local = [&]() { return b->GetRotation().InverseRotate(b->GetAngularVelocity()); };
		Vec3 w0 = Local();
		float e0 = 0.5f * w0.Dot(w0 * inertia), l0 = (w0 * inertia).Length();

		outFlips = 0;
		float sign = 0.0f;
		for (int t = 0; t < 1800; ++t)                                 // 30 s
		{
			w.Step(1);
			b = w.mSystem.TryGetBody(id);
			Vec3 wl = Local();
			if (Abs(wl.y) > 2.5f)
			{
				float sg = wl.y > 0.0f ? 1.0f : -1.0f;
				if (sign != 0.0f && sg != sign) ++outFlips;
				sign = sg;
			}
		}
		Vec3 wn = Local();
		float e1 = 0.5f * wn.Dot(wn * inertia), l1 = (wn * inertia).Length();
		outEnergyErr = e1 / e0 - 1.0f;
		outMomentumErr = l1 / l0 - 1.0f;
	};

	int flips_on = 0, flips_off = 0;
	float e_on = 0, l_on = 0, e_off = 0, l_off = 0;
	Run(true, flips_on, e_on, l_on);
	Run(false, flips_off, e_off, l_off);

	CHECK_MSG(flips_on >= 3, "mit gyroskopischen Kraeften muss der Koerper periodisch umklappen");
	CHECK_MSG(flips_off == 0, "ohne sie darf er es NICHT — sonst misst der Test etwas anderes");
	// §11.1 implizit geloest: beides muss erhalten bleiben. Der vorherige EXPLIZITE
	// Schritt lieferte hier +18.3 % Energie und +8.8 % Drehimpuls.
	CHECK_MSG(Abs(l_on) < 0.01f, "der Drehimpuls eines kraeftefreien Koerpers muss erhalten bleiben");
	CHECK_MSG(Abs(e_on) < 0.02f, "die Rotationsenergie muss erhalten bleiben");
	std::printf("\n      Gyro an: %d Umklapper, Energie %+.3f %%, Drehimpuls %+.3f %% | Gyro aus: %d Umklapper ",
		flips_on, 100.0 * e_on, 100.0 * l_on, flips_off);
}

// A7: Der Turm-Test mit Sleeping deckt die Langzeit-Instabilitaet nicht auf —
// der Turm schlaeft vorher ein. Dieser Test laeuft OHNE Sleeping und mit der
// Substep-Zahl, bei der er nachweislich stabil ist (Docs/ABWEICHUNGEN.md A7).
TEST_CASE("S4 Solver", "20-Block-Turm steht 60 s OHNE Sleeping (A7)")
{
	World w;
	w.mSystem.GetPhysicsSettings().mAllowSleeping = false;
	w.mSystem.GetPhysicsSettings().mNumSubSteps = 8;      // siehe A7: ab 8 Substeps stabil
	w.AddGround();
	std::vector<BodyID> ids;
	const int n = 20;
	for (int i = 0; i < n; ++i) ids.push_back(w.AddBox(Vec3(0.5f, 0.25f, 0.5f), RVec3(0, 0.25f + i * 0.5f, 0)));

	uint total_misses = 0, total_recovered = 0;
	for (int t = 0; t < 3600; ++t)
	{
		w.Step(1);
		total_misses += w.mSystem.GetNumWarmStartMisses();
		total_recovered += w.mSystem.GetNumWarmStartRecovered();
	}
	float worst_r = 0.0f, worst_dy = 0.0f;
	for (int i = 0; i < n; ++i)
	{
		const Body *b = w.mSystem.TryGetBody(ids[i]);
		worst_r = Max(worst_r, Vec3((float)b->GetPosition().x, 0, (float)b->GetPosition().z).Length());
		worst_dy = Max(worst_dy, Abs((float)b->GetPosition().y - (0.25f + i * 0.5f)));
	}
	CHECK_MSG(worst_r < 0.2f, "der Turm darf ueber 60 s nicht seitlich wegkippen");
	CHECK_MSG(worst_dy < 0.15f, "und nicht durchsacken");
	std::printf("\n      60 s ohne Sleeping: seitlich %.5f m, Senkung %.5f m, %u Warm-Start-Fehlschlaege (%u gerettet) ",
		(double)worst_r, (double)worst_dy, total_misses, total_recovered);
}

// ---------------------------------------------------------------- A34 Zylinder-Auflage
// Der Bug: CylinderShape/TaperedCylinderShape lieferten ihre Deckflaeche
// ANDERSHERUM gewickelt als Box/ConvexHull/Triangle. Die Seitenebenen des
// Reference Face entstehen in CollideConvexVsConvex aus edge x ref_face_n —
// mit umgekehrter Wicklung zeigen sie nach INNEN, Sutherland-Hodgman behaelt
// das Komplement und liefert ein LEERES Polygon. Der Kontakt fiel damit auf
// den einen GJK-Zeugenpunkt zurueck (Feature-ID 3), der pro Frame ueber die
// ganze Deckflaeche sprang.
//
// Gemessen VOR dem Fix (900 Ticks, g=-9.81, Kiste auf Zylinder):
//   Manifold: n=1, ID dauerhaft 0x00000003, Punkt wanderte Tick fuer Tick
//   zwischen (0.37,-0.32) und (-0.29,0.26), Eindringtiefe pendelte 24/41 mm,
//   |v_zyl| = 0.386 m/s, |v_box| = 0.267 m/s, kein Einschlafen.
// NACH dem Fix: n=4, IDs konstant, Eindringtiefe 1.1 mm, |v| = 0.

TEST_CASE("S4 Solver", "Kiste auf Zylinder kommt zur Ruhe")
{
	World w;
	w.AddGround();
	BodyCreationSettings cs(new CylinderShape(0.5f, 0.5f, 0.05f), RVec3(0, 0.5f, 0), Quat::sIdentity(), EMotionType::Dynamic, LAYER_MOVING);
	cs.mFriction = 0.6f; cs.mLinearDamping = 0.0f; cs.mAngularDamping = 0.0f;
	BodyID cyl = w.mSystem.CreateAndAddBody(cs);
	BodyID box = w.AddBox(Vec3(0.5f, 0.5f, 0.5f), RVec3(0, 1.6f, 0));

	w.Step(900);

	const Body *bc = w.mSystem.TryGetBody(cyl);
	const Body *bb = w.mSystem.TryGetBody(box);
	CHECK_MSG(bc->GetLinearVelocity().Length() < 0.001f, "der Zylinder muss nach 900 Ticks stillstehen");
	CHECK_MSG(bb->GetLinearVelocity().Length() < 0.001f, "die Kiste darauf ebenso");
	// Ein Ein-Punkt-Manifold traegt die Last nicht: der Zylinder sackte ~25 mm ein.
	CHECK_NEAR((float)bc->GetPosition().y, 0.5f, 0.01);
	CHECK_NEAR((float)bb->GetPosition().y, 1.5f, 0.02);
	// Und er darf nicht ueber den Boden wandern.
	CHECK_MSG(Vec3((float)bc->GetPosition().x, 0, (float)bc->GetPosition().z).Length() < 0.02f,
	          "der Zylinder darf nicht seitlich wegwandern");
	std::printf("\n      |v_zyl|=%.5f |v_box|=%.5f y_zyl=%.5f ",
		(double)bc->GetLinearVelocity().Length(), (double)bb->GetLinearVelocity().Length(), (double)bc->GetPosition().y);
}

TEST_CASE("S4 Solver", "Zylinder bleibt auch unter 20-facher Schwerkraft ruhig")
{
	// Der Ein-Punkt-Kontakt wurde LASTABHAENGIG instabil: bei g=-9.81 schlief ein
	// einzelner Zylinder noch ein, bei g=-196 nicht mehr (gemessen |v|=1.735).
	World w;
	w.mSystem.SetGravity(Vec3(0, -196.0f, 0));
	w.AddGround();
	BodyCreationSettings cs(new CylinderShape(0.5f, 0.5f, 0.05f), RVec3(0, 0.5f, 0), Quat::sIdentity(), EMotionType::Dynamic, LAYER_MOVING);
	cs.mFriction = 0.6f; cs.mLinearDamping = 0.0f; cs.mAngularDamping = 0.0f;
	BodyID cyl = w.mSystem.CreateAndAddBody(cs);

	w.Step(900);

	const Body *b = w.mSystem.TryGetBody(cyl);
	CHECK_MSG(b->GetLinearVelocity().Length() < 0.001f, "auch unter hoher Auflagelast muss der Zylinder ruhig liegen");
	CHECK_NEAR((float)b->GetPosition().y, 0.5f, 0.02);
	std::printf("\n      g=-196: |v|=%.5f y=%.5f ", (double)b->GetLinearVelocity().Length(), (double)b->GetPosition().y);
}

TEST_CASE("S4 Solver", "Zylinder-Auflage liefert ein Vier-Punkt-Manifold")
{
	// Der schaerfste Waechter: nicht die Folge (Zittern), sondern die Ursache.
	// Ein Ein-Punkt-Manifold auf einer flachen Auflage ist der Fehler selbst.
	struct Peek final : public ContactListener
	{
		uint mNumPoints = 0;
		uint32 mID0 = 0;
		void OnContactAdded(const Body &, const Body &, const ContactManifold &m, ContactSettings &) override
		{ mNumPoints = m.mNumPoints; mID0 = m.mNumPoints > 0 ? m.mPoints[0].mFeatureID : 0; }
		void OnContactPersisted(const Body &a, const Body &b, const ContactManifold &m, ContactSettings &s) override
		{ OnContactAdded(a, b, m, s); }
	} peek;

	World w;
	w.mSystem.SetContactListener(&peek);
	w.mSystem.GetPhysicsSettings().mAllowSleeping = false;   // sonst gibt es ab Tick ~60 keine Kontakte mehr
	w.AddGround();
	BodyCreationSettings cs(new CylinderShape(0.5f, 0.5f, 0.05f), RVec3(0, 0.5f, 0), Quat::sIdentity(), EMotionType::Dynamic, LAYER_MOVING);
	cs.mFriction = 0.6f; cs.mLinearDamping = 0.0f; cs.mAngularDamping = 0.0f;
	w.mSystem.CreateAndAddBody(cs);

	w.Step(300);

	CHECK_MSG(peek.mNumPoints == 4, "die Deckflaeche eines liegenden Zylinders muss 4 Kontaktpunkte tragen");
	// 3 = der Notausgang "geclipptes Polygon leer" in CollideConvexVsConvex.
	CHECK_MSG(peek.mID0 != 3u, "der Kontakt darf nicht auf den Ein-Punkt-Notfall zurueckfallen");
	std::printf("\n      Manifold-Punkte=%u erste Feature-ID=0x%08x ", peek.mNumPoints, peek.mID0);
}
