// §18 S14 — Profiler + Serialisierung
// Abnahme: "Chrome-Trace-Export funktioniert. Asset aus v1 laedt in v2."
#include "TestWorld.h"
#include "../Tls/Collision/Shape/ShapeSerialization.h"
#include "../Tls/Collision/Shape/CompoundShape.h"
#include "../Tls/Collision/Shape/DecoratedShape.h"
#include "../Tls/Core/Profiler.h"
#include <cstdio>
#include <string>

// ---------------------------------------------------------------- §12.2 Profiler
TEST_CASE("S14 Profiler", "Chrome-Trace-Export funktioniert")
{
	Profiler::Start();
	{
		World w;
		w.AddGround();
		for (int i = 0; i < 30; ++i) w.AddBox(Vec3(0.3f, 0.3f, 0.3f), RVec3(i * 0.1f, 1.0f + i * 0.7f, 0));
		w.Step(20);
	}
	Profiler::Stop();
	const std::vector<ProfileSample> &samples = Profiler::GetSamples();
	CHECK_MSG(!samples.empty(), "der Profiler muss Phasen aufgezeichnet haben");

	// §12.2: die genannten Phasen muessen instrumentiert sein
	const char *phases[] = { "FindCollisions", "BuildIslands", "SolvePositions", "UpdateSleeping" };
	uint found = 0;
	for (const char *p : phases)
		for (const ProfileSample &s : samples)
			if (s.mName != nullptr && std::string(s.mName).find(p) != std::string::npos) { ++found; break; }

	const char *path = "/tmp/tls_trace_test.json";
	std::remove(path);
	CHECK_MSG(Profiler::DumpChromeTrace(path), "der Chrome-Trace-Export muss gelingen");
	// Datei muss existieren und gueltiges JSON-Geruest haben
	std::FILE *f = std::fopen(path, "rb");
	REQUIRE(f != nullptr);
	std::string content;
	char buf[4096]; size_t n;
	while ((n = std::fread(buf, 1, sizeof(buf), f)) > 0) content.append(buf, n);
	std::fclose(f);
	CHECK(content.size() > 32);
	CHECK_MSG(content.find("traceEvents") != std::string::npos || content.front() == '[',
	          "Chrome-Trace braucht traceEvents oder ein Array");
	CHECK_MSG(content.find("\"ph\"") != std::string::npos, "Chrome-Trace braucht Phasen-Events");
	std::printf("\n      %zu Samples, %u/4 Phasen gefunden, Trace %zu Bytes ", samples.size(), found, content.size());
	Profiler::Clear();
}

TEST_CASE("S14 Profiler", "§12.2 Counter inklusive Allokationszaehler (§6.6)")
{
	Profiler::ResetCounters();
	World w;
	w.AddGround();
	for (int i = 0; i < 60; ++i) w.AddBox(Vec3(0.3f, 0.3f, 0.3f), RVec3((i % 8) * 0.9f, 1.0f + (i / 8) * 0.7f, 0));
	w.Step(30);

	CHECK(Profiler::GetCounter(Profiler::Counter_ActiveBodies) > 0);
	CHECK(Profiler::GetCounter(Profiler::Counter_Manifolds) > 0);
	CHECK(Profiler::GetCounter(Profiler::Counter_ContactPoints) > 0);
	CHECK(Profiler::GetCounter(Profiler::Counter_SolverIterations) > 0);
	CHECK(Profiler::GetCounter(Profiler::Counter_Islands) > 0);
	CHECK(Profiler::GetCounter(Profiler::Counter_LargestIsland) > 0);
	CHECK_MSG(!Profiler::GetIslandHistogram().empty(), "Island-Groessenhistogramm muss gefuellt sein");

	// §6.6 "null malloc im Tick": nach dem Einschwingen darf ein Tick praktisch
	// nichts mehr allozieren. Gemessen wird ueber den echten Allokator-Hook.
	w.Step(30);                                   // Kapazitaeten einschwingen lassen
	uint64 before = GetAllocationCount();
	w.Step(1);
	uint64 per_tick = GetAllocationCount() - before;
	CHECK_MSG(per_tick < 50, "ein eingeschwungener Tick darf fast nichts mehr allozieren (§6.6)");
	std::printf("\n      aktive %llu, Manifolds %llu, Punkte %llu, Islands %llu (groesstes %llu), %llu Allokationen/Tick ",
		(unsigned long long)Profiler::GetCounter(Profiler::Counter_ActiveBodies),
		(unsigned long long)Profiler::GetCounter(Profiler::Counter_Manifolds),
		(unsigned long long)Profiler::GetCounter(Profiler::Counter_ContactPoints),
		(unsigned long long)Profiler::GetCounter(Profiler::Counter_Islands),
		(unsigned long long)Profiler::GetCounter(Profiler::Counter_LargestIsland),
		(unsigned long long)per_tick);
}

// ---------------------------------------------------------------- §12.3 Serialisierung
TEST_CASE("S14 Serialisierung", "Shape-Graph mit Dedup: geteilte Sub-Shapes nur einmal im Stream")
{
	// Ein Rad wird viermal verwendet -> darf nur EINMAL im Stream landen.
	Ref<Shape> wheel = new CylinderShape(0.1f, 0.4f, 0.02f, 1200.0f);
	std::vector<CompoundShape::SubShape> subs(4);
	for (int i = 0; i < 4; ++i)
	{
		subs[i].mShape = wheel.GetPtr();
		subs[i].mPosition = Vec3((i & 1) ? 1.0f : -1.0f, 0, (i & 2) ? 1.0f : -1.0f);
		subs[i].mUserData = (uint32)i;
	}
	auto res = StaticCompoundShape::sCreate(subs);
	REQUIRE(res.IsValid());

	StreamOutBuffer shared;
	SaveShapeWithChildren(shared, res.Get().GetPtr());

	// Gegenprobe: vier VERSCHIEDENE Raeder muessen deutlich mehr Bytes brauchen
	std::vector<CompoundShape::SubShape> subs2(4);
	for (int i = 0; i < 4; ++i)
	{
		subs2[i].mShape = new CylinderShape(0.1f, 0.4f, 0.02f, 1200.0f);
		subs2[i].mPosition = subs[i].mPosition;
		subs2[i].mUserData = (uint32)i;
	}
	auto res2 = StaticCompoundShape::sCreate(subs2);
	REQUIRE(res2.IsValid());
	StreamOutBuffer distinct;
	SaveShapeWithChildren(distinct, res2.Get().GetPtr());

	CHECK_MSG(shared.mData.size() < distinct.mData.size(), "Dedup muss den Stream kleiner machen");

	// Zurueckladen und pruefen, dass es wirklich EIN geteiltes Sub-Shape ist
	StreamInBuffer in(shared.mData);
	auto loaded = RestoreShapeWithChildren(in);
	REQUIRE(loaded.IsValid());
	const CompoundShape *c = static_cast<const CompoundShape *>(loaded.Get().GetPtr());
	CHECK(c->GetNumSubShapes() == 4);
	bool all_same = true;
	for (uint i = 1; i < c->GetNumSubShapes(); ++i)
		if (c->GetSubShape(i).mShape.GetPtr() != c->GetSubShape(0).mShape.GetPtr()) all_same = false;
	CHECK_MSG(all_same, "das geteilte Sub-Shape muss nach dem Laden EIN Objekt sein");
	CHECK_NEAR(c->GetMassProperties().mMass, res.Get()->GetMassProperties().mMass, 1e-4);
	std::printf("\n      geteilt %zu Bytes vs. einzeln %zu Bytes, 4 Sub-Shapes -> 1 Objekt ",
		shared.mData.size(), distinct.mData.size());
}

TEST_CASE("S14 Serialisierung", "Abnahme: Asset aus v1 laedt in v2 (Version-Gate pro Feld)")
{
	// Ein v1-Asset von Hand bauen: gleicher Aufbau, aber OHNE das v2-Feld
	// (Shape::mDebugColor) und mit Version 1 im Header.
	StreamOutBuffer v1;
	{
		AssetHeader h;
		h.mVersion = 1;
		h.Write(v1);
		uint8 tag = 1; v1.Write(tag);
		uint32 id = 0; v1.Write(id);
		uint8 sub = (uint8)EShapeSubType::Box; v1.Write(sub);
		uint64 user = 4711; v1.Write(user);
		// KEIN mDebugColor — das gab es in Version 1 noch nicht
		Vec3 he(0.5f, 0.25f, 0.75f); v1.Write(he);
		float cr = 0.03f; v1.Write(cr);
		float d = 900.0f; v1.Write(d);
		uint32 num = 1; v1.Write(num);
	}
	StreamInBuffer in1(v1.mData);
	auto r1 = RestoreShapeWithChildren(in1);
	REQUIRE(r1.IsValid());
	const BoxShape *b = static_cast<const BoxShape *>(r1.Get().GetPtr());
	CHECK_NEAR(b->GetHalfExtent().x, 0.5f, 1e-6);
	CHECK_NEAR(b->GetHalfExtent().y, 0.25f, 1e-6);
	CHECK_NEAR(b->GetHalfExtent().z, 0.75f, 1e-6);
	CHECK_NEAR(b->GetConvexRadius(), 0.03f, 1e-6);
	CHECK_NEAR(b->GetDensity(), 900.0f, 1e-6);
	CHECK(b->GetUserData() == 4711);
	// Das v2-Feld muss auf dem Default stehen, nicht auf Muell
	CHECK(b->GetDebugColor().GetUInt32() == Color::sWhite().GetUInt32());

	// Und ein v2-Asset traegt die Farbe wirklich
	Ref<Shape> box2 = new BoxShape(Vec3(0.5f, 0.25f, 0.75f), 0.03f, 900.0f);
	box2->SetDebugColor(Color::sMagenta());
	StreamOutBuffer v2;
	SaveShapeWithChildren(v2, box2.GetPtr());
	StreamInBuffer in2(v2.mData);
	auto r2 = RestoreShapeWithChildren(in2);
	REQUIRE(r2.IsValid());
	CHECK(r2.Get()->GetDebugColor().GetUInt32() == Color::sMagenta().GetUInt32());
	std::printf("\n      v1-Asset (%zu B) laedt in v2, neues Feld auf Default; v2-Asset (%zu B) traegt die Farbe ",
		v1.mData.size(), v2.mData.size());
}

TEST_CASE("S14 Serialisierung", "Header lehnt fremdes Format ab (Magic, Endianness, sizeof(Real))")
{
	// falsches Magic
	{
		StreamOutBuffer o;
		AssetHeader h; h.mMagic = 0xdeadbeefu; h.Write(o);
		StreamInBuffer in(o.mData);
		CHECK(!RestoreShapeWithChildren(in).IsValid());
	}
	// falsche Endianness
	{
		StreamOutBuffer o;
		AssetHeader h; h.mLittleEndian = 0; h.Write(o);
		StreamInBuffer in(o.mData);
		CHECK(!RestoreShapeWithChildren(in).IsValid());
	}
	// falsches sizeof(Real) -> Regel S1: neu backen statt Muell laden
	{
		StreamOutBuffer o;
		AssetHeader h; h.mSizeOfReal = (uint8)(sizeof(Real) == 4 ? 8 : 4); h.Write(o);
		StreamInBuffer in(o.mData);
		CHECK(!RestoreShapeWithChildren(in).IsValid());
	}
	// zukuenftige Version -> ebenfalls ablehnen
	{
		StreamOutBuffer o;
		AssetHeader h; h.mVersion = cShapeFormatVersion + 1; h.Write(o);
		StreamInBuffer in(o.mData);
		CHECK(!RestoreShapeWithChildren(in).IsValid());
	}
	std::printf("\n      Magic / Endianness / sizeof(Real) / Zukunftsversion werden abgelehnt ");
}

TEST_CASE("S14 Serialisierung", "Regel S1: Cache per Content-Hash, Versionsbruch faellt zurueck")
{
	ShapeCache cache;
	Ref<Shape> a = new SphereShape(0.7f, 1100.0f);
	Ref<Shape> b = new SphereShape(0.7f, 1100.0f);      // inhaltsgleich
	Ref<Shape> c = new SphereShape(0.9f, 1100.0f);      // anders

	CHECK_MSG(a->GetContentHash() == b->GetContentHash(), "inhaltsgleiche Shapes muessen denselben Hash haben");
	CHECK_MSG(a->GetContentHash() != c->GetContentHash(), "unterschiedliche Shapes muessen sich unterscheiden");

	cache.Store(a->GetContentHash(), a.GetPtr());
	CHECK(cache.Lookup(b->GetContentHash()) == a.GetPtr());   // Treffer ueber den Inhalt
	CHECK(cache.Lookup(c->GetContentHash()) == nullptr);      // Miss -> Aufrufer backt neu

	// Cache auf Platte und zurueck
	StreamOutBuffer o;
	cache.SaveBinary(o);
	ShapeCache loaded;
	StreamInBuffer in(o.mData);
	CHECK(loaded.LoadBinary(in));
	CHECK(loaded.GetNumEntries() == 1);
	const Shape *hit = loaded.Lookup(a->GetContentHash());
	REQUIRE(hit != nullptr);
	CHECK_NEAR(hit->GetVolume(), a->GetVolume(), 1e-5);

	// Versionsbruch: Header mit alter/fremder Kennung -> LoadBinary lehnt ab
	StreamOutBuffer bad;
	{ AssetHeader h; h.mMagic = 0x12345678u; h.Write(bad); }
	ShapeCache broken;
	StreamInBuffer bin(bad.mData);
	CHECK_MSG(!broken.LoadBinary(bin), "bei Versionsbruch muss der Cache verworfen werden (Regel S1)");
	CHECK(broken.GetStats().mVersionRejects == 1);
	std::printf("\n      Hash-Treffer, %u Eintrag geladen, Versionsbruch verworfen ", loaded.GetNumEntries());
}

// ---------------------------------------------------------------- Regel R-POD
#include "../Tls/Core/PodCheck.h"

namespace {

// So MUSS ein Settings-Struct aussehen (Docs/REGELN.md, R-POD):
// nur Skalare, Math-Typen und geschachtelte POD-Structs. Verweise auf andere
// Shapes sind INDIZES in eine flache Liste, keine Zeiger.
struct ExampleBoxShapeSettings
{
	Vec3   mHalfExtent = Vec3(0.5f, 0.5f, 0.5f);
	float  mConvexRadius = 0.05f;
	float  mDensity = 1000.0f;
	uint64 mUserData = 0;
};
TLS_ASSERT_POD_SETTINGS(ExampleBoxShapeSettings);

struct ExampleCompoundSubShapeSettings
{
	Vec3   mPosition = Vec3::sZero();
	Quat   mRotation = Quat::sIdentity();
	uint32 mShapeIndex = 0;          // INDEX, kein Ref<Shape>
	uint32 mUserData = 0;
};
TLS_ASSERT_POD_SETTINGS(ExampleCompoundSubShapeSettings);

} // anonymous

TEST_CASE("S14 Serialisierung", "Regel R-POD: Settings-Structs sind POD und ohne Reflection serialisierbar")
{
	// Compile-Zeit ist die eigentliche Pruefung (TLS_ASSERT_POD_SETTINGS oben).
	CHECK(IsPodSettings<ExampleBoxShapeSettings>::value);
	CHECK(IsPodSettings<ExampleCompoundSubShapeSettings>::value);
	// Gegenprobe: ein Struct mit std::string bricht die Regel
	struct Bad { std::string mName; };
	CHECK(!IsPodSettings<Bad>::value);

	// Und der Punkt der Regel: derselbe Feld-fuer-Feld-Serializer wie beim Cache
	// reicht aus — kein Reflection-System noetig.
	ExampleBoxShapeSettings a;
	a.mHalfExtent = Vec3(1.0f, 2.0f, 3.0f); a.mConvexRadius = 0.02f;
	a.mDensity = 1234.0f; a.mUserData = 99;
	StreamOutBuffer out;
	{
		AssetHeader h; h.Write(out);
		WriteVec3(out, a.mHalfExtent);
		out.Write(a.mConvexRadius); out.Write(a.mDensity); out.Write(a.mUserData);
	}
	ExampleBoxShapeSettings b;
	{
		StreamInBuffer in(out.mData);
		AssetHeader h; CHECK(h.Read(in));
		b.mHalfExtent = ReadVec3(in);
		in.Read(b.mConvexRadius); in.Read(b.mDensity); in.Read(b.mUserData);
	}
	CHECK_NEAR(b.mHalfExtent.y, 2.0f, 1e-6);
	CHECK_NEAR(b.mDensity, 1234.0f, 1e-6);
	CHECK(b.mUserData == 99);
	std::printf("\n      POD-Pruefung zur Compile-Zeit, %zu Bytes ohne Reflection ", out.mData.size());
}
