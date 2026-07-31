// §12.3 Cache-Pfad fuer die TEUREN Shapes (Mesh, HeightField, ConvexHull).
// Der Cache existierte zuerst nur fuer Box/Sphere/Capsule — dort ist er wertlos,
// der "Bake" sind drei Floats. Gemessen wird deshalb, was er dort spart, wo der
// Bake wirklich etwas kostet: BVH-Bau, Active-Edges, QuickHull.
#include "TestWorld.h"
#include "../Tal/Collision/Shape/ShapeSerialization.h"
#include "../Tal/Collision/Shape/MeshShape.h"
#include "../Tal/Collision/Shape/HeightFieldShape.h"
#include "../Tal/Collision/Shape/ConvexHullShape.h"
#include "../Tal/Collision/Shape/CompoundShape.h"

namespace {

// Gitter-Mesh mit inN x inN Feldern -> 2*inN^2 Dreiecke
void BuildGrid(uint inN, std::vector<Vec3> &outVerts, std::vector<IndexedTriangle> &outTris)
{
	outVerts.clear(); outTris.clear();
	CounterRNG rng(99);
	for (uint z = 0; z <= inN; ++z)
		for (uint x = 0; x <= inN; ++x)
			outVerts.push_back(Vec3((float)x * 0.5f, rng.NextFloat(-0.3f, 0.3f), (float)z * 0.5f));
	for (uint z = 0; z < inN; ++z)
		for (uint x = 0; x < inN; ++x)
		{
			uint32 i0 = z * (inN + 1) + x, i1 = i0 + 1, i2 = i0 + inN + 1, i3 = i2 + 1;
			IndexedTriangle a, b;
			a.mIdx[0] = i0; a.mIdx[1] = i2; a.mIdx[2] = i1;
			b.mIdx[0] = i1; b.mIdx[1] = i2; b.mIdx[2] = i3;
			outTris.push_back(a); outTris.push_back(b);
		}
}

double MS(std::chrono::steady_clock::time_point a, std::chrono::steady_clock::time_point b)
{ return std::chrono::duration<double, std::milli>(b - a).count(); }

} // anonymous

TEST_CASE("S14 Cache", "Mesh: Cache laedt schneller als der BVH-Bake und liefert dasselbe")
{
	std::vector<Vec3> verts; std::vector<IndexedTriangle> tris;
	BuildGrid(90, verts, tris);                    // 16.200 Dreiecke

	auto t0 = std::chrono::steady_clock::now();
	auto baked = MeshShape::sCreate(verts, tris);
	auto t1 = std::chrono::steady_clock::now();
	REQUIRE(baked.IsValid());
	double bake_ms = MS(t0, t1);

	StreamOutBuffer out;
	SaveShapeWithChildren(out, baked.Get().GetPtr());

	auto t2 = std::chrono::steady_clock::now();
	StreamInBuffer in(out.mData);
	auto loaded = RestoreShapeWithChildren(in);
	auto t3 = std::chrono::steady_clock::now();
	REQUIRE(loaded.IsValid());
	double load_ms = MS(t2, t3);

	const MeshShape *a = static_cast<const MeshShape *>(baked.Get().GetPtr());
	const MeshShape *b = static_cast<const MeshShape *>(loaded.Get().GetPtr());
	CHECK(b->GetNumTriangles() == a->GetNumTriangles());
	CHECK(b->GetStats().mNumTriangles == a->GetStats().mNumTriangles);
	// Active-Edges muessen mitkommen, nicht neu berechnet werden
	CHECK(b->GetBuildStats().mNumActiveEdges == a->GetBuildStats().mNumActiveEdges);

	// Das BVH muss funktionieren: derselbe Strahl trifft dasselbe Dreieck
	uint same = 0, tested = 0;
	CounterRNG rng(5);
	for (int i = 0; i < 200; ++i)
	{
		Vec3 o(rng.NextFloat(1, 43), 5.0f, rng.NextFloat(1, 43));
		RayCast ray(ToRVec3(o), Vec3(0, -20, 0));
		RayCastResult ha, hb;
		bool oka = a->CastRay(ray, SubShapeIDCreator(), ha);
		bool okb = b->CastRay(ray, SubShapeIDCreator(), hb);
		if (oka || okb) ++tested;
		if (oka == okb && (!oka || (ha.mSubShapeID2 == hb.mSubShapeID2 && ha.mFraction == hb.mFraction))) ++same;
	}
	CHECK_MSG(tested > 100, "die Teststrahlen muessen das Mesh treffen");
	CHECK_MSG(same == 200, "Cache-Mesh und gebackenes Mesh muessen identisch antworten");
	CHECK_MSG(load_ms < bake_ms, "der Cache muss schneller sein als der Bake — sonst ist er sinnlos");
	std::printf("\n      %u Dreiecke: Bake %.2f ms vs Cache-Laden %.2f ms (%.1fx), %zu Bytes ",
		a->GetNumTriangles(), bake_ms, load_ms, bake_ms / Max(load_ms, 1e-6), out.mData.size());
}

TEST_CASE("S14 Cache", "ConvexHull: Cache spart den QuickHull-Lauf")
{
	CounterRNG rng(77);
	std::vector<Vec3> pts;
	for (int i = 0; i < 2000; ++i)
		pts.push_back(Vec3(rng.NextFloat(-1, 1), rng.NextFloat(-1, 1), rng.NextFloat(-1, 1)));

	auto t0 = std::chrono::steady_clock::now();
	auto baked = ConvexHullShape::sCreate(pts, 0.02f, 1000.0f);
	auto t1 = std::chrono::steady_clock::now();
	REQUIRE(baked.IsValid());
	double bake_ms = MS(t0, t1);

	StreamOutBuffer out;
	SaveShapeWithChildren(out, baked.Get().GetPtr());
	auto t2 = std::chrono::steady_clock::now();
	StreamInBuffer in(out.mData);
	auto loaded = RestoreShapeWithChildren(in);
	auto t3 = std::chrono::steady_clock::now();
	REQUIRE(loaded.IsValid());
	double load_ms = MS(t2, t3);

	const ConvexHullShape *a = static_cast<const ConvexHullShape *>(baked.Get().GetPtr());
	const ConvexHullShape *b = static_cast<const ConvexHullShape *>(loaded.Get().GetPtr());
	CHECK(b->GetNumPoints() == a->GetNumPoints());
	CHECK(b->GetNumFaces() == a->GetNumFaces());
	CHECK_NEAR(b->GetVolume(), a->GetVolume(), 1e-5 * Max(a->GetVolume(), 1.0f));
	CHECK_NEAR(b->GetMassProperties().mMass, a->GetMassProperties().mMass, 1e-4 * a->GetMassProperties().mMass);
	CHECK_NEAR(b->GetInnerRadius(), a->GetInnerRadius(), 1e-6);
	CHECK_NEAR(b->GetConvexRadius(), a->GetConvexRadius(), 1e-6);
	// Support-Funktion muss identisch antworten (haengt am Shrink-Wrap)
	uint same = 0;
	for (int i = 0; i < 200; ++i)
	{
		Vec3 d = Vec3(rng.NextFloat(-1, 1), rng.NextFloat(-1, 1), rng.NextFloat(-1, 1)).NormalizedOr(Vec3::sAxisY());
		if (a->GetSupportUnscaled(d) == b->GetSupportUnscaled(d)) ++same;
	}
	CHECK_MSG(same == 200, "die Support-Funktion muss nach dem Laden identisch sein");
	CHECK_MSG(load_ms < bake_ms, "der Cache muss den QuickHull-Lauf sparen");
	std::printf("\n      2000 Punkte -> %u Ecken/%u Flaechen: Bake %.2f ms vs Cache %.2f ms (%.1fx) ",
		a->GetNumPoints(), a->GetNumFaces(), bake_ms, load_ms, bake_ms / Max(load_ms, 1e-6));
}

TEST_CASE("S14 Cache", "HeightField: Cache uebernimmt Samples und Bounds")
{
	const uint n = 257;
	std::vector<float> heights(n * n);
	CounterRNG rng(21);
	for (uint i = 0; i < n * n; ++i) heights[i] = rng.NextFloat(0.0f, 4.0f);
	heights[n * 3 + 7] = HeightFieldShape::cNoCollisionValue;      // Loch

	auto baked = HeightFieldShape::sCreate(heights, n, Vec3(-64, 0, -64), Vec3(0.5f, 1.0f, 0.5f));
	REQUIRE(baked.IsValid());

	StreamOutBuffer out;
	SaveShapeWithChildren(out, baked.Get().GetPtr());
	StreamInBuffer in(out.mData);
	auto loaded = RestoreShapeWithChildren(in);
	REQUIRE(loaded.IsValid());

	const HeightFieldShape *a = static_cast<const HeightFieldShape *>(baked.Get().GetPtr());
	const HeightFieldShape *b = static_cast<const HeightFieldShape *>(loaded.Get().GetPtr());
	CHECK(b->GetSampleCount() == a->GetSampleCount());
	CHECK_MSG(b->IsHole(7, 3) == a->IsHole(7, 3), "Loecher muessen erhalten bleiben");
	uint same = 0;
	for (uint i = 0; i < 500; ++i)
	{
		uint x = i % n, z = (i * 7) % n;
		if (a->GetHeight(x, z) == b->GetHeight(x, z)) ++same;
	}
	CHECK(same == 500);
	AABox ba = a->GetLocalBounds(), bb = b->GetLocalBounds();
	CHECK_NEAR(ba.mMin.y, bb.mMin.y, 1e-6);
	CHECK_NEAR(ba.mMax.y, bb.mMax.y, 1e-6);
	std::printf("\n      %u x %u Samples, %zu Bytes, Bounds und Loecher identisch ", n, n, out.mData.size());
}

TEST_CASE("S14 Cache", "Teure Shapes im Compound: Dedup greift auch dort")
{
	std::vector<Vec3> verts; std::vector<IndexedTriangle> tris;
	BuildGrid(30, verts, tris);
	auto mesh = MeshShape::sCreate(verts, tris);
	REQUIRE(mesh.IsValid());

	std::vector<CompoundShape::SubShape> subs(3);
	for (int i = 0; i < 3; ++i)
	{
		subs[i].mShape = mesh.Get().GetPtr();          // DREIMAL dasselbe Mesh
		subs[i].mPosition = Vec3((float)i * 20.0f, 0, 0);
	}
	auto comp = StaticCompoundShape::sCreate(subs);
	REQUIRE(comp.IsValid());

	StreamOutBuffer out;
	SaveShapeWithChildren(out, comp.Get().GetPtr());

	StreamOutBuffer single;
	SaveShapeWithChildren(single, mesh.Get().GetPtr());
	// Dedup: das Compound darf kaum groesser sein als EIN Mesh
	CHECK_MSG(out.mData.size() < single.mData.size() * 3 / 2,
	          "das dreifach verwendete Mesh darf nur einmal im Stream stehen");

	StreamInBuffer in(out.mData);
	auto loaded = RestoreShapeWithChildren(in);
	REQUIRE(loaded.IsValid());
	const CompoundShape *c = static_cast<const CompoundShape *>(loaded.Get().GetPtr());
	CHECK(c->GetNumSubShapes() == 3);
	CHECK(c->GetSubShape(0).mShape.GetPtr() == c->GetSubShape(1).mShape.GetPtr());
	CHECK(c->GetSubShape(1).mShape.GetPtr() == c->GetSubShape(2).mShape.GetPtr());
	std::printf("\n      1 Mesh %zu B, 3x im Compound %zu B (statt %zu B ohne Dedup) ",
		single.mData.size(), out.mData.size(), single.mData.size() * 3);
}

TEST_CASE("S14 Cache", "Mesh-Cache in der Simulation: Kugel rollt identisch")
{
	// Der Cache ist nur dann brauchbar, wenn die SIMULATION identisch laeuft.
	std::vector<Vec3> verts; std::vector<IndexedTriangle> tris;
	BuildGrid(20, verts, tris);
	auto baked = MeshShape::sCreate(verts, tris);
	REQUIRE(baked.IsValid());
	StreamOutBuffer out;
	SaveShapeWithChildren(out, baked.Get().GetPtr());
	StreamInBuffer in(out.mData);
	auto loaded = RestoreShapeWithChildren(in);
	REQUIRE(loaded.IsValid());

	auto Run = [](const Shape *inMesh) {
		World w;
		BodyCreationSettings ms(inMesh, RVec3(0, 0, 0), Quat::sIdentity(), EMotionType::Static, LAYER_STATIC);
		w.mSystem.CreateAndAddBody(ms, false);
		BodyCreationSettings bs(new SphereShape(0.4f), RVec3(2.5f, 4, 2.5f), Quat::sIdentity(), EMotionType::Dynamic, LAYER_MOVING);
		BodyID id = w.mSystem.CreateAndAddBody(bs);
		w.mSystem.TryGetBody(id)->SetLinearVelocity(Vec3(3, 0, 1));
		w.Step(180);
		return w.mSystem.GetStateHash();
	};
	uint64 h1 = Run(baked.Get().GetPtr());
	uint64 h2 = Run(loaded.Get().GetPtr());
	CHECK_MSG(h1 == h2, "die Simulation muss mit dem Cache-Mesh bit-identisch laufen");
	std::printf("\n      Hash %016llx identisch mit gebackenem und geladenem Mesh ", (unsigned long long)h1);
}
