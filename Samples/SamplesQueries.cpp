// Samples/SamplesQueries.cpp — §12.5: Kategorie "Queries" (§11.4).
// Raycasts, Punkt-, Shape- und Sweep-Abfragen samt Sortierregel Q2.
#include "Framework/Sample.h"

using namespace Talos;

namespace {

// Eine Welt mit drei Kugeln auf der x-Achse und einem Boden.
void BuildQueryWorld(SampleContext &c)
{
	c.AddGround();
	for (int i = 0; i < 3; ++i)
		c.mTracked.push_back(c.AddBody(new SphereShape(0.5f), RVec3(2.0f + i * 3.0f, 2, 0), EMotionType::Static));
	// Die Broadphase-Baeume werden sonst erst im ersten Update gebaut; eine
	// Query VOR dem ersten Tick faende dann nichts (S11-Befund).
	c.mSystem.OptimizeBroadPhase();
}

} // namespace

REGISTER_SAMPLE("Queries", "query_ray_closest", "CastRayClosest trifft die naechste Kugel", 1,
	BuildQueryWorld,
	[](SampleContext &c) -> std::string {
		RRayCast ray(ToRVec3(Vec3(-5, 2, 0)), Vec3(30, 0, 0));
		RayCastResult hit;
		if (!c.mSystem.CastRayClosest(ray, hit)) return "kein Treffer";
		// Vorderkante der ersten Kugel bei x = 1,5 -> fraction = 6,5 / 30
		return Near("Trefferabstand", (double)hit.mFraction * 30.0, 6.5, 0.05);
	})

REGISTER_SAMPLE("Queries", "query_ray_all_sorted", "AllHit + Sortierung nach Regel Q2 (§11.4)", 1,
	BuildQueryWorld,
	[](SampleContext &c) -> std::string {
		RRayCast ray(ToRVec3(Vec3(-5, 2, 0)), Vec3(30, 0, 0));
		AllHitCollisionCollector<RayCastResult> collector;
		c.mSystem.CastRay(ray, RayCastSettings(), collector, BroadPhaseLayerFilter(), ObjectLayerFilter(), BodyFilter());
		if (collector.mHits.size() != 3) return "erwartet drei Treffer";
		// Q2: dieselbe Query zweimal muss dieselbe Reihenfolge liefern.
		AllHitCollisionCollector<RayCastResult> again;
		c.mSystem.CastRay(ray, RayCastSettings(), again, BroadPhaseLayerFilter(), ObjectLayerFilter(), BodyFilter());
		for (size_t i = 0; i < collector.mHits.size(); ++i)
			if (!(collector.mHits[i].mBodyID == again.mHits[i].mBodyID)) return "Reihenfolge nicht reproduzierbar (Q2)";
		return std::string();
	})

REGISTER_SAMPLE("Queries", "query_ray_sorted_collector", "SortedCollisionCollector liefert den naechsten zuerst", 1,
	BuildQueryWorld,
	[](SampleContext &c) -> std::string {
		RRayCast ray(ToRVec3(Vec3(-5, 2, 0)), Vec3(30, 0, 0));
		SortedCollisionCollector<RayCastResult> collector;
		c.mSystem.CastRay(ray, RayCastSettings(), collector, BroadPhaseLayerFilter(), ObjectLayerFilter(), BodyFilter());
		if (!collector.HadHit()) return "kein Treffer";
		float prev = -1.0f;
		for (const RayCastResult &h : collector.mHits)
		{
			if (h.mFraction < prev) return "nicht aufsteigend sortiert";
			prev = h.mFraction;
		}
		return Near("naechster Treffer", (double)collector.GetClosest().mFraction * 30.0, 6.5, 0.05);
	})

REGISTER_SAMPLE("Queries", "query_ray_miss", "Strahl daneben: kein Treffer, kein Absturz", 1,
	BuildQueryWorld,
	[](SampleContext &c) -> std::string {
		RRayCast ray(ToRVec3(Vec3(-5, 20, 0)), Vec3(30, 0, 0));
		RayCastResult hit;
		return c.mSystem.CastRayClosest(ray, hit) ? "unerwarteter Treffer" : std::string();
	})

REGISTER_SAMPLE("Queries", "query_ray_before_update", "Query VOR dem ersten Update liefert Treffer (S11)", 1,
	[](SampleContext &c) {
		c.AddGround();
		c.mTracked.push_back(c.AddBody(new BoxShape(Vec3(1, 1, 1)), RVec3(0, 5, 0), EMotionType::Static));
		// KEIN OptimizeBroadPhase und kein Step: genau der Fall, der frueher
		// still null Treffer lieferte, weil die Baeume erst im Tick entstanden.
	},
	[](SampleContext &c) -> std::string {
		RRayCast ray(ToRVec3(Vec3(0, 20, 0)), Vec3(0, -30, 0));
		RayCastResult hit;
		return c.mSystem.CastRayClosest(ray, hit) ? std::string() : "Query vor dem ersten Update fand nichts";
	})

REGISTER_SAMPLE("Queries", "query_collide_point", "CollidePoint findet den Koerper unter einem Punkt", 1,
	BuildQueryWorld,
	[](SampleContext &c) -> std::string {
		AllHitCollisionCollector<CollidePointResult> collector;
		c.mSystem.CollidePoint(Vec3(2, 2, 0), collector, BroadPhaseLayerFilter(), ObjectLayerFilter(), BodyFilter());
		if (collector.mHits.size() != 1) return "erwartet genau einen Treffer im Kugelmittelpunkt";
		AllHitCollisionCollector<CollidePointResult> outside;
		c.mSystem.CollidePoint(Vec3(0, 8, 0), outside, BroadPhaseLayerFilter(), ObjectLayerFilter(), BodyFilter());
		return outside.mHits.empty() ? std::string() : "Punkt im Leeren liefert Treffer";
	})

REGISTER_SAMPLE("Queries", "query_collide_shape", "CollideShape findet Ueberlappungen mit Tiefe", 1,
	BuildQueryWorld,
	[](SampleContext &c) -> std::string {
		// Leicht versetzt statt deckungsgleich: zwei exakt konzentrische Kugeln
		// haben keine eindeutige Trennachse — GJK/EPA braucht eine Richtung.
		Ref<Shape> probe = new SphereShape(1.0f);
		AllHitCollisionCollector<CollideShapeResult> collector;
		c.mSystem.CollideShape(probe.GetPtr(), Vec3::sOne(), RMat44::sTranslation(RVec3(2.8f, 2, 0)),
		                       CollideShapeSettings(), collector,
		                       BroadPhaseLayerFilter(), ObjectLayerFilter(), BodyFilter());
		if (collector.mHits.empty()) return "keine Ueberlappung gefunden";
		// Kugeln mit r = 0,5 und 1,0 im Abstand 0,8 -> Durchdringung 0,7
		return Near("Durchdringungstiefe", (double)collector.mHits[0].mPenetrationDepth, 0.7, 0.15);
	})

REGISTER_SAMPLE("Queries", "query_cast_shape", "CastShape: Kugel-Sweep trifft das erste Hindernis", 1,
	BuildQueryWorld,
	[](SampleContext &c) -> std::string {
		Ref<Shape> probe = new SphereShape(0.25f);
		ClosestHitCollisionCollector<ShapeCastResult> collector;
		ShapeCastSettings settings;
		c.mSystem.CastShape(probe.GetPtr(), Vec3::sOne(), RMat44::sTranslation(RVec3(-5, 2, 0)),
		                    Vec3(30, 0, 0), settings, collector,
		                    BroadPhaseLayerFilter(), ObjectLayerFilter(), BodyFilter());
		if (!collector.HadHit()) return "Sweep hat nichts getroffen";
		// Kontakt bei x = 2 - 0,5 - 0,25 = 1,25 -> fraction = 6,25 / 30
		return Near("Sweep-Fraktion", (double)collector.mHit.mFraction * 30.0, 6.25, 0.15);
	})

REGISTER_SAMPLE("Queries", "query_shape_vs_shape", "CollideShapeVsShape ohne Welt (§11.4)", 1,
	[](SampleContext &c) { c.AddGround(); },
	[](SampleContext &c) -> std::string {
		Ref<Shape> a = new BoxShape(Vec3(0.5f, 0.5f, 0.5f));
		Ref<Shape> b = new SphereShape(0.5f);
		AllHitCollisionCollector<CollideShapeResult> collector;
		PhysicsSystem::CollideShapeVsShape(a.GetPtr(), RMat44::sTranslation(RVec3(0, 0, 0)), Vec3::sOne(),
		                                   b.GetPtr(), RMat44::sTranslation(RVec3(0.8f, 0, 0)), Vec3::sOne(),
		                                   CollideShapeSettings(), collector);
		if (collector.mHits.empty()) return "Ueberlappung nicht erkannt";
		return Near("Durchdringung", (double)collector.mHits[0].mPenetrationDepth, 0.2, 0.05);
	})

REGISTER_SAMPLE("Queries", "query_body_filter", "BodyFilter blendet einen Koerper aus", 1,
	BuildQueryWorld,
	[](SampleContext &c) -> std::string {
		class SkipFirst final : public BodyFilter
		{
		public:
			BodyID mSkip;
			bool ShouldCollide(const BodyID &inBodyID) const override { return !(inBodyID == mSkip); }
		};
		SkipFirst filter;
		filter.mSkip = c.mTracked[0];
		RRayCast ray(ToRVec3(Vec3(-5, 2, 0)), Vec3(30, 0, 0));
		SortedCollisionCollector<RayCastResult> collector;
		c.mSystem.CastRay(ray, RayCastSettings(), collector, BroadPhaseLayerFilter(), ObjectLayerFilter(), filter);
		if (!collector.HadHit()) return "kein Treffer";
		if (collector.GetClosest().mBodyID == c.mTracked[0]) return "gefilterter Koerper wurde trotzdem getroffen";
		// Naechster Treffer ist jetzt die zweite Kugel bei x = 5 - 0,5 = 4,5
		return Near("Trefferabstand", (double)collector.GetClosest().mFraction * 30.0, 9.5, 0.1);
	})

REGISTER_SAMPLE("Queries", "query_layer_filter", "ObjectLayerFilter trennt statisch und dynamisch", 60,
	[](SampleContext &c) {
		c.AddGround();
		c.mTracked.push_back(c.AddBody(new BoxShape(Vec3(0.5f, 0.5f, 0.5f)), RVec3(0, 4, 0), EMotionType::Static));
		c.mTracked.push_back(c.AddBox(Vec3(0.5f, 0.5f, 0.5f), RVec3(0, 8, 0)));
		c.mSystem.OptimizeBroadPhase();
	},
	[](SampleContext &c) -> std::string {
		class OnlyStatic final : public ObjectLayerFilter
		{
		public:
			bool ShouldCollide(ObjectLayer inLayer) const override { return inLayer == LAYER_STATIC; }
		};
		OnlyStatic filter;
		RRayCast ray(ToRVec3(Vec3(0, 20, 0)), Vec3(0, -30, 0));
		SortedCollisionCollector<RayCastResult> collector;
		c.mSystem.CastRay(ray, RayCastSettings(), collector, BroadPhaseLayerFilter(), filter, BodyFilter());
		if (!collector.HadHit()) return "kein statischer Treffer";
		for (const RayCastResult &h : collector.mHits)
			if (h.mBodyID == c.mTracked[1]) return "dynamischer Koerper trotz Filter getroffen";
		return std::string();
	})

REGISTER_SAMPLE("Queries", "query_get_triangles", "GetTriangles liefert die Geometrie im Bereich (§11.4)", 1,
	[](SampleContext &c) {
		c.AddGround();
		c.mSystem.OptimizeBroadPhase();
	},
	[](SampleContext &c) -> std::string {
		std::vector<Vec3> tris;
		c.mSystem.GetTriangles(AABox(Vec3(-5, -2, -5), Vec3(5, 2, 5)), tris);
		if (tris.size() % 3 != 0) return "Dreiecksliste ist nicht durch 3 teilbar";
		return Greater("Dreiecke im Bereich", (double)tris.size(), 2.5);
	})

REGISTER_SAMPLE("Queries", "query_determinism", "Dieselbe Query nach demselben Tick liefert dasselbe (Z1)", 120,
	[](SampleContext &c) {
		c.AddGround();
		CounterRNG rng(7);
		for (int i = 0; i < 30; ++i)
			c.mTracked.push_back(c.AddSphere(0.3f, RVec3(rng.NextFloat(-2, 2), 1.0f + i * 0.7f, rng.NextFloat(-2, 2))));
	},
	[](SampleContext &c) -> std::string {
		RRayCast ray(ToRVec3(Vec3(-8, 1.5f, 0)), Vec3(16, 0, 0));
		AllHitCollisionCollector<RayCastResult> a;
		AllHitCollisionCollector<RayCastResult> b;
		c.mSystem.CastRay(ray, RayCastSettings(), a, BroadPhaseLayerFilter(), ObjectLayerFilter(), BodyFilter());
		c.mSystem.CastRay(ray, RayCastSettings(), b, BroadPhaseLayerFilter(), ObjectLayerFilter(), BodyFilter());
		if (a.mHits.size() != b.mHits.size()) return "unterschiedliche Trefferzahl";
		for (size_t i = 0; i < a.mHits.size(); ++i)
			if (a.mHits[i].mFraction != b.mHits[i].mFraction) return "unterschiedliche Fraktionen";
		return std::string();
	})
