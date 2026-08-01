// UnitTests/AssetTests.cpp — §18 S18/S19: Asset-Pipeline.
//
// Abnahme S18: „Beliebiges Künstler-Mesh → benutzbare Kollisionsgeometrie ohne
// Handarbeit."  Abnahme S19: „Alle Warnungen aus §14.7 implementiert."
// Der zweite Punkt wird hier wörtlich genommen: für jede Zeile der Tabelle in
// §14.7 gibt es einen Fall, der sie auslöst.
#include "TestWorld.h"
#include "../TalTools/AssetPipeline.h"

namespace {

// Ein geschlossenes L-Profil: der einfachste ehrlich konkave Körper.
void MakeL(std::vector<Vec3> &outV, std::vector<IndexedTriangle> &outT)
{
	const float w = 2.0f, h = 2.0f, d = 0.6f, t = 0.6f;
	std::vector<Vec3> profile = {
		Vec3(0, 0, 0), Vec3(w, 0, 0), Vec3(w, t, 0), Vec3(t, t, 0), Vec3(t, h, 0), Vec3(0, h, 0)
	};
	uint n = (uint)profile.size();
	for (const Vec3 &p : profile) outV.push_back(Vec3(p.x, p.y, -d));
	for (const Vec3 &p : profile) outV.push_back(Vec3(p.x, p.y, d));
	auto quad = [&](uint32 a, uint32 b, uint32 c, uint32 dd) {
		IndexedTriangle t1, t2;
		t1.mIdx[0] = a; t1.mIdx[1] = b; t1.mIdx[2] = c;
		t2.mIdx[0] = a; t2.mIdx[1] = c; t2.mIdx[2] = dd;
		outT.push_back(t1); outT.push_back(t2);
	};
	for (uint i = 0; i < n; ++i) quad(i, (i + 1) % n, n + (i + 1) % n, n + i);
	for (uint i = 1; i + 1 < n; ++i)
	{
		IndexedTriangle t1, t2;
		t1.mIdx[0] = 0; t1.mIdx[1] = i + 1; t1.mIdx[2] = i;
		t2.mIdx[0] = n; t2.mIdx[1] = n + i; t2.mIdx[2] = n + i + 1;
		outT.push_back(t1); outT.push_back(t2);
	}
}

void MakeBox(std::vector<Vec3> &outV, std::vector<IndexedTriangle> &outT, float inHalf = 1.0f)
{
	outV = { Vec3(-inHalf, -inHalf, -inHalf), Vec3(inHalf, -inHalf, -inHalf), Vec3(inHalf, inHalf, -inHalf), Vec3(-inHalf, inHalf, -inHalf),
	         Vec3(-inHalf, -inHalf, inHalf), Vec3(inHalf, -inHalf, inHalf), Vec3(inHalf, inHalf, inHalf), Vec3(-inHalf, inHalf, inHalf) };
	const uint32 faces[6][4] = { {0,3,2,1}, {4,5,6,7}, {0,1,5,4}, {2,3,7,6}, {1,2,6,5}, {0,4,7,3} };
	for (const auto &f : faces)
	{
		IndexedTriangle t1, t2;
		t1.mIdx[0] = f[0]; t1.mIdx[1] = f[1]; t1.mIdx[2] = f[2];
		t2.mIdx[0] = f[0]; t2.mIdx[1] = f[2]; t2.mIdx[2] = f[3];
		outT.push_back(t1); outT.push_back(t2);
	}
}

bool HasIssue(const std::vector<AssetIssue> &inIssues, EAssetIssue inWanted)
{
	for (const AssetIssue &i : inIssues) if (i.mIssue == inWanted) return true;
	return false;
}

// Jede Warnung MUSS einen Fix-Vorschlag mitbringen — eine Warnung ohne Fix ist
// nur eine hoeflichere Form von "geht nicht" (§14.7).
bool AllHaveFixes(const std::vector<AssetIssue> &inIssues)
{
	for (const AssetIssue &i : inIssues)
		if (i.mFix.empty() || i.mWhy.empty() || i.mWhat.empty()) return false;
	return true;
}

} // namespace

// ---------------------------------------------------------------- §14.3 Pipeline
TEST_CASE("S18 Assets", "Vertex-Welding fuehrt doppelte Punkte zusammen")
{
	std::vector<Vec3> v;
	std::vector<IndexedTriangle> t;
	MakeBox(v, t);
	uint32 original = (uint32)v.size();
	// Jeden Vertex ein zweites Mal, minimal versetzt — der klassische Export-Fehler.
	std::vector<IndexedTriangle> extra = t;
	for (uint32 i = 0; i < original; ++i) v.push_back(v[i] + Vec3(1.0e-7f, 0, 0));
	for (IndexedTriangle &tri : extra)
		for (uint k = 0; k < 3; ++k) tri.mIdx[k] += original;
	t.insert(t.end(), extra.begin(), extra.end());

	MeshCleanReport report;
	MeshCleaner::Clean(v, t, MeshCleanSettings(), report);
	CHECK(report.mWeldedVertices == original);
	CHECK(v.size() == original);
	CHECK_MSG(report.mDuplicatesRemoved == 12, "die doppelte Box muss als Duplikat erkannt werden");
	CHECK(report.mIsClosed);
}

TEST_CASE("S18 Assets", "Degenerierte Dreiecke und Duplikate fliegen raus")
{
	std::vector<Vec3> v;
	std::vector<IndexedTriangle> t;
	MakeBox(v, t);
	uint before = (uint)t.size();
	IndexedTriangle degen;
	degen.mIdx[0] = 0; degen.mIdx[1] = 1; degen.mIdx[2] = 1;     // doppelter Index
	t.push_back(degen);
	t.push_back(t[0]);                                            // exaktes Duplikat
	IndexedTriangle flipped = t[1];
	std::swap(flipped.mIdx[1], flipped.mIdx[2]);
	t.push_back(flipped);                                         // Duplikat mit anderer Reihenfolge

	MeshCleanReport report;
	MeshCleaner::Clean(v, t, MeshCleanSettings(), report);
	CHECK(report.mDegenerateRemoved == 1);
	CHECK(report.mDuplicatesRemoved == 2);
	CHECK(t.size() == before);
}

TEST_CASE("S18 Assets", "Winding-Korrektur: BFS und globale Orientierung")
{
	std::vector<Vec3> v;
	std::vector<IndexedTriangle> t;
	MakeBox(v, t);

	// a) einzelne Dreiecke verdreht -> BFS muss sie zurueckdrehen
	std::vector<Vec3> v1 = v;
	std::vector<IndexedTriangle> t1 = t;
	std::swap(t1[3].mIdx[1], t1[3].mIdx[2]);
	std::swap(t1[7].mIdx[1], t1[7].mIdx[2]);
	MeshCleanReport r1;
	MeshCleaner::Clean(v1, t1, MeshCleanSettings(), r1);
	CHECK(r1.mFlippedTriangles >= 2);
	CHECK_MSG(r1.mSignedVolume > 0.0f, "nach der Korrektur muessen die Normalen nach aussen zeigen");
	CHECK_NEAR(r1.mSignedVolume, 8.0, 0.01);            // 2x2x2-Box

	// b) ALLE Dreiecke verdreht -> global invertiert, per Volumen erkannt
	std::vector<Vec3> v2 = v;
	std::vector<IndexedTriangle> t2 = t;
	for (IndexedTriangle &tri : t2) std::swap(tri.mIdx[1], tri.mIdx[2]);
	MeshCleanReport r2;
	MeshCleaner::Clean(v2, t2, MeshCleanSettings(), r2);
	CHECK(r2.mWasGloballyInverted);
	CHECK(r2.mSignedVolume > 0.0f);
}

TEST_CASE("S18 Assets", "Offene Kanten, Non-Manifold und getrennte Teile werden gemeldet")
{
	// offen: eine Seite der Box fehlt
	std::vector<Vec3> v;
	std::vector<IndexedTriangle> t;
	MakeBox(v, t);
	t.pop_back();
	t.pop_back();
	MeshCleanReport open_report;
	MeshCleaner::Clean(v, t, MeshCleanSettings(), open_report);
	CHECK(open_report.mOpenEdges > 0);
	CHECK(!open_report.mIsClosed);

	// non-manifold: ein drittes Dreieck an einer bestehenden Kante
	std::vector<Vec3> v2;
	std::vector<IndexedTriangle> t2;
	MakeBox(v2, t2);
	v2.push_back(Vec3(0, 3, 0));
	IndexedTriangle fin;
	fin.mIdx[0] = 2; fin.mIdx[1] = 3; fin.mIdx[2] = (uint32)v2.size() - 1;
	t2.push_back(fin);
	MeshCleanReport nm_report;
	MeshCleaner::Clean(v2, t2, MeshCleanSettings(), nm_report);
	CHECK(nm_report.mNonManifoldEdges > 0);

	// getrennte Teile: zwei Boxen in einem Mesh
	std::vector<Vec3> v3;
	std::vector<IndexedTriangle> t3;
	MakeBox(v3, t3);
	std::vector<Vec3> vb;
	std::vector<IndexedTriangle> tb;
	MakeBox(vb, tb);
	uint32 offset = (uint32)v3.size();
	for (const Vec3 &p : vb) v3.push_back(p + Vec3(10, 0, 0));
	for (IndexedTriangle tri : tb)
	{
		for (uint k = 0; k < 3; ++k) tri.mIdx[k] += offset;
		t3.push_back(tri);
	}
	MeshCleanReport parts_report;
	MeshCleaner::Clean(v3, t3, MeshCleanSettings(), parts_report);
	CHECK(parts_report.mDisconnectedParts == 2);
}

// ---------------------------------------------------------------- §14.2 Zerlegung
TEST_CASE("S18 Assets", "Konvex-Zerlegung: L-Profil wird in Huellen zerlegt")
{
	std::vector<Vec3> v;
	std::vector<IndexedTriangle> t;
	MakeL(v, t);

	// Eine EINZELNE Huelle betoniert die Innenecke zu — das ist der Grund fuer
	// die Zerlegung, und der Test misst genau diesen Unterschied.
	Result<Ref<ConvexHullShape>> single = ConvexHullShape::sCreate(v);
	REQUIRE(single.IsValid());
	float mesh_volume = Abs(MeshCleaner::SignedVolume(v, t));
	CHECK_MSG(single.Get()->GetVolume() > mesh_volume * 1.2f, "die einzelne Huelle muss deutlich zu gross sein");

	SplitDecomposer decomposer;
	DecompositionSettings settings;
	Result<DecompositionResult> dec = decomposer.Decompose(v, t, settings);
	REQUIRE(dec.IsValid());
	CHECK(dec.Get().mHulls.size() >= 2);
	CHECK(dec.Get().mHulls.size() <= settings.mMaxHulls);
	CHECK_MSG(Abs(dec.Get().VolumeError()) < 0.15f, "Zerlegung muss das Volumen deutlich besser treffen");
	std::printf("\n      %s ", dec.Get().ToString().c_str());
}

TEST_CASE("S18 Assets", "Zerlegung ist deterministisch und respektiert das Huellen-Limit")
{
	std::vector<Vec3> v;
	std::vector<IndexedTriangle> t;
	MakeL(v, t);
	SplitDecomposer d;
	DecompositionSettings s;
	s.mMaxHulls = 4;
	s.mConcavityThreshold = 0.001f;        // erzwingt Teilen bis zum Limit
	Result<DecompositionResult> a = d.Decompose(v, t, s);
	Result<DecompositionResult> b = d.Decompose(v, t, s);
	REQUIRE(a.IsValid());
	REQUIRE(b.IsValid());
	CHECK(a.Get().mHulls.size() <= s.mMaxHulls);
	REQUIRE(a.Get().mHulls.size() == b.Get().mHulls.size());
	for (size_t i = 0; i < a.Get().mHulls.size(); ++i)
		CHECK(a.Get().mHulls[i].mVolume == b.Get().mHulls[i].mVolume);
}

// ---------------------------------------------------------------- §18 S18 Abnahme
TEST_CASE("S18 Assets", "ABNAHME: kaputtes Kuenstler-Mesh -> benutzbares Shape ohne Handarbeit")
{
	std::vector<Vec3> v;
	std::vector<IndexedTriangle> t;
	MakeL(v, t);
	// Genau das, was aus einem DCC herauskommt: Dubletten, Nulldreieck,
	// Duplikat, verdrehtes Winding, unbenutzte Vertices.
	uint32 n = (uint32)v.size();
	for (uint32 i = 0; i < n; ++i) v.push_back(v[i] + Vec3(2.0e-7f, 0, 0));
	v.push_back(Vec3(50, 50, 50));                     // unbenutzt
	IndexedTriangle degen;
	degen.mIdx[0] = 0; degen.mIdx[1] = 3; degen.mIdx[2] = 3;
	t.push_back(degen);
	t.push_back(t[0]);
	std::swap(t[2].mIdx[1], t[2].mIdx[2]);

	AssetBuildSettings settings;
	settings.mIntendedDynamic = true;                  // -> muss zerlegt werden
	ShapeCache cache;
	Result<AssetBuildResult> r = AssetPipeline::Build(v, t, settings, &cache);
	REQUIRE(r.IsValid());
	const AssetBuildResult &res = r.Get();

	CHECK(res.IsValid());
	CHECK(res.mShape->GetSubType() == EShapeSubType::StaticCompound);
	CHECK(res.mCleanReport.mWeldedVertices > 0);
	CHECK(res.mCleanReport.mDegenerateRemoved > 0);
	CHECK(res.mCleanReport.mDuplicatesRemoved > 0);
	CHECK(res.mCleanReport.mUnusedVerticesRemoved > 0);
	CHECK(res.mCleanReport.mIsClosed);
	CHECK(!AssetValidator::HasErrors(res.mIssues));    // nichts, was den Bau verhindert
	CHECK(AllHaveFixes(res.mIssues));

	// Und das Ergebnis ist wirklich benutzbar: als dynamischer Koerper simulieren.
	World w(16);
	w.AddGround();
	BodyCreationSettings bcs(res.mShape.GetPtr(), RVec3(0, 4, 0), Quat::sIdentity(), EMotionType::Dynamic, LAYER_MOVING);
	BodyID id = w.mSystem.CreateAndAddBody(bcs);
	w.Step(180);
	const Body *b = w.mSystem.TryGetBody(id);
	REQUIRE(b != nullptr);
	CHECK_MSG((float)b->GetPosition().y > 0.05f, "der Koerper darf nicht durch den Boden fallen");
	CHECK(b->GetLinearVelocity().Length() < 1.0f);
}

TEST_CASE("S18 Assets", "Auto-Rebuild: unveraendertes Mesh kommt aus dem Cache (§14.7)")
{
	std::vector<Vec3> v;
	std::vector<IndexedTriangle> t;
	MakeL(v, t);
	AssetBuildSettings settings;
	ShapeCache cache;

	Result<AssetBuildResult> first = AssetPipeline::Build(v, t, settings, &cache);
	REQUIRE(first.IsValid());
	CHECK(!first.Get().mFromCache);

	Result<AssetBuildResult> second = AssetPipeline::Build(v, t, settings, &cache);
	REQUIRE(second.IsValid());
	CHECK_MSG(second.Get().mFromCache, "zweiter Bau desselben Meshes muss aus dem Cache kommen");
	CHECK(second.Get().mContentHash == first.Get().mContentHash);

	// Geaenderte EINSTELLUNGEN muessen den Schluessel aendern — sonst liefert der
	// Cache ein Shape, das mit anderen Parametern gebacken wurde.
	AssetBuildSettings other = settings;
	other.mDecomposition.mMaxHulls = 8;
	other.mTarget = EAssetTarget::ConvexDecompose;
	Result<AssetBuildResult> third = AssetPipeline::Build(v, t, other, &cache);
	REQUIRE(third.IsValid());
	CHECK(third.Get().mContentHash != first.Get().mContentHash);
	CHECK(!third.Get().mFromCache);
}

// ---------------------------------------------------------------- §18 S19 Abnahme
TEST_CASE("S19 Assets", "ABNAHME: alle Warnungen aus §14.7 werden ausgeloest")
{
	// 1. offene Kanten
	{
		std::vector<Vec3> v; std::vector<IndexedTriangle> t;
		MakeBox(v, t);
		t.pop_back(); t.pop_back();
		AssetValidationInput in;
		in.mVertices = &v; in.mTriangles = &t;
		std::vector<AssetIssue> issues = AssetValidator::Validate(in);
		CHECK(HasIssue(issues, EAssetIssue::OpenEdges));
		CHECK(AllHaveFixes(issues));
	}
	// 2. invertiertes Winding
	{
		std::vector<Vec3> v; std::vector<IndexedTriangle> t;
		MakeBox(v, t);
		for (IndexedTriangle &tri : t) std::swap(tri.mIdx[1], tri.mIdx[2]);
		AssetValidationInput in;
		in.mVertices = &v; in.mTriangles = &t;
		CHECK(HasIssue(AssetValidator::Validate(in), EAssetIssue::InvertedWinding));
	}
	// 3. degenerierte Dreiecke
	{
		std::vector<Vec3> v; std::vector<IndexedTriangle> t;
		MakeBox(v, t);
		IndexedTriangle degen;
		degen.mIdx[0] = 0; degen.mIdx[1] = 1; degen.mIdx[2] = 1;
		t.push_back(degen);
		AssetValidationInput in;
		in.mVertices = &v; in.mTriangles = &t;
		CHECK(HasIssue(AssetValidator::Validate(in), EAssetIssue::DegenerateTriangles));
	}
	// 4. Vertex-Count ueber Limit
	{
		std::vector<Vec3> v; std::vector<IndexedTriangle> t;
		MakeBox(v, t);
		CounterRNG rng(3);
		for (int i = 0; i < 300; ++i)
			v.push_back(Vec3(rng.NextFloat(-1, 1), rng.NextFloat(-1, 1), rng.NextFloat(-1, 1)));
		AssetValidationInput in;
		in.mVertices = &v; in.mTriangles = &t;
		in.mVertexLimitPerHull = 64;
		CHECK(HasIssue(AssetValidator::Validate(in), EAssetIssue::VertexCountOverLimit));
	}
	// 5. Huellen-Volumenabweichung
	{
		std::vector<Vec3> v; std::vector<IndexedTriangle> t;
		MakeL(v, t);
		DecompositionResult fake;
		fake.mSourceVolume = 1.0f;
		fake.mHullVolume = 2.0f;                       // 100 % zu viel
		AssetValidationInput in;
		in.mVertices = &v; in.mTriangles = &t;
		in.mDecomposition = &fake;
		CHECK(HasIssue(AssetValidator::Validate(in), EAssetIssue::HullVolumeDeviation));
	}
	// 6. extremes Traegheitsverhaeltnis
	{
		std::vector<Vec3> v; std::vector<IndexedTriangle> t;
		MakeBox(v, t);
		Ref<Shape> needle = new BoxShape(Vec3(0.01f, 3.0f, 0.01f));
		AssetValidationInput in;
		in.mVertices = &v; in.mTriangles = &t;
		in.mShape = needle.GetPtr();
		CHECK(HasIssue(AssetValidator::Validate(in), EAssetIssue::ExtremeInertiaRatio));
	}
	// 7. Dreiecke unter der Kollisionstoleranz
	{
		std::vector<Vec3> v; std::vector<IndexedTriangle> t;
		MakeBox(v, t, 0.0005f);                        // ganze Box kleiner als der Slop
		AssetValidationInput in;
		in.mVertices = &v; in.mTriangles = &t;
		CHECK(HasIssue(AssetValidator::Validate(in), EAssetIssue::TrianglesBelowTolerance));
	}
	// 8. Mesh als dynamischer Body
	{
		std::vector<Vec3> v; std::vector<IndexedTriangle> t;
		MakeBox(v, t);
		AssetValidationInput in;
		in.mVertices = &v; in.mTriangles = &t;
		in.mIntendedDynamic = true;
		std::vector<AssetIssue> issues = AssetValidator::Validate(in);
		CHECK(HasIssue(issues, EAssetIssue::MeshAsDynamicBody));
		CHECK_MSG(AssetValidator::HasErrors(issues), "das ist ein FEHLER, keine Warnung");
	}
	// 9. ungueltige Skalierung fuer das Shape
	{
		std::vector<Vec3> v; std::vector<IndexedTriangle> t;
		MakeBox(v, t);
		Ref<Shape> sphere = new SphereShape(0.5f);
		AssetValidationInput in;
		in.mVertices = &v; in.mTriangles = &t;
		in.mShape = sphere.GetPtr();
		in.mIntendedScale = Vec3(2.0f, 1.0f, 1.0f);    // bei Kugeln verboten (§9.1)
		std::vector<AssetIssue> issues = AssetValidator::Validate(in);
		CHECK(HasIssue(issues, EAssetIssue::InvalidScaleForShape));
		CHECK(AllHaveFixes(issues));
	}
	// 10./11. non-manifold und getrennte Teile (Zugabe zur Tabelle)
	{
		std::vector<Vec3> v; std::vector<IndexedTriangle> t;
		MakeBox(v, t);
		v.push_back(Vec3(0, 3, 0));
		IndexedTriangle fin;
		fin.mIdx[0] = 2; fin.mIdx[1] = 3; fin.mIdx[2] = (uint32)v.size() - 1;
		t.push_back(fin);
		AssetValidationInput in;
		in.mVertices = &v; in.mTriangles = &t;
		CHECK(HasIssue(AssetValidator::Validate(in), EAssetIssue::NonManifoldEdges));
	}
}

TEST_CASE("S19 Assets", "Sauberes Mesh erzeugt keine falschen Warnungen")
{
	std::vector<Vec3> v;
	std::vector<IndexedTriangle> t;
	MakeBox(v, t);
	AssetValidationInput in;
	in.mVertices = &v;
	in.mTriangles = &t;
	std::vector<AssetIssue> issues = AssetValidator::Validate(in);
	CHECK_MSG(issues.empty(), "eine saubere geschlossene Box darf nichts melden");
}
