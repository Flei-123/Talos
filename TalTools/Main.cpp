// TalTools/Main.cpp — §18 S18/S19: das Asset-Werkzeug `talasset`.
//
// Nimmt ein Mesh (OBJ oder eine der eingebauten Testformen), fährt die Pipeline
// und schreibt einen Bericht. Mit --preview entsteht zusätzlich eine
// Aufzeichnung für den Viewer, in der jede konvexe Hülle ihre eigene Farbe hat
// (§14.7 „Preview mit Farbcodierung, eine Farbe pro Hülle").
//
//   talasset --info mesh.obj
//   talasset --build mesh.obj [--dynamic] [--target mesh|hull|decompose]
//   talasset --preview mesh.obj out.talrec [--dynamic]
//   talasset --demo                       eingebaute Testformen durchfahren
#include "AssetPipeline.h"
#include "../TalViewer/Recorder.h"
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <string>
#include <vector>

using namespace Talos;

namespace {

// ---------------------------------------------------------------- OBJ-Leser
// Bewusst minimal: v und f, Rest wird ignoriert. Ein Asset-Werkzeug soll ein
// kaputtes OBJ nicht mit einem Absturz quittieren (§9.4).
bool LoadOBJ(const char *inPath, std::vector<Vec3> &outVertices, std::vector<IndexedTriangle> &outTriangles,
             std::string &outError)
{
	std::FILE *f = std::fopen(inPath, "rb");
	if (f == nullptr) { outError = "Datei nicht lesbar"; return false; }
	char line[1024];
	while (std::fgets(line, sizeof(line), f) != nullptr)
	{
		if (line[0] == 'v' && line[1] == ' ')
		{
			float x = 0, y = 0, z = 0;
			if (std::sscanf(line + 2, "%f %f %f", &x, &y, &z) == 3) outVertices.push_back(Vec3(x, y, z));
		}
		else if (line[0] == 'f' && line[1] == ' ')
		{
			// f a b c ... — auch f a/b/c und Polygone mit mehr als 3 Ecken (Fan)
			std::vector<int> idx;
			const char *p = line + 2;
			while (*p != '\0')
			{
				while (*p == ' ' || *p == '\t') ++p;
				if (*p == '\0' || *p == '\n' || *p == '\r') break;
				int v = std::atoi(p);
				if (v != 0) idx.push_back(v);
				while (*p != '\0' && *p != ' ' && *p != '\t' && *p != '\n' && *p != '\r') ++p;
			}
			for (size_t i = 2; i < idx.size(); ++i)
			{
				auto resolve = [&](int v) -> uint32 {
					// OBJ zaehlt ab 1; negative Indizes zaehlen vom Ende.
					return v > 0 ? (uint32)(v - 1) : (uint32)((int)outVertices.size() + v);
				};
				IndexedTriangle t;
				t.mIdx[0] = resolve(idx[0]);
				t.mIdx[1] = resolve(idx[i - 1]);
				t.mIdx[2] = resolve(idx[i]);
				if (t.mIdx[0] < outVertices.size() && t.mIdx[1] < outVertices.size() && t.mIdx[2] < outVertices.size())
					outTriangles.push_back(t);
			}
		}
	}
	std::fclose(f);
	if (outVertices.empty() || outTriangles.empty()) { outError = "keine Geometrie gefunden"; return false; }
	return true;
}

// ---------------------------------------------------------------- Testformen
// Ein L-Profil ist der klassische konkave Fall: eine einzelne Huelle wuerde die
// Innenecke zubetonieren.
void MakeLShape(std::vector<Vec3> &outV, std::vector<IndexedTriangle> &outT, bool inBroken)
{
	const float w = 2.0f, h = 2.0f, d = 0.6f, t = 0.6f;
	// Profil in der XY-Ebene, extrudiert entlang z.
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
	for (uint i = 0; i < n; ++i) quad(i, (i + 1) % n, n + (i + 1) % n, n + i);   // Mantel
	// Deckel per Fan (das Profil ist sternfoermig zum ersten Punkt)
	for (uint i = 1; i + 1 < n; ++i)
	{
		IndexedTriangle t1, t2;
		t1.mIdx[0] = 0; t1.mIdx[1] = i + 1; t1.mIdx[2] = i;
		t2.mIdx[0] = n; t2.mIdx[1] = n + i; t2.mIdx[2] = n + i + 1;
		outT.push_back(t1); outT.push_back(t2);
	}
	if (inBroken)
	{
		// Genau die Fehler, die aus einem DCC kommen: doppelte Vertices, ein
		// entartetes Dreieck, ein Duplikat und ein falsch herum gedrehtes.
		outV.push_back(outV[0]);                       // exakte Dublette
		outV.push_back(outV[1] + Vec3(1.0e-7f, 0, 0)); // fast identisch
		IndexedTriangle degen;
		degen.mIdx[0] = 0; degen.mIdx[1] = 1; degen.mIdx[2] = 1;
		outT.push_back(degen);
		outT.push_back(outT[0]);                       // Duplikat
		std::swap(outT[1].mIdx[1], outT[1].mIdx[2]);   // falsches Winding
	}
}

int Report(const AssetBuildResult &inResult)
{
	std::printf("%s", inResult.ToString().c_str());
	return AssetValidator::HasErrors(inResult.mIssues) ? 1 : 0;
}

// §14.7 Preview: jede Huelle bekommt eine eigene Farbe, das Original liegt als
// Drahtgitter darueber. Aufgezeichnet fuer `talviewer`.
int WritePreview(const AssetBuildResult &inResult, const std::vector<Vec3> &inVertices,
                 const std::vector<IndexedTriangle> &inTriangles, const char *inPath)
{
	StreamOutFile file(inPath);
	DebugRendererRecorder rec(file);
	rec.BeginFrame(0.0f);

	// Original als Drahtgitter (grau)
	rec.SetDrawTag(cInvalidIndex, cInvalidIndex);
	for (const IndexedTriangle &t : inTriangles)
		rec.DrawWireTriangle(ToRVec3(inVertices[t.mIdx[0]]), ToRVec3(inVertices[t.mIdx[1]]),
		                     ToRVec3(inVertices[t.mIdx[2]]), Color(90, 90, 90));

	// Huellen, jede in eigener Farbe und mit eigenem Etikett (im Viewer filterbar)
	uint index = 0;
	for (const DecompositionHull &h : inResult.mDecomposition.mHulls)
	{
		if (h.mShape.GetPtr() == nullptr) continue;
		rec.SetDrawTag(index, index);
		h.mShape->DrawDebug(&rec, RMat44::sIdentity(), Vec3::sOne(), Color::sGetDistinctColor(index), false, false);
		++index;
	}
	if (index == 0 && inResult.mShape.GetPtr() != nullptr)
	{
		rec.SetDrawTag(0, 0);
		inResult.mShape->DrawDebug(&rec, RMat44::sIdentity(), Vec3::sOne(), Color::sGreen(), false, true);
	}
	rec.EndFrame();
	rec.Finish();
	std::printf("Preview: %u Huelle(n) farbcodiert -> %s  (ansehen mit: talviewer --shot %s 0 bild.ppm --solid)\n",
		index, inPath, inPath);
	return 0;
}

void Usage()
{
	std::printf(
		"TALOS Asset-Werkzeug (S18/S19)\n"
		"  --info    <mesh.obj>                    nur analysieren und validieren\n"
		"  --build   <mesh.obj> [Optionen]         Pipeline fahren und berichten\n"
		"  --preview <mesh.obj> <out.talrec>       Zerlegung farbcodiert aufzeichnen\n"
		"  --demo                                  eingebaute Testformen durchfahren\n"
		"Optionen: --dynamic --target mesh|hull|decompose --hulls N --threshold F\n");
}

} // namespace

int main(int argc, char **argv)
{
	if (argc < 2) { Usage(); return 1; }

	AssetBuildSettings settings;
	const char *preview_path = nullptr;
	for (int i = 2; i < argc; ++i)
	{
		if (!std::strcmp(argv[i], "--dynamic")) settings.mIntendedDynamic = true;
		else if (!std::strcmp(argv[i], "--target") && i + 1 < argc)
		{
			const char *t = argv[++i];
			if (!std::strcmp(t, "mesh")) settings.mTarget = EAssetTarget::StaticMesh;
			else if (!std::strcmp(t, "hull")) settings.mTarget = EAssetTarget::ConvexHull;
			else if (!std::strcmp(t, "decompose")) settings.mTarget = EAssetTarget::ConvexDecompose;
		}
		else if (!std::strcmp(argv[i], "--hulls") && i + 1 < argc) settings.mDecomposition.mMaxHulls = (uint)std::atoi(argv[++i]);
		else if (!std::strcmp(argv[i], "--threshold") && i + 1 < argc) settings.mDecomposition.mConcavityThreshold = (float)std::atof(argv[++i]);
		else if (argv[i][0] != '-' && preview_path == nullptr) preview_path = argv[i];
	}

	if (!std::strcmp(argv[1], "--demo"))
	{
		ShapeCache cache;
		for (int broken = 0; broken < 2; ++broken)
			for (int dynamic = 0; dynamic < 2; ++dynamic)
			{
				std::vector<Vec3> v;
				std::vector<IndexedTriangle> t;
				MakeLShape(v, t, broken != 0);
				AssetBuildSettings s;
				s.mIntendedDynamic = dynamic != 0;
				std::printf("\n=== L-Profil %s, Ziel %s ===\n",
					broken ? "MIT typischen DCC-Fehlern" : "sauber", dynamic ? "dynamisch" : "statisch");
				Result<AssetBuildResult> r = AssetPipeline::Build(v, t, s, &cache);
				if (!r.IsValid()) { std::printf("FEHLGESCHLAGEN: %s\n", r.GetMessage()); continue; }
				Report(r.Get());
			}
		// Auto-Rebuild: derselbe Aufruf noch einmal muss aus dem Cache kommen.
		std::vector<Vec3> v;
		std::vector<IndexedTriangle> t;
		MakeLShape(v, t, false);
		AssetBuildSettings s;
		Result<AssetBuildResult> again = AssetPipeline::Build(v, t, s, &cache);
		std::printf("\n=== Auto-Rebuild: derselbe Aufruf ein zweites Mal ===\n");
		if (again.IsValid()) std::printf("%s", again.Get().ToString().c_str());
		std::printf("Cache: %u Eintraege, %u Treffer, %u Fehlversuche\n",
			cache.GetNumEntries(), cache.GetStats().mHits, cache.GetStats().mMisses);
		return 0;
	}

	if (argc < 3) { Usage(); return 1; }
	std::vector<Vec3> vertices;
	std::vector<IndexedTriangle> triangles;
	std::string err;
	if (!LoadOBJ(argv[2], vertices, triangles, err))
	{
		std::printf("Konnte %s nicht laden: %s\n", argv[2], err.c_str());
		return 2;
	}
	std::printf("Geladen: %zu Vertices, %zu Dreiecke aus %s\n", vertices.size(), triangles.size(), argv[2]);

	if (!std::strcmp(argv[1], "--info"))
	{
		MeshCleanReport rep = MeshCleaner::Analyze(vertices, triangles);
		std::printf("%s\n", rep.ToString().c_str());
		AssetValidationInput vin;
		vin.mVertices = &vertices;
		vin.mTriangles = &triangles;
		vin.mIntendedDynamic = settings.mIntendedDynamic;
		std::vector<AssetIssue> issues = AssetValidator::Validate(vin);
		std::printf("%s", AssetValidator::Report(issues).c_str());
		return AssetValidator::HasErrors(issues) ? 1 : 0;
	}

	ShapeCache cache;
	Result<AssetBuildResult> r = AssetPipeline::Build(vertices, triangles, settings, &cache);
	if (!r.IsValid()) { std::printf("Pipeline fehlgeschlagen: %s\n", r.GetMessage()); return 2; }

	if (!std::strcmp(argv[1], "--preview") && argc >= 4)
	{
		Report(r.Get());
		return WritePreview(r.Get(), vertices, triangles, argv[3]);
	}
	return Report(r.Get());
}
