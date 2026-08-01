// TalTools/AssetPipeline.h — §18 S18/S19: ein Aufruf, ein benutzbares Shape.
//
// Abnahme S18: „Beliebiges Künstler-Mesh → benutzbare Kollisionsgeometrie ohne
// Handarbeit." Genau das ist `Build()`: Mesh rein, Shape raus, Bericht dazu.
//
// Der Auto-Rebuild aus §14.7 kommt über den Content-Hash: Ein Mesh, dessen Hash
// sich nicht geändert hat, wird nicht neu gebaut, sondern aus dem `ShapeCache`
// geladen (Regel S1). Das ist derselbe Cache, den die Laufzeit benutzt — für
// ein 16.200-Dreieck-Mesh 16,2 ms Bauzeit gegen 0,78 ms Ladezeit.
#pragma once
#include "MeshCleaner.h"
#include "ConvexDecomposition.h"
#include "AssetValidator.h"
#include "../Tal/Collision/Shape/ShapeSerialization.h"

namespace Talos {

enum class EAssetTarget : uint8
{
	StaticMesh,        // Dreiecksnetz, nur statisch/kinematisch
	ConvexHull,        // eine einzelne konvexe Hülle
	ConvexDecompose,   // Compound aus konvexen Hüllen (dynamikfähig)
	Auto,              // dynamisch -> zerlegen, sonst Netz
};

struct AssetBuildSettings
{
	EAssetTarget mTarget = EAssetTarget::Auto;
	bool  mIntendedDynamic = false;
	MeshCleanSettings     mClean;
	DecompositionSettings mDecomposition;
	Vec3  mIntendedScale = Vec3::sOne();
	bool  mUseCache = true;
};

struct AssetBuildResult
{
	Ref<Shape> mShape;
	MeshCleanReport mCleanReport;
	DecompositionResult mDecomposition;
	std::vector<AssetIssue> mIssues;
	bool mFromCache = false;
	uint64 mContentHash = 0;
	std::string mTargetName;

	bool IsValid() const { return mShape.GetPtr() != nullptr; }
	std::string ToString() const;
};

class AssetPipeline
{
public:
	// Die vollständige Kette: reinigen -> validieren -> bauen -> cachen.
	static Result<AssetBuildResult> Build(std::vector<Vec3> inVertices, std::vector<IndexedTriangle> inTriangles,
	                                      const AssetBuildSettings &inSettings, ShapeCache *inCache = nullptr,
	                                      Decomposer *inDecomposer = nullptr);

	// Content-Hash des ROHEN Meshes plus der Einstellungen, die das Ergebnis
	// beeinflussen. Ändert sich eine Einstellung, ändert sich der Hash —
	// sonst würde der Cache ein Shape mit falschen Parametern liefern.
	static uint64 ContentHash(const std::vector<Vec3> &inVertices, const std::vector<IndexedTriangle> &inTriangles,
	                          const AssetBuildSettings &inSettings);
};

} // namespace Talos
