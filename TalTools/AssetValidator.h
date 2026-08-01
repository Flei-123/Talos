// TalTools/AssetValidator.h — §14.7 / §18 S19: Validierung mit Fix-Vorschlägen.
//
// Der EDD ist an dieser Stelle ungewöhnlich deutlich:
//
//   „Diese Warnungen sind kein Luxus. Ohne sie landet jeder Asset-Fehler als
//    'die Physik ist kaputt'-Bugreport bei dir."
//
// Deshalb hat jede Warnung drei Teile: WAS ist auffällig, WARUM ist das ein
// Problem, und WAS soll der Künstler tun. Eine Warnung ohne Fix-Vorschlag ist
// nur eine höflichere Form von „geht nicht".
#pragma once
#include "MeshCleaner.h"
#include "ConvexDecomposition.h"
#include "../Tal/Collision/Shape/Shape.h"
#include <string>
#include <vector>

namespace Talos {

enum class EAssetSeverity : uint8 { Info, Warning, Error };

// Die neun Punkte aus der Tabelle in §14.7, plus zwei aus der Praxis.
enum class EAssetIssue : uint8
{
	OpenEdges,               // nicht geschlossenes Mesh -> Masse falsch
	InvertedWinding,         // Kollision von innen
	DegenerateTriangles,     // §13.1
	VertexCountOverLimit,    // §14.1
	HullVolumeDeviation,     // Zerlegung zu grob
	ExtremeInertiaRatio,     // §13.4
	TrianglesBelowTolerance, // werden ignoriert, Künstler weiß es nicht
	MeshAsDynamicBody,       // nicht erlaubt
	InvalidScaleForShape,    // §9.2 negative/nicht-uniforme Skalierung
	NonManifoldEdges,        // > 2 Dreiecke an einer Kante
	DisconnectedParts,       // mehrere Zusammenhangskomponenten
};

struct AssetIssue
{
	EAssetIssue    mIssue;
	EAssetSeverity mSeverity;
	std::string    mWhat;        // was gemessen wurde
	std::string    mWhy;         // warum das ein Problem ist
	std::string    mFix;         // was zu tun ist
	std::string ToString() const;
};

struct AssetValidationInput
{
	const std::vector<Vec3> *mVertices = nullptr;
	const std::vector<IndexedTriangle> *mTriangles = nullptr;
	const DecompositionResult *mDecomposition = nullptr;   // optional
	const Shape *mShape = nullptr;                          // optional, für Trägheit
	bool  mIntendedDynamic = false;                         // soll der Body dynamisch werden?
	Vec3  mIntendedScale = Vec3::sOne();
	uint  mVertexLimitPerHull = 256;                        // §14.1
	float mCollisionTolerance = 0.005f;                     // linearSlop
	float mMaxHullVolumeDeviation = 0.25f;                  // 25 %
	float mMaxInertiaRatio = 100.0f;                        // §13.4
};

class AssetValidator
{
public:
	static std::vector<AssetIssue> Validate(const AssetValidationInput &inInput);
	static std::string Report(const std::vector<AssetIssue> &inIssues);
	static bool HasErrors(const std::vector<AssetIssue> &inIssues);
};

} // namespace Talos
