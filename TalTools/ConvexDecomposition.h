// TalTools/ConvexDecomposition.h — §14.2 / §18 S18: konkaves Mesh -> konvexe Hüllen.
//
// Der EDD empfiehlt ausdrücklich, CoACD oder V-HACD als externe Bibliothek
// einzubinden statt selbst zu bauen. Genau dafür ist `Decomposer` da: ein
// Interface, das ein externer Zerleger implementiert (ein Adapter, ~50 Zeilen).
//
// Damit die Pipeline auch OHNE externe Abhängigkeit vollständig ist, gibt es
// `SplitDecomposer`: eine bewusst einfache, deterministische Zerlegung durch
// rekursives Teilen an achsenparallelen Ebenen. Sie ersetzt CoACD nicht — sie
// ist der ehrliche Fallback, damit "Künstler-Mesh rein, benutzbare Kollisions-
// geometrie raus" ohne Handarbeit funktioniert.
//
// Gütemaß ist in beiden Fällen dasselbe (§14.7): Volumenabweichung der
// Hüllensumme gegenüber dem Original.
#pragma once
#include "ConvexHullBuilder.h"
#include "../Tal/Collision/Shape/ConvexHullShape.h"
#include "../Tal/Collision/Shape/MeshShape.h"
#include "../Tal/Collision/Shape/CompoundShape.h"
#include <memory>
#include <string>
#include <vector>

namespace Talos {

struct DecompositionSettings
{
	uint  mMaxHulls = 32;                  // harte Obergrenze
	uint  mMaxVerticesPerHull = 64;        // §14.1
	uint  mMaxRecursionDepth = 6;
	// Abbruch: liegt das Volumen der Hülle nah genug am Teilmesh, ist der Teil
	// "konvex genug" und wird nicht weiter geteilt.
	float mConcavityThreshold = 0.05f;     // 5 % Volumenüberschuss
	float mMinPartVolumeFraction = 0.001f; // Splitter kleiner als das fliegen raus
};

struct DecompositionHull
{
	std::vector<Vec3> mPoints;             // Eingabepunkte der Hülle
	Ref<ConvexHullShape> mShape;           // fertiges Shape (kann null sein)
	float mVolume = 0.0f;
};

struct DecompositionResult
{
	std::vector<DecompositionHull> mHulls;
	float mSourceVolume = 0.0f;
	float mHullVolume = 0.0f;
	float VolumeError() const
	{ return mSourceVolume > 0.0f ? (mHullVolume - mSourceVolume) / mSourceVolume : 0.0f; }
	std::string ToString() const;
};

// Schnittstelle für externe Zerleger (CoACD, V-HACD).
class Decomposer
{
public:
	virtual ~Decomposer() = default;
	virtual const char *GetName() const = 0;
	virtual Result<DecompositionResult> Decompose(const std::vector<Vec3> &inVertices,
	                                              const std::vector<IndexedTriangle> &inTriangles,
	                                              const DecompositionSettings &inSettings) = 0;
};

// Eingebauter Fallback: rekursives Teilen an der längsten Achse.
class SplitDecomposer final : public Decomposer
{
public:
	const char *GetName() const override { return "split (eingebaut)"; }
	Result<DecompositionResult> Decompose(const std::vector<Vec3> &inVertices,
	                                      const std::vector<IndexedTriangle> &inTriangles,
	                                      const DecompositionSettings &inSettings) override;
};

// Aus einer Zerlegung ein einsatzbereites Compound-Shape bauen.
Result<Ref<StaticCompoundShape>> BuildCompoundFromDecomposition(const DecompositionResult &inResult);

} // namespace Talos
