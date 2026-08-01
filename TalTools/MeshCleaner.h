// TalTools/MeshCleaner.h — §14.3 / §18 S18: Mesh-Aufbereitung.
//
// Ein Kuenstler-Mesh ist selten kollisionstauglich: doppelte Vertices, Dreiecke
// mit null Flaeche, Duplikate, gemischtes Winding, offene Kanten, T-Vertices.
// Diese Pipeline macht daraus benutzbare Kollisionsgeometrie — in genau der
// Reihenfolge aus §14.3, weil jede Stufe auf der vorherigen aufbaut:
//
//   1. Vertex-Welding        (Spatial Hash, Toleranz ~1e-4 * Objektgroesse)
//   2. Degenerate-Removal    (Flaeche < eps, kollinear, doppelte Indizes)
//   3. Duplikat-Dreiecke     (gleiche Indexmenge, egal in welcher Reihenfolge)
//   4. Winding-Konsistenz    (BFS ueber den Adjazenzgraphen + signiertes Volumen)
//   5. Non-Manifold-Kanten   (mehr als zwei Dreiecke an einer Kante) melden
//   6. Vertex-Reduktion      (optional, nur unbenutzte Vertices entfernen)
//
// Active Edges und BVH baut MeshShape::sCreate danach selbst (§14.3 Schritte 6+7).
//
// Alles hier ist DETERMINISTISCH: gleiche Eingabe -> gleiche Ausgabe, Byte fuer
// Byte. Sonst waere der Content-Hash des Shape-Caches wertlos (Regel S1).
#pragma once
#include "../Tal/Collision/Shape/MeshShape.h"
#include <string>
#include <vector>

namespace Talos {

struct MeshCleanSettings
{
	// Toleranz relativ zur Diagonale der Bounding-Box. §14.3 nennt 1e-4.
	float mWeldToleranceRelative = 1.0e-4f;
	// Absolute Untergrenze, damit ein winziges Mesh nicht alles verschweisst.
	float mWeldToleranceMin = 1.0e-6f;
	float mDegenerateAreaEpsilon = 1.0e-12f;
	bool  mRemoveDuplicateTriangles = true;
	bool  mFixWinding = true;
	bool  mDropUnusedVertices = true;
};

struct MeshCleanReport
{
	uint mInputVertices = 0, mInputTriangles = 0;
	uint mOutputVertices = 0, mOutputTriangles = 0;
	uint mWeldedVertices = 0;          // zusammengefallene Vertices
	uint mDegenerateRemoved = 0;
	uint mDuplicatesRemoved = 0;
	uint mFlippedTriangles = 0;        // durch die Winding-Korrektur gedreht
	uint mNonManifoldEdges = 0;        // Kanten mit mehr als zwei Dreiecken
	uint mOpenEdges = 0;               // Kanten mit genau einem Dreieck
	uint mUnusedVerticesRemoved = 0;
	uint mDisconnectedParts = 0;       // Zusammenhangskomponenten
	float mSignedVolume = 0.0f;        // < 0 = global invertiert (vor der Korrektur)
	bool  mIsClosed = false;           // keine offenen Kanten
	bool  mWasGloballyInverted = false;

	std::string ToString() const;
};

class MeshCleaner
{
public:
	// Bereinigt Vertices und Dreiecke an Ort und Stelle.
	static void Clean(std::vector<Vec3> &ioVertices, std::vector<IndexedTriangle> &ioTriangles,
	                  const MeshCleanSettings &inSettings, MeshCleanReport &outReport);

	// Nur analysieren, nichts aendern — die Grundlage der Validierung (§14.7).
	static MeshCleanReport Analyze(const std::vector<Vec3> &inVertices, const std::vector<IndexedTriangle> &inTriangles,
	                               const MeshCleanSettings &inSettings = MeshCleanSettings());

	// Signiertes Volumen ueber den Divergenzsatz. Negativ = Winding zeigt nach innen.
	static float SignedVolume(const std::vector<Vec3> &inVertices, const std::vector<IndexedTriangle> &inTriangles);
};

} // namespace Talos
