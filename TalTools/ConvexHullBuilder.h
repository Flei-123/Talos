// TalTools/ConvexHullBuilder.h — QuickHull mit Coplanar-Merging und Shrink-Wrap (§14.1)
// "Der groesste Convex-Brocken" — 15-25 MT. Fuzzing-fest (§13.1, Ziel Z7):
// nie Absturz, nie Endlosschleife, immer ein Result<T>.
#pragma once
#include "../Tal/Collision/Shape/ConvexShape.h"

namespace Talos {

struct ConvexHullResult
{
	std::vector<Vec3>   mVertices;          // nur Hull-Punkte
	std::vector<uint16> mFaceVertexIndices;
	struct Face { uint32 mFirstVertex; uint16 mNumVertices; TalPlane mPlane; };
	std::vector<Face>   mFaces;
	Vec3                mCenter = Vec3::sZero();
	uint                mNumRemovedInteriorPoints = 0;
	bool                mIsFlat = false;    // degeneriert: alle Punkte in einer Ebene
};

class ConvexHullBuilder
{
public:
	// inTolerance: Punkte naeher als das gelten als koplanar/identisch
	static Result<ConvexHullResult> Build(const std::vector<Vec3> &inPoints, float inTolerance = 1.0e-3f,
	                                      uint inMaxVertices = 256);

	// Punkte verschweissen (§14.3 Welding) — deterministisch, O(n^2) nur fuer kleine Wolken
	static void WeldPoints(std::vector<Vec3> &ioPoints, float inTolerance);

	// Shrink-Wrap: Vertices um inConvexRadius nach innen versetzen (§3.2)
	// Gibt false zurueck, wenn das nicht sauber geht -> Convex Radius muss 0 sein.
	static bool ShrinkByConvexRadius(const ConvexHullResult &inHull, float inConvexRadius, std::vector<Vec3> &outShrunkVertices);
};

} // namespace Talos
