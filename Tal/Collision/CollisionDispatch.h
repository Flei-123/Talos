// Tal/Collision/CollisionDispatch.h — Shape x Shape Dispatch-Matrix (§9.4)
#pragma once
#include "ContactManifold.h"

namespace Talos {

class CollisionDispatch
{
public:
	// Erzeugt alle Manifolds zwischen zwei (auch zusammengesetzten) Shapes.
	// inTransform bildet Shape-lokale Koordinaten in den Weltraum ab.
	static void sCollideShapeVsShape(const Shape *inShape1, const RMat44 &inTransform1, const Vec3 &inScale1,
	                                 const Shape *inShape2, const RMat44 &inTransform2, const Vec3 &inScale2,
	                                 const SubShapeIDCreator &inCreator1, const SubShapeIDCreator &inCreator2,
	                                 float inMaxSeparation, std::vector<ContactManifold> &outManifolds);

	// Query-Variante: liefert CollideShapeResult (§11.4)
	static void sCollideShapeVsShapeQuery(const Shape *inShape1, const RMat44 &inTransform1, const Vec3 &inScale1,
	                                      const Shape *inShape2, const RMat44 &inTransform2, const Vec3 &inScale2,
	                                      const SubShapeIDCreator &inCreator1, const SubShapeIDCreator &inCreator2,
	                                      const CollideShapeSettings &inSettings, CollisionCollector<CollideShapeResult> &ioCollector);

	// Shape-Sweep (§3.4 Linear Cast, §11.4 CastShape)
	static void sCastShapeVsShape(const Shape *inShape1, const RMat44 &inTransform1, const Vec3 &inScale1, const Vec3 &inDirection,
	                              const Shape *inShape2, const RMat44 &inTransform2, const Vec3 &inScale2,
	                              const SubShapeIDCreator &inCreator1, const SubShapeIDCreator &inCreator2,
	                              const ShapeCastSettings &inSettings, CollisionCollector<ShapeCastResult> &ioCollector);
};

} // namespace Talos
