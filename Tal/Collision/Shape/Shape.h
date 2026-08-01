// Tal/Collision/Shape/Shape.h — Shape-Basis, ShapeSettings->Shape-Trennung, Result<T> (§9.4)
#pragma once
#include "../../Core/Ref.h"
#include "../../Core/Color.h"
#include "../../Core/Stream.h"
#include "../../Math/Math.h"
#include "../../Geometry/AABox.h"
#include "../MassProperties.h"
#include "../CollisionTypes.h"
#include "../Collectors.h"
#include "../PhysicsMaterial.h"
#include "../../Renderer/DebugRenderer.h"   // §12.1: TriangleBatchRef fuer den persistenten Debug-Batch

namespace Talos {

class Shape;
class DebugRenderer;
using ShapeRefC = Ref<const Shape>;
using ShapeRef  = Ref<Shape>;

enum class EShapeType : uint8
{
	Convex, Compound, Decorated, Mesh, HeightField, Plane, Empty, User1
};

enum class EShapeSubType : uint8
{
	// Convex
	Sphere, Box, Triangle, Capsule, TaperedCapsule, Cylinder, TaperedCylinder, ConvexHull,
	// Compound
	StaticCompound, MutableCompound,
	// Decorated
	RotatedTranslated, Scaled, OffsetCenterOfMass,
	// Other
	Mesh, HeightField, Plane, Empty,
	Num
};

const char *ShapeSubTypeName(EShapeSubType inSubType);

struct ShapeStats
{
	size_t mSizeBytes = 0;
	uint   mNumTriangles = 0;
	uint   mNumShapes = 1;
};

class ShapeSettings;

// ---------------------------------------------------------------- Shape
class Shape : public RefTarget
{
public:
	Shape(EShapeType inType, EShapeSubType inSubType) : mShapeType(inType), mShapeSubType(inSubType) {}

	EShapeType    GetType() const    { return mShapeType; }
	EShapeSubType GetSubType() const { return mShapeSubType; }
	uint64        GetUserData() const { return mUserData; }
	// §11.2/§12.3: Debug-Farbe pro Shape. Ab Format-Version 2 serialisiert.
	Color         GetDebugColor() const { return mDebugColor; }
	void          SetDebugColor(Color inColor) { mDebugColor = inColor; }
	void          SetUserData(uint64 inUserData) { mUserData = inUserData; }

	// --- Geometrie
	virtual Vec3   GetCenterOfMass() const { return Vec3::sZero(); }
	virtual AABox  GetLocalBounds() const = 0;
	virtual AABox  GetWorldSpaceBounds(const Mat44 &inCenterOfMassTransform, const Vec3 &inScale) const
	{
		return GetLocalBounds().Scaled(inScale).Transformed(inCenterOfMassTransform);
	}
	// §13.2: Broadphase-AABBs bleiben float. Fuer eine KONSERVATIVE Huelle
	// reicht das — man muss nur den Rundungsfehler dazuschlagen, den das
	// Herunterrechnen der Position erzeugt (bei 100 km rund 8 mm). Ohne diesen
	// Zuschlag waere die Huelle im Double-Modus gelegentlich ZU KLEIN, und ein
	// Kontakt fiele schon in der Broadphase heraus.
	AABox GetWorldSpaceBoundsSafe(const RMat44 &inCenterOfMassTransform, const Vec3 &inScale) const
	{
#ifdef TAL_DOUBLE_PRECISION
		Vec3 t = ToVec3(inCenterOfMassTransform.GetTranslation());
		Mat44 m = inCenterOfMassTransform.mRotation;
		m.SetTranslation(t);
		AABox box = GetWorldSpaceBounds(m, inScale);
		float ulp = t.Abs3().ReduceMax() * 1.2e-7f + 1.0e-4f;
		box.ExpandBy(Vec3::sReplicate(ulp));
		return box;
#else
		return GetWorldSpaceBounds(inCenterOfMassTransform, inScale);
#endif
	}
	virtual float  GetInnerRadius() const = 0;             // groesste Kugel im Shape
	virtual MassProperties GetMassProperties() const = 0;
	virtual float  GetVolume() const = 0;
	virtual uint   GetSubShapeIDBitsRecursive() const { return 0; }
	// §12.1: Convex Radius separat zeichnen (geschrumpfter Kern + Huelle)
	virtual float  GetConvexRadiusForDebug() const { return 0.0f; }
	// §12.1: aktive Kanten (Ghost-Collision-Diagnose). Liefert Linienpaare.
	virtual void   GetActiveEdgesForDebug(std::vector<Vec3> &outLines, const Vec3 &inScale) const { outLines.clear(); }

	// --- Material und Oberflaeche
	virtual const PhysicsMaterial *GetMaterial(const SubShapeID &inSubShapeID) const { return PhysicsMaterial::sDefault(); }
	virtual Vec3   GetSurfaceNormal(const SubShapeID &inSubShapeID, const Vec3 &inLocalSurfacePosition) const = 0;
	virtual uint64 GetSubShapeUserData(const SubShapeID &inSubShapeID) const { return mUserData; }

	// --- Skalierung §9.2
	virtual bool   IsValidScale(const Vec3 &inScale) const
	{
		return inScale.x != 0.0f && inScale.y != 0.0f && inScale.z != 0.0f && inScale.IsFiniteV();
	}
	virtual Vec3   MakeScaleValid(const Vec3 &inScale) const { return inScale; }

	// --- Queries §11.4
	virtual bool   CastRay(const RayCast &inRay, const SubShapeIDCreator &inSubShapeIDCreator, RayCastResult &ioHit) const = 0;
	virtual void   CastRay(const RayCast &inRay, const RayCastSettings &inSettings, const SubShapeIDCreator &inSubShapeIDCreator,
	                       CollisionCollector<RayCastResult> &ioCollector) const = 0;
	virtual void   CollidePoint(const Vec3 &inPoint, const SubShapeIDCreator &inSubShapeIDCreator,
	                            CollisionCollector<CollidePointResult> &ioCollector) const = 0;

	// --- Geometrie-Iteration §11.4 GetTriangles
	virtual void   GetTrianglesForDebug(std::vector<Vec3> &outTriangles, const Vec3 &inScale) const = 0;

	// --- Serialisierung §12.3
	virtual void   SaveBinaryState(StreamOut &inStream) const;
	virtual uint64 GetContentHash() const;                 // Cache-Invalidierung per Content-Hash
	virtual ShapeStats GetStats() const { return ShapeStats(); }

	// --- Debug §12.1
	virtual void   DrawDebug(DebugRenderer *inRenderer, const RMat44 &inCenterOfMassTransform, const Vec3 &inScale,
	                         Color inColor, bool inUseMaterialColors, bool inDrawWireframe) const;
	// Convex Radius separat zeichnen (§12.1)
	virtual void   DrawGetSupportFunction(DebugRenderer *inRenderer, const RMat44 &inCenterOfMassTransform,
	                                      const Vec3 &inScale, Color inColor, bool inDrawSupportDirection) const {}

	virtual ~Shape() = default;

protected:
	EShapeType    mShapeType;
	EShapeSubType mShapeSubType;
	uint64        mUserData = 0;
	Color         mDebugColor = Color::sWhite();

	// §12.1: persistenter Debug-Batch. Ein Shape wird EINMAL zu Dreiecken
	// kompiliert und danach nur noch mit einer Matrix instanziiert. Vorher
	// emittierte DrawDebug jeden Frame Einzeldreiecke bzw. Wireframe-Linien —
	// eine 12-Koerper-Szene ergab 14.163 Linien und 379 KiB pro Frame in der
	// Aufzeichnung (A25). mutable, weil DrawDebug const ist; der Debug-Pfad
	// laeuft seriell im Aufrufer-Thread (kein Solver-Zustand).
	mutable TriangleBatchRef mDebugBatch;
	mutable const DebugRenderer *mDebugBatchOwner = nullptr;
	mutable Vec3  mDebugBatchScale = Vec3::sZero();
	mutable bool  mDebugBatchWireframe = false;
};

// ---------------------------------------------------------------- ShapeSettings §9.4
// Settings -> Shape mit Result<T> statt Crash.
class ShapeSettings : public RefTarget
{
public:
	using ShapeResult = Result<ShapeRefC>;
	virtual ShapeResult Create() const = 0;
	void ClearCachedResult() const { mCachedResult = ShapeResult(); mHasCachedResult = false; }
	uint64 mUserData = 0;
protected:
	mutable ShapeResult mCachedResult;
	mutable bool        mHasCachedResult = false;
};

} // namespace Talos
