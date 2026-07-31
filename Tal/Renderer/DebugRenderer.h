// Tal/Renderer/DebugRenderer.h — §12.1 Debug-Visualisierung
#pragma once
#include "../Math/Math.h"
#include "../Core/Ref.h"
#include "../Geometry/AABox.h"
#include "../Core/Color.h"
#include <vector>
#include <string>

namespace Talos {

enum class ECullMode : uint8 { CullBackFace, CullFrontFace, Off };
enum class ECastShadow : uint8 { On, Off };
enum class EDrawMode : uint8 { Solid, Wireframe };

// §12.1: persistente Mesh-Batches. Ein Shape wird EINMAL kompiliert, nicht pro
// Frame als Linien re-emittiert — sonst ist der Debug-Modus langsamer als die
// Simulation und wird abgeschaltet, womit er wertlos ist.
class TriangleBatch : public RefTarget
{
public:
	virtual ~TriangleBatch() = default;
};
using TriangleBatchRef = Ref<TriangleBatch>;

struct DebugVertex
{
	Vec3  mPosition;
	Vec3  mNormal;
	Color mColor = Color::sWhite();
};

// §12.1: Was gezeichnet wird — jeder Punkt der Liste einzeln schaltbar.
struct BodyDrawSettings
{
	bool mDrawShape = true;
	bool mDrawShapeWireframe = true;
	bool mDrawConvexRadius = true;        // geschrumpfter Kern + Radius-Huelle
	bool mDrawBoundingBox = true;         // eingefaerbt nach Broadphase-Layer
	bool mDrawCenterOfMass = true;        // COM vs. Shape-Origin
	bool mDrawInertiaEllipsoid = true;    // Traegheitstensor
	bool mDrawVelocity = true;            // linear + angular am COM
	bool mDrawSleepState = true;          // grau/blau
	bool mDrawIslandColor = true;         // Island-Zugehoerigkeit farbcodiert
	bool mDrawActiveEdges = true;         // Ghost-Collision-Diagnose bei Meshes
};

struct ContactDrawSettings
{
	bool  mDrawContactPoints = true;
	bool  mDrawContactNormals = true;
	bool  mDrawPenetrationDepth = true;
	bool  mDrawImpulses = true;           // Normal- UND Reibungsimpuls
	bool  mDrawManifoldInfo = true;       // Manifold-ID + Alter (Warm-Start-Verlust)
	bool  mDrawFrictionState = true;      // haftend/gleitend (TALOS-spezifisch, §4)
	float mImpulseScale = 0.01f;
};

class DebugRenderer
{
public:
	virtual ~DebugRenderer() = default;

	// §12.4/S16: Herkunfts-Etikett fuer alles, was danach gezeichnet wird.
	// Der Recorder schreibt es in den Stream; der Viewer filtert damit nach
	// BodyID/Island ("Shape-Isolation"). Ein Renderer, der das nicht braucht,
	// ignoriert es — deshalb keine rein virtuelle Methode.
	virtual void SetDrawTag(uint32 inBodyIndex, uint32 inIslandIndex) { (void)inBodyIndex; (void)inIslandIndex; }
	void ClearDrawTag() { SetDrawTag(cInvalidIndex, cInvalidIndex); }

	virtual void DrawLine(const RVec3 &inFrom, const RVec3 &inTo, Color inColor) = 0;
	virtual void DrawTriangle(const RVec3 &inV1, const RVec3 &inV2, const RVec3 &inV3, Color inColor, ECastShadow inCastShadow = ECastShadow::Off) = 0;
	virtual void DrawText3D(const RVec3 &inPosition, const std::string &inString, Color inColor = Color::sWhite(), float inHeight = 0.5f) = 0;

	// §12.1 persistente Batches. Die Default-Implementierung faellt auf
	// Einzeldreiecke zurueck, damit ein minimaler Renderer nichts implementieren muss.
	virtual TriangleBatchRef CreateTriangleBatch(const std::vector<DebugVertex> &inVertices,
	                                             const std::vector<uint32> &inIndices);
	virtual void DrawGeometry(const RMat44 &inModelMatrix, const AABox &inWorldSpaceBounds, float inLODScaleSq,
	                          Color inModelColor, const TriangleBatchRef &inGeometry,
	                          ECullMode inCullMode = ECullMode::CullBackFace,
	                          ECastShadow inCastShadow = ECastShadow::On,
	                          EDrawMode inDrawMode = EDrawMode::Solid);

	// Hilfsformen (default aus Linien/Dreiecken gebaut)
	void DrawWireBox(const AABox &inBox, Color inColor);
	void DrawWireBox(const RMat44 &inMatrix, const AABox &inBox, Color inColor);
	void DrawMarker(const RVec3 &inPosition, Color inColor, float inSize);
	void DrawArrow(const RVec3 &inFrom, const RVec3 &inTo, Color inColor, float inSize);
	void DrawCoordinateSystem(const RMat44 &inTransform, float inSize = 1.0f);
	void DrawSphere(const RVec3 &inCenter, float inRadius, Color inColor, uint inLevel = 2);
	void DrawWireSphere(const RVec3 &inCenter, float inRadius, Color inColor, uint inLevel = 2);
	void DrawCapsule(const RMat44 &inMatrix, float inHalfHeight, float inRadius, Color inColor);
	void DrawCylinder(const RMat44 &inMatrix, float inHalfHeight, float inRadius, Color inColor);
	void DrawWireTriangle(const RVec3 &a, const RVec3 &b, const RVec3 &c, Color inColor);
	void DrawWirePolygon(const RMat44 &inTransform, const std::vector<Vec3> &inVertices, Color inColor, float inArrowSize = 0.0f);
	void DrawPlane(const RVec3 &inPoint, const Vec3 &inNormal, Color inColor, float inSize);
	void DrawWireUnitSphere(const RMat44 &inMatrix, Color inColor, uint inLevel = 2);
	void DrawSwingConeLimits(const RMat44 &inMatrix, float inSwingYHalfAngle, float inSwingZHalfAngle, float inEdgeLength, Color inColor);
	void DrawPie(const RVec3 &inCenter, float inRadius, const Vec3 &inNormal, const Vec3 &inAxis, float inMinAngle, float inMaxAngle, Color inColor);
	// §12.1 CCD-Sweep als Kapselspur
	void DrawSweptSphere(const RVec3 &inFrom, const RVec3 &inTo, float inRadius, Color inColor);
	// §12.1 Traegheitstensor als Ellipsoid
	void DrawInertiaEllipsoid(const RMat44 &inTransform, const Vec3 &inHalfAxes, Color inColor);

protected:
	// Rueckfall-Batch: haelt die Dreiecke und zeichnet sie einzeln.
	class FallbackBatch final : public TriangleBatch
	{
	public:
		std::vector<DebugVertex> mVertices;
		std::vector<uint32>      mIndices;
	};
};

} // namespace Talos
