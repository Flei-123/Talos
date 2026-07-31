// Tls/Renderer/DebugRenderer.h — §12.1 Debug-Visualisierung
#pragma once
#include "../Math/Math.h"
#include "../Core/Ref.h"
#include "../Geometry/AABox.h"
#include "../Core/Color.h"
#include <vector>
#include <string>

namespace Tls {

enum class ECullMode : uint8 { CullBackFace, CullFrontFace, Off };
enum class ECastShadow : uint8 { On, Off };
enum class EDrawMode : uint8 { Solid, Wireframe };

class DebugRenderer
{
public:
	virtual ~DebugRenderer() = default;

	virtual void DrawLine(const RVec3 &inFrom, const RVec3 &inTo, Color inColor) = 0;
	virtual void DrawTriangle(const RVec3 &inV1, const RVec3 &inV2, const RVec3 &inV3, Color inColor, ECastShadow inCastShadow = ECastShadow::Off) = 0;
	virtual void DrawText3D(const RVec3 &inPosition, const std::string &inString, Color inColor = Color::sWhite(), float inHeight = 0.5f) = 0;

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
};

} // namespace Tls
