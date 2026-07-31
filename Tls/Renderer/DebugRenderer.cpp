#include "DebugRenderer.h"

namespace Tls {

void DebugRenderer::DrawWireTriangle(const RVec3 &a, const RVec3 &b, const RVec3 &c, Color inColor)
{
	DrawLine(a, b, inColor); DrawLine(b, c, inColor); DrawLine(c, a, inColor);
}
void DebugRenderer::DrawWireBox(const AABox &inBox, Color inColor)
{
	Vec3 v[8] = {
		Vec3(inBox.mMin.x, inBox.mMin.y, inBox.mMin.z), Vec3(inBox.mMax.x, inBox.mMin.y, inBox.mMin.z),
		Vec3(inBox.mMax.x, inBox.mMax.y, inBox.mMin.z), Vec3(inBox.mMin.x, inBox.mMax.y, inBox.mMin.z),
		Vec3(inBox.mMin.x, inBox.mMin.y, inBox.mMax.z), Vec3(inBox.mMax.x, inBox.mMin.y, inBox.mMax.z),
		Vec3(inBox.mMax.x, inBox.mMax.y, inBox.mMax.z), Vec3(inBox.mMin.x, inBox.mMax.y, inBox.mMax.z) };
	static const uint e[12][2] = { {0,1},{1,2},{2,3},{3,0},{4,5},{5,6},{6,7},{7,4},{0,4},{1,5},{2,6},{3,7} };
	for (uint i = 0; i < 12; ++i) DrawLine(ToRVec3(v[e[i][0]]), ToRVec3(v[e[i][1]]), inColor);
}
void DebugRenderer::DrawWireBox(const RMat44 &inMatrix, const AABox &inBox, Color inColor)
{
	Vec3 v[8] = {
		Vec3(inBox.mMin.x, inBox.mMin.y, inBox.mMin.z), Vec3(inBox.mMax.x, inBox.mMin.y, inBox.mMin.z),
		Vec3(inBox.mMax.x, inBox.mMax.y, inBox.mMin.z), Vec3(inBox.mMin.x, inBox.mMax.y, inBox.mMin.z),
		Vec3(inBox.mMin.x, inBox.mMin.y, inBox.mMax.z), Vec3(inBox.mMax.x, inBox.mMin.y, inBox.mMax.z),
		Vec3(inBox.mMax.x, inBox.mMax.y, inBox.mMax.z), Vec3(inBox.mMin.x, inBox.mMax.y, inBox.mMax.z) };
	static const uint e[12][2] = { {0,1},{1,2},{2,3},{3,0},{4,5},{5,6},{6,7},{7,4},{0,4},{1,5},{2,6},{3,7} };
	for (uint i = 0; i < 12; ++i) DrawLine(inMatrix * v[e[i][0]], inMatrix * v[e[i][1]], inColor);
}
void DebugRenderer::DrawMarker(const RVec3 &inPosition, Color inColor, float inSize)
{
	DrawLine(inPosition - Vec3(inSize,0,0), inPosition + Vec3(inSize,0,0), inColor);
	DrawLine(inPosition - Vec3(0,inSize,0), inPosition + Vec3(0,inSize,0), inColor);
	DrawLine(inPosition - Vec3(0,0,inSize), inPosition + Vec3(0,0,inSize), inColor);
}
void DebugRenderer::DrawArrow(const RVec3 &inFrom, const RVec3 &inTo, Color inColor, float inSize)
{
	DrawLine(inFrom, inTo, inColor);
	Vec3 dir = ToVec3(inTo) - ToVec3(inFrom);
	float len = dir.Length();
	if (len < 1.0e-6f || inSize <= 0.0f) return;
	dir = dir / len;
	Vec3 t1, t2; dir.GetNormalizedPerpendiculars(t1, t2);
	Vec3 base = ToVec3(inTo) - dir * inSize;
	DrawLine(inTo, ToRVec3(base + t1 * inSize * 0.5f), inColor);
	DrawLine(inTo, ToRVec3(base - t1 * inSize * 0.5f), inColor);
	DrawLine(inTo, ToRVec3(base + t2 * inSize * 0.5f), inColor);
	DrawLine(inTo, ToRVec3(base - t2 * inSize * 0.5f), inColor);
}
void DebugRenderer::DrawCoordinateSystem(const RMat44 &inTransform, float inSize)
{
	RVec3 o = inTransform * Vec3::sZero();
	DrawArrow(o, inTransform * (Vec3::sAxisX() * inSize), Color::sRed(), inSize * 0.1f);
	DrawArrow(o, inTransform * (Vec3::sAxisY() * inSize), Color::sGreen(), inSize * 0.1f);
	DrawArrow(o, inTransform * (Vec3::sAxisZ() * inSize), Color::sBlue(), inSize * 0.1f);
}
static void SphereVerts(uint inLevel, std::vector<Vec3> &outVerts)
{
	uint segs = 4u << inLevel, rings = 2u << inLevel;
	for (uint j = 0; j < rings; ++j)
		for (uint i = 0; i < segs; ++i)
		{
			auto P = [&](uint ii, uint jj) {
				float phi = cPi * (float)jj / (float)rings;
				float th = cTwoPi * (float)ii / (float)segs;
				float sp, cp, st, ct; SinCos(phi, sp, cp); SinCos(th, st, ct);
				return Vec3(sp * ct, cp, sp * st);
			};
			outVerts.push_back(P(i, j)); outVerts.push_back(P(i + 1, j)); outVerts.push_back(P(i + 1, j + 1));
			outVerts.push_back(P(i, j)); outVerts.push_back(P(i + 1, j + 1)); outVerts.push_back(P(i, j + 1));
		}
}
void DebugRenderer::DrawSphere(const RVec3 &inCenter, float inRadius, Color inColor, uint inLevel)
{
	std::vector<Vec3> v; SphereVerts(inLevel, v);
	for (size_t i = 0; i + 2 < v.size(); i += 3)
		DrawTriangle(inCenter + v[i] * inRadius, inCenter + v[i+1] * inRadius, inCenter + v[i+2] * inRadius, inColor);
}
void DebugRenderer::DrawWireSphere(const RVec3 &inCenter, float inRadius, Color inColor, uint inLevel)
{
	std::vector<Vec3> v; SphereVerts(inLevel, v);
	for (size_t i = 0; i + 2 < v.size(); i += 3)
		DrawWireTriangle(inCenter + v[i] * inRadius, inCenter + v[i+1] * inRadius, inCenter + v[i+2] * inRadius, inColor);
}
void DebugRenderer::DrawWireUnitSphere(const RMat44 &inMatrix, Color inColor, uint inLevel)
{
	std::vector<Vec3> v; SphereVerts(inLevel, v);
	for (size_t i = 0; i + 2 < v.size(); i += 3)
		DrawWireTriangle(inMatrix * v[i], inMatrix * v[i+1], inMatrix * v[i+2], inColor);
}
void DebugRenderer::DrawCapsule(const RMat44 &inMatrix, float inHalfHeight, float inRadius, Color inColor)
{
	const uint segs = 16;
	for (uint i = 0; i < segs; ++i)
	{
		float a0 = cTwoPi * i / segs, a1 = cTwoPi * (i + 1) / segs;
		float s0, c0, s1, c1; SinCos(a0, s0, c0); SinCos(a1, s1, c1);
		Vec3 p0(c0 * inRadius, inHalfHeight, s0 * inRadius), p1(c1 * inRadius, inHalfHeight, s1 * inRadius);
		Vec3 q0(c0 * inRadius, -inHalfHeight, s0 * inRadius), q1(c1 * inRadius, -inHalfHeight, s1 * inRadius);
		DrawLine(inMatrix * p0, inMatrix * p1, inColor);
		DrawLine(inMatrix * q0, inMatrix * q1, inColor);
		DrawLine(inMatrix * p0, inMatrix * q0, inColor);
	}
	DrawWireSphere(inMatrix * Vec3(0, inHalfHeight, 0), inRadius, inColor, 1);
	DrawWireSphere(inMatrix * Vec3(0, -inHalfHeight, 0), inRadius, inColor, 1);
}
void DebugRenderer::DrawCylinder(const RMat44 &inMatrix, float inHalfHeight, float inRadius, Color inColor)
{
	const uint segs = 16;
	for (uint i = 0; i < segs; ++i)
	{
		float a0 = cTwoPi * i / segs, a1 = cTwoPi * (i + 1) / segs;
		float s0, c0, s1, c1; SinCos(a0, s0, c0); SinCos(a1, s1, c1);
		Vec3 p0(c0 * inRadius, inHalfHeight, s0 * inRadius), p1(c1 * inRadius, inHalfHeight, s1 * inRadius);
		Vec3 q0(c0 * inRadius, -inHalfHeight, s0 * inRadius), q1(c1 * inRadius, -inHalfHeight, s1 * inRadius);
		DrawLine(inMatrix * p0, inMatrix * p1, inColor);
		DrawLine(inMatrix * q0, inMatrix * q1, inColor);
		DrawLine(inMatrix * p0, inMatrix * q0, inColor);
	}
}
void DebugRenderer::DrawWirePolygon(const RMat44 &inTransform, const std::vector<Vec3> &inVertices, Color inColor, float inArrowSize)
{
	uint n = (uint)inVertices.size();
	for (uint i = 0; i < n; ++i)
	{
		RVec3 a = inTransform * inVertices[i];
		RVec3 b = inTransform * inVertices[(i + 1) % n];
		if (inArrowSize > 0.0f) DrawArrow(a, b, inColor, inArrowSize); else DrawLine(a, b, inColor);
	}
}
void DebugRenderer::DrawPlane(const RVec3 &inPoint, const Vec3 &inNormal, Color inColor, float inSize)
{
	Vec3 t1, t2; inNormal.NormalizedOr(Vec3::sAxisY()).GetNormalizedPerpendiculars(t1, t2);
	RVec3 a = inPoint + (t1 + t2) * inSize, b = inPoint + (t1 - t2) * inSize;
	RVec3 c = inPoint - (t1 + t2) * inSize, d = inPoint - (t1 - t2) * inSize;
	DrawLine(a, b, inColor); DrawLine(b, c, inColor); DrawLine(c, d, inColor); DrawLine(d, a, inColor);
	DrawArrow(inPoint, inPoint + inNormal * inSize, inColor, inSize * 0.1f);
}
void DebugRenderer::DrawSwingConeLimits(const RMat44 &inMatrix, float inSwingYHalfAngle, float inSwingZHalfAngle, float inEdgeLength, Color inColor)
{
	const uint segs = 32;
	RVec3 center = inMatrix * Vec3::sZero();
	Vec3 prev;
	for (uint i = 0; i <= segs; ++i)
	{
		float t = cTwoPi * (float)i / (float)segs;
		float st, ct; SinCos(t, st, ct);
		// Ellipsen-Kegel: getrennte Halbwinkel um Y und Z (§10.2 SwingTwist)
		float ay = inSwingYHalfAngle * ct, az = inSwingZHalfAngle * st;
		Quat q = Quat::sRotation(Vec3::sAxisY(), ay) * Quat::sRotation(Vec3::sAxisZ(), az);
		Vec3 p = q * Vec3::sAxisX() * inEdgeLength;
		if (i > 0) DrawLine(inMatrix * prev, inMatrix * p, inColor);
		DrawLine(center, inMatrix * p, Color(inColor.r, inColor.g, inColor.b, 64));
		prev = p;
	}
}
void DebugRenderer::DrawPie(const RVec3 &inCenter, float inRadius, const Vec3 &inNormal, const Vec3 &inAxis,
                            float inMinAngle, float inMaxAngle, Color inColor)
{
	const uint segs = 32;
	Vec3 axis = inAxis.NormalizedOr(Vec3::sAxisX());
	Vec3 n = inNormal.NormalizedOr(Vec3::sAxisY());
	Vec3 perp = n.Cross(axis);
	Vec3 prev;
	for (uint i = 0; i <= segs; ++i)
	{
		float a = inMinAngle + (inMaxAngle - inMinAngle) * (float)i / (float)segs;
		float s, c; SinCos(a, s, c);
		Vec3 p = (axis * c + perp * s) * inRadius;
		if (i > 0) DrawLine(inCenter + prev, inCenter + p, inColor);
		prev = p;
	}
	float s0, c0, s1, c1; SinCos(inMinAngle, s0, c0); SinCos(inMaxAngle, s1, c1);
	DrawLine(inCenter, inCenter + (axis * c0 + perp * s0) * inRadius, inColor);
	DrawLine(inCenter, inCenter + (axis * c1 + perp * s1) * inRadius, inColor);
}

} // namespace Tls
