#include "Shape.h"
#include "ConvexShape.h"
#include "../../Renderer/DebugRenderer.h"
#include "../../Core/Hash.h"
#include <algorithm>

namespace Talos {

const char *ShapeSubTypeName(EShapeSubType inSubType)
{
	static const char *names[] = { "Sphere", "Box", "Triangle", "Capsule", "TaperedCapsule", "Cylinder",
		"TaperedCylinder", "ConvexHull", "StaticCompound", "MutableCompound", "RotatedTranslated",
		"Scaled", "OffsetCenterOfMass", "Mesh", "HeightField", "Plane", "Empty" };
	uint i = (uint)inSubType;
	return i < sizeof(names) / sizeof(names[0]) ? names[i] : "?";
}

void Shape::SaveBinaryState(StreamOut &inStream) const
{
	uint32 version = TAL_ENGINE_VERSION;
	inStream.Write(version);
	uint8 type = (uint8)mShapeType, sub = (uint8)mShapeSubType;
	inStream.Write(type); inStream.Write(sub);
	inStream.Write(mUserData);
}
uint64 Shape::GetContentHash() const
{
	uint64 h = cFNVOffsetBasis;
	h = HashU32((uint32)mShapeSubType, h);
	return h;
}
void Shape::DrawDebug(DebugRenderer *inRenderer, const RMat44 &inCenterOfMassTransform, const Vec3 &inScale,
                      Color inColor, bool inUseMaterialColors, bool inDrawWireframe) const
{
	if (inRenderer == nullptr) return;

	// §12.1 persistente Batches: nur einmal kompilieren. Neu gebaut wird nur,
	// wenn Renderer, Skalierung oder Zeichenmodus wechseln.
	if (mDebugBatch.GetPtr() == nullptr || mDebugBatchOwner != inRenderer
	    || mDebugBatchScale != inScale || mDebugBatchWireframe != inDrawWireframe)
	{
		std::vector<Vec3> tris;
		GetTrianglesForDebug(tris, inScale);
		std::vector<DebugVertex> vertices;
		std::vector<uint32> indices;
		vertices.reserve(tris.size());
		indices.reserve(tris.size());
		for (size_t i = 0; i + 2 < tris.size(); i += 3)
		{
			Vec3 n = (tris[i + 1] - tris[i]).Cross(tris[i + 2] - tris[i]).NormalizedOr(Vec3::sAxisY());
			for (uint k = 0; k < 3; ++k)
			{
				DebugVertex v;
				v.mPosition = tris[i + k];
				v.mNormal = n;
				v.mColor = Color::sWhite();          // Farbe kommt pro Instanz
				indices.push_back((uint32)vertices.size());
				vertices.push_back(v);
			}
		}
		mDebugBatch = inRenderer->CreateTriangleBatch(vertices, indices);
		mDebugBatchOwner = inRenderer;
		mDebugBatchScale = inScale;
		mDebugBatchWireframe = inDrawWireframe;
	}
	if (mDebugBatch.GetPtr() == nullptr) return;

	AABox local = GetLocalBounds();
	AABox world = AABox::sFromTwoPoints(ToVec3(inCenterOfMassTransform * (local.mMin * inScale)),
	                                    ToVec3(inCenterOfMassTransform * (local.mMax * inScale)));
	inRenderer->DrawGeometry(inCenterOfMassTransform, world, 1.0f, inColor, mDebugBatch,
	                         ECullMode::CullBackFace, ECastShadow::On,
	                         inDrawWireframe ? EDrawMode::Wireframe : EDrawMode::Solid);
}

// ---------------------------------------------------------------- PhysicsMaterial
const PhysicsMaterial *PhysicsMaterial::sDefault()
{
	static PhysicsMaterial sMat("default");
	return &sMat;
}

FrictionPair MaterialPairTable::Combine(const PhysicsMaterial *inA, const PhysicsMaterial *inB) const
{
	if (inA == nullptr) inA = PhysicsMaterial::sDefault();
	if (inB == nullptr) inB = PhysicsMaterial::sDefault();
	uint16 a = inA->mMaterialID, b = inB->mMaterialID;
	if (a > b) { uint16 t = a; a = b; b = t; }
	// §4.5: erst die Tabelle, dann Fallback auf sqrt
	for (const Entry &e : mEntries)
		if (e.mA == a && e.mB == b) return e.mPair;

	const FrictionPair &f1 = inA->mFriction, &f2 = inB->mFriction;
	FrictionPair r;
	r.mStaticFriction  = Sqrt(f1.mStaticFriction  * f2.mStaticFriction);
	r.mKineticFriction = Sqrt(f1.mKineticFriction * f2.mKineticFriction);
	r.mRollingFriction = Sqrt(f1.mRollingFriction * f2.mRollingFriction);
	r.mSpinFriction    = Sqrt(f1.mSpinFriction    * f2.mSpinFriction);
	r.mBreakVelocity   = Max(f1.mBreakVelocity, f2.mBreakVelocity);
	r.mStickVelocity   = Min(f1.mStickVelocity, f2.mStickVelocity);
	r.mRestitution     = Max(f1.mRestitution, f2.mRestitution);
	return r;
}

// ---------------------------------------------------------------- MassProperties
void MassProperties::Scale(const Vec3 &inScale)
{
	// Traegheitstensor unter nicht-uniformer Skalierung: ueber die Kovarianzmatrix
	float trace = mInertia(0,0) + mInertia(1,1) + mInertia(2,2);
	Mat44 cov = Mat44::sZero();
	for (uint i = 0; i < 3; ++i)
		for (uint j = 0; j < 3; ++j)
			cov(i, j) = (i == j ? 0.5f * trace : 0.0f) - mInertia(i, j);
	for (uint i = 0; i < 3; ++i)
		for (uint j = 0; j < 3; ++j)
			cov(i, j) *= inScale[i] * inScale[j];
	float s = Abs(inScale.x * inScale.y * inScale.z);
	mMass *= s;
	float new_trace = cov(0,0) + cov(1,1) + cov(2,2);
	Mat44 inertia = Mat44::sZero();
	for (uint i = 0; i < 3; ++i)
		for (uint j = 0; j < 3; ++j)
			inertia(i, j) = ((i == j ? new_trace : 0.0f) - cov(i, j)) * s;
	inertia.mCol[3] = Vec4(0,0,0,1);
	mInertia = inertia;
}

bool MassProperties::DecomposePrincipalMomentsOfInertia(Mat44 &outRotation, Vec3 &outDiagonal) const
{
	// Jacobi-Eigenwertverfahren, feste Iterationszahl -> deterministisch
	float a[3][3];
	for (uint i = 0; i < 3; ++i) for (uint j = 0; j < 3; ++j) a[i][j] = mInertia(i, j);
	float v[3][3] = { {1,0,0}, {0,1,0}, {0,0,1} };
	for (uint sweep = 0; sweep < 32; ++sweep)
	{
		float off = Abs(a[0][1]) + Abs(a[0][2]) + Abs(a[1][2]);
		if (off < 1.0e-12f) break;
		for (uint p = 0; p < 2; ++p)
			for (uint q = p + 1; q < 3; ++q)
			{
				if (Abs(a[p][q]) < 1.0e-20f) continue;
				float theta = (a[q][q] - a[p][p]) / (2.0f * a[p][q]);
				float t = Sign(theta) / (Abs(theta) + Sqrt(theta * theta + 1.0f));
				float c = 1.0f / Sqrt(t * t + 1.0f);
				float s = t * c;
				for (uint k = 0; k < 3; ++k)
				{
					float akp = a[k][p], akq = a[k][q];
					a[k][p] = c * akp - s * akq;
					a[k][q] = s * akp + c * akq;
				}
				for (uint k = 0; k < 3; ++k)
				{
					float apk = a[p][k], aqk = a[q][k];
					a[p][k] = c * apk - s * aqk;
					a[q][k] = s * apk + c * aqk;
				}
				for (uint k = 0; k < 3; ++k)
				{
					float vkp = v[k][p], vkq = v[k][q];
					v[k][p] = c * vkp - s * vkq;
					v[k][q] = s * vkp + c * vkq;
				}
			}
	}
	outRotation = Mat44::sIdentity();
	for (uint i = 0; i < 3; ++i) for (uint j = 0; j < 3; ++j) outRotation(i, j) = v[i][j];
	outDiagonal = Vec3(a[0][0], a[1][1], a[2][2]);
	return true;
}

} // namespace Talos
