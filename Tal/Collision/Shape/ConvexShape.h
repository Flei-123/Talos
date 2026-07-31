// Tal/Collision/Shape/ConvexShape.h — Support-Mapping, Convex Radius, Polyeder-Daten (§9.4, §3.2)
#pragma once
#include "Shape.h"

namespace Talos {

// Ebene: n . x + d = 0
struct TalPlane
{
	Vec3  mNormal = Vec3::sAxisY();
	float mConstant = 0.0f;
	TalPlane() = default;
	TalPlane(const Vec3 &inNormal, float inConstant) : mNormal(inNormal), mConstant(inConstant) {}
	static TalPlane sFromPointAndNormal(const Vec3 &inPoint, const Vec3 &inNormal) { return TalPlane(inNormal, -inNormal.Dot(inPoint)); }
	static TalPlane sFromPointsCCW(const Vec3 &a, const Vec3 &b, const Vec3 &c)
	{
		Vec3 n = (b - a).Cross(c - a).NormalizedOr(Vec3::sAxisY());
		return sFromPointAndNormal(a, n);
	}
	float SignedDistance(const Vec3 &inPoint) const { return mNormal.Dot(inPoint) + mConstant; }
	TalPlane Offset(float inD) const { return TalPlane(mNormal, mConstant - inD); }
};

// §3.2: SAT braucht Flaechen UND Kanten mit den beiden angrenzenden Flaechennormalen
// (Gauss-Map-Pruning). Box, Triangle und ConvexHull liefern das.
struct Polyhedron
{
	struct Face { uint32 mFirstVertex; uint16 mNumVertices; TalPlane mPlane; };
	struct Edge { uint16 mV0, mV1; uint16 mF0, mF1; };

	std::vector<Vec3>   mVertices;
	std::vector<uint16> mFaceVertexIndices;    // konkateniert
	std::vector<Face>   mFaces;
	std::vector<Edge>   mEdges;

	uint GetNumFaces() const { return (uint)mFaces.size(); }
	uint GetNumEdges() const { return (uint)mEdges.size(); }
	const uint16 *GetFaceVertices(uint inFace) const { return &mFaceVertexIndices[mFaces[inFace].mFirstVertex]; }
	void BuildEdgesFromFaces();
	bool IsValid() const { return mVertices.size() >= 3 && !mFaces.empty(); }
};

// §9.2: Polyeder skalieren. Bei NEGATIVER Determinante (Spiegelung) kehrt sich
// die Umlaufrichtung jeder Flaeche um — wer danach die Ebene aus den ersten drei
// Vertices im CCW-Sinn neu berechnet, bekommt nach INNEN zeigende Normalen und
// damit ein SAT-Ergebnis ohne Bedeutung (A27: eine gespiegelte Box fiel durch
// den Boden). Deshalb wird die Vertexreihenfolge hier mitgedreht.
Polyhedron ScalePolyhedron(const Polyhedron &inPoly, const Vec3 &inScale);
// true, wenn inScale spiegelt (ungerade Anzahl negativer Komponenten)
TAL_INLINE bool IsScaleInsideOut(const Vec3 &inScale) { return inScale.x * inScale.y * inScale.z < 0.0f; }

struct SupportingFace
{
	static constexpr uint cMaxVertices = 64;
	Vec3 mVertices[cMaxVertices];
	uint mNumVertices = 0;
	void Clear() { mNumVertices = 0; }
	void Add(const Vec3 &v) { if (mNumVertices < cMaxVertices) mVertices[mNumVertices++] = v; }
};

class ConvexShape : public Shape
{
public:
	ConvexShape(EShapeSubType inSubType) : Shape(EShapeType::Convex, inSubType) {}

	// Support des GESCHRUMPFTEN Shapes (ohne Convex Radius), lokale Koordinaten, ohne Skalierung
	virtual Vec3  GetSupportUnscaled(const Vec3 &inDirection) const = 0;
	virtual float GetConvexRadius() const { return 0.0f; }
	float GetDensity() const { return mDensity; }
	void  SetDensity(float inDensity) { mDensity = inDensity; }
	float GetConvexRadiusForDebug() const override { return GetConvexRadius(); }

	// Support inkl. Skalierung und Convex Radius
	Vec3 GetSupport(const Vec3 &inDirection, const Vec3 &inScale, bool inIncludeConvexRadius = true) const
	{
		// support_scaled(d) = scale * support_unscaled(scale * d)
		Vec3 d_local = inDirection * inScale;
		Vec3 p = GetSupportUnscaled(d_local) * inScale;
		if (inIncludeConvexRadius)
		{
			float r = GetScaledConvexRadius(inScale);
			if (r > 0.0f)
			{
				Vec3 n = inDirection.NormalizedOr(Vec3::sZero());
				p = p + n * r;
			}
		}
		return p;
	}
	float GetScaledConvexRadius(const Vec3 &inScale) const
	{
		float r = GetConvexRadius();
		if (r <= 0.0f) return 0.0f;
		return r * inScale.Abs3().ReduceMin();
	}

	// Flaeche, die am besten gegen inDirection zeigt (fuer Manifold-Clipping §3.3)
	virtual void GetSupportingFace(const Vec3 &inDirection, const Vec3 &inScale, SupportingFace &outFace) const = 0;

	// Polyeder-Daten fuer SAT (nullptr => GJK-Pfad)
	virtual const Polyhedron *GetPolyhedron() const { return nullptr; }

	// Material pro Shape
	const PhysicsMaterial *GetMaterial(const SubShapeID &) const override { return mMaterial != nullptr ? mMaterial.GetPtr() : PhysicsMaterial::sDefault(); }
	void SetMaterial(const PhysicsMaterial *inMaterial) { mMaterial = const_cast<PhysicsMaterial *>(inMaterial); }

	float mDensity = 1000.0f;
	Ref<PhysicsMaterial> mMaterial;
};

// Support-Adapter fuer GJK/EPA/MPR
struct ConvexShapeSupport
{
	const ConvexShape *mShape;
	Vec3  mScale;
	bool  mIncludeConvexRadius;
	ConvexShapeSupport(const ConvexShape &inShape, const Vec3 &inScale = Vec3::sOne(), bool inIncludeConvexRadius = true)
		: mShape(&inShape), mScale(inScale), mIncludeConvexRadius(inIncludeConvexRadius) {}
	Vec3 GetSupport(const Vec3 &inDirection) const { return mShape->GetSupport(inDirection, mScale, mIncludeConvexRadius); }
};

// ... zusaetzlich transformiert (Shape-Raum -> Zielraum)
struct TransformedConvexSupport
{
	const ConvexShape *mShape;
	Mat44 mTransform;
	Vec3  mScale;
	bool  mIncludeConvexRadius;
	TransformedConvexSupport(const ConvexShape &inShape, const Mat44 &inTransform, const Vec3 &inScale = Vec3::sOne(), bool inIncludeConvexRadius = true)
		: mShape(&inShape), mTransform(inTransform), mScale(inScale), mIncludeConvexRadius(inIncludeConvexRadius) {}
	Vec3 GetSupport(const Vec3 &inDirection) const
	{
		Vec3 local = mTransform.Multiply3x3Transposed(inDirection);
		return mTransform * mShape->GetSupport(local, mScale, mIncludeConvexRadius);
	}
};

} // namespace Talos
