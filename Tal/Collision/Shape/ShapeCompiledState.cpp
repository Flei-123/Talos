// §12.3 Cache-Pfad fuer die TEUREN Shapes.
//
// Der Cache existierte zuerst nur fuer Box/Sphere/Capsule — dort ist er wertlos,
// der "Bake" sind drei Floats. Er fehlte genau dort, wo er etwas bringt:
// Mesh (BVH-Bau + Active-Edge-Berechnung), HeightField (Quantisierung/Bounds)
// und ConvexHull (QuickHull + Kantenaufbau + Massenintegration).
//
// Regel S1 bleibt: das hier ist ein CACHE, kein Archiv. Passt die Version nicht,
// wird aus den Settings neu gebacken.
#include "ShapeSerialization.h"
#include "MeshShape.h"
#include "HeightFieldShape.h"
#include "ConvexHullShape.h"

namespace Talos {

// ---------------------------------------------------------------- Materialien
void WriteMaterials(StreamOut &s, const std::vector<Ref<PhysicsMaterial>> &inMaterials)
{
	uint32 n = (uint32)inMaterials.size();
	s.Write(n);
	for (const Ref<PhysicsMaterial> &m : inMaterials)
	{
		s.WriteString(m != nullptr ? m->mName : std::string("default"));
		uint16 id = m != nullptr ? m->mMaterialID : 0;
		s.Write(id);
		uint32 col = m != nullptr ? m->mDebugColor : 0xffccccccu;
		s.Write(col);
		uint64 ud = m != nullptr ? m->mUserData : 0;
		s.Write(ud);
		FrictionPair f = m != nullptr ? m->mFriction : FrictionPair();
		s.Write(f.mStaticFriction); s.Write(f.mKineticFriction);
		s.Write(f.mBreakVelocity);  s.Write(f.mStickVelocity);
		s.Write(f.mRollingFriction); s.Write(f.mSpinFriction); s.Write(f.mRestitution);
	}
}
bool ReadMaterials(StreamIn &s, std::vector<Ref<PhysicsMaterial>> &outMaterials)
{
	uint32 n = s.Read<uint32>();
	if (s.IsFailed() || n > (1u << 16)) return false;
	outMaterials.clear();
	outMaterials.reserve(n);
	for (uint32 i = 0; i < n; ++i)
	{
		Ref<PhysicsMaterial> m = new PhysicsMaterial();
		s.ReadString(m->mName);
		s.Read(m->mMaterialID);
		s.Read(m->mDebugColor);
		s.Read(m->mUserData);
		FrictionPair &f = m->mFriction;
		s.Read(f.mStaticFriction); s.Read(f.mKineticFriction);
		s.Read(f.mBreakVelocity);  s.Read(f.mStickVelocity);
		s.Read(f.mRollingFriction); s.Read(f.mSpinFriction); s.Read(f.mRestitution);
		outMaterials.push_back(m);
	}
	return !s.IsFailed();
}

// ================================================================ MeshShape
void MeshShape::SaveCompiledState(StreamOut &s) const
{
	WriteVec3Array(s, mVertices);

	uint32 nt = (uint32)mTriangles.size();
	s.Write(nt);
	for (const IndexedTriangle &t : mTriangles)
	{
		s.Write(t.mIdx[0]); s.Write(t.mIdx[1]); s.Write(t.mIdx[2]);
		s.Write(t.mMaterialIndex);
	}
	s.WriteVector(mActiveEdges);
	s.WriteVector(mOrder);

	// Das BVH ist der eigentliche Grund fuer den Cache.
	uint32 nn = (uint32)mNodes.size();
	s.Write(nn);
	for (const BVHNode &n : mNodes)
	{
		for (uint i = 0; i < 4; ++i) WriteAABox(s, n.mBounds[i]);
		for (uint i = 0; i < 4; ++i) s.Write(n.mChild[i]);
		for (uint i = 0; i < 4; ++i) s.Write(n.mTriBegin[i]);
		for (uint i = 0; i < 4; ++i) s.Write(n.mTriCount[i]);
	}
	s.Write(mRoot);
	WriteAABox(s, mLocalBounds);
	s.Write(mBuildStats.mNumDegenerate); s.Write(mBuildStats.mNumWelded);
	s.Write(mBuildStats.mNumActiveEdges); s.Write(mBuildStats.mNumInternalEdges);
	WriteMaterials(s, mMaterials);
}

Result<Ref<MeshShape>> MeshShape::sRestoreCompiledState(StreamIn &s, uint32 inVersion)
{
	TAL_UNUSED(inVersion);
	Ref<MeshShape> m = new MeshShape();
	if (!ReadVec3Array(s, m->mVertices)) return Result<Ref<MeshShape>>::Fail(EError::CorruptData, "Mesh-Cache: Vertices");

	uint32 nt = s.Read<uint32>();
	if (s.IsFailed() || nt > (1u << 24)) return Result<Ref<MeshShape>>::Fail(EError::CorruptData, "Mesh-Cache: Dreieckszahl");
	m->mTriangles.resize(nt);
	for (uint32 i = 0; i < nt; ++i)
	{
		IndexedTriangle &t = m->mTriangles[i];
		s.Read(t.mIdx[0]); s.Read(t.mIdx[1]); s.Read(t.mIdx[2]);
		s.Read(t.mMaterialIndex);
		if (t.mIdx[0] >= m->mVertices.size() || t.mIdx[1] >= m->mVertices.size() || t.mIdx[2] >= m->mVertices.size())
			return Result<Ref<MeshShape>>::Fail(EError::CorruptData, "Mesh-Cache: Index ausserhalb");
	}
	s.ReadVector(m->mActiveEdges);
	s.ReadVector(m->mOrder);

	uint32 nn = s.Read<uint32>();
	if (s.IsFailed() || nn > (1u << 24)) return Result<Ref<MeshShape>>::Fail(EError::CorruptData, "Mesh-Cache: Knotenzahl");
	m->mNodes.resize(nn);
	for (uint32 i = 0; i < nn; ++i)
	{
		BVHNode &n = m->mNodes[i];
		for (uint k = 0; k < 4; ++k) n.mBounds[k] = ReadAABox(s);
		for (uint k = 0; k < 4; ++k) s.Read(n.mChild[k]);
		for (uint k = 0; k < 4; ++k) s.Read(n.mTriBegin[k]);
		for (uint k = 0; k < 4; ++k) s.Read(n.mTriCount[k]);
	}
	s.Read(m->mRoot);
	m->mLocalBounds = ReadAABox(s);
	s.Read(m->mBuildStats.mNumDegenerate); s.Read(m->mBuildStats.mNumWelded);
	s.Read(m->mBuildStats.mNumActiveEdges); s.Read(m->mBuildStats.mNumInternalEdges);
	if (!ReadMaterials(s, m->mMaterials)) return Result<Ref<MeshShape>>::Fail(EError::CorruptData, "Mesh-Cache: Materialien");
	if (s.IsFailed()) return Result<Ref<MeshShape>>::Fail(EError::CorruptData, "Mesh-Cache: Stream unvollstaendig");
	return Result<Ref<MeshShape>>(m);
}

// ================================================================ HeightFieldShape
void HeightFieldShape::SaveCompiledState(StreamOut &s) const
{
	s.WriteVector(mHeights);
	uint32 sc = (uint32)mSampleCount;
	s.Write(sc);
	WriteVec3(s, mOffset);
	WriteVec3(s, mScale);
	WriteAABox(s, mLocalBounds);
}
Result<Ref<HeightFieldShape>> HeightFieldShape::sRestoreCompiledState(StreamIn &s, uint32 inVersion)
{
	TAL_UNUSED(inVersion);
	Ref<HeightFieldShape> h = new HeightFieldShape();
	s.ReadVector(h->mHeights);
	uint32 sc = s.Read<uint32>();
	h->mSampleCount = sc;
	h->mOffset = ReadVec3(s);
	h->mScale = ReadVec3(s);
	h->mLocalBounds = ReadAABox(s);
	if (s.IsFailed() || (size_t)sc * (size_t)sc != h->mHeights.size())
		return Result<Ref<HeightFieldShape>>::Fail(EError::CorruptData, "HeightField-Cache: Groesse passt nicht");
	return Result<Ref<HeightFieldShape>>(h);
}

// ================================================================ ConvexHullShape
static void WritePolyhedron(StreamOut &s, const Polyhedron &p)
{
	WriteVec3Array(s, p.mVertices);
	s.WriteVector(p.mFaceVertexIndices);
	uint32 nf = (uint32)p.mFaces.size();
	s.Write(nf);
	for (const Polyhedron::Face &f : p.mFaces)
	{
		s.Write(f.mFirstVertex); s.Write(f.mNumVertices);
		WritePlane(s, f.mPlane);
	}
	uint32 ne = (uint32)p.mEdges.size();
	s.Write(ne);
	for (const Polyhedron::Edge &e : p.mEdges)
	{
		s.Write(e.mV0); s.Write(e.mV1); s.Write(e.mF0); s.Write(e.mF1);
	}
}
static bool ReadPolyhedron(StreamIn &s, Polyhedron &p)
{
	if (!ReadVec3Array(s, p.mVertices)) return false;
	s.ReadVector(p.mFaceVertexIndices);
	uint32 nf = s.Read<uint32>();
	if (s.IsFailed() || nf > (1u << 22)) return false;
	p.mFaces.resize(nf);
	for (uint32 i = 0; i < nf; ++i)
	{
		s.Read(p.mFaces[i].mFirstVertex); s.Read(p.mFaces[i].mNumVertices);
		p.mFaces[i].mPlane = ReadPlane(s);
	}
	uint32 ne = s.Read<uint32>();
	if (s.IsFailed() || ne > (1u << 22)) return false;
	p.mEdges.resize(ne);
	for (uint32 i = 0; i < ne; ++i)
	{
		s.Read(p.mEdges[i].mV0); s.Read(p.mEdges[i].mV1);
		s.Read(p.mEdges[i].mF0); s.Read(p.mEdges[i].mF1);
	}
	return !s.IsFailed();
}

void ConvexHullShape::SaveCompiledState(StreamOut &s) const
{
	WritePolyhedron(s, mPolyhedron);
	WriteVec3Array(s, mShrunkVertices);
	s.WriteVector(mTriangles);
	s.Write(mConvexRadius); s.Write(mInnerRadius); s.Write(mVolume);
	s.Write(mDensity);
	WriteVec3(s, mCenterOfMass);
	WriteAABox(s, mLocalBounds);
	WriteMassProperties(s, mMassProperties);
}
Result<Ref<ConvexHullShape>> ConvexHullShape::sRestoreCompiledState(StreamIn &s, uint32 inVersion)
{
	TAL_UNUSED(inVersion);
	Ref<ConvexHullShape> h = new ConvexHullShape();
	if (!ReadPolyhedron(s, h->mPolyhedron)) return Result<Ref<ConvexHullShape>>::Fail(EError::CorruptData, "Hull-Cache: Polyeder");
	if (!ReadVec3Array(s, h->mShrunkVertices)) return Result<Ref<ConvexHullShape>>::Fail(EError::CorruptData, "Hull-Cache: Shrink-Wrap");
	s.ReadVector(h->mTriangles);
	s.Read(h->mConvexRadius); s.Read(h->mInnerRadius); s.Read(h->mVolume);
	s.Read(h->mDensity);
	h->mCenterOfMass = ReadVec3(s);
	h->mLocalBounds = ReadAABox(s);
	h->mMassProperties = ReadMassProperties(s);
	if (s.IsFailed() || !h->mPolyhedron.IsValid())
		return Result<Ref<ConvexHullShape>>::Fail(EError::CorruptData, "Hull-Cache: Polyeder ungueltig");
	return Result<Ref<ConvexHullShape>>(h);
}

} // namespace Talos
