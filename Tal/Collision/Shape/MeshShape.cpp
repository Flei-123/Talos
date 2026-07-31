#include "MeshShape.h"
#include <algorithm>

namespace Talos {

Result<Ref<MeshShape>> MeshShape::sCreate(const std::vector<Vec3> &inVertices, const std::vector<IndexedTriangle> &inTriangles,
                                          const std::vector<Ref<PhysicsMaterial>> &inMaterials)
{
	using R = Result<Ref<MeshShape>>;
	if (inTriangles.empty()) return R::Fail(EError::DegenerateGeometry, "Mesh ohne Dreiecke");
	if (inTriangles.size() > (1u << 24)) return R::Fail(EError::TooManyPoints, "mehr als 16M Dreiecke");

	Ref<MeshShape> m = new MeshShape();
	m->mVertices = inVertices;
	m->mMaterials = inMaterials;
	for (const Vec3 &v : inVertices)
		if (!v.IsFiniteV()) return R::Fail(EError::DegenerateGeometry, "nicht-endlicher Vertex");

	// §14.3: Degenerate-Removal
	for (const IndexedTriangle &t : inTriangles)
	{
		if (t.mIdx[0] >= inVertices.size() || t.mIdx[1] >= inVertices.size() || t.mIdx[2] >= inVertices.size())
			return R::Fail(EError::InvalidArgument, "Dreiecksindex ausserhalb des Bereichs");
		Vec3 a = inVertices[t.mIdx[0]], b = inVertices[t.mIdx[1]], c = inVertices[t.mIdx[2]];
		float area2 = (b - a).Cross(c - a).LengthSq();
		if (area2 < 1.0e-16f || t.mIdx[0] == t.mIdx[1] || t.mIdx[1] == t.mIdx[2] || t.mIdx[0] == t.mIdx[2])
		{
			++m->mBuildStats.mNumDegenerate;
			continue;
		}
		m->mTriangles.push_back(t);
	}
	if (m->mTriangles.empty()) return R::Fail(EError::DegenerateGeometry, "alle Dreiecke degeneriert");

	for (const Vec3 &v : m->mVertices) m->mLocalBounds.Encapsulate(v);
	m->ComputeActiveEdges();
	m->mOrder.resize(m->mTriangles.size());
	for (uint32 i = 0; i < m->mOrder.size(); ++i) m->mOrder[i] = i;
	m->mNodes.reserve(m->mTriangles.size() / 4 + 4);
	m->mRoot = m->BuildBVH(0, (uint32)m->mOrder.size());
	return R(m);
}

void MeshShape::ComputeActiveEdges()
{
	// §14.3: eine Kante ist aktiv, wenn sie konvex ist (oder keinen Nachbarn hat).
	// Ohne das haengt der Spieler an inneren Mesh-Kanten fest (§8.1).
	mActiveEdges.assign(mTriangles.size(), 0b111);
	struct EdgeRef { uint64 mKey; uint32 mTri; uint8 mEdge; };
	std::vector<EdgeRef> edges;
	edges.reserve(mTriangles.size() * 3);
	for (uint32 t = 0; t < mTriangles.size(); ++t)
		for (uint8 e = 0; e < 3; ++e)
		{
			uint32 a = mTriangles[t].mIdx[e], b = mTriangles[t].mIdx[(e + 1) % 3];
			uint64 key = a < b ? ((uint64)a << 32) | b : ((uint64)b << 32) | a;
			edges.push_back({ key, t, e });
		}
	std::stable_sort(edges.begin(), edges.end(), [](const EdgeRef &x, const EdgeRef &y)
	{ return x.mKey != y.mKey ? x.mKey < y.mKey : (x.mTri != y.mTri ? x.mTri < y.mTri : x.mEdge < y.mEdge); });

	auto Normal = [&](uint32 t) {
		const IndexedTriangle &tr = mTriangles[t];
		return (mVertices[tr.mIdx[1]] - mVertices[tr.mIdx[0]]).Cross(mVertices[tr.mIdx[2]] - mVertices[tr.mIdx[0]]).NormalizedOr(Vec3::sAxisY());
	};
	for (size_t i = 0; i + 1 < edges.size(); ++i)
	{
		if (edges[i].mKey != edges[i + 1].mKey) continue;
		uint32 t1 = edges[i].mTri, t2 = edges[i + 1].mTri;
		Vec3 n1 = Normal(t1), n2 = Normal(t2);
		const IndexedTriangle &tr = mTriangles[t1];
		Vec3 a = mVertices[tr.mIdx[edges[i].mEdge]];
		Vec3 b = mVertices[tr.mIdx[(edges[i].mEdge + 1) % 3]];
		Vec3 edge = (b - a).NormalizedOr(Vec3::sAxisX());
		float sign = n1.Cross(n2).Dot(edge);
		float cosang = n1.Dot(n2);
		bool convex = sign > 0.0f;
		// Nahezu koplanar oder konkav -> inaktive (interne) Kante
		if (!convex || cosang > 0.999f)
		{
			mActiveEdges[t1] &= (uint8)~(1u << edges[i].mEdge);
			mActiveEdges[t2] &= (uint8)~(1u << edges[i + 1].mEdge);
			++mBuildStats.mNumInternalEdges;
		}
		++i;
	}
	for (uint8 f : mActiveEdges) if (f == 0b111) ++mBuildStats.mNumActiveEdges;
}

uint32 MeshShape::BuildBVH(uint32 inBegin, uint32 inEnd)
{
	uint32 count = inEnd - inBegin;
	if (count == 0) return cEmpty;
	if (count <= cMaxTrianglesPerLeaf) return cLeafBit | inBegin | ((count - 1) << 24);

	auto TriCenter = [&](uint32 i) {
		const IndexedTriangle &t = mTriangles[mOrder[i]];
		return (mVertices[t.mIdx[0]] + mVertices[t.mIdx[1]] + mVertices[t.mIdx[2]]) * (1.0f / 3.0f);
	};
	auto TriBounds = [&](uint32 i) {
		const IndexedTriangle &t = mTriangles[mOrder[i]];
		AABox b; b.Encapsulate(mVertices[t.mIdx[0]]); b.Encapsulate(mVertices[t.mIdx[1]]); b.Encapsulate(mVertices[t.mIdx[2]]);
		return b;
	};
	auto Split = [&](uint32 b, uint32 e) -> uint32
	{
		AABox box;
		for (uint32 i = b; i < e; ++i) box.Encapsulate(TriCenter(i));
		uint axis = box.GetSize().GetHighestComponentIndex();
		std::stable_sort(mOrder.begin() + b, mOrder.begin() + e, [&](uint32 l, uint32 r)
		{
			const IndexedTriangle &tl = mTriangles[l], &tr = mTriangles[r];
			float cl = (mVertices[tl.mIdx[0]][axis] + mVertices[tl.mIdx[1]][axis] + mVertices[tl.mIdx[2]][axis]);
			float cr = (mVertices[tr.mIdx[0]][axis] + mVertices[tr.mIdx[1]][axis] + mVertices[tr.mIdx[2]][axis]);
			if (cl != cr) return cl < cr;
			return l < r;
		});
		return b + (e - b) / 2;
	};
	uint32 mid = Split(inBegin, inEnd);
	uint32 q1 = Split(inBegin, mid), q3 = Split(mid, inEnd);
	uint32 ranges[4][2] = { { inBegin, q1 }, { q1, mid }, { mid, q3 }, { q3, inEnd } };

	uint32 node = (uint32)mNodes.size();
	mNodes.push_back(BVHNode());
	for (uint c = 0; c < 4; ++c)
	{
		AABox box;
		for (uint32 i = ranges[c][0]; i < ranges[c][1]; ++i) box.Encapsulate(TriBounds(i));
		uint32 child = BuildBVH(ranges[c][0], ranges[c][1]);
		mNodes[node].mChild[c] = child;
		mNodes[node].mBounds[c] = box;
	}
	return node;
}

void MeshShape::CollectTriangles(const AABox &inBox, std::vector<TriangleHit> &outTriangles) const
{
	if (mRoot == cEmpty) return;
	uint32 stack[128]; uint sp = 0;
	stack[sp++] = mRoot;
	while (sp > 0)
	{
		uint32 n = stack[--sp];
		if (n & cLeafBit)
		{
			uint32 begin = n & 0x00ffffffu;
			uint32 count = ((n >> 24) & 0x7f) + 1;
			for (uint32 i = 0; i < count; ++i)
			{
				uint32 ti = mOrder[begin + i];
				const IndexedTriangle &t = mTriangles[ti];
				TriangleHit h;
				h.mV[0] = mVertices[t.mIdx[0]]; h.mV[1] = mVertices[t.mIdx[1]]; h.mV[2] = mVertices[t.mIdx[2]];
				AABox tb; tb.Encapsulate(h.mV[0]); tb.Encapsulate(h.mV[1]); tb.Encapsulate(h.mV[2]);
				if (!tb.Overlaps(inBox)) continue;
				h.mTriangleIndex = ti;
				h.mActiveEdges = mActiveEdges[ti];
				h.mMaterialIndex = t.mMaterialIndex;
				outTriangles.push_back(h);
			}
			continue;
		}
		const BVHNode &node = mNodes[n];
		for (uint i = 0; i < 4; ++i)
			if (node.mChild[i] != cEmpty && node.mBounds[i].IsValid() && node.mBounds[i].Overlaps(inBox) && sp < 127)
				stack[sp++] = node.mChild[i];
	}
	// Deterministische Reihenfolge (§5.1 Nr.8)
	std::stable_sort(outTriangles.begin(), outTriangles.end(),
		[](const TriangleHit &a, const TriangleHit &b) { return a.mTriangleIndex < b.mTriangleIndex; });
}

MassProperties MeshShape::GetMassProperties() const
{
	MassProperties mp; mp.mMass = 0.0f;
	mp.mInertia = Mat44::sZero();
	mp.mInertia(0,0) = mp.mInertia(1,1) = mp.mInertia(2,2) = 1.0f;
	mp.mInertia.mCol[3] = Vec4(0,0,0,1);
	return mp;
}
const PhysicsMaterial *MeshShape::GetMaterial(const SubShapeID &inSubShapeID) const
{
	if (mMaterials.empty()) return PhysicsMaterial::sDefault();
	SubShapeID rest;
	uint32 tri = inSubShapeID.PopID(GetSubShapeIDBitsRecursive(), rest);
	if (tri >= mTriangles.size()) return PhysicsMaterial::sDefault();
	uint16 mi = mTriangles[tri].mMaterialIndex;
	return mi < mMaterials.size() ? mMaterials[mi].GetPtr() : PhysicsMaterial::sDefault();
}
Vec3 MeshShape::GetSurfaceNormal(const SubShapeID &inSubShapeID, const Vec3 &) const
{
	SubShapeID rest;
	uint32 tri = inSubShapeID.PopID(GetSubShapeIDBitsRecursive(), rest);
	if (tri >= mTriangles.size()) return Vec3::sAxisY();
	const IndexedTriangle &t = mTriangles[tri];
	return (mVertices[t.mIdx[1]] - mVertices[t.mIdx[0]]).Cross(mVertices[t.mIdx[2]] - mVertices[t.mIdx[0]]).NormalizedOr(Vec3::sAxisY());
}
bool MeshShape::CastRay(const RayCast &inRay, const SubShapeIDCreator &inCreator, RayCastResult &ioHit) const
{
	if (mRoot == cEmpty) return false;
	bool hit = false;
	uint bits = GetSubShapeIDBitsRecursive();
	uint32 stack[128]; uint sp = 0;
	stack[sp++] = mRoot;
	while (sp > 0)
	{
		uint32 n = stack[--sp];
		if (n & cLeafBit)
		{
			uint32 begin = n & 0x00ffffffu;
			uint32 count = ((n >> 24) & 0x7f) + 1;
			for (uint32 i = 0; i < count; ++i)
			{
				uint32 ti = mOrder[begin + i];
				const IndexedTriangle &t = mTriangles[ti];
				Vec3 v0 = mVertices[t.mIdx[0]], v1 = mVertices[t.mIdx[1]], v2 = mVertices[t.mIdx[2]];
				Vec3 e1 = v1 - v0, e2 = v2 - v0;
				Vec3 p = inRay.mDirection.Cross(e2);
				float det = e1.Dot(p);
				if (Abs(det) < 1.0e-20f) continue;
				float inv = 1.0f / det;
				Vec3 tv = inRay.mOrigin - v0;
				float u = tv.Dot(p) * inv;
				if (u < 0.0f || u > 1.0f) continue;
				Vec3 q = tv.Cross(e1);
				float vv = inRay.mDirection.Dot(q) * inv;
				if (vv < 0.0f || u + vv > 1.0f) continue;
				float f = e2.Dot(q) * inv;
				if (f < 0.0f || f > 1.0f || f >= ioHit.mFraction) continue;
				ioHit.mFraction = f;
				ioHit.mSubShapeID2 = inCreator.PushID(ti, bits).GetID();
				hit = true;
			}
			continue;
		}
		const BVHNode &node = mNodes[n];
		for (uint i = 0; i < 4; ++i)
			if (node.mChild[i] != cEmpty && node.mBounds[i].IsValid() && node.mBounds[i].RayCast(inRay.mOrigin, inRay.mDirection) <= ioHit.mFraction && sp < 127)
				stack[sp++] = node.mChild[i];
	}
	return hit;
}
void MeshShape::CastRay(const RayCast &inRay, const RayCastSettings &inSettings, const SubShapeIDCreator &inCreator, CollisionCollector<RayCastResult> &ioCollector) const
{
	RayCastResult r; r.mFraction = Min(1.0f + 1.0e-6f, ioCollector.GetEarlyOutFraction());
	if (CastRay(inRay, inCreator, r)) { r.mBodyID = ioCollector.GetContext(); ioCollector.AddHit(r); }
}
void MeshShape::GetTrianglesForDebug(std::vector<Vec3> &outTriangles, const Vec3 &inScale) const
{
	for (const IndexedTriangle &t : mTriangles)
	{
		outTriangles.push_back(mVertices[t.mIdx[0]] * inScale);
		outTriangles.push_back(mVertices[t.mIdx[1]] * inScale);
		outTriangles.push_back(mVertices[t.mIdx[2]] * inScale);
	}
}
void MeshShape::SaveBinaryState(StreamOut &inStream) const
{
	Shape::SaveBinaryState(inStream);
	inStream.WriteVector(mVertices);
	uint32 n = (uint32)mTriangles.size();
	inStream.Write(n);
	for (const IndexedTriangle &t : mTriangles) { inStream.Write(t.mIdx[0]); inStream.Write(t.mIdx[1]); inStream.Write(t.mIdx[2]); inStream.Write(t.mMaterialIndex); }
	inStream.WriteVector(mActiveEdges);
}
uint64 MeshShape::GetContentHash() const
{
	uint64 h = Shape::GetContentHash();
	for (const Vec3 &v : mVertices) { h = HashFloat(v.x, h); h = HashFloat(v.y, h); h = HashFloat(v.z, h); }
	for (const IndexedTriangle &t : mTriangles) { h = HashU32(t.mIdx[0], h); h = HashU32(t.mIdx[1], h); h = HashU32(t.mIdx[2], h); }
	return h;
}
ShapeStats MeshShape::GetStats() const
{
	ShapeStats s;
	s.mSizeBytes = sizeof(*this)
	             + mVertices.size() * sizeof(Vec3)
	             + mTriangles.size() * sizeof(IndexedTriangle)
	             + mActiveEdges.size() * sizeof(uint8)
	             + mOrder.size() * sizeof(uint32)
	             + mNodes.size() * sizeof(BVHNode);
	s.mNumTriangles = (uint)mTriangles.size();
	return s;
}

// §12.1/§14.3: aktive Kanten sichtbar machen — die haeufigste Ursache fuer
// Ghost-Collisions ist eine faelschlich als aktiv markierte Innenkante.
void MeshShape::GetActiveEdgesForDebug(std::vector<Vec3> &outLines, const Vec3 &inScale) const
{
	outLines.clear();
	for (size_t t = 0; t < mTriangles.size(); ++t)
	{
		uint8 flags = t < mActiveEdges.size() ? mActiveEdges[t] : 0;
		Vec3 v[3] = { mVertices[mTriangles[t].mIdx[0]] * inScale,
		              mVertices[mTriangles[t].mIdx[1]] * inScale,
		              mVertices[mTriangles[t].mIdx[2]] * inScale };
		for (uint e = 0; e < 3; ++e)
			if (flags & (1u << e)) { outLines.push_back(v[e]); outLines.push_back(v[(e + 1) % 3]); }
	}
}

} // namespace Talos
