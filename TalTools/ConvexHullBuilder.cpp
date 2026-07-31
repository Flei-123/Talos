#include "ConvexHullBuilder.h"
#include <algorithm>

namespace Talos {

void ConvexHullBuilder::WeldPoints(std::vector<Vec3> &ioPoints, float inTolerance)
{
	float tol_sq = inTolerance * inTolerance;
	std::vector<Vec3> out;
	out.reserve(ioPoints.size());
	for (const Vec3 &p : ioPoints)
	{
		bool dup = false;
		for (const Vec3 &q : out) if ((p - q).LengthSq() <= tol_sq) { dup = true; break; }
		if (!dup) out.push_back(p);
	}
	ioPoints.swap(out);
}

namespace {

struct Tri
{
	uint16 mV[3];
	Vec3   mNormal;
	float  mD;
	bool   mRemoved = false;
};

TAL_INLINE bool BuildTri(const std::vector<Vec3> &inP, uint16 a, uint16 b, uint16 c, Tri &outTri, float inTol)
{
	Vec3 n = (inP[b] - inP[a]).Cross(inP[c] - inP[a]);
	float len = n.Length();
	if (len < inTol * inTol * 1.0e-3f || len < 1.0e-20f) return false;
	outTri.mV[0] = a; outTri.mV[1] = b; outTri.mV[2] = c;
	outTri.mNormal = n / len;
	outTri.mD = -outTri.mNormal.Dot(inP[a]);
	outTri.mRemoved = false;
	return true;
}

} // anonymous

Result<ConvexHullResult> ConvexHullBuilder::Build(const std::vector<Vec3> &inPointsIn, float inTolerance, uint inMaxVertices)
{
	using R = Result<ConvexHullResult>;

	// --- Validierung (§13.1: degenerierte Eingaben)
	std::vector<Vec3> pts;
	pts.reserve(inPointsIn.size());
	for (const Vec3 &p : inPointsIn)
		if (p.IsFiniteV()) pts.push_back(p);
	if (pts.size() < 4) return R::Fail(EError::DegenerateGeometry, "weniger als 4 gueltige Punkte");
	if (pts.size() > 100000) return R::Fail(EError::TooManyPoints, "mehr als 100k Punkte");
	WeldPoints(pts, inTolerance * 0.1f);
	if (pts.size() < 4) return R::Fail(EError::DegenerateGeometry, "nach dem Verschweissen < 4 Punkte");

	// --- Startsimplex: Extrempunkte
	uint16 i0 = 0, i1 = 0;
	{
		float best = -1.0e30f;
		uint16 minmax[6] = { 0,0,0,0,0,0 };
		for (uint a = 0; a < 3; ++a)
		{
			float lo = 1.0e30f, hi = -1.0e30f;
			for (uint16 i = 0; i < (uint16)pts.size(); ++i)
			{
				if (pts[i][a] < lo) { lo = pts[i][a]; minmax[a * 2] = i; }
				if (pts[i][a] > hi) { hi = pts[i][a]; minmax[a * 2 + 1] = i; }
			}
		}
		for (uint a = 0; a < 3; ++a)
		{
			float d = (pts[minmax[a*2+1]] - pts[minmax[a*2]]).LengthSq();
			if (d > best) { best = d; i0 = minmax[a*2]; i1 = minmax[a*2+1]; }
		}
		if (best < inTolerance * inTolerance) return R::Fail(EError::DegenerateGeometry, "alle Punkte identisch");
	}
	uint16 i2 = 0; { // am weitesten von der Geraden i0-i1
		Vec3 dir = (pts[i1] - pts[i0]).Normalized();
		float best = -1.0f;
		for (uint16 i = 0; i < (uint16)pts.size(); ++i)
		{
			Vec3 d = pts[i] - pts[i0];
			float dist = (d - dir * d.Dot(dir)).LengthSq();
			if (dist > best) { best = dist; i2 = i; }
		}
		if (best < inTolerance * inTolerance) return R::Fail(EError::DegenerateGeometry, "alle Punkte kollinear");
	}
	uint16 i3 = 0; float best_vol = 0.0f;
	{
		Vec3 n = (pts[i1] - pts[i0]).Cross(pts[i2] - pts[i0]).Normalized();
		for (uint16 i = 0; i < (uint16)pts.size(); ++i)
		{
			float d = n.Dot(pts[i] - pts[i0]);
			if (Abs(d) > Abs(best_vol)) { best_vol = d; i3 = i; }
		}
	}

	ConvexHullResult hull;
	// --- Flacher Fall: alle Punkte koplanar -> 2D-Hull mit zwei Flaechen
	if (Abs(best_vol) < inTolerance)
	{
		Vec3 n = (pts[i1] - pts[i0]).Cross(pts[i2] - pts[i0]).Normalized();
		Vec3 t1, t2; n.GetNormalizedPerpendiculars(t1, t2);
		// 2D-Punkte, Andrew's Monotone Chain (deterministisch)
		struct P2 { float x, y; uint16 idx; };
		std::vector<P2> p2;
		for (uint16 i = 0; i < (uint16)pts.size(); ++i)
			p2.push_back({ t1.Dot(pts[i] - pts[i0]), t2.Dot(pts[i] - pts[i0]), i });
		std::stable_sort(p2.begin(), p2.end(), [](const P2 &a, const P2 &b) { return a.x != b.x ? a.x < b.x : a.y < b.y; });
		std::vector<P2> h(2 * p2.size());
		size_t k = 0;
		auto cross2 = [](const P2 &o, const P2 &a, const P2 &b) { return (double)(a.x-o.x)*(b.y-o.y) - (double)(a.y-o.y)*(b.x-o.x); };
		for (size_t i = 0; i < p2.size(); ++i)
		{
			while (k >= 2 && cross2(h[k-2], h[k-1], p2[i]) <= 0) k--;
			h[k++] = p2[i];
		}
		for (size_t i = p2.size() - 1, t = k + 1; i > 0; --i)
		{
			while (k >= t && cross2(h[k-2], h[k-1], p2[i-1]) <= 0) k--;
			h[k++] = p2[i-1];
		}
		if (k < 4) return R::Fail(EError::DegenerateGeometry, "flache Punktwolke ohne Flaeche");
		h.resize(k - 1);
		for (const P2 &p : h) hull.mVertices.push_back(pts[p.idx]);
		uint16 nv = (uint16)hull.mVertices.size();
		ConvexHullResult::Face f0, f1;
		f0.mFirstVertex = 0; f0.mNumVertices = nv;
		for (uint16 i = 0; i < nv; ++i) hull.mFaceVertexIndices.push_back(i);
		f1.mFirstVertex = nv; f1.mNumVertices = nv;
		for (uint16 i = 0; i < nv; ++i) hull.mFaceVertexIndices.push_back((uint16)(nv - 1 - i));
		Vec3 fn = (hull.mVertices[1] - hull.mVertices[0]).Cross(hull.mVertices[2] - hull.mVertices[0]).Normalized();
		f0.mPlane = TalPlane::sFromPointAndNormal(hull.mVertices[0], fn);
		f1.mPlane = TalPlane::sFromPointAndNormal(hull.mVertices[0], -fn);
		hull.mFaces = { f0, f1 };
		hull.mIsFlat = true;
		Vec3 c = Vec3::sZero(); for (const Vec3 &v : hull.mVertices) c += v;
		hull.mCenter = c / (float)hull.mVertices.size();
		return R(hull);
	}

	// --- QuickHull (inkrementell)
	std::vector<Tri> tris;
	tris.reserve(256);
	uint16 s[4] = { i0, i1, i2, i3 };
	if (best_vol > 0.0f) { uint16 t = s[1]; s[1] = s[2]; s[2] = t; }
	Tri t0, t1, t2, t3;
	bool ok = BuildTri(pts, s[0], s[1], s[2], t0, inTolerance)
	       && BuildTri(pts, s[0], s[3], s[1], t1, inTolerance)
	       && BuildTri(pts, s[1], s[3], s[2], t2, inTolerance)
	       && BuildTri(pts, s[2], s[3], s[0], t3, inTolerance);
	if (!ok) return R::Fail(EError::DegenerateGeometry, "Startsimplex nicht konstruierbar");
	tris = { t0, t1, t2, t3 };
	Vec3 centroid = (pts[s[0]] + pts[s[1]] + pts[s[2]] + pts[s[3]]) * 0.25f;
	for (Tri &t : tris)
		if (t.mNormal.Dot(centroid) + t.mD > 0.0f)
		{
			uint16 tmp = t.mV[1]; t.mV[1] = t.mV[2]; t.mV[2] = tmp;
			t.mNormal = -t.mNormal; t.mD = -t.mD;
		}

	std::vector<bool> used(pts.size(), false);
	for (uint i = 0; i < 4; ++i) used[s[i]] = true;

	// Harte Iterationsgrenze -> keine Endlosschleife (Ziel Z7)
	const uint max_iterations = (uint)pts.size() + 1024;
	for (uint iter = 0; iter < max_iterations; ++iter)
	{
		// Punkt mit der groessten Distanz ausserhalb finden (deterministisch: kleinster Index gewinnt bei Gleichstand)
		int best_point = -1; float best_dist = inTolerance;
		for (uint16 i = 0; i < (uint16)pts.size(); ++i)
		{
			if (used[i]) continue;
			for (const Tri &t : tris)
			{
				if (t.mRemoved) continue;
				float d = t.mNormal.Dot(pts[i]) + t.mD;
				if (d > best_dist) { best_dist = d; best_point = (int)i; }
			}
		}
		if (best_point < 0) break;
		uint16 pi = (uint16)best_point;
		used[pi] = true;
		if (hull.mVertices.size() + tris.size() > inMaxVertices * 8) break;

		// Sichtbare Dreiecke entfernen, Horizont sammeln
		std::vector<std::pair<uint16, uint16>> horizon;
		bool any_visible = false;
		for (Tri &t : tris)
		{
			if (t.mRemoved) continue;
			if (t.mNormal.Dot(pts[pi]) + t.mD > 1.0e-7f)
			{
				t.mRemoved = true; any_visible = true;
				for (uint e = 0; e < 3; ++e)
				{
					uint16 a = t.mV[e], b = t.mV[(e + 1) % 3];
					bool found = false;
					for (size_t k = 0; k < horizon.size(); ++k)
						if (horizon[k].first == b && horizon[k].second == a)
						{ horizon[k] = horizon.back(); horizon.pop_back(); found = true; break; }
					if (!found) horizon.push_back({ a, b });
				}
			}
		}
		if (!any_visible || horizon.empty()) continue;
		std::vector<Tri> kept;
		kept.reserve(tris.size());
		for (const Tri &t : tris) if (!t.mRemoved) kept.push_back(t);
		tris.swap(kept);
		for (const auto &e : horizon)
		{
			Tri nt;
			if (BuildTri(pts, e.first, e.second, pi, nt, inTolerance))
			{
				if (nt.mNormal.Dot(centroid) + nt.mD > 0.0f)
				{
					uint16 tmp = nt.mV[1]; nt.mV[1] = nt.mV[2]; nt.mV[2] = tmp;
					nt.mNormal = -nt.mNormal; nt.mD = -nt.mD;
				}
				tris.push_back(nt);
			}
		}
		if (tris.size() < 4) return R::Fail(EError::DegenerateGeometry, "Hull kollabiert");
	}

	// --- Koplanare Dreiecke zusammenfassen (§14.1 Coplanar-Merging)
	std::vector<int> group((uint)tris.size(), -1);
	std::vector<TalPlane> planes;
	const float cos_tol = 0.9999f;
	for (uint i = 0; i < tris.size(); ++i)
	{
		for (uint g = 0; g < planes.size(); ++g)
			if (planes[g].mNormal.Dot(tris[i].mNormal) > cos_tol && Abs(planes[g].mConstant - tris[i].mD) < inTolerance)
			{ group[i] = (int)g; break; }
		if (group[i] < 0)
		{
			group[i] = (int)planes.size();
			planes.push_back(TalPlane(tris[i].mNormal, tris[i].mD));
		}
	}

	// Vertex-Remapping: nur benutzte Punkte behalten
	std::vector<int> remap(pts.size(), -1);
	auto MapVertex = [&](uint16 v) -> uint16
	{
		if (remap[v] < 0) { remap[v] = (int)hull.mVertices.size(); hull.mVertices.push_back(pts[v]); }
		return (uint16)remap[v];
	};

	for (uint g = 0; g < planes.size(); ++g)
	{
		// Randkanten der Gruppe finden
		std::vector<std::pair<uint16, uint16>> edges;
		for (uint i = 0; i < tris.size(); ++i)
		{
			if (group[i] != (int)g) continue;
			for (uint e = 0; e < 3; ++e)
			{
				uint16 a = tris[i].mV[e], b = tris[i].mV[(e + 1) % 3];
				bool found = false;
				for (size_t k = 0; k < edges.size(); ++k)
					if (edges[k].first == b && edges[k].second == a)
					{ edges[k] = edges.back(); edges.pop_back(); found = true; break; }
				if (!found) edges.push_back({ a, b });
			}
		}
		if (edges.size() < 3) continue;
		// Kantenzug zu einem Polygon verketten
		std::vector<uint16> poly;
		poly.push_back(edges[0].first);
		uint16 cur = edges[0].second;
		std::vector<bool> used_edge(edges.size(), false);
		used_edge[0] = true;
		for (uint step = 0; step < edges.size() + 2 && cur != poly[0]; ++step)
		{
			bool found = false;
			for (size_t k = 0; k < edges.size(); ++k)
				if (!used_edge[k] && edges[k].first == cur)
				{ poly.push_back(cur); cur = edges[k].second; used_edge[k] = true; found = true; break; }
			if (!found) break;
		}
		if (poly.size() < 3) continue;
		ConvexHullResult::Face f;
		f.mFirstVertex = (uint32)hull.mFaceVertexIndices.size();
		f.mNumVertices = (uint16)poly.size();
		for (uint16 v : poly) hull.mFaceVertexIndices.push_back(MapVertex(v));
		f.mPlane = planes[g];
		hull.mFaces.push_back(f);
	}
	if (hull.mFaces.size() < 4 || hull.mVertices.size() < 4)
		return R::Fail(EError::DegenerateGeometry, "Hull hat zu wenige Flaechen");

	hull.mNumRemovedInteriorPoints = (uint)(pts.size() - hull.mVertices.size());
	Vec3 c = Vec3::sZero();
	for (const Vec3 &v : hull.mVertices) c += v;
	hull.mCenter = c / (float)hull.mVertices.size();
	return R(hull);
}

bool ConvexHullBuilder::ShrinkByConvexRadius(const ConvexHullResult &inHull, float inConvexRadius, std::vector<Vec3> &outShrunkVertices)
{
	outShrunkVertices.clear();
	if (inConvexRadius <= 0.0f || inHull.mIsFlat) return false;
	uint nv = (uint)inHull.mVertices.size();
	std::vector<std::vector<uint>> vertex_faces(nv);
	for (uint f = 0; f < inHull.mFaces.size(); ++f)
	{
		const auto &face = inHull.mFaces[f];
		for (uint i = 0; i < face.mNumVertices; ++i)
			vertex_faces[inHull.mFaceVertexIndices[face.mFirstVertex + i]].push_back(f);
	}
	outShrunkVertices.resize(nv);
	for (uint v = 0; v < nv; ++v)
	{
		const std::vector<uint> &faces = vertex_faces[v];
		if (faces.size() != 3) return false;                 // nur der saubere 3-Flaechen-Fall
		Mat44 m = Mat44::sIdentity();
		Vec3 rhs;
		for (uint i = 0; i < 3; ++i)
		{
			const TalPlane &p = inHull.mFaces[faces[i]].mPlane;
			m(i, 0) = p.mNormal.x; m(i, 1) = p.mNormal.y; m(i, 2) = p.mNormal.z;
			rhs[i] = -(p.mConstant + inConvexRadius);
		}
		if (Abs(m.Determinant3x3()) < 1.0e-9f) return false;
		Vec3 p = m.Inversed3x3() * rhs;
		// Der geschrumpfte Punkt muss innerhalb bleiben
		if (!p.IsFiniteV()) return false;
		outShrunkVertices[v] = p;
	}
	return true;
}

} // namespace Talos
