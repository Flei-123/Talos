// Tal/Geometry/EPA.h — Expanding Polytope Algorithm, nur bei echter tiefer
// Durchdringung (§3.2: 2-5x teurer als GJK, deshalb erst nach Convex-Radius-Trick)
#pragma once
#include "GJK.h"

namespace Talos {

template <typename ConvexA, typename ConvexB>
class EPAPenetrationDepth
{
public:
	static constexpr uint cMaxPoints = 128;
	static constexpr uint cMaxTriangles = 256;
	static constexpr uint cMaxIterations = 64;

	// Gibt true zurueck, wenn eine Durchdringung gefunden wurde.
	// outPenetrationAxis zeigt von A nach B, Laenge = Durchdringungstiefe.
	bool GetPenetrationDepth(const ConvexA &inA, const ConvexB &inB, float inTolerance,
	                         Vec3 &ioV, Vec3 &outPointA, Vec3 &outPointB, Vec3 &outPenetrationAxis)
	{
		// 1) GJK bis zum Simplex, der den Ursprung enthaelt
		GJKClosestPoint<ConvexA, ConvexB> gjk;
		Vec3 pa, pb;
		float dist_sq = gjk.GetClosestPoints(inA, inB, inTolerance, 0.0f, ioV, pa, pb);
		if (dist_sq > inTolerance * inTolerance && gjk.GetNumPoints() < 4)
		{
			// Kein Ueberlapp
			outPointA = pa; outPointB = pb;
			outPenetrationAxis = ioV;
			return false;
		}

		// 2) Startpolytop aus dem GJK-Simplex aufbauen
		mNumPoints = 0;
		for (uint i = 0; i < gjk.GetNumPoints(); ++i) AddPoint(gjk.GetY()[i], gjk.GetP()[i], gjk.GetQ()[i]);
		if (!BuildInitialTetrahedron(inA, inB)) return false;

		// 3) Iterativ die naechste Flaeche zum Ursprung nach aussen schieben
		float best_dist = 1.0e30f;
		Vec3 best_normal = Vec3::sAxisY();
		uint best_tri = 0;
		for (uint iter = 0; iter < cMaxIterations; ++iter)
		{
			int t = FindClosestTriangle();
			if (t < 0) break;
			Triangle &tri = mTriangles[t];
			best_dist = tri.mDistance;
			best_normal = tri.mNormal;
			best_tri = (uint)t;

			Vec3 p = inA.GetSupport(tri.mNormal);
			Vec3 q = inB.GetSupport(-tri.mNormal);
			Vec3 w = p - q;
			float d = w.Dot(tri.mNormal);
			if (d - tri.mDistance < 1.0e-4f || mNumPoints >= cMaxPoints) break;

			if (!ExpandPolytope(w, p, q)) break;
		}

		// 4) Zeugenpunkte aus dem baryzentrischen Anteil der besten Flaeche
		const Triangle &tri = mTriangles[best_tri];
		Vec3 proj = best_normal * best_dist;
		float u, v, w2;
		if (!ClosestPoint::GetBaryCentricCoordinates(mY[tri.mV[0]] - proj, mY[tri.mV[1]] - proj, mY[tri.mV[2]] - proj, u, v, w2))
		{ u = 1.0f; v = 0.0f; w2 = 0.0f; }
		outPointA = mP[tri.mV[0]] * u + mP[tri.mV[1]] * v + mP[tri.mV[2]] * w2;
		outPointB = mQ[tri.mV[0]] * u + mQ[tri.mV[1]] * v + mQ[tri.mV[2]] * w2;
		outPenetrationAxis = best_normal * Max(best_dist, 0.0f);
		if (outPenetrationAxis.IsNearZero()) outPenetrationAxis = best_normal * 1.0e-6f;
		return true;
	}

private:
	struct Triangle
	{
		uint16 mV[3];
		Vec3   mNormal;
		float  mDistance;
		bool   mRemoved = false;
	};

	void AddPoint(const Vec3 &inY, const Vec3 &inP, const Vec3 &inQ)
	{
		if (mNumPoints >= cMaxPoints) return;
		mY[mNumPoints] = inY; mP[mNumPoints] = inP; mQ[mNumPoints] = inQ;
		++mNumPoints;
	}
	bool AddTriangle(uint16 a, uint16 b, uint16 c)
	{
		if (mNumTriangles >= cMaxTriangles) return false;
		Triangle t;
		t.mV[0] = a; t.mV[1] = b; t.mV[2] = c;
		Vec3 n = (mY[b] - mY[a]).Cross(mY[c] - mY[a]);
		float len = n.Length();
		if (len < 1.0e-12f) return false;                 // degeneriertes Dreieck verwerfen (§13.1)
		t.mNormal = n / len;
		t.mDistance = t.mNormal.Dot(mY[a]);
		if (t.mDistance < 0.0f)                            // nach aussen orientieren
		{
			t.mV[0] = a; t.mV[1] = c; t.mV[2] = b;
			t.mNormal = -t.mNormal;
			t.mDistance = -t.mDistance;
		}
		t.mRemoved = false;
		mTriangles[mNumTriangles++] = t;
		return true;
	}
	bool BuildInitialTetrahedron(const ConvexA &inA, const ConvexB &inB)
	{
		// Simplex auf 4 Punkte auffuellen
		uint guard = 0;
		while (mNumPoints < 4 && guard++ < 16)
		{
			Vec3 dir;
			if (mNumPoints == 0) dir = Vec3::sAxisX();
			else if (mNumPoints == 1) dir = Vec3::sAxisY();
			else if (mNumPoints == 2)
			{
				Vec3 e = mY[1] - mY[0];
				Vec3 t1, t2; e.NormalizedOr(Vec3::sAxisX()).GetNormalizedPerpendiculars(t1, t2);
				dir = t1;
			}
			else
			{
				dir = (mY[1] - mY[0]).Cross(mY[2] - mY[0]);
				if (dir.IsNearZero()) dir = Vec3::sAxisZ();
			}
			Vec3 p = inA.GetSupport(dir), q = inB.GetSupport(-dir);
			Vec3 w = p - q;
			bool dup = false;
			for (uint i = 0; i < mNumPoints; ++i) if ((mY[i] - w).IsNearZero(1.0e-12f)) dup = true;
			if (dup) { p = inA.GetSupport(-dir); q = inB.GetSupport(dir); w = p - q; }
			AddPoint(w, p, q);
		}
		if (mNumPoints < 4) return false;
		mNumTriangles = 0;
		bool ok = AddTriangle(0, 1, 2) | AddTriangle(0, 2, 3) | AddTriangle(0, 3, 1) | AddTriangle(1, 3, 2);
		return ok && mNumTriangles >= 3;
	}
	int FindClosestTriangle() const
	{
		int best = -1; float best_d = 1.0e30f;
		for (uint i = 0; i < mNumTriangles; ++i)
			if (!mTriangles[i].mRemoved && mTriangles[i].mDistance < best_d)
			{
				best_d = mTriangles[i].mDistance; best = (int)i;
			}
		return best;
	}
	bool ExpandPolytope(const Vec3 &inW, const Vec3 &inP, const Vec3 &inQ)
	{
		uint16 new_index = (uint16)mNumPoints;
		AddPoint(inW, inP, inQ);
		if (mNumPoints != (uint)new_index + 1) return false;

		// Sichtbare Dreiecke entfernen, Horizontkanten sammeln
		uint num_edges = 0;
		uint16 edges[cMaxTriangles * 3][2];
		for (uint i = 0; i < mNumTriangles; ++i)
		{
			Triangle &t = mTriangles[i];
			if (t.mRemoved) continue;
			if (t.mNormal.Dot(inW - mY[t.mV[0]]) > 0.0f)
			{
				t.mRemoved = true;
				for (uint e = 0; e < 3; ++e)
				{
					uint16 a = t.mV[e], b = t.mV[(e + 1) % 3];
					bool found = false;
					for (uint k = 0; k < num_edges; ++k)
						if (edges[k][0] == b && edges[k][1] == a)
						{
							edges[k][0] = edges[num_edges - 1][0];
							edges[k][1] = edges[num_edges - 1][1];
							--num_edges; found = true; break;
						}
					if (!found && num_edges < cMaxTriangles * 3) { edges[num_edges][0] = a; edges[num_edges][1] = b; ++num_edges; }
				}
			}
		}
		if (num_edges == 0) return false;
		// Kompaktieren
		uint n = 0;
		for (uint i = 0; i < mNumTriangles; ++i) if (!mTriangles[i].mRemoved) mTriangles[n++] = mTriangles[i];
		mNumTriangles = n;
		for (uint k = 0; k < num_edges; ++k) AddTriangle(edges[k][0], edges[k][1], new_index);
		return mNumTriangles > 0;
	}

	Vec3     mY[cMaxPoints], mP[cMaxPoints], mQ[cMaxPoints];
	uint     mNumPoints = 0;
	Triangle mTriangles[cMaxTriangles];
	uint     mNumTriangles = 0;
};

} // namespace Talos
