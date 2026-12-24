// Tal/Geometry/GJK.h — GJK mit Signed-Volume (§3.2) + Ray Cast + Shape Cast
#pragma once
#include "ClosestPoint.h"
#include "../Core/Assert.h"

namespace Talos {

// Support-Interface: struct mit Vec3 GetSupport(const Vec3 &inDirection) const
template <typename ConvexA, typename ConvexB>
class GJKClosestPoint
{
public:
	static constexpr uint cMaxIterations = 64;

	// Naechste Punkte zwischen A und B. ioV ist Ein-/Ausgabe-Suchrichtung (von B nach A).
	// Rueckgabe: Quadrat der Distanz, oder FLT_MAX wenn > inMaxDistSq.
	float GetClosestPoints(const ConvexA &inA, const ConvexB &inB, float inTolerance, float inMaxDistSq,
	                       Vec3 &ioV, Vec3 &outPointA, Vec3 &outPointB)
	{
		float tol_sq = inTolerance * inTolerance;
		mNumPoints = 0;
		float prev_v_len_sq = 1.0e30f;
		Vec3 v = ioV;
		if (v.IsNearZero()) v = Vec3::sAxisX();

		for (uint iter = 0; iter < cMaxIterations; ++iter)
		{
			// Support in Richtung -v (Minkowski-Differenz A - B)
			Vec3 p = inA.GetSupport(-v);
			Vec3 q = inB.GetSupport(v);
			Vec3 w = p - q;

			float v_dot_w = v.Dot(w);
			float v_len_sq = v.LengthSq();

			// Trennende Achse mit zu grosser Distanz -> abbrechen
			if (v_dot_w > 0.0f && v_dot_w * v_dot_w > v_len_sq * inMaxDistSq)
			{
				ioV = v;
				return 1.0e30f;
			}
			// Konvergenz
			if (v_len_sq - v_dot_w <= tol_sq * v_len_sq || v_len_sq <= tol_sq)
				break;

			// Duplikate vermeiden (Endlosschleifen bei degenerierter Geometrie, §13.1)
			bool duplicate = false;
			for (uint i = 0; i < mNumPoints; ++i)
				if ((mY[i] - w).IsNearZero(1.0e-12f)) { duplicate = true; break; }
			if (duplicate) break;

			mY[mNumPoints] = w; mP[mNumPoints] = p; mQ[mNumPoints] = q;
			++mNumPoints;

			uint32 set = 0;
			Vec3 new_v = ClosestPoint::GetClosestPointOnSimplex(mY, mNumPoints, set);
			ReduceSimplex(set);

			if (mNumPoints == 4) { v = Vec3::sZero(); break; }     // Ursprung im Simplex -> Durchdringung
			float new_len_sq = new_v.LengthSq();
			if (new_len_sq >= prev_v_len_sq) { break; }            // keine Verbesserung -> numerisches Limit
			prev_v_len_sq = new_len_sq;
			v = new_v;
			if (new_len_sq <= tol_sq) break;
		}

		CalculateWitnessPoints(v, outPointA, outPointB);
		ioV = v;
		return v.LengthSq();
	}

	// Nur Ueberlappungstest
	bool Intersects(const ConvexA &inA, const ConvexB &inB, float inTolerance, Vec3 &ioV)
	{
		Vec3 pa, pb;
		float d = GetClosestPoints(inA, inB, inTolerance, 0.0f, ioV, pa, pb);
		return d <= inTolerance * inTolerance;
	}

	// Ray Cast gegen ein konvexes Objekt (Gino van den Bergen 2004).
	// inA = konvexes Objekt (Support in seinem eigenen Raum), Strahl in demselben Raum.
	bool CastRay(const Vec3 &inRayOrigin, const Vec3 &inRayDirection, float inTolerance, const ConvexA &inA, float &ioLambda)
	{
		float lambda = 0.0f;
		Vec3 x = inRayOrigin;
		Vec3 v = x - inA.GetSupport(Vec3::sZero());
		if (v.IsNearZero()) v = Vec3(1.0e-6f, 0, 0);
		float tol_sq = inTolerance * inTolerance;
		mNumPoints = 0;

		for (uint iter = 0; iter < cMaxIterations; ++iter)
		{
			Vec3 p = inA.GetSupport(v);
			Vec3 w = x - p;
			float v_dot_w = v.Dot(w);
			if (v_dot_w > 0.0f)
			{
				float v_dot_r = v.Dot(inRayDirection);
				if (v_dot_r >= 0.0f) return false;            // Strahl entfernt sich
				lambda -= v_dot_w / v_dot_r;
				if (lambda >= ioLambda) return false;
				x = inRayOrigin + inRayDirection * lambda;
				mNumPoints = 0;                                 // Simplex zuruecksetzen
			}
			// w neu berechnen mit aktualisiertem x
			w = x - p;
			bool duplicate = false;
			for (uint i = 0; i < mNumPoints; ++i)
				if ((mY[i] - w).IsNearZero(1.0e-12f)) { duplicate = true; break; }
			if (!duplicate)
			{
				mY[mNumPoints] = w; mP[mNumPoints] = p; mQ[mNumPoints] = x;
				++mNumPoints;
			}
			uint32 set = 0;
			v = ClosestPoint::GetClosestPointOnSimplex(mY, mNumPoints, set);
			ReduceSimplex(set);
			if (mNumPoints == 4 || v.LengthSq() <= tol_sq)
			{
				ioLambda = lambda;
				return true;
			}
		}
		ioLambda = lambda;
		return true;
	}

	// Shape Cast: A bewegt sich um inDirection, B steht still (§3.4 Linear Cast)
	bool CastShape(const ConvexA &inA, const ConvexB &inB, const Vec3 &inDirection, float inTolerance,
	               float &ioLambda, Vec3 &outPointA, Vec3 &outPointB, Vec3 &outNormal)
	{
		float lambda = 0.0f;
		Vec3 offset = Vec3::sZero();
		Vec3 v = inA.GetSupport(Vec3::sZero()) - inB.GetSupport(Vec3::sZero());
		if (v.IsNearZero()) v = -inDirection.NormalizedOr(Vec3::sAxisX());
		float tol_sq = inTolerance * inTolerance;
		mNumPoints = 0;
		Vec3 normal = Vec3::sZero();

		for (uint iter = 0; iter < cMaxIterations; ++iter)
		{
			Vec3 p = inA.GetSupport(-v) + offset;
			Vec3 q = inB.GetSupport(v);
			Vec3 w = p - q;
			float v_dot_w = v.Dot(w);
			if (v_dot_w > 0.0f)
			{
				float v_dot_r = v.Dot(inDirection);
				if (v_dot_r >= 0.0f) return false;
				lambda -= v_dot_w / v_dot_r;
				if (lambda >= ioLambda) return false;
				offset = inDirection * lambda;
				normal = v;
				mNumPoints = 0;
				p = inA.GetSupport(-v) + offset;
				w = p - q;
			}
			bool duplicate = false;
			for (uint i = 0; i < mNumPoints; ++i)
				if ((mY[i] - w).IsNearZero(1.0e-12f)) { duplicate = true; break; }
			if (!duplicate)
			{
				mY[mNumPoints] = w; mP[mNumPoints] = p; mQ[mNumPoints] = q;
				++mNumPoints;
			}
			uint32 set = 0;
			// In double: a cast against a large shape has a huge simplex.
			PreciseVec3 simplex[4];
			for (uint i = 0; i < mNumPoints; ++i) simplex[i] = PreciseVec3(mY[i]);
			Vec3 new_v = ClosestPoint::GetClosestPointOnSimplex(simplex, mNumPoints, set).ToVec3();
			ReduceSimplex(set);
			if (mNumPoints == 4 || new_v.LengthSq() <= tol_sq)
			{
				ioLambda = lambda;
				CalculateWitnessPoints(new_v, outPointA, outPointB);
				outPointA = outPointA - inDirection * lambda;
				outNormal = normal.IsNearZero() ? -inDirection : normal;
				return true;
			}
			v = new_v;
		}
		ioLambda = lambda;
		CalculateWitnessPoints(v, outPointA, outPointB);
		outNormal = normal.IsNearZero() ? -inDirection : normal;
		return true;
	}

	// Zugriff auf den finalen Simplex (fuer EPA-Start)
	uint GetNumPoints() const { return mNumPoints; }
	const Vec3 *GetY() const { return mY; }
	const Vec3 *GetP() const { return mP; }
	const Vec3 *GetQ() const { return mQ; }

private:
	void ReduceSimplex(uint32 inSet)
	{
		uint n = 0;
		for (uint i = 0; i < mNumPoints; ++i)
			if (inSet & (1u << i))
			{
				mY[n] = mY[i]; mP[n] = mP[i]; mQ[n] = mQ[i];
				++n;
			}
		mNumPoints = n;
	}
	void CalculateWitnessPoints(const Vec3 &inV, Vec3 &outPointA, Vec3 &outPointB) const
	{
		if (mNumPoints == 0) { outPointA = Vec3::sZero(); outPointB = Vec3::sZero(); return; }
		if (mNumPoints == 1) { outPointA = mP[0]; outPointB = mQ[0]; return; }
		if (mNumPoints == 2)
		{
			float u, v;
			ClosestPoint::GetBaryCentricCoordinates(mY[0], mY[1], u, v);
			u = Clamp(u, 0.0f, 1.0f); v = 1.0f - u;
			outPointA = mP[0] * u + mP[1] * v;
			outPointB = mQ[0] * u + mQ[1] * v;
			return;
		}
		float u, v, w;
		if (!ClosestPoint::GetBaryCentricCoordinates(mY[0], mY[1], mY[2], u, v, w)) { u = 1; v = 0; w = 0; }
		outPointA = mP[0] * u + mP[1] * v + mP[2] * w;
		outPointB = mQ[0] * u + mQ[1] * v + mQ[2] * w;
	}

	Vec3 mY[4], mP[4], mQ[4];
	uint mNumPoints = 0;
};

// ---------------------------------------------------------------- Support-Adapter
// Punkt
struct PointSupport
{
	Vec3 mPoint;
	explicit PointSupport(const Vec3 &inPoint) : mPoint(inPoint) {}
	Vec3 GetSupport(const Vec3 &) const { return mPoint; }
};

// Transformierter Support eines beliebigen Support-Objekts
template <typename T>
struct TransformedSupport
{
	const T *mShape;
	Mat44    mTransform;
	TransformedSupport(const T &inShape, const Mat44 &inTransform) : mShape(&inShape), mTransform(inTransform) {}
	Vec3 GetSupport(const Vec3 &inDirection) const
	{
		Vec3 local_dir = mTransform.Multiply3x3Transposed(inDirection);
		return mTransform * mShape->GetSupport(local_dir);
	}
};

// Support um einen Radius aufgeblasen (Convex Radius, §3.2)
template <typename T>
struct AddConvexRadius
{
	const T *mShape;
	float    mRadius;
	AddConvexRadius(const T &inShape, float inRadius) : mShape(&inShape), mRadius(inRadius) {}
	Vec3 GetSupport(const Vec3 &inDirection) const
	{
		Vec3 n = inDirection.NormalizedOr(Vec3::sZero());
		return mShape->GetSupport(inDirection) + n * mRadius;
	}
};

// Minkowski-Summe zweier Support-Objekte
template <typename A, typename B>
struct MinkowskiSum
{
	const A *mA; const B *mB;
	MinkowskiSum(const A &inA, const B &inB) : mA(&inA), mB(&inB) {}
	Vec3 GetSupport(const Vec3 &inDirection) const { return mA->GetSupport(inDirection) + mB->GetSupport(inDirection); }
};

} // namespace Talos
