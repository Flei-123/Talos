// Tal/Geometry/MPR.h — XenoCollide als EPA-Fallback, nicht als Primaerpfad (§3.2)
// Robuster gegen Degeneration, liefert aber nur eine lokale (portal-abhaengige)
// Penetrationstiefe und keine Distanz bei Trennung.
#pragma once
#include "GJK.h"

namespace Talos {

template <typename ConvexA, typename ConvexB>
class MPR
{
public:
	static constexpr uint cMaxIterations = 64;

	static bool GetPenetration(const ConvexA &inA, const ConvexB &inB, const Vec3 &inInteriorA, const Vec3 &inInteriorB,
	                           float inTolerance, Vec3 &outNormal, float &outDepth, Vec3 &outPointA, Vec3 &outPointB)
	{
		// v0 = Innenpunkt der Minkowski-Differenz
		Vec3 v0 = inInteriorA - inInteriorB;
		if (v0.IsNearZero()) v0 = Vec3(1.0e-5f, 0, 0);

		Vec3 n = -v0;
		Vec3 v1a = inA.GetSupport(n), v1b = inB.GetSupport(-n);
		Vec3 v1 = v1a - v1b;
		if (v1.Dot(n) <= 0.0f) return false;

		n = v1.Cross(v0);
		if (n.IsNearZero())
		{
			outNormal = (v1 - v0).NormalizedOr(Vec3::sAxisX());
			outDepth = 0.0f;
			outPointA = v1a; outPointB = v1b;
			return true;
		}
		Vec3 v2a = inA.GetSupport(n), v2b = inB.GetSupport(-n);
		Vec3 v2 = v2a - v2b;
		if (v2.Dot(n) <= 0.0f) return false;

		n = (v1 - v0).Cross(v2 - v0);
		if (n.Dot(v0) > 0.0f)
		{
			Vec3 t = v1; v1 = v2; v2 = t;
			t = v1a; v1a = v2a; v2a = t;
			t = v1b; v1b = v2b; v2b = t;
			n = -n;
		}
		Vec3 v3a, v3b, v3;
		// Portal finden
		for (uint i = 0; i < cMaxIterations; ++i)
		{
			n = (v1 - v0).Cross(v2 - v0);
			if (n.IsNearZero()) return false;
			v3a = inA.GetSupport(n); v3b = inB.GetSupport(-n);
			v3 = v3a - v3b;
			if (v3.Dot(n) <= 0.0f) return false;
			if (v0.Cross(v1).Dot(v3) < 0.0f) { v2 = v3; v2a = v3a; v2b = v3b; continue; }
			if (v0.Cross(v3).Dot(v2) < 0.0f) { v1 = v3; v1a = v3a; v1b = v3b; continue; }
			break;
		}
		// Portal verfeinern
		for (uint i = 0; i < cMaxIterations; ++i)
		{
			n = (v2 - v1).Cross(v3 - v1);
			float nl = n.Length();
			if (nl < 1.0e-12f) break;
			n = n / nl;
			float d = n.Dot(v1);
			Vec3 v4a = inA.GetSupport(n), v4b = inB.GetSupport(-n);
			Vec3 v4 = v4a - v4b;
			float delta = n.Dot(v4) - d;
			if (delta < inTolerance || i == cMaxIterations - 1)
			{
				outNormal = n;
				outDepth = Max(d, 0.0f);
				// Zeugenpunkte aus baryzentrischer Interpolation des Portals
				float u, vv, w;
				if (!ClosestPoint::GetBaryCentricCoordinates(v1 - n * d, v2 - n * d, v3 - n * d, u, vv, w))
				{ u = 1.0f; vv = 0.0f; w = 0.0f; }
				outPointA = v1a * u + v2a * vv + v3a * w;
				outPointB = v1b * u + v2b * vv + v3b * w;
				return true;
			}
			// Ersetze den Punkt, der am wenigsten beitraegt
			if (v0.Cross(v4).Dot(v1) < 0.0f)
			{
				if (v0.Cross(v4).Dot(v2) < 0.0f) { v1 = v4; v1a = v4a; v1b = v4b; }
				else { v3 = v4; v3a = v4a; v3b = v4b; }
			}
			else
			{
				if (v0.Cross(v4).Dot(v3) < 0.0f) { v2 = v4; v2a = v4a; v2b = v4b; }
				else { v1 = v4; v1a = v4a; v1b = v4b; }
			}
		}
		return false;
	}
};

} // namespace Talos
