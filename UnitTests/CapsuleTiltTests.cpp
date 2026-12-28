#include "TestFramework.h"
#include "../Tal/Collision/ContactManifold.h"
#include "../Tal/Collision/Shape/ConvexShapes.h"

using namespace Talos;

// An upright capsule on a tilted floor touches it with its round end. It used to
// be given its whole side as the supporting face and sank by the radius.
TEST_CASE("Narrowphase", "Upright capsule on a tilted box touches it with its cap")
{
	BoxShape ground(Vec3(3, 0.2f, 3), 0.05f);
	CapsuleShape capsule(0.9f, 0.3f);
	for (float degrees : { 0.5f, 3.0f, 9.0f, 15.0f })
	{
		const float a = degrees * cPi / 180.0f;
		const Mat44 floor = Mat44::sRotationTranslation(Quat::sRotation(Vec3::sAxisZ(), a), Vec3::sZero());
		// lowest cap sphere rests 1 cm deep in the face
		const Vec3 normal(-Sin(a), Cos(a), 0.0f);
		const Vec3 centre = normal * (0.2f + 0.3f - 0.01f) + Vec3(0, 0.9f, 0);
		ContactManifold m;
		REQUIRE(CollideConvexVsConvex(ground, floor, Vec3::sOne(), capsule,
		                              Mat44::sRotationTranslation(Quat::sIdentity(), centre), Vec3::sOne(), 0.02f, m));
		CHECK_NEAR(m.mPenetrationDepth, 0.01f, 2e-3);
		CHECK(m.mNumPoints >= 1);
		CHECK_NEAR(m.mPoints[0].mSeparation, -0.01f, 2e-3);
	}
}
