// Samples/HashProbe.cpp — §18 S15 "SIMD-vs-Skalar-Property-Test" auf SYSTEMEBENE.
//
// Die Property-Tests in UnitTests/MathTests.cpp vergleichen den SSE-Pfad von Vec3
// bitgenau gegen die skalare Referenz (ScalarRef). Das prueft die Bausteine.
// Diese Sonde prueft die Aussage, die wirklich zaehlt: laeuft die GANZE Simulation
// im skalaren Build (TAL_MATH_FORCE_SCALAR) auf denselben State-Hash wie im
// SIMD-Build? Dieselbe Sonde dient als Compiler-Kreuzprobe (g++ vs clang++).
//
// Aufruf:   ./build/HashProbe [ticks]        Standard 300
//           ./build/HashProbe 300 --trace    Zwischenhashes alle 30 Ticks
//
// Verwendet von ci.sh: die Hashes aus build/, build_scalar/ und dem clang-Build
// muessen uebereinstimmen. Weicht einer ab, zeigt --trace den ERSTEN Tick, an dem
// die Pfade auseinanderlaufen — das ist die eigentliche Diagnoseinformation.
#include "../Tal/Physics/PhysicsSystem.h"
#include "../Tal/Physics/Constraints/BasicConstraints.h"
#include "../Tal/Collision/Shape/ConvexShapes.h"
#include "../Tal/Collision/Shape/ConvexHullShape.h"
#include "../Tal/Collision/Shape/CompoundShape.h"
#include "../Tal/Collision/Shape/DecoratedShape.h"
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <vector>

using namespace Talos;

namespace {
enum Layers : ObjectLayer { LAYER_STATIC = 0, LAYER_MOVING = 1 };
class LayerPairFilter final : public ObjectLayerPairFilter {
public: bool ShouldCollide(ObjectLayer a, ObjectLayer b) const override { return a == LAYER_MOVING || b == LAYER_MOVING; } };
class BPFilter final : public ObjectVsBroadPhaseLayerFilter {
public: bool ShouldCollide(ObjectLayer a, BroadPhaseLayer b) const override { return a == LAYER_MOVING || b == BroadPhaseLayers::DYNAMIC; } };
}

int main(int argc, char **argv)
{
	uint ticks = 300;
	bool trace = false;
	for (int i = 1; i < argc; ++i)
	{
		if (std::strcmp(argv[i], "--trace") == 0) trace = true;
		else ticks = (uint)std::atoi(argv[i]);
	}

	LayerPairFilter lf; BPFilter bf;
	PhysicsSystem sys;
	sys.Init(2048, &bf, &lf);
	TempAllocatorImpl temp(32 * 1024 * 1024);
	JobSystemSingleThreaded jobs;               // seriell: hier geht es um MATHE, nicht um Threads

	PhysicsSettings &st = sys.GetPhysicsSettings();
	st.mAllowSleeping = false;                  // sonst friert die Szene ein und der Hash sagt nichts mehr

	// --- Boden
	{
		BodyCreationSettings g(new BoxShape(Vec3(60.0f, 0.5f, 60.0f)), RVec3(0, -0.5f, 0), Quat::sIdentity(),
		                       EMotionType::Static, LAYER_STATIC);
		g.mFriction = 0.7f;
		sys.CreateAndAddBody(g, false);
	}

	CounterRNG rng(0x7a105);

	// --- Ruhende Stapel: Kontakte, Reibung, Warm-Start, NGS
	for (int tower = 0; tower < 6; ++tower)
		for (int i = 0; i < 8; ++i)
		{
			BodyCreationSettings b(new BoxShape(Vec3(0.5f, 0.25f, 0.5f)),
			                       RVec3(tower * 1.6f - 4.0f, 0.25f + i * 0.5f, -6.0f),
			                       Quat::sIdentity(), EMotionType::Dynamic, LAYER_MOVING);
			b.mFriction = 0.6f;
			sys.CreateAndAddBody(b);
		}

	// --- Gemischte Shapes mit Rotation: SAT/GJK/EPA, Traegheitstensoren, Quaternionen
	for (int i = 0; i < 40; ++i)
	{
		Ref<Shape> shape;
		switch (i % 5)
		{
		case 0: shape = new SphereShape(0.35f); break;
		case 1: shape = new BoxShape(Vec3(0.4f, 0.25f, 0.6f)); break;
		case 2: shape = new CapsuleShape(0.3f, 0.2f); break;
		case 3: shape = new CylinderShape(0.3f, 0.35f); break;
		default:
		{
			std::vector<Vec3> pts;
			for (int k = 0; k < 12; ++k)
				pts.push_back(Vec3(rng.NextFloat(-0.4f, 0.4f), rng.NextFloat(-0.4f, 0.4f), rng.NextFloat(-0.4f, 0.4f)));
			Result<Ref<ConvexHullShape>> res = ConvexHullShape::sCreate(pts);
			shape = res.IsValid() ? Ref<Shape>(res.Get().GetPtr()) : Ref<Shape>(new SphereShape(0.35f));
			break;
		}
		}
		BodyCreationSettings b(shape, RVec3(rng.NextFloat(-6, 6), 2.0f + i * 0.7f, rng.NextFloat(-2, 4)),
		                       Quat::sRotation(Vec3(rng.NextFloat(-1, 1), rng.NextFloat(-1, 1), rng.NextFloat(-1, 1)).NormalizedOr(Vec3::sAxisY()),
		                                       rng.NextFloat(-3.1f, 3.1f)),
		                       EMotionType::Dynamic, LAYER_MOVING);
		b.mFriction = 0.5f;
		b.mRestitution = (i % 7) * 0.1f;
		b.mAngularVelocity = Vec3(rng.NextFloat(-4, 4), rng.NextFloat(-4, 4), rng.NextFloat(-4, 4));
		b.mApplyGyroscopicForce = (i % 3) == 0;      // §11.1 impliziter Gyro-Schritt (Newton + Ruckprojektion)
		sys.CreateAndAddBody(b);
	}

	// --- Gelenkkette: Constraint-Parts, Massenmatrizen, Limits
	{
		BodyCreationSettings as(new BoxShape(Vec3(0.1f, 0.1f, 0.1f)), RVec3(8, 12, 0), Quat::sIdentity(),
		                        EMotionType::Static, LAYER_STATIC);
		as.mIsSensor = true;
		Body *prev = sys.TryGetBody(sys.CreateAndAddBody(as, false));
		for (int i = 0; i < 8; ++i)
		{
			BodyCreationSettings bs(new CapsuleShape(0.2f, 0.1f), RVec3(8, 12.0f - (i + 1) * 0.6f, 0),
			                        Quat::sIdentity(), EMotionType::Dynamic, LAYER_MOVING);
			bs.mLinearDamping = 0.01f; bs.mAngularDamping = 0.01f;
			Body *cur = sys.TryGetBody(sys.CreateAndAddBody(bs));
			if ((i % 2) == 0)
			{
				PointConstraintSettings ps; ps.mSpace = EConstraintSpace::WorldSpace;
				ps.mPoint1 = ps.mPoint2 = RVec3(8, 12.0f - i * 0.6f, 0);
				sys.AddConstraint(new PointConstraint(*prev, *cur, ps));
			}
			else
			{
				HingeConstraintSettings hs; hs.mSpace = EConstraintSpace::WorldSpace;
				hs.mPoint1 = hs.mPoint2 = RVec3(8, 12.0f - i * 0.6f, 0);
				hs.mHingeAxis1 = hs.mHingeAxis2 = Vec3::sAxisZ();
				hs.mNormalAxis1 = hs.mNormalAxis2 = Vec3::sAxisX();
				hs.mLimitsMin = -1.0f; hs.mLimitsMax = 1.0f;
				sys.AddConstraint(new HingeConstraint(*prev, *cur, hs));
			}
			prev = cur;
		}
	}

	// --- Schnelles Geschoss mit LinearCast-CCD (§3.4)
	{
		BodyCreationSettings p(new SphereShape(0.05f), RVec3(-30, 3, 6), Quat::sIdentity(),
		                       EMotionType::Dynamic, LAYER_MOVING);
		p.mMotionQuality = EMotionQuality::LinearCast;
		p.mLinearVelocity = Vec3(120.0f, 0.0f, 0.0f);
		p.mAllowSleeping = false;
		sys.CreateAndAddBody(p);
		BodyCreationSettings wall(new BoxShape(Vec3(0.01f, 3.0f, 3.0f)), RVec3(0, 3, 6), Quat::sIdentity(),
		                          EMotionType::Static, LAYER_STATIC);
		sys.CreateAndAddBody(wall, false);
	}

	std::printf("HashProbe: %u Bodies, %u Ticks, Mathe-Pfad = %s\n",
		sys.GetBodyManager().GetNumBodies(), ticks,
#if defined(TAL_USE_SSE)
		"SSE"
#else
		"skalar"
#endif
		);

	for (uint t = 0; t < ticks; ++t)
	{
		sys.Update(1.0f / 60.0f, 1, &temp, &jobs);
		if (trace && (t % 30) == 29)
			std::printf("  tick %4u  %016llx\n", t + 1, (unsigned long long)sys.GetStateHash());
	}
	std::printf("HASH %016llx\n", (unsigned long long)sys.GetStateHash());
	return 0;
}
