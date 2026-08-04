// §18 S10 — Compound und Dekoratoren
// Abnahme: Verschachtelte Compounds: Kontakt bis zum Dreieck rueckverfolgbar.
//          Massenberechnung gegen analytische Referenz auf 1e-5.
#include "TestWorld.h"
#include "../Tal/Collision/Shape/CompoundShape.h"
#include "../Tal/Collision/Shape/DecoratedShape.h"
#include "../Tal/Collision/Shape/MeshShape.h"
#include "../Tal/Collision/Shape/ConvexHullShape.h"

// ---------------------------------------------------------------- Masse + Steiner
TEST_CASE("S10 Compound", "Steiner-Kombination gegen analytische Referenz auf 1e-5")
{
	// Zwei gleiche Kugeln, je 1 m links/rechts vom Ursprung.
	// Analytisch: m = 2*m_s, I_yy = 2*(2/5 m_s r^2 + m_s d^2)
	const float r = 0.5f, rho = 1000.0f, d = 1.0f;
	float m_s = (4.0f / 3.0f) * cPi * r * r * r * rho;

	std::vector<CompoundShape::SubShape> subs(2);
	subs[0].mShape = new SphereShape(r, rho); subs[0].mPosition = Vec3(-d, 0, 0);
	subs[1].mShape = new SphereShape(r, rho); subs[1].mPosition = Vec3(d, 0, 0);
	auto res = StaticCompoundShape::sCreate(subs);
	REQUIRE(res.IsValid());
	Ref<StaticCompoundShape> comp = res.Get();

	MassProperties mp = comp->GetMassProperties();
	float ref_m = 2.0f * m_s;
	float ref_iyy = 2.0f * (0.4f * m_s * r * r + m_s * d * d);
	float ref_ixx = 2.0f * (0.4f * m_s * r * r);
	CHECK_NEAR(mp.mMass, ref_m, 1e-5 * ref_m);
	CHECK_NEAR(mp.mInertia(1, 1), ref_iyy, 1e-5 * ref_iyy);
	CHECK_NEAR(mp.mInertia(2, 2), ref_iyy, 1e-5 * ref_iyy);
	CHECK_NEAR(mp.mInertia(0, 0), ref_ixx, 1e-5 * ref_ixx);
	// Symmetrisch -> Massenschwerpunkt im Ursprung
	CHECK_NEAR(comp->GetCenterOfMass().Length(), 0.0f, 1e-5);
	std::printf("\n      m=%.6f (soll %.6f), Iyy=%.6f (soll %.6f) ",
		(double)mp.mMass, (double)ref_m, (double)mp.mInertia(1, 1), (double)ref_iyy);
}

TEST_CASE("S10 Compound", "Verschachtelte Compounds: Masse und Massenschwerpunkt stimmen")
{
	const float r = 0.4f, rho = 800.0f;
	float m_s = (4.0f / 3.0f) * cPi * r * r * r * rho;

	std::vector<CompoundShape::SubShape> isubs(2);
	isubs[0].mShape = new SphereShape(r, rho); isubs[0].mPosition = Vec3(0, 0.5f, 0);
	isubs[1].mShape = new SphereShape(r, rho); isubs[1].mPosition = Vec3(0, -0.5f, 0);
	auto ires = StaticCompoundShape::sCreate(isubs);
	REQUIRE(ires.IsValid());
	Ref<StaticCompoundShape> inner = ires.Get();

	std::vector<CompoundShape::SubShape> osubs(2);
	osubs[0].mShape = inner.GetPtr(); osubs[0].mPosition = Vec3(2, 0, 0);
	osubs[1].mShape = inner.GetPtr(); osubs[1].mPosition = Vec3(-2, 0, 0);
	auto ores = StaticCompoundShape::sCreate(osubs);
	REQUIRE(ores.IsValid());
	Ref<StaticCompoundShape> outer = ores.Get();

	MassProperties mp = outer->GetMassProperties();
	CHECK_NEAR(mp.mMass, 4.0f * m_s, 1e-5 * 4.0f * m_s);
	CHECK_NEAR(outer->GetCenterOfMass().Length(), 0.0f, 1e-5);
	// I_zz = 4 * (2/5 m r^2) + Steiner ueber (2, 0.5) je Kugel
	float ref_izz = 4.0f * (0.4f * m_s * r * r) + 4.0f * m_s * (2.0f * 2.0f + 0.5f * 0.5f);
	CHECK_NEAR(mp.mInertia(2, 2), ref_izz, 1e-5 * ref_izz);
	std::printf("\n      4 Kugeln in 2 Ebenen: m=%.5f, Izz=%.5f (soll %.5f) ",
		(double)mp.mMass, (double)mp.mInertia(2, 2), (double)ref_izz);
}

// ---------------------------------------------------------------- Dekoratoren
TEST_CASE("S10 Compound", "Dekoratoren: RotatedTranslated, Scaled, OffsetCenterOfMass")
{
	// RotatedTranslated: Bounds verschieben sich mit
	{
		Ref<Shape> box = new BoxShape(Vec3(0.5f, 0.5f, 0.5f), 0.0f, 1000.0f);
		Ref<Shape> rt = new RotatedTranslatedShape(Vec3(3, 0, 0), Quat::sIdentity(), box);
		AABox b = rt->GetLocalBounds();
		CHECK_NEAR(b.GetCenter().x, 3.0f, 1e-4);
		CHECK_NEAR(rt->GetVolume(), 1.0f, 1e-4);
	}
	// Scaled: Volumen skaliert mit dem Produkt der Faktoren
	{
		Ref<Shape> box = new BoxShape(Vec3(0.5f, 0.5f, 0.5f), 0.0f, 1000.0f);
		Ref<Shape> sc = new ScaledShape(box, Vec3(2, 3, 4));
		CHECK_NEAR(sc->GetVolume(), 24.0f, 1e-3);
		MassProperties mp = sc->GetMassProperties();
		CHECK_NEAR(mp.mMass, 24000.0f, 1e-3 * 24000.0f);
		// BoxShape(0.5,0.5,0.5) = HALBmasse -> Kantenlaenge 1; skaliert also 2/3/4.
		AABox b = sc->GetLocalBounds();
		CHECK_NEAR(b.GetSize().x, 2.0f, 1e-4);
		CHECK_NEAR(b.GetSize().y, 3.0f, 1e-4);
		CHECK_NEAR(b.GetSize().z, 4.0f, 1e-4);
	}
	// OffsetCenterOfMass: verschiebt NUR den Schwerpunkt, nicht die Geometrie
	{
		Ref<Shape> box = new BoxShape(Vec3(0.5f, 0.5f, 0.5f), 0.0f, 1000.0f);
		Ref<Shape> off = new OffsetCenterOfMassShape(Vec3(0, -0.4f, 0), box);
		CHECK_NEAR(off->GetVolume(), 1.0f, 1e-4);
		CHECK_NEAR(off->GetCenterOfMass().y, -0.4f, 1e-5);
		CHECK_NEAR(off->GetMassProperties().mMass, 1000.0f, 1e-3);
	}
	std::printf("\n      RotatedTranslated / Scaled / OffsetCenterOfMass ok ");
}

// ---------------------------------------------------------------- SubShapeID
TEST_CASE("S10 Compound", "SubShapeID: Kontakt bis zum Dreieck rueckverfolgbar")
{
	// Verschachtelung: Compound -> Compound -> Mesh -> Dreieck.
	// Jedes Dreieck bekommt ein eigenes Material; ueber die SubShapeID muss
	// genau dieses Material wieder herauskommen.
	std::vector<Vec3> verts = {
		Vec3(-1, 0, -1), Vec3(1, 0, -1), Vec3(1, 0, 1), Vec3(-1, 0, 1)
	};
	std::vector<IndexedTriangle> tris(2);
	tris[0].mIdx[0] = 0; tris[0].mIdx[1] = 1; tris[0].mIdx[2] = 2; tris[0].mMaterialIndex = 0;
	tris[1].mIdx[0] = 0; tris[1].mIdx[1] = 2; tris[1].mIdx[2] = 3; tris[1].mMaterialIndex = 1;
	std::vector<Ref<PhysicsMaterial>> mats;
	Ref<PhysicsMaterial> m0 = new PhysicsMaterial("tri0"); m0->mMaterialID = 100;
	Ref<PhysicsMaterial> m1 = new PhysicsMaterial("tri1"); m1->mMaterialID = 200;
	mats.push_back(m0); mats.push_back(m1);

	auto mres = MeshShape::sCreate(verts, tris, mats);
	REQUIRE(mres.IsValid());
	Ref<MeshShape> mesh = mres.Get();

	std::vector<CompoundShape::SubShape> isubs(2);
	isubs[0].mShape = new BoxShape(Vec3(0.1f, 0.1f, 0.1f)); isubs[0].mPosition = Vec3(0, -2, 0);
	isubs[1].mShape = mesh.GetPtr();                                  isubs[1].mPosition = Vec3(0, 0, 0);
	auto ires = StaticCompoundShape::sCreate(isubs);
	REQUIRE(ires.IsValid());
	Ref<StaticCompoundShape> inner = ires.Get();

	std::vector<CompoundShape::SubShape> osubs(2);
	osubs[0].mShape = new SphereShape(0.2f); osubs[0].mPosition = Vec3(5, 0, 0);
	osubs[1].mShape = inner.GetPtr();                 osubs[1].mPosition = Vec3(0, 0, 0);
	auto ores = StaticCompoundShape::sCreate(osubs);
	REQUIRE(ores.IsValid());
	Ref<StaticCompoundShape> outer = ores.Get();

	CHECK(outer->GetSubShapeIDBitsRecursive() <= SubShapeID::cMaxBits);

	// Strahl von oben auf beide Dreiecke: das Material muss stimmen.
	// Dreieck 0 = (-1,-1),(1,-1),(1,1) -> Punkt (0.5, 0.5) liegt darin (z>x? nein)
	// Wir treffen bewusst zwei Punkte, die in verschiedenen Dreiecken liegen.
	struct Probe { Vec3 mXZ; uint64 mExpected; };
	Probe probes[] = { { Vec3(0.5f, 0, -0.5f), 100 }, { Vec3(-0.5f, 0, 0.5f), 200 } };
	uint hits = 0;
	for (const Probe &p : probes)
	{
		RayCast ray(Vec3(p.mXZ.x, 5.0f, p.mXZ.z), Vec3(0, -10.0f, 0));
		ClosestHitCollisionCollector<RayCastResult> collector;
		RayCastSettings rs;
		outer->CastRay(ray, rs, SubShapeIDCreator(), collector);
		if (!collector.HadHit()) continue;
		++hits;
		const PhysicsMaterial *mat = outer->GetMaterial(collector.mHit.mSubShapeID2);
		CHECK_MSG(mat != nullptr, "Material muss ueber die SubShapeID auffindbar sein");
		if (mat != nullptr) CHECK(mat->mMaterialID == p.mExpected);
	}
	CHECK_MSG(hits == 2, "beide Dreiecke muessen getroffen werden");
	std::printf("\n      %u Bits SubShapeID, %u/2 Dreiecke ueber die ID identifiziert ",
		outer->GetSubShapeIDBitsRecursive(), hits);
}

// ---------------------------------------------------------------- MutableCompound
TEST_CASE("S10 Compound", "MutableCompoundShape: Aendern zur Laufzeit")
{
	Ref<MutableCompoundShape> mc = new MutableCompoundShape();
	uint i0 = mc->AddShape(Vec3(0, 0, 0), Quat::sIdentity(), new SphereShape(0.5f, 1000.0f));
	mc->AddShape(Vec3(2, 0, 0), Quat::sIdentity(), new SphereShape(0.5f, 1000.0f));
	float m2 = mc->GetMassProperties().mMass;
	CHECK(mc->GetNumSubShapes() == 2);

	mc->RemoveShape(i0);
	CHECK(mc->GetNumSubShapes() == 1);
	float m1 = mc->GetMassProperties().mMass;
	CHECK_NEAR(m1, m2 * 0.5f, 1e-4 * m2);

	mc->ModifyShape(0, Vec3(0, 4, 0), Quat::sIdentity());
	CHECK_NEAR(mc->GetCenterOfMass().y, 4.0f, 1e-4);
	std::printf("\n      2 -> 1 Sub-Shape, Masse %.3f -> %.3f, COM y=%.4f ",
		(double)m2, (double)m1, (double)mc->GetCenterOfMass().y);
}

// ---------------------------------------------------------------- Simulation
TEST_CASE("S10 Compound", "Compound faellt und liegt stabil auf dem Boden")
{
	World w;
	w.AddGround();
	// Hantel: zwei Kugeln an den Enden eines Stabs
	std::vector<CompoundShape::SubShape> subs(3);
	subs[0].mShape = new SphereShape(0.4f); subs[0].mPosition = Vec3(-1, 0, 0);
	subs[1].mShape = new SphereShape(0.4f); subs[1].mPosition = Vec3(1, 0, 0);
	subs[2].mShape = new BoxShape(Vec3(0.6f, 0.1f, 0.1f)); subs[2].mPosition = Vec3(0, 0, 0);
	auto dres = StaticCompoundShape::sCreate(subs);
	REQUIRE(dres.IsValid());
	Ref<StaticCompoundShape> dumbbell = dres.Get();

	BodyCreationSettings bs(dumbbell, RVec3(0, 3, 0), Quat::sIdentity(), EMotionType::Dynamic, LAYER_MOVING);
	BodyID id = w.mSystem.CreateAndAddBody(bs);
	w.Step(600);
	const Body *b = w.mSystem.TryGetBody(id);
	CHECK_NEAR((float)b->GetPosition().y, 0.4f, 0.03);
	CHECK(b->GetLinearVelocity().Length() < 0.05f);
	std::printf("\n      Hantel liegt bei y=%.4f (soll 0.4), |v|=%.5f ",
		(double)b->GetPosition().y, (double)b->GetLinearVelocity().Length());
}

TEST_CASE("S10 Compound", "Stuetzflaechen sind zur Richtung hin gewickelt (A34)")
{
	// Stiller Vertrag von GetSupportingFace, auf den sich das Manifold-Clipping
	// verlaesst: (v1-v0) x (v2-v0) muss IN Richtung inDirection zeigen. Nur dann
	// ergibt edge x face_normal in CollideConvexVsConvex eine nach AUSSEN zeigende
	// Seitenebene. CylinderShape und TaperedCylinderShape verletzten ihn (A34) —
	// das Clipping lieferte ein leeres Polygon und der Kontakt fiel auf einen
	// einzelnen, pro Frame springenden Punkt zurueck.
	std::vector<Vec3> hull_pts = { Vec3(-1,-1,-1), Vec3(1,-1,-1), Vec3(1,-1,1), Vec3(-1,-1,1),
	                               Vec3(-1,1,-1), Vec3(1,1,-1), Vec3(1,1,1), Vec3(-1,1,1) };
	Result<Ref<ConvexHullShape>> hull = ConvexHullShape::sCreate(hull_pts, 0.05f);
	REQUIRE(hull.IsValid());

	BoxShape box(Vec3(0.5f, 0.5f, 0.5f), 0.05f);
	CylinderShape cyl(0.5f, 0.5f, 0.05f);
	TaperedCylinderShape tcyl(0.5f, 0.2f, 0.5f, 0.05f);
	const ConvexShape *shapes[] = { &box, &cyl, &tcyl, hull.Get().GetPtr() };
	const char *names[] = { "Box", "Cylinder", "TaperedCylinder", "ConvexHull" };

	const Vec3 dirs[] = { Vec3(0,1,0), Vec3(0,-1,0), Vec3(1,0,0), Vec3(-1,0,0), Vec3(0,0,1), Vec3(0,0,-1),
	                      Vec3(0.3f,1,0.2f), Vec3(0.3f,-1,0.2f), Vec3(-0.2f,1,-0.4f), Vec3(0.6f,-1,0.1f) };
	uint checked = 0;
	for (uint s = 0; s < 4; ++s)
		for (const Vec3 &d : dirs)
		{
			SupportingFace f;
			Vec3 dir = d.Normalized();
			shapes[s]->GetSupportingFace(dir, Vec3(1, 1, 1), f);
			if (f.mNumVertices < 3) continue;                 // Kante/Punkt: keine Wicklung
			Vec3 n = (f.mVertices[1] - f.mVertices[0]).Cross(f.mVertices[2] - f.mVertices[0]).Normalized();
			CHECK_MSG(n.Dot(dir) > 0.0f, names[s]);
			++checked;
		}
	CHECK(checked >= 20);
	std::printf("\n      %u Stuetzflaechen geprueft ", checked);
}
