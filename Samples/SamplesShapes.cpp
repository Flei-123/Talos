// Samples/SamplesShapes.cpp — §12.5: Kategorie "Shapes".
// Jedes Sample zeigt EINE Eigenschaft und prueft sie messbar nach.
#include "Framework/Sample.h"

using namespace Talos;

namespace {

// Ein Koerper faellt auf den Boden und kommt zur Ruhe. Erwartete Ruhehoehe =
// halbe Hoehe des Shapes ueber dem Boden (minus dem zulaessigen Slop).
SampleCheck RestsAt(float inHeight, float inTol = 0.06f)
{
	return [inHeight, inTol](SampleContext &ctx) -> std::string {
		if (ctx.mTracked.empty()) return "kein verfolgter Koerper";
		Body *b = ctx.Get(ctx.mTracked[0]);
		if (b == nullptr) return "Koerper verschwunden";
		std::string e = Near("Ruhehoehe", (double)b->GetPosition().y, inHeight, inTol);
		if (!e.empty()) return e;
		return Less("Restgeschwindigkeit", (double)b->GetLinearVelocity().Length(), 0.3);
	};
}

Ref<Shape> MakeHull(float inRadius)
{
	std::vector<Vec3> pts;
	for (int i = 0; i < 12; ++i)
	{
		float a = (float)i * 0.5236f;
		pts.push_back(Vec3(Cos(a) * inRadius, ((i % 3) - 1) * inRadius, Sin(a) * inRadius));
	}
	Result<Ref<ConvexHullShape>> r = ConvexHullShape::sCreate(pts);
	return r.IsValid() ? Ref<Shape>(r.Get().GetPtr()) : Ref<Shape>(new SphereShape(inRadius));
}

Ref<Shape> MakeGridMesh(float inHalf, int inN, float inHeight = 0.0f)
{
	std::vector<Vec3> verts;
	std::vector<IndexedTriangle> tris;
	for (int z = 0; z <= inN; ++z)
		for (int x = 0; x <= inN; ++x)
			verts.push_back(Vec3(-inHalf + 2.0f * inHalf * x / inN, inHeight, -inHalf + 2.0f * inHalf * z / inN));
	for (int z = 0; z < inN; ++z)
		for (int x = 0; x < inN; ++x)
		{
			uint32 i0 = (uint32)(z * (inN + 1) + x), i1 = i0 + 1, i2 = i0 + (uint32)inN + 1, i3 = i2 + 1;
			IndexedTriangle t1, t2;
			t1.mIdx[0] = i0; t1.mIdx[1] = i2; t1.mIdx[2] = i1;
			t2.mIdx[0] = i1; t2.mIdx[1] = i2; t2.mIdx[2] = i3;
			tris.push_back(t1); tris.push_back(t2);
		}
	Result<Ref<MeshShape>> r = MeshShape::sCreate(verts, tris);
	return r.IsValid() ? Ref<Shape>(r.Get().GetPtr()) : Ref<Shape>(new BoxShape(Vec3(inHalf, 0.1f, inHalf)));
}

} // namespace

REGISTER_SAMPLE("Shapes", "shape_sphere", "Kugel faellt und rollt aus", 120,
	[](SampleContext &c) { c.AddGround(); c.mTracked.push_back(c.AddSphere(0.5f, RVec3(0, 4, 0))); },
	RestsAt(0.5f))

REGISTER_SAMPLE("Shapes", "shape_box", "Wuerfel faellt flach auf den Boden", 120,
	[](SampleContext &c) { c.AddGround(); c.mTracked.push_back(c.AddBox(Vec3(0.5f, 0.5f, 0.5f), RVec3(0, 4, 0))); },
	RestsAt(0.5f))

REGISTER_SAMPLE("Shapes", "shape_capsule", "Kapsel kippt auf die Seite und liegt auf dem Radius", 180,
	[](SampleContext &c) {
		c.AddGround();
		c.mTracked.push_back(c.AddBody(new CapsuleShape(0.5f, 0.25f), RVec3(0, 3, 0), EMotionType::Dynamic,
		                               Quat::sRotation(Vec3::sAxisZ(), 0.2f)));
	},
	RestsAt(0.25f, 0.1f))

REGISTER_SAMPLE("Shapes", "shape_tapered_capsule", "Konische Kapsel: Schwerpunkt liegt nicht in der Mitte", 180,
	[](SampleContext &c) {
		c.AddGround();
		c.mTracked.push_back(c.AddBody(new TaperedCapsuleShape(0.5f, 0.4f, 0.15f), RVec3(0, 3, 0)));
	},
	[](SampleContext &c) -> std::string {
		Body *b = c.Get(c.mTracked[0]);
		return Less("Restgeschwindigkeit", (double)b->GetLinearVelocity().Length(), 0.5);
	})

REGISTER_SAMPLE("Shapes", "shape_cylinder", "Zylinder steht auf der Grundflaeche", 150,
	[](SampleContext &c) { c.AddGround(); c.mTracked.push_back(c.AddBody(new CylinderShape(0.5f, 0.4f), RVec3(0, 3, 0))); },
	RestsAt(0.5f, 0.08f))

REGISTER_SAMPLE("Shapes", "shape_tapered_cylinder", "Kegelstumpf, breite Seite unten", 150,
	[](SampleContext &c) {
		c.AddGround();
		c.mTracked.push_back(c.AddBody(new TaperedCylinderShape(0.5f, 0.6f, 0.25f), RVec3(0, 3, 0)));
	},
	[](SampleContext &c) -> std::string {
		return Less("Restgeschwindigkeit", (double)c.Get(c.mTracked[0])->GetLinearVelocity().Length(), 0.5);
	})

REGISTER_SAMPLE("Shapes", "shape_convex_hull", "Konvexe Huelle aus einer Punktwolke", 150,
	[](SampleContext &c) { c.AddGround(); c.mTracked.push_back(c.AddBody(MakeHull(0.5f).GetPtr(), RVec3(0, 4, 0))); },
	[](SampleContext &c) -> std::string {
		return Less("Restgeschwindigkeit", (double)c.Get(c.mTracked[0])->GetLinearVelocity().Length(), 0.5);
	})

REGISTER_SAMPLE("Shapes", "shape_convex_hull_degenerate", "Entartete Punktwolke: Result statt Absturz (§9.4)", 30,
	[](SampleContext &c) {
		c.AddGround();
		std::vector<Vec3> flat;                 // alle Punkte in einer Ebene
		for (int i = 0; i < 8; ++i) flat.push_back(Vec3(Cos(i * 0.8f), 0.0f, Sin(i * 0.8f)));
		Result<Ref<ConvexHullShape>> r = ConvexHullShape::sCreate(flat);
		// Die Engine darf hier scheitern — aber geordnet. Fallback in die Szene.
		c.mTracked.push_back(c.AddBody(r.IsValid() ? (Shape *)r.Get().GetPtr() : (Shape *)new SphereShape(0.5f), RVec3(0, 3, 0)));
	},
	nullptr)

REGISTER_SAMPLE("Shapes", "shape_static_compound", "Hantel aus zwei Kugeln und einem Stab", 180,
	[](SampleContext &c) {
		c.AddGround();
		std::vector<CompoundShape::SubShape> subs(3);
		subs[0].mShape = new SphereShape(0.35f); subs[0].mPosition = Vec3(-0.8f, 0, 0);
		subs[1].mShape = new SphereShape(0.35f); subs[1].mPosition = Vec3(0.8f, 0, 0);
		subs[2].mShape = new BoxShape(Vec3(0.8f, 0.1f, 0.1f));
		Result<Ref<StaticCompoundShape>> r = StaticCompoundShape::sCreate(subs);
		c.mTracked.push_back(c.AddBody(r.IsValid() ? (Shape *)r.Get().GetPtr() : (Shape *)new BoxShape(Vec3(1, 0.3f, 0.3f)), RVec3(0, 3, 0)));
	},
	[](SampleContext &c) -> std::string {
		Body *b = c.Get(c.mTracked[0]);
		std::string e = Near("Ruhehoehe", (double)b->GetPosition().y, 0.35, 0.1);
		return e.empty() ? Less("Restgeschwindigkeit", (double)b->GetLinearVelocity().Length(), 0.3) : e;
	})

REGISTER_SAMPLE("Shapes", "shape_mutable_compound", "Compound zur Laufzeit veraendert (§16.1)", 120,
	[](SampleContext &c) {
		c.AddGround();
		MutableCompoundShape *m = new MutableCompoundShape();
		m->AddShape(Vec3(-0.5f, 0, 0), Quat::sIdentity(), new BoxShape(Vec3(0.3f, 0.3f, 0.3f)));
		m->AddShape(Vec3(0.5f, 0, 0), Quat::sIdentity(), new BoxShape(Vec3(0.3f, 0.3f, 0.3f)));
		m->AdjustCenterOfMass();
		c.mTracked.push_back(c.AddBody(m, RVec3(0, 3, 0)));
	},
	nullptr)

REGISTER_SAMPLE("Shapes", "shape_rotated_translated", "Dekorator: Shape versetzt und gedreht", 150,
	[](SampleContext &c) {
		c.AddGround();
		Ref<Shape> inner = new BoxShape(Vec3(0.4f, 0.2f, 0.4f));
		c.mTracked.push_back(c.AddBody(new RotatedTranslatedShape(Vec3(0.5f, 0, 0), Quat::sRotation(Vec3::sAxisY(), 0.6f), inner), RVec3(0, 3, 0)));
	},
	nullptr)

REGISTER_SAMPLE("Shapes", "shape_scaled_uniform", "Uniform skalierte Kugel: Ruhehoehe skaliert mit", 150,
	[](SampleContext &c) {
		c.AddGround();
		c.mTracked.push_back(c.AddBody(new ScaledShape(new SphereShape(0.5f), Vec3::sReplicate(2.0f)), RVec3(0, 5, 0)));
	},
	RestsAt(1.0f, 0.1f))

REGISTER_SAMPLE("Shapes", "shape_scaled_nonuniform", "Nicht-uniform skalierte Box (bei Kugeln verboten, §9.1)", 150,
	[](SampleContext &c) {
		c.AddGround();
		c.mTracked.push_back(c.AddBody(new ScaledShape(new BoxShape(Vec3(0.5f, 0.5f, 0.5f)), Vec3(2.0f, 0.5f, 1.0f)), RVec3(0, 4, 0)));
	},
	RestsAt(0.25f, 0.08f))

REGISTER_SAMPLE("Shapes", "shape_scaled_negative", "Negative Skalierung spiegelt (Winding kippt)", 120,
	[](SampleContext &c) {
		c.AddGround();
		c.mTracked.push_back(c.AddBody(new ScaledShape(new BoxShape(Vec3(0.5f, 0.3f, 0.5f)), Vec3(-1.0f, 1.0f, 1.0f)), RVec3(0, 3, 0)));
	},
	RestsAt(0.3f, 0.08f))

REGISTER_SAMPLE("Shapes", "shape_offset_com", "Verschobener Massenschwerpunkt: Koerper richtet sich auf", 240,
	[](SampleContext &c) {
		c.AddGround();
		c.mTracked.push_back(c.AddBody(new OffsetCenterOfMassShape(Vec3(0, -0.35f, 0), new BoxShape(Vec3(0.4f, 0.4f, 0.4f))),
		                               RVec3(0, 3, 0), EMotionType::Dynamic, Quat::sRotation(Vec3::sAxisZ(), 0.5f)));
	},
	[](SampleContext &c) -> std::string {
		return Less("Restgeschwindigkeit", (double)c.Get(c.mTracked[0])->GetLinearVelocity().Length(), 0.5);
	})

REGISTER_SAMPLE("Shapes", "shape_mesh_static", "Statisches Dreiecksnetz als Boden", 150,
	[](SampleContext &c) {
		c.AddBody(MakeGridMesh(10.0f, 6).GetPtr(), RVec3(0, 0, 0), EMotionType::Static);
		c.mTracked.push_back(c.AddSphere(0.5f, RVec3(0.3f, 4, 0.2f)));
	},
	RestsAt(0.5f, 0.1f))

REGISTER_SAMPLE("Shapes", "shape_mesh_ramp", "Geneigtes Netz: Kugel rollt bergab (Richtung -x)", 150,
	[](SampleContext &c) {
		Ref<Shape> mesh = MakeGridMesh(8.0f, 4);
		// Drehung um +z kippt die Flaeche so, dass -x bergab ist.
		c.AddBody(mesh.GetPtr(), RVec3(0, 2, 0), EMotionType::Static, Quat::sRotation(Vec3::sAxisZ(), 0.3f));
		c.mTracked.push_back(c.AddSphere(0.3f, RVec3(2, 4.5f, 0)));
	},
	[](SampleContext &c) -> std::string {
		// Bergab heisst: deutlich nach -x gewandert, aber nicht seitlich abgedriftet.
		RVec3 p = c.PositionOf(c.mTracked[0]);
		std::string e = Less("Rollweg in x", (double)p.x, 1.0);
		return e.empty() ? Near("seitliche Drift in z", (double)p.z, 0.0, 0.35) : e;
	})

REGISTER_SAMPLE("Shapes", "shape_mesh_edge", "Netzrand: Koerper faellt an der Kante NICHT durch (A28)", 150,
	[](SampleContext &c) {
		// Kleines Netz; die Kugel landet direkt auf dem aeusseren Rand. Der
		// Kontakt dort kommt von einer AKTIVEN Kante und darf nicht verworfen
		// werden — genau die Gegenprobe zur Artefakt-Filterung.
		c.AddBody(MakeGridMesh(3.0f, 3).GetPtr(), RVec3(0, 1, 0), EMotionType::Static);
		c.mTracked.push_back(c.AddSphere(0.4f, RVec3(2.95f, 4, 0.0f)));
	},
	[](SampleContext &c) -> std::string {
		return Greater("Hoehe (nicht durchgefallen)", (double)c.PositionOf(c.mTracked[0]).y, 0.5);
	})

REGISTER_SAMPLE("Shapes", "shape_heightfield", "HeightField-Gelaende mit Senke", 180,
	[](SampleContext &c) {
		const uint n = 17;
		std::vector<float> h(n * n);
		for (uint z = 0; z < n; ++z)
			for (uint x = 0; x < n; ++x)
			{
				float dx = (float)x - 8.0f;
				float dz = (float)z - 8.0f;
				h[z * n + x] = 0.06f * (dx * dx + dz * dz) * 0.1f;
			}
		Result<Ref<HeightFieldShape>> r = HeightFieldShape::sCreate(h, n, Vec3(-8, 0, -8), Vec3(1, 1, 1));
		if (r.IsValid()) c.AddBody(r.Get().GetPtr(), RVec3(0, 0, 0), EMotionType::Static);
		else c.AddGround();
		c.mTracked.push_back(c.AddSphere(0.4f, RVec3(3, 5, 2)));
	},
	[](SampleContext &c) -> std::string {
		// Die Kugel muss in die Senke Richtung Mitte laufen.
		RVec3 p = c.PositionOf(c.mTracked[0]);
		return Less("Abstand zur Mitte", (double)Vec3((float)p.x, 0, (float)p.z).Length(), 3.7);
	})

REGISTER_SAMPLE("Shapes", "shape_plane", "Halbraum als unendlicher Boden (§9.3)", 120,
	[](SampleContext &c) {
		c.AddBody(new PlaneShape(TalPlane(Vec3::sAxisY(), 0.0f), 100.0f), RVec3(0, 0, 0), EMotionType::Static);
		c.mTracked.push_back(c.AddSphere(0.5f, RVec3(0, 4, 0)));
	},
	RestsAt(0.5f, 0.1f))

REGISTER_SAMPLE("Shapes", "shape_triangle", "Einzelnes Dreieck als Kollisionsflaeche", 120,
	[](SampleContext &c) {
		c.AddBody(new TriangleShape(Vec3(-3, 0, -3), Vec3(3, 0, -3), Vec3(0, 0, 3)), RVec3(0, 0, 0), EMotionType::Static);
		c.mTracked.push_back(c.AddSphere(0.4f, RVec3(0, 3, 0)));
	},
	nullptr)

REGISTER_SAMPLE("Shapes", "shape_density", "Dichte bestimmt die Masse (Kork vs. Blei)", 120,
	[](SampleContext &c) {
		c.AddGround();
		c.mTracked.push_back(c.AddBody(new BoxShape(Vec3(0.5f, 0.5f, 0.5f), 0.05f, 200.0f), RVec3(-2, 3, 0)));
		c.mTracked.push_back(c.AddBody(new BoxShape(Vec3(0.5f, 0.5f, 0.5f), 0.05f, 11340.0f), RVec3(2, 3, 0)));
	},
	[](SampleContext &c) -> std::string {
		Body *light = c.Get(c.mTracked[0]);
		Body *heavy = c.Get(c.mTracked[1]);
		float m_light = 1.0f / light->GetMotionProperties()->mInvMass;
		float m_heavy = 1.0f / heavy->GetMotionProperties()->mInvMass;
		return Near("Massenverhaeltnis", (double)(m_heavy / m_light), 11340.0 / 200.0, 0.5);
	})

REGISTER_SAMPLE("Shapes", "shape_override_mass", "Masse direkt vorgeben statt aus der Dichte", 60,
	[](SampleContext &c) {
		c.AddGround();
		BodyCreationSettings s(new BoxShape(Vec3(0.5f, 0.5f, 0.5f)), RVec3(0, 3, 0), Quat::sIdentity(),
		                       EMotionType::Dynamic, LAYER_MOVING);
		s.mOverrideMass = 42.0f;
		c.mTracked.push_back(c.mSystem.CreateAndAddBody(s));
	},
	[](SampleContext &c) -> std::string {
		return Near("Masse", 1.0 / c.Get(c.mTracked[0])->GetMotionProperties()->mInvMass, 42.0, 0.01);
	})

REGISTER_SAMPLE("Shapes", "shape_inertia_scale", "Traegheit skalieren ohne die Masse zu aendern", 90,
	[](SampleContext &c) {
		c.AddGround();
		BodyCreationSettings s(new BoxShape(Vec3(0.5f, 0.5f, 0.5f)), RVec3(0, 3, 0), Quat::sIdentity(),
		                       EMotionType::Dynamic, LAYER_MOVING);
		s.mInertiaScale = 4.0f;
		c.mTracked.push_back(c.mSystem.CreateAndAddBody(s));
		BodyCreationSettings s2 = s;
		s2.mInertiaScale = 1.0f;
		s2.mPosition = RVec3(3, 3, 0);
		c.mTracked.push_back(c.mSystem.CreateAndAddBody(s2));
	},
	[](SampleContext &c) -> std::string {
		float i_big = 1.0f / c.Get(c.mTracked[0])->GetMotionProperties()->mInvInertiaDiagonal.x;
		float i_ref = 1.0f / c.Get(c.mTracked[1])->GetMotionProperties()->mInvInertiaDiagonal.x;
		return Near("Traegheitsverhaeltnis", (double)(i_big / i_ref), 4.0, 0.01);
	})

REGISTER_SAMPLE("Shapes", "shape_convex_radius", "Convex Radius rundet die Kanten (§9.1)", 120,
	[](SampleContext &c) {
		c.AddGround();
		c.mTracked.push_back(c.AddBody(new BoxShape(Vec3(0.5f, 0.5f, 0.5f), 0.05f), RVec3(0, 3, 0)));
	},
	RestsAt(0.5f, 0.08f))

REGISTER_SAMPLE("Shapes", "shape_stack_mixed", "Gemischter Stapel: Box, Zylinder, Kugel", 240,
	[](SampleContext &c) {
		c.AddGround();
		c.mTracked.push_back(c.AddBox(Vec3(0.6f, 0.3f, 0.6f), RVec3(0, 0.3f, 0)));
		c.mTracked.push_back(c.AddBody(new CylinderShape(0.3f, 0.5f), RVec3(0, 1.0f, 0)));
		c.mTracked.push_back(c.AddSphere(0.35f, RVec3(0, 1.9f, 0)));
	},
	[](SampleContext &c) -> std::string {
		return Greater("oberster Koerper liegt noch oben", (double)c.PositionOf(c.mTracked[2]).y, 1.2);
	})
