// Samples/SamplesSoftBody.cpp — §12.5: Kategorie "SoftBody" (§18 S23).
// Tuch, Volumenkörper, Druck, Biegung, Kollision und Rückwirkung auf Rigid Bodies.
#include "Framework/Sample.h"

using namespace Talos;

namespace {

float LowestY(const SoftBody &b)
{
	float lo = 1.0e30f;
	for (uint i = 0; i < b.GetVertexCount(); ++i) lo = Min(lo, (float)ToVec3(b.GetVertexPosition(i)).y);
	return lo;
}
float MaxStretch(const SoftBody &b, const SoftBodySharedSettings &s)
{
	float worst = 0.0f;
	for (const SoftBodySharedSettings::Edge &e : s.mEdges)
	{
		if (e.mRestLength < 1.0e-6f) continue;
		float len = (b.GetVertices()[e.mV[0]].mPosition - b.GetVertices()[e.mV[1]].mPosition).Length();
		worst = Max(worst, Abs(len - e.mRestLength) / e.mRestLength);
	}
	return worst;
}

} // anonymous

REGISTER_SAMPLE("SoftBody", "soft_free_fall", "Der Schwerpunkt eines Soft Bodies faellt wie ein Massenpunkt", 60,
	[](SampleContext &c) {
		SoftBodyCreationSettings s;
		s.mSettings = SoftBodySharedSettings::sCreateCloth(4, 4, 0.25f);
		s.mPosition = RVec3(0, 100, 0);
		s.mLinearDamping = 0.0f;
		c.AddSoftBody(s);
	},
	[](SampleContext &c) -> std::string {
		// Wie beim Rigid Body (§2.2) laeuft der semi-implizite Euler um
		// g*h_substep*t/2 vor; h_substep = 1/(60*5).
		double drop = 100.0 - (double)ToVec3(c.mSoftBodies[0]->GetWorldCenterOfMass()).y;
		return Near("Fallhoehe nach 1 s", drop, 4.905 + 9.81 / 300.0 / 2.0, 0.01);
	})

REGISTER_SAMPLE("SoftBody", "soft_cloth_hang", "Aufgehaengtes Tuch: Aufhaengung haelt, Kanten leiern nicht aus", 300,
	[](SampleContext &c) {
		SoftBodyCreationSettings s;
		s.mSettings = SoftBodySharedSettings::sCreateCloth(6, 6, 0.2f, 0.0f, 1.0e-4f, 4);
		s.mSettings->CalculateMassFromArea(0.3f);
		s.mPosition = RVec3(0, 5, 0);
		s.mLinearDamping = 3.0f;
		c.AddSoftBody(s);
	},
	[](SampleContext &c) -> std::string {
		SoftBody *b = c.mSoftBodies[0];
		std::string e = Less("Dehnung", MaxStretch(*b, *b->GetSettings().mSettings), 0.02);
		if (!e.empty()) return e;
		// Die fixierte Reihe darf sich NICHT bewegen (Wurzel-Nachziehen aus).
		return Near("Aufhaengung y", (double)ToVec3(b->GetVertexPosition(0)).y, 5.0, 1.0e-4);
	})

REGISTER_SAMPLE("SoftBody", "soft_xpbd_compliance", "XPBD: Dehnung = Compliance * Kraft (hier 1e-4 m/N * 9,81 N)", 400,
	[](SampleContext &c) {
		Ref<SoftBodySharedSettings> s = new SoftBodySharedSettings();
		s->AddVertex(Vec3(0, 0, 0), 0.0f);
		s->AddVertex(Vec3(0, -1, 0), 1.0f);
		s->AddEdge(0, 1, 1.0e-4f);
		SoftBodyCreationSettings cs;
		cs.mSettings = s;
		cs.mPosition = RVec3(0, 10, 0);
		cs.mNumSubsteps = 10;
		cs.mLinearDamping = 6.0f;
		c.AddSoftBody(cs);
	},
	[](SampleContext &c) -> std::string {
		SoftBody *b = c.mSoftBodies[0];
		double len = (b->GetVertices()[0].mPosition - b->GetVertices()[1].mPosition).Length();
		return Near("Dehnung", len - 1.0, 1.0e-4 * 9.81, 3.0e-5);
	})

REGISTER_SAMPLE("SoftBody", "soft_bend_stiff", "Biegesteifigkeit: steifer Kragarm haengt kaum durch", 400,
	[](SampleContext &c) {
		SoftBodyCreationSettings s;
		s.mSettings = SoftBodySharedSettings::sCreateCloth(6, 6, 0.2f, 0.0f, 1.0e-7f);
		s.mSettings->CalculateMassFromArea(0.3f);
		// ZWEI Reihen fixieren: eine Randkante gehoert nur einem Dreieck und hat
		// deshalb kein Dihedral — bei nur einer fixierten Reihe klappt das Tuch
		// als vollkommen flache Platte herunter, ohne einen Constraint zu verletzen.
		for (uint i = 0; i < 12; ++i) s.mSettings->mVertices[i].mInvMass = 0.0f;
		s.mPosition = RVec3(0, 5, 0);
		s.mLinearDamping = 3.0f;
		c.AddSoftBody(s);
	},
	[](SampleContext &c) -> std::string {
		return Less("Durchhang", 5.0 - (double)LowestY(*c.mSoftBodies[0]), 0.05);
	})

REGISTER_SAMPLE("SoftBody", "soft_bend_loose", "Weiche Biegung: dasselbe Tuch haengt deutlich durch", 400,
	[](SampleContext &c) {
		SoftBodyCreationSettings s;
		s.mSettings = SoftBodySharedSettings::sCreateCloth(6, 6, 0.2f, 0.0f, 1.0f);
		s.mSettings->CalculateMassFromArea(0.3f);
		for (uint i = 0; i < 12; ++i) s.mSettings->mVertices[i].mInvMass = 0.0f;
		s.mPosition = RVec3(0, 5, 0);
		s.mLinearDamping = 3.0f;
		c.AddSoftBody(s);
	},
	[](SampleContext &c) -> std::string {
		return Greater("Durchhang", 5.0 - (double)LowestY(*c.mSoftBodies[0]), 0.2);
	})

REGISTER_SAMPLE("SoftBody", "soft_cloth_ground", "Tuch faellt auf den Boden und bleibt darauf liegen", 150,
	[](SampleContext &c) {
		c.AddGround();
		SoftBodyCreationSettings s;
		s.mSettings = SoftBodySharedSettings::sCreateCloth(6, 6, 0.2f, 0.0f, 1.0e-4f);
		s.mSettings->CalculateMassFromArea(0.3f);
		s.mPosition = RVec3(0, 1.0f, 0);
		s.mVertexRadius = 0.02f;
		c.AddSoftBody(s);
	},
	[](SampleContext &c) -> std::string {
		float lo = LowestY(*c.mSoftBodies[0]);
		std::string e = Greater("tiefster Vertex", lo, -0.01);
		return e.empty() ? Less("liegt auf", lo, 0.05) : e;
	})

REGISTER_SAMPLE("SoftBody", "soft_cloth_drape", "Tuch faellt ueber eine Kugel und legt sich darum", 200,
	[](SampleContext &c) {
		c.AddGround();
		c.AddSphere(0.35f, RVec3(0, 0.35f, 0), EMotionType::Static);
		SoftBodyCreationSettings s;
		s.mSettings = SoftBodySharedSettings::sCreateCloth(7, 7, 0.18f, 0.0f, 1.0e-3f);
		s.mSettings->CalculateMassFromArea(0.3f);
		s.mPosition = RVec3(0, 1.2f, 0);
		s.mVertexRadius = 0.02f;
		c.AddSoftBody(s);
	},
	[](SampleContext &c) -> std::string {
		SoftBody *b = c.mSoftBodies[0];
		// Die Mitte liegt auf der Kugel (nicht durchgefallen), der Rand haengt herunter.
		double centre = (double)ToVec3(b->GetVertexPosition(24)).y;
		std::string e = Greater("Mitte liegt auf der Kugel", centre, 0.6);
		// Der Rand haengt UNTER der Mitte — das ist der Drapier-Nachweis. Ein
		// absoluter Grenzwert waere nur die Steifigkeit dieses Tuchs gemessen.
		return e.empty() ? Less("Rand unter der Mitte", (double)LowestY(*b), centre - 0.05) : e;
	})

REGISTER_SAMPLE("SoftBody", "soft_volume_cube", "Volumen-Constraint: weicher Wuerfel behaelt sein Volumen", 180,
	[](SampleContext &c) {
		c.AddGround();
		SoftBodyCreationSettings s;
		s.mSettings = SoftBodySharedSettings::sCreateBox(Vec3(0.25f, 0.25f, 0.25f), 1.0e-4f, 0.0f);
		s.mSettings->CalculateMassFromVolume(500.0f);
		s.mPosition = RVec3(0, 1.5f, 0);
		s.mVertexRadius = 0.02f;
		c.AddSoftBody(s);
	},
	[](SampleContext &c) -> std::string {
		return Near("Volumen / Ruhevolumen", (double)c.mSoftBodies[0]->GetVolume() / 0.125, 1.0, 0.15);
	})

REGISTER_SAMPLE("SoftBody", "soft_pressure_ball", "Druck haelt eine Huelle ohne Tetraeder aufgeblasen", 180,
	[](SampleContext &c) {
		c.AddGround();
		SoftBodyCreationSettings s;
		s.mSettings = SoftBodySharedSettings::sCreateSphere(0.3f, 1, 1.0e-5f);
		s.mSettings->CalculateMassFromArea(1.0f);
		s.mPosition = RVec3(0, 1.0f, 0);
		s.mVertexRadius = 0.02f;
		s.mPressure = 1.0f;
		c.AddSoftBody(s);
	},
	[](SampleContext &c) -> std::string {
		SoftBody *b = c.mSoftBodies[0];
		double rest = (double)b->GetSettings().mSettings->CalculateVolume();
		return Near("Volumen / Ruhevolumen", (double)b->GetVolume() / rest, 1.0, 0.15);
	})

REGISTER_SAMPLE("SoftBody", "soft_push_rigid", "Impulserhalt: weicher Wuerfel stoesst eine Kiste an", 120,
	[](SampleContext &c) {
		c.mSystem.SetGravity(Vec3::sZero());
		BodyID box = c.AddBox(Vec3(0.2f, 0.2f, 0.2f), RVec3(0.6f, 0, 0));
		c.Get(box)->GetMotionProperties()->SetInverseMass(1.0f / 2.0f);
		c.mTracked.push_back(box);
		SoftBodyCreationSettings s;
		s.mSettings = SoftBodySharedSettings::sCreateBox(Vec3(0.2f, 0.2f, 0.2f), 1.0e-5f, 0.0f);
		s.mSettings->CalculateMassFromVolume(5.0f / 0.064f);
		s.mPosition = RVec3(-0.6f, 0, 0);
		s.mVertexRadius = 0.02f;
		s.mGravityFactor = 0.0f;
		s.mLinearDamping = 0.0f;
		c.AddSoftBody(s)->SetLinearVelocity(Vec3(2.0f, 0, 0));
	},
	[](SampleContext &c) -> std::string {
		SoftBody *b = c.mSoftBodies[0];
		double v_box = (double)c.Get(c.mTracked[0])->GetLinearVelocity().x;
		std::string e = Greater("Kiste bewegt sich", v_box, 0.3);
		if (!e.empty()) return e;
		double p = (double)b->GetTotalMass() * b->GetCenterOfMassVelocity().x + 2.0 * v_box;
		return Near("Impuls (5 kg * 2 m/s)", p, 10.0, 2.5);
	})

REGISTER_SAMPLE("SoftBody", "soft_on_moving_platform", "Tuch auf einer kinematisch bewegten Plattform bleibt oben", 150,
	[](SampleContext &c) {
		BodyCreationSettings bs(new BoxShape(Vec3(1.0f, 0.1f, 1.0f)), RVec3(0, 0, 0), Quat::sIdentity(),
		                        EMotionType::Kinematic, LAYER_MOVING);
		bs.mLinearVelocity = Vec3(0.5f, 0, 0);
		c.mTracked.push_back(c.mSystem.CreateAndAddBody(bs));
		SoftBodyCreationSettings s;
		s.mSettings = SoftBodySharedSettings::sCreateCloth(5, 5, 0.2f, 0.0f, 1.0e-4f);
		s.mSettings->CalculateMassFromArea(0.5f);
		s.mPosition = RVec3(0, 0.5f, 0);
		s.mVertexRadius = 0.02f;
		s.mFriction = 1.0f;
		c.AddSoftBody(s);
	},
	[](SampleContext &c) -> std::string {
		SoftBody *b = c.mSoftBodies[0];
		std::string e = Greater("liegt auf der Plattform", (double)LowestY(*b), 0.05);
		// Reibung nimmt das Tuch mit — nicht vollstaendig, aber messbar.
		return e.empty() ? Greater("Mitnahme in x", (double)ToVec3(b->GetWorldCenterOfMass()).x, 0.05) : e;
	})
