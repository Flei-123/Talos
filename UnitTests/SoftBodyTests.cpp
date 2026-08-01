// UnitTests/SoftBodyTests.cpp — §18 S23: Soft Bodies (XPBD).
#include "TestWorld.h"
#include "../Tal/Physics/SoftBody/SoftBody.h"
#include <cstdio>

namespace {

// Groesste relative Dehnung ueber alle Kanten. Das ist DIE Kennzahl fuer einen
// Positions-Solver: ein Netz, das sich um 30 % dehnt, ist kein Stoff mehr.
float MaxEdgeStretch(const SoftBody &inBody, const SoftBodySharedSettings &inShared)
{
	float worst = 0.0f;
	for (const SoftBodySharedSettings::Edge &e : inShared.mEdges)
	{
		if (e.mRestLength < 1.0e-6f) continue;
		float len = (inBody.GetVertices()[e.mV[0]].mPosition - inBody.GetVertices()[e.mV[1]].mPosition).Length();
		worst = Max(worst, Abs(len - e.mRestLength) / e.mRestLength);
	}
	return worst;
}

float LowestVertexY(const SoftBody &inBody)
{
	float lo = 1.0e30f;
	for (uint i = 0; i < inBody.GetVertexCount(); ++i) lo = Min(lo, (float)ToVec3(inBody.GetVertexPosition(i)).y);
	return lo;
}

} // anonymous

// ================================================================ Topologie
TEST_CASE("S23 SoftBody", "CreateEdges dedupliziert jede Kante genau einmal")
{
	// 3x3-Gitter: 12 Randkanten + 4 innere + 4 Diagonalen der Zellen.
	// Formel Gitter n x n: 2*n*(n-1) Achsen-Kanten + (n-1)^2 Diagonalen.
	Ref<SoftBodySharedSettings> s = SoftBodySharedSettings::sCreateCloth(3, 3, 0.5f);
	uint expected = 2 * 3 * 2 + 2 * 2;
	CHECK(s->mVertices.size() == 9);
	CHECK(s->mFaces.size() == 8);
	CHECK_MSG(s->mEdges.size() == expected, "doppelte Kante = doppelte Steifigkeit");

	// Keine Kante zweimal, keine Kante mit sich selbst.
	for (uint i = 0; i < s->mEdges.size(); ++i)
	{
		CHECK(s->mEdges[i].mV[0] != s->mEdges[i].mV[1]);
		for (uint j = i + 1; j < s->mEdges.size(); ++j)
		{
			bool same = (s->mEdges[i].mV[0] == s->mEdges[j].mV[0] && s->mEdges[i].mV[1] == s->mEdges[j].mV[1])
			         || (s->mEdges[i].mV[0] == s->mEdges[j].mV[1] && s->mEdges[i].mV[1] == s->mEdges[j].mV[0]);
			CHECK(!same);
		}
	}
	// Biegung nur an INNEREN Kanten (zwei Dreiecke). Bei 3x3: 4 innere Achsen-
	// kanten + 4 Zelldiagonalen = 8.
	CHECK(s->mBendConstraints.size() == 8);
}

TEST_CASE("S23 SoftBody", "Validate faengt kaputte Topologie")
{
	Ref<SoftBodySharedSettings> s = SoftBodySharedSettings::sCreateCloth(3, 3, 0.5f);
	CHECK(s->Validate().empty());
	s->mEdges[0].mV[1] = 999;
	CHECK(!s->Validate().empty());
}

TEST_CASE("S23 SoftBody", "Box-Generator: Volumen und Orientierung stimmen")
{
	Ref<SoftBodySharedSettings> s = SoftBodySharedSettings::sCreateBox(Vec3(0.5f, 0.5f, 0.5f));
	// 1 m Kantenlaenge -> 1 m^3, POSITIV (Normalen nach aussen).
	CHECK_NEAR(s->CalculateVolume(), 1.0, 1.0e-5);
	// 5 Tetraeder muessen dasselbe Volumen ergeben.
	double tet = 0.0;
	for (const SoftBodySharedSettings::Volume &v : s->mVolumeConstraints) tet += Abs((double)v.mSixRestVolume) / 6.0;
	CHECK_NEAR(tet, 1.0, 1.0e-5);
}

// ================================================================ Dynamik
TEST_CASE("S23 SoftBody", "Freier Fall: der Schwerpunkt faellt wie ein Massenpunkt")
{
	World w;
	SoftBodyCreationSettings cs;
	cs.mSettings = SoftBodySharedSettings::sCreateCloth(4, 4, 0.25f);
	cs.mPosition = RVec3(0, 100, 0);
	cs.mLinearDamping = 0.0f;
	Ref<SoftBody> body = new SoftBody(cs, w.mSystem);
	body->AddToPhysicsSystem();

	w.Step(60);
	double drop = 100.0 - (double)ToVec3(body->GetWorldCenterOfMass()).y;
	// Wie beim Rigid Body (§2.2) laeuft der semi-implizite Euler um
	// g*h_substep*t/2 vor; h_substep = 1/(60*5).
	double expected = 4.905 + 9.81 / 300.0 / 2.0;
	CHECK_NEAR(drop, expected, 0.01);
	CHECK(MaxEdgeStretch(*body, *cs.mSettings) < 1.0e-3f);   // freier Fall dehnt nichts
}

TEST_CASE("S23 SoftBody", "Aufgehaengtes Tuch dehnt sich unter Eigengewicht kaum")
{
	World w;
	SoftBodyCreationSettings cs;
	cs.mSettings = SoftBodySharedSettings::sCreateCloth(6, 6, 0.2f, 0.0f, 1.0e-4f, 4 /* ganze Reihe z=0 */);
	cs.mSettings->CalculateMassFromArea(0.3f);
	cs.mPosition = RVec3(0, 5, 0);
	cs.mLinearDamping = 3.0f;                  // ins Gleichgewicht, nicht in die Momentaufnahme
	Ref<SoftBody> body = new SoftBody(cs, w.mSystem);
	body->AddToPhysicsSystem();

	w.Step(600);
	float stretch = MaxEdgeStretch(*body, *cs.mSettings);
	std::printf("    [Tuch] Dehnung %.5f, Durchhang %.3f m, Aufhaengung bei y=%.5f\n",
	            stretch, 5.0f - LowestVertexY(*body), (float)ToVec3(body->GetVertexPosition(0)).y);
	CHECK_MSG(stretch < 0.02f, "haengendes Tuch darf nicht ausleiern");
	// Die fixierte Reihe MUSS stehen bleiben (Wurzel-Nachziehen darf sie nicht mitnehmen).
	CHECK_NEAR((float)ToVec3(body->GetVertexPosition(0)).y, 5.0, 1.0e-4);
	CHECK(LowestVertexY(*body) < 5.0f - 0.2f);
}

TEST_CASE("S23 SoftBody", "XPBD: Dehnung = Compliance * Kraft, unabhaengig von der Substep-Zahl")
{
	// DAS ist der Grund fuer XPBD statt Federn. Im Gleichgewicht gilt exakt
	//     C = -alpha * lambda = -compliance * f,
	// also Dehnung = compliance * Zugkraft — und zwar UNABHAENGIG von h.
	// Eine Federkonstante liefert das nicht: sie wirkt bei 60 Hz anders als bei
	// 600 Hz. Aufbau: ein fixierter Punkt, 1 kg daran, eine Kante.
	const float mass = 1.0f, compliance = 1.0e-4f;
	auto run = [&](uint inSubsteps) {
		World w;
		Ref<SoftBodySharedSettings> s = new SoftBodySharedSettings();
		s->AddVertex(Vec3(0, 0, 0), 0.0f);
		s->AddVertex(Vec3(0, -1, 0), 1.0f / mass);
		s->AddEdge(0, 1, compliance);
		SoftBodyCreationSettings cs;
		cs.mSettings = s;
		cs.mPosition = RVec3(0, 10, 0);
		cs.mNumSubsteps = inSubsteps;
		cs.mLinearDamping = 6.0f;               // schnell in die Ruhelage
		Ref<SoftBody> b = new SoftBody(cs, w.mSystem);
		b->AddToPhysicsSystem();
		w.Step(600);
		return (double)(b->GetVertices()[0].mPosition - b->GetVertices()[1].mPosition).Length() - 1.0;
	};
	double expected = (double)compliance * mass * 9.81;
	double s2 = run(2), s20 = run(20);
	std::printf("    [XPBD] Dehnung analytisch %.6f m | 2 Substeps %.6f | 20 Substeps %.6f\n", expected, s2, s20);
	// 2 Substeps liegen 5 % unter dem Sollwert: mit EINER Iteration je Substep
	// erreicht lambda das Gleichgewicht nicht ganz. 20 Substeps treffen auf 0,6 %.
	// Entscheidend ist, dass beide DENSELBEN Wert anpeilen — eine Federkonstante
	// laege hier um Groessenordnungen auseinander.
	CHECK_NEAR(s2, expected, 0.06 * expected);
	CHECK_NEAR(s20, expected, 0.02 * expected);
}

TEST_CASE("S23 SoftBody", "Biegesteifigkeit: steifes Tuch haengt weniger durch")
{
	// ZWEI Reihen fixieren, nicht eine. Grund (im Diagnoselauf gemessen): eine
	// Randkante gehoert nur EINEM Dreieck, hat also kein Dihedral. Ein an einer
	// Reihe aufgehaengtes Tuch klappt deshalb als starre, vollkommen FLACHE
	// Flaeche herunter — Winkelfehler 0,2 Grad, Durchhang trotzdem 1,00 m. Der
	// Bend-Constraint ist dabei nicht wirkungslos, er wird nur nicht verletzt.
	auto sag = [](float inBendCompliance) {
		World w;
		SoftBodyCreationSettings cs;
		cs.mSettings = SoftBodySharedSettings::sCreateCloth(6, 6, 0.2f, 0.0f, inBendCompliance);
		cs.mSettings->CalculateMassFromArea(0.3f);
		for (uint i = 0; i < 12; ++i) cs.mSettings->mVertices[i].mInvMass = 0.0f;   // Reihen z=0 und z=1
		cs.mPosition = RVec3(0, 5, 0);
		cs.mLinearDamping = 3.0f;
		Ref<SoftBody> b = new SoftBody(cs, w.mSystem);
		b->AddToPhysicsSystem();
		w.Step(600);
		return 5.0 - (double)LowestVertexY(*b);
	};
	double stiff = sag(1.0e-7f);       // Blech
	double soft = sag(1.0f);           // Seide
	std::printf("    [Bend] Durchhang steif %.3f m, weich %.3f m\n", stiff, soft);
	CHECK_MSG(stiff < soft, "Biegesteifigkeit muss den Durchhang verringern");
	CHECK(stiff < 0.5 * soft);
}

// ================================================================ Kollision
TEST_CASE("S23 SoftBody", "Tuch faellt nicht durch den Boden")
{
	World w;
	w.AddGround();
	SoftBodyCreationSettings cs;
	cs.mSettings = SoftBodySharedSettings::sCreateCloth(6, 6, 0.2f, 0.0f, 1.0e-4f);
	cs.mSettings->CalculateMassFromArea(0.3f);
	cs.mPosition = RVec3(0, 1.0f, 0);
	cs.mVertexRadius = 0.02f;
	Ref<SoftBody> body = new SoftBody(cs, w.mSystem);
	body->AddToPhysicsSystem();

	w.Step(120);
	float lo = LowestVertexY(*body);
	std::printf("    [Kollision] tiefster Vertex %.4f m, Kontakte %u\n", lo, body->GetNumCollisions());
	CHECK_MSG(lo > -0.01f, "Tuch ist durch den Boden gefallen");
	CHECK(lo < 0.05f);                         // liegt auch wirklich auf
	CHECK(body->GetNumCollisions() > 0);
}

TEST_CASE("S23 SoftBody", "Volumen-Constraint: der Wuerfel bleibt ein Wuerfel")
{
	auto drop = [](float inVolumeCompliance) {
		World w;
		w.AddGround();
		SoftBodyCreationSettings cs;
		cs.mSettings = SoftBodySharedSettings::sCreateBox(Vec3(0.25f, 0.25f, 0.25f), 1.0e-4f, inVolumeCompliance);
		cs.mSettings->CalculateMassFromVolume(500.0f);
		cs.mPosition = RVec3(0, 1.5f, 0);
		cs.mVertexRadius = 0.02f;
		Ref<SoftBody> b = new SoftBody(cs, w.mSystem);
		b->AddToPhysicsSystem();
		w.Step(180);
		return (double)b->GetVolume() / 0.125;
	};
	double stiff = drop(0.0f);
	std::printf("    [Volumen] Rest-Volumen nach Aufprall: %.3f (Soll 1,0)\n", stiff);
	CHECK_MSG(stiff > 0.8, "Wuerfel ist kollabiert");
	CHECK(stiff < 1.2);
}

TEST_CASE("S23 SoftBody", "Druck haelt eine Huelle ohne Tetraeder aufgeblasen")
{
	World w;
	w.AddGround();
	SoftBodyCreationSettings cs;
	cs.mSettings = SoftBodySharedSettings::sCreateSphere(0.3f, 1, 1.0e-5f);
	cs.mSettings->CalculateMassFromArea(1.0f);
	cs.mPosition = RVec3(0, 1.0f, 0);
	cs.mVertexRadius = 0.02f;
	cs.mPressure = 1.0f;
	Ref<SoftBody> body = new SoftBody(cs, w.mSystem);
	body->AddToPhysicsSystem();
	float rest = body->GetVolume();
	w.Step(180);
	double ratio = (double)body->GetVolume() / (double)rest;
	std::printf("    [Druck] Volumen nach Aufprall: %.3f x Ruhevolumen\n", ratio);
	CHECK(ratio > 0.85);
	CHECK(ratio < 1.15);
}

TEST_CASE("S23 SoftBody", "Gegenimpuls: Impulserhalt beim Stoss gegen einen Rigid Body")
{
	// Ohne Schwerkraft, damit die Messung wirklich den Stoss misst: ein weicher
	// Wuerfel (5 kg) fliegt mit 2 m/s gegen eine freie Kiste (2 kg).
	World w;
	w.mSystem.SetGravity(Vec3::sZero());
	BodyID box = w.AddBox(Vec3(0.2f, 0.2f, 0.2f), RVec3(0.6f, 0, 0));
	w.mSystem.TryGetBody(box)->GetMotionProperties()->SetInverseMass(1.0f / 2.0f);

	SoftBodyCreationSettings cs;
	cs.mSettings = SoftBodySharedSettings::sCreateBox(Vec3(0.2f, 0.2f, 0.2f), 1.0e-5f, 0.0f);
	cs.mSettings->CalculateMassFromVolume(5.0f / 0.064f);        // 5 kg
	cs.mPosition = RVec3(-0.6f, 0, 0);
	cs.mVertexRadius = 0.02f;
	cs.mGravityFactor = 0.0f;
	cs.mLinearDamping = 0.0f;
	Ref<SoftBody> body = new SoftBody(cs, w.mSystem);
	body->AddToPhysicsSystem();
	body->SetLinearVelocity(Vec3(2.0f, 0, 0));

	float p_before = body->GetTotalMass() * 2.0f;
	uint contacts = 0;
	for (uint i = 0; i < 120; ++i) { w.Step(1); contacts = Max(contacts, body->GetNumCollisions()); }
	float v_box = w.mSystem.TryGetBody(box)->GetLinearVelocity().x;
	float p_after = body->GetTotalMass() * body->GetCenterOfMassVelocity().x + 2.0f * v_box;
	std::printf("    [Reaktion] Masse %.2f kg | Kiste %.3f m/s | Impuls vorher %.3f, nachher %.3f (%.1f %%)\n",
	            body->GetTotalMass(), v_box, p_before, p_after, 100.0f * p_after / p_before);
	CHECK(contacts > 0);
	CHECK_MSG(v_box > 0.3f, "Rigid Body hat keinen Gegenimpuls bekommen");
	CHECK_MSG(Abs(p_after - p_before) < 0.25f * p_before, "Impulserhalt verletzt");
}

// ================================================================ Skinning
TEST_CASE("S23 SoftBody", "Skinning: harte Bindung folgt der Animation, MaxDistance begrenzt den Rest")
{
	World w;
	Ref<SoftBodySharedSettings> s = SoftBodySharedSettings::sCreateCloth(4, 4, 0.2f);
	// Vertex 0 hart an Gelenk 0, Vertex 1 mit 5 cm Spielraum.
	SoftBodySharedSettings::SkinnedVertex sv;
	sv.mVertex = 0; sv.mNumWeights = 1; sv.mWeights[0] = { 0, 1.0f }; sv.mMaxDistance = 0.0f;
	s->mSkinnedVertices.push_back(sv);
	sv.mVertex = 1; sv.mMaxDistance = 0.05f;
	s->mSkinnedVertices.push_back(sv);
	CHECK(s->Validate().empty());

	SoftBodyCreationSettings cs;
	cs.mSettings = s;
	cs.mPosition = RVec3(0, 5, 0);
	Ref<SoftBody> body = new SoftBody(cs, w.mSystem);
	body->AddToPhysicsSystem();

	// Gelenk 0 verschiebt sich um 1 m nach oben.
	Mat44 joint = Mat44::sTranslation(Vec3(0, 1, 0));
	body->SkinVertices(&joint, 1, true);
	CHECK_NEAR(body->GetVertices()[0].mPosition.y, s->mVertices[0].mPosition.y + 1.0f, 1.0e-5);

	// Nach 60 Ticks Schwerkraft: der harte Vertex klebt am Ziel, der weiche
	// haengt hoechstens MaxDistance darunter.
	w.Step(60);
	body->SkinVertices(&joint, 1, false);
	w.Step(1);
	Vec3 t0 = body->GetSkinnedPositions()[0], t1 = body->GetSkinnedPositions()[1];
	CHECK_NEAR((body->GetVertices()[0].mPosition - t0).Length(), 0.0, 1.0e-5);
	CHECK((body->GetVertices()[1].mPosition - t1).Length() <= 0.05f + 1.0e-4f);
}

// ================================================================ Determinismus
TEST_CASE("S23 SoftBody", "Z1 Determinismus: zweimal derselbe Lauf, derselbe Hash")
{
	auto run = []() {
		World w;
		w.AddGround();
		SoftBodyCreationSettings cs;
		cs.mSettings = SoftBodySharedSettings::sCreateBox(Vec3(0.25f, 0.25f, 0.25f), 1.0e-4f, 0.0f);
		cs.mSettings->CalculateMassFromVolume(500.0f);
		cs.mPosition = RVec3(0.1f, 1.5f, -0.2f);
		cs.mVertexRadius = 0.02f;
		Ref<SoftBody> b = new SoftBody(cs, w.mSystem);
		b->AddToPhysicsSystem();
		w.Step(120);
		return b->GetStateHash();
	};
	CHECK(run() == run());
}

TEST_CASE("S23 SoftBody", "Z2 Rollback: SaveState/RestoreState reproduziert bitgenau")
{
	World w;
	w.AddGround();
	SoftBodyCreationSettings cs;
	cs.mSettings = SoftBodySharedSettings::sCreateCloth(5, 5, 0.2f, 0.0f, 1.0e-4f);
	cs.mSettings->CalculateMassFromArea(0.5f);
	cs.mPosition = RVec3(0, 0.8f, 0);
	cs.mVertexRadius = 0.02f;
	Ref<SoftBody> body = new SoftBody(cs, w.mSystem);
	body->AddToPhysicsSystem();

	w.Step(40);
	StreamOutBuffer soft_state, world_state;
	body->SaveState(soft_state);
	w.mSystem.SaveState(world_state);

	w.Step(40);
	uint64 expected = body->GetStateHash();

	StreamInBuffer si_soft(soft_state.mData), si_world(world_state.mData);
	CHECK(body->RestoreState(si_soft));
	CHECK(w.mSystem.RestoreState(si_world));
	w.Step(40);
	CHECK_MSG(body->GetStateHash() == expected, "Rollback nicht bitgenau");
}

TEST_CASE("S23 SoftBody", "RestoreState mit falscher Vertexzahl schlaegt sauber fehl")
{
	World w;
	SoftBodyCreationSettings cs;
	cs.mSettings = SoftBodySharedSettings::sCreateCloth(4, 4, 0.2f);
	cs.mPosition = RVec3(0, 5, 0);
	Ref<SoftBody> a = new SoftBody(cs, w.mSystem);
	StreamOutBuffer st;
	a->SaveState(st);

	SoftBodyCreationSettings cs2 = cs;
	cs2.mSettings = SoftBodySharedSettings::sCreateCloth(5, 5, 0.2f);
	Ref<SoftBody> b = new SoftBody(cs2, w.mSystem);
	StreamInBuffer si(st.mData);
	CHECK(!b->RestoreState(si));                 // §13.9: kein Absturz, sauberes false
}

// ================================================================ Debug §12.1
namespace {

class SoftCountingRenderer final : public DebugRenderer
{
public:
	void DrawLine(const RVec3 &, const RVec3 &, Color inColor) override
	{ ++mLines; if (inColor.GetUInt32() == Color::sRed().GetUInt32()) ++mRedLines; }
	void DrawTriangle(const RVec3 &, const RVec3 &, const RVec3 &, Color, ECastShadow) override { ++mTriangles; }
	void DrawText3D(const RVec3 &, const std::string &, Color, float) override {}
	uint mLines = 0, mRedLines = 0, mTriangles = 0;
};

} // anonymous

TEST_CASE("S23 SoftBody", "Debug-Draw: Flaechen, Kanten und fixierte Vertices werden sichtbar")
{
	World w;
	SoftBodyCreationSettings cs;
	cs.mSettings = SoftBodySharedSettings::sCreateCloth(4, 4, 0.2f, 0.0f, 1.0e-4f, 4);
	cs.mPosition = RVec3(0, 5, 0);
	Ref<SoftBody> body = new SoftBody(cs, w.mSystem);
	body->AddToPhysicsSystem();
	w.Step(30);

	SoftCountingRenderer r;
	SoftBodyDrawSettings ds;
	ds.mDrawEdges = true;
	body->Draw(&r, ds);
	CHECK(r.mTriangles == cs.mSettings->mFaces.size());
	CHECK(r.mLines >= cs.mSettings->mEdges.size());     // Kanten + Marker der fixierten Reihe
	CHECK(r.mRedLines == 0);                            // nichts ist um mehr als 5 % gedehnt

	// Abgeschaltet zeichnet es NICHTS — sonst waere die Einstellung Zierrat.
	SoftCountingRenderer r2;
	SoftBodyDrawSettings off;
	off.mDrawFaces = false; off.mDrawFixedVertices = false;
	body->Draw(&r2, off);
	CHECK(r2.mLines == 0);
	CHECK(r2.mTriangles == 0);
}
