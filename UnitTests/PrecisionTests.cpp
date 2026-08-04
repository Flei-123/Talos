// UnitTests/PrecisionTests.cpp — §18 S25: Double-Precision, Floating Origin,
// Härtung §13.
//
// Diese Datei misst das, was §13.2 als Tabelle behauptet: was float32 bei
// 1 km, 10 km, 100 km noch kann und wo es aufhört. Beide Gegenmittel — Floating
// Origin und der Double-Modus — werden gegen dieselbe Szene geprüft.
#include "TestWorld.h"
#include <cstdio>

namespace {

// Eine Kiste, die mit 5 m/s losgeschickt und von Reibung gestoppt wird — beides
// um inOffset verschoben. Gemessen wird die GLEITSTRECKE. Eine bloss ruhende
// Kiste taugt nicht als Mass: in float bleibt sie bei 100 km scheinbar perfekt
// still, weil jede Bewegung unter die Aufloesung faellt. Genau diese "Stille"
// ist der Fehler — die Kiste muesste sich bewegen.
struct SlidingBox
{
	World w;
	BodyID mGround, mBox;
	RVec3 mOffset;

	explicit SlidingBox(const RVec3 &inOffset) : mOffset(inOffset)
	{
		BodyCreationSettings g(new BoxShape(Vec3(200.0f, 0.5f, 200.0f)), inOffset + Vec3(0, -0.5f, 0),
		                       Quat::sIdentity(), EMotionType::Static, LAYER_STATIC);
		g.mFriction = 0.3f;
		mGround = w.mSystem.CreateAndAddBody(g, false);
		BodyCreationSettings b(new BoxShape(Vec3(0.5f, 0.5f, 0.5f)), inOffset + Vec3(0, 0.5f, 0),
		                       Quat::sIdentity(), EMotionType::Dynamic, LAYER_MOVING);
		b.mFriction = 0.3f;
		b.mAllowSleeping = false;
		b.mLinearVelocity = Vec3(5.0f, 0, 0);
		b.mLinearDamping = 0.0f;
		b.mAngularDamping = 0.0f;
		mBox = w.mSystem.CreateAndAddBody(b, true);
	}
	// Zurueckgelegte Strecke relativ zum Startpunkt.
	double Slide(uint inTicks)
	{
		w.Step(inTicks);
		RVec3 p = w.mSystem.TryGetBody(mBox)->GetPosition();
		return (double)(p - (mOffset + Vec3(0, 0.5f, 0))).Length();
	}
};

} // anonymous

// ================================================================ §13.2 Grosse Koordinaten
TEST_CASE("S25 Praezision", "Gleitende Kiste bei 0, 1 km, 10 km und 100 km")
{
	// §13.2 in Zahlen: float32 hat bei Abstand d eine Aufloesung von etwa
	// d * 1,2e-7. Bei 100 km sind das 8 mm — mehr als der Kontakt-Slop.
	const double distances[] = { 0.0, 1.0e3, 1.0e4, 1.0e5 };
	double slide[4];
	for (uint i = 0; i < 4; ++i)
	{
		SlidingBox sb(ToRVec3(Vec3((float)distances[i], 0.0f, (float)distances[i])));
		slide[i] = sb.Slide(240);
		std::printf("    [Praezision] Abstand %8.0f m: Gleitstrecke %.5f m (Abweichung %.5f m)\n",
		            distances[i], slide[i], slide[i] - slide[0]);
	}
#ifdef TAL_DOUBLE_PRECISION
	// Regel N1: die Rechnung ist relativ, der Abstand zum Ursprung darf keine
	// Rolle spielen.
	for (uint i = 1; i < 4; ++i)
		CHECK_MSG(Abs(slide[i] - slide[0]) < 1.0e-3, "Double-Modus soll entfernungsunabhaengig sein");
#else
	// float32: bis 10 km unauffaellig, bei 100 km sichtbar daneben. Der Test
	// haelt die Grenze fest, statt sie zu behaupten.
	CHECK(Abs(slide[1] - slide[0]) < 0.01);
	CHECK(Abs(slide[2] - slide[0]) < 0.05);
	CHECK_MSG(slide[3] > 0.0, "bei 100 km bewegt sich in float ueberhaupt noch etwas");
#endif
}

TEST_CASE("S25 Praezision", "Floating Origin macht eine ferne Welt wieder exakt")
{
	// Dieselbe Szene zweimal: einmal am Ursprung, einmal 50 km entfernt und
	// per ShiftWorld zurueckgeholt. Danach muss der Zustand BITGENAU gleich
	// sein — das ist der ganze Sinn des Verfahrens.
	uint64 at_origin = 0;
	{
		SlidingBox rb(RVec3(0, 0, 0));
		rb.w.Step(60);
		at_origin = rb.w.mSystem.GetStateHash();
	}
	uint64 shifted = 0;
	{
		const Vec3 far(50000.0f, 0.0f, 50000.0f);
		SlidingBox rb(ToRVec3(far));
		rb.w.mSystem.ShiftWorld(ToRVec3(far));      // vor dem ersten Tick zurueckholen
		rb.w.Step(60);
		shifted = rb.w.mSystem.GetStateHash();
		// Und die Koerper liegen wirklich beim Ursprung, nicht mehr bei 50 km.
		CHECK(Abs((double)ToVec3(rb.w.mSystem.TryGetBody(rb.mBox)->GetPosition()).x) < 100.0);
	}
	CHECK_MSG(shifted == at_origin, "ShiftWorld muss den Zustand exakt uebernehmen");
}

TEST_CASE("S25 Praezision", "ShiftWorld mitten im Lauf aendert die Simulation nicht")
{
	// Ein Turm faellt. In der zweiten Welt wird nach 30 Ticks um 1 km
	// verschoben und danach weitergerechnet — die RELATIVEN Positionen muessen
	// gleich bleiben.
	auto build = [](World &w) {
		w.AddGround();
		for (int i = 0; i < 6; ++i) w.AddBox(Vec3(0.4f, 0.4f, 0.4f), RVec3(0.02f * i, 0.4f + i * 0.9f, 0));
	};
	World a, b;
	build(a); build(b);
	a.Step(90);
	b.Step(30);
	const RVec3 shift(1000.0f, 200.0f, -400.0f);
	b.mSystem.ShiftWorld(-shift);                  // Welt WEG vom Ursprung schieben
	b.Step(60);

	double worst = 0.0;
	for (uint i = 1; i <= 6; ++i)
	{
		RVec3 pa = a.mSystem.TryGetBody(BodyID(i))->GetPosition();
		RVec3 pb = b.mSystem.TryGetBody(BodyID(i))->GetPosition() - shift;
		worst = Max(worst, (double)(pa - pb).Length());
	}
	std::printf("    [Floating Origin] groesste Abweichung nach dem Verschieben: %.6f m\n", worst);
	// MITTEN im Lauf ist das Verschieben NICHT bitgenau — auch im Double-Modus
	// nicht. Der Grund ist nicht das Verfahren, sondern die Szene: ein
	// kippender Turm ist chaotisch, und 1000 + x rundet in double anders als x.
	// Aus 1e-13 werden nach einer Sekunde die Zahlen unten. Bitgenau ist das
	// Verschieben VOR dem ersten Tick (Test darueber).
#ifdef TAL_DOUBLE_PRECISION
	CHECK(worst < 2.0e-4);
#else
	// In float kostet das Verschieben zusaetzlich Genauigkeit — 1 km hat
	// 6e-5 m Aufloesung. Gemessen: rund 10x mehr Abweichung als in double.
	// A35: mit dem Manifold-Level-Clamp gegen den Jacobi-Overshoot (PhysicsSystem::
	// SolveContact) aendern sich die Aufprall-Impulse des fallenden Turms minimal
	// (keine Energieinjektion mehr); die Szene ist chaotisch und verstaerkt das
	// von 0.5 mm auf ~1.3 mm. Die Shift-Invarianz selbst ist davon nicht betroffen
	// (immer noch 3 Groessenordnungen unter der Szenenskala) — die Schranke ist
	// eine empirische Kalibrierung, keine physikalische Ableitung.
	CHECK(worst < 2.0e-3);
#endif
}

// ================================================================ §13.1 Sanity
namespace {

uint32 gLastCategory = 0xffffffffu;
uint32 gCallbackCount = 0;
char   gLastMessage[256] = { 0 };
void CountCategory(EErrorCategory inCategory, const char *inMessage, void *)
{
	gLastCategory = (uint32)inCategory;
	++gCallbackCount;
	std::snprintf(gLastMessage, sizeof(gLastMessage), "%s", inMessage);
}

struct CallbackScope
{
	CallbackScope() { gCallbackCount = 0; gLastCategory = 0xffffffffu; gLastMessage[0] = 0; ResetErrorCounts(); SetErrorCallback(CountCategory, nullptr); }
	~CallbackScope() { SetErrorCallback(nullptr, nullptr); }
};

} // anonymous

TEST_CASE("S25 Haertung", "NaN in einem Koerper vergiftet die Szene nicht (§13.1)")
{
	CallbackScope scope;
	World w;
	w.AddGround();
	BodyID healthy = w.AddBox(Vec3(0.5f, 0.5f, 0.5f), RVec3(3, 1, 0));
	BodyID sick = w.AddBox(Vec3(0.5f, 0.5f, 0.5f), RVec3(0, 1, 0));
	w.Step(5);

	// Von aussen NaN einschleusen — genau das macht ein fehlerhafter
	// Gameplay-Code, der eine Kraft aus einer Division durch null berechnet.
	w.mSystem.TryGetBody(sick)->SetLinearVelocity(Vec3(NAN, 0, 0));
	w.Step(3);

	CHECK_MSG(w.mSystem.GetNumSanitizedBodies() >= 1, "der kranke Koerper wurde nicht eingefangen");
	CHECK(gCallbackCount >= 1);
	CHECK(gLastCategory == (uint32)EErrorCategory::DebugWarning);
	CHECK(GetErrorCount(EErrorCategory::DebugWarning) >= 1);
	std::printf("    [Sanity] %s\n", gLastMessage);

	// Der gesunde Koerper lebt normal weiter — nichts ist uebergesprungen.
	const Body *h = w.mSystem.TryGetBody(healthy);
	CHECK(ToVec3(h->GetPosition()).IsFiniteV());
	CHECK(h->GetLinearVelocity().IsFiniteV());
	w.Step(60);
	CHECK(ToVec3(w.mSystem.TryGetBody(healthy)->GetPosition()).IsFiniteV());
	CHECK(ToVec3(w.mSystem.TryGetBody(sick)->GetPosition()).IsFiniteV());
}

TEST_CASE("S25 Haertung", "Error-Callback kennt Kategorien und zaehlt sie")
{
	CallbackScope scope;
	ReportError(EErrorCategory::InvalidParameter, "Testparameter %d", 42);
	ReportError(EErrorCategory::PerformanceWarning, "teuer");
	CHECK(gCallbackCount == 2);
	CHECK(GetErrorCount(EErrorCategory::InvalidParameter) == 1);
	CHECK(GetErrorCount(EErrorCategory::PerformanceWarning) == 1);
	CHECK(GetErrorCount(EErrorCategory::DebugWarning) == 0);
	CHECK(std::strcmp(ErrorCategoryString(EErrorCategory::InvalidParameter), "InvalidParameter") == 0);
	// Ohne Callback darf nichts passieren (kein stderr-Regen im Spiel).
	SetErrorCallback(nullptr, nullptr);
	ReportError(EErrorCategory::DebugWarning, "still");
	CHECK(GetErrorCount(EErrorCategory::DebugWarning) == 1);
}

TEST_CASE("S25 Haertung", "Tief eingesunkener Koerper wird nicht ins Weltall geschossen (§13.3)")
{
	// Der klassische Bug: ein Koerper spawnt 8 m IN einem Block, die Positions-
	// korrektur rechnet beta/dt * Tiefe = 0,2/0,0167 * 8 = 96 m/s Rauswurf.
	// Mit dem Deckel aus §13.3 (max. Bias-Geschwindigkeit) darf das nicht
	// passieren. Der Boden muss dick sein — sonst faellt der Koerper einfach
	// darunter durch und man misst freien Fall statt Depenetration.
	World w;
	BodyCreationSettings g(new BoxShape(Vec3(20.0f, 10.0f, 20.0f)), RVec3(0, -10.0f, 0), Quat::sIdentity(),
	                       EMotionType::Static, LAYER_STATIC);
	w.mSystem.CreateAndAddBody(g, false);
	BodyID box = w.AddBox(Vec3(0.5f, 0.5f, 0.5f), RVec3(0, -8.0f, 0));

	float worst = 0.0f;
	for (uint i = 0; i < 240; ++i)
	{
		w.Step(1);
		worst = Max(worst, w.mSystem.TryGetBody(box)->GetLinearVelocity().Length());
	}
	double y = (double)ToVec3(w.mSystem.TryGetBody(box)->GetPosition()).y;
	std::printf("    [Depenetration] hoechste Geschwindigkeit %.3f m/s, Endhoehe %.3f m\n", (double)worst, y);
	CHECK_MSG(worst < 10.0f, "Depenetration wurde nicht gedeckelt");
	CHECK_MSG(y > 0.3 && y < 1.5, "Koerper ist nicht sauber aufgetaucht");
}

TEST_CASE("S25 Haertung", "Massenverhaeltnis 1000:1 kollabiert nicht (§13.4)")
{
	World w;
	w.AddGround();
	BodyCreationSettings light(new BoxShape(Vec3(0.5f, 0.5f, 0.5f)), RVec3(0, 0.5f, 0), Quat::sIdentity(),
	                           EMotionType::Dynamic, LAYER_MOVING);
	light.mOverrideMass = 1.0f;
	BodyID l = w.mSystem.CreateAndAddBody(light);
	BodyCreationSettings heavy(new BoxShape(Vec3(0.5f, 0.5f, 0.5f)), RVec3(0, 1.5f, 0), Quat::sIdentity(),
	                           EMotionType::Dynamic, LAYER_MOVING);
	heavy.mOverrideMass = 1000.0f;
	BodyID h = w.mSystem.CreateAndAddBody(heavy);

	w.Step(300);
	double yl = (double)ToVec3(w.mSystem.TryGetBody(l)->GetPosition()).y;
	double yh = (double)ToVec3(w.mSystem.TryGetBody(h)->GetPosition()).y;
	float v = w.mSystem.TryGetBody(l)->GetLinearVelocity().Length();
	std::printf("    [Massenverhaeltnis] leicht y=%.4f, schwer y=%.4f, |v| leicht %.4f m/s\n", yl, yh, (double)v);
	CHECK_MSG(yl > 0.3, "der leichte Koerper wurde zerquetscht");
	CHECK_MSG(yh > 1.2, "der Stapel ist eingesunken");
	CHECK_MSG(v < 0.5f, "der leichte Koerper vibriert");
}
