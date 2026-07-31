// Tal/Physics/PhysicsSettings.h — §15.6 Einheiten: Meter, Kilogramm, Sekunden.
// Alle Defaults sind auf menschengrosse Objekte (0,1-10 m) getunt.
#pragma once
#include "../Math/Math.h"

namespace Talos {

// Globale Laengenskalierung (§15.6): wer in Zentimetern baut, ruft das einmal auf.
void  SetLengthScale(float inScale);
float GetLengthScale();

struct PhysicsSettings
{
	// --- Solver §2.3
	uint  mNumSubSteps = 4;                    // TGS Soft: 4 Substeps @ 60 Hz
	uint  mNumVelocityIterations = 1;          // pro Substep
	uint  mNumRelaxIterations = 1;             // Relax-Pass ohne Bias (§2.3 Schritt e)
	// Positions-Pass (NGS / Pseudo-Geschwindigkeit). Der weiche Geschwindigkeits-Bias
	// allein kann die Durchdringung eines hohen Stapels nur ueber echte Geschwindigkeit
	// abbauen — die summiert sich nach oben auf und schleudert den Stapel hoch.
	// Der Positions-Pass korrigiert die Lage OHNE Energie einzutragen (Catto: PGS_NGS).
	uint  mNumPositionIterations = 3;
	bool  mUseSoftConstraints = true;
	bool  mUseWarmStarting = true;             // §2.1: TGS_Sticky verliert ohne Warm Start
	bool  mUseSeparateRestitutionPass = true;  // §2.3 Schritt 6

	// --- Soft-Constraint-Parameter §2.4
	// §2.4 Kontaktsteifigkeit. Gemessen (Samples/DiagTower): die Ruhe-Durchdringung
	// eines Stapels ist ~ n(n+1)/2 * g / omega^2, also ~1/hertz^2, und unabhaengig
	// von der Daempfung. Mit 30 Hz sackte ein 30-Block-Turm um 0,35 m durch, mit
	// 60 Hz nur noch um 0,09 m. Der Solver kappt intern auf 0.25/h (Stabilitaets-
	// grenze des impliziten Schemas), 60 Hz ist bei 4 Substeps @60 Hz exakt diese
	// Grenze — also der steifste noch stabile Wert.
	float mContactHertz = 60.0f;
	float mContactDampingRatio = 10.0f;        // ueberdaempft, kein Nachschwingen
	float mJointHertz = 60.0f;
	float mJointDampingRatio = 2.0f;

	// --- Toleranzen §15.6
	float mLinearSlop = 0.005f;                // 5 mm
	float mSpeculativeContactDistance = 0.02f; // 4 * linearSlop (§3.4)
	float mMaxPenetrationDistance = 0.2f;
	float mPenetrationSlop = 0.02f;
	float mBaumgarte = 0.2f;                   // nur fuer den harten Fallback-Pfad
	float mMaxBiasVelocity = 4.0f;             // m/s Push-out-Deckel

	// --- Broadphase §3.1
	float mBroadPhaseFatMargin = 0.1f;         // konstanter Margin
	float mBroadPhaseVelocityPrediction = 4.0f;// zusaetzlich 4 * v * dt

	// --- Sleeping §11.3
	bool  mAllowSleeping = true;
	float mPointVelocitySleepThreshold = 0.03f;// m/s an den Shape-Extrempunkten
	float mTimeBeforeSleep = 0.5f;             // s

	// --- Geschwindigkeits-Clamps §11.1
	float mMaxLinearVelocity = 500.0f;
	float mMaxAngularVelocity = 0.25f * cPi * 60.0f;

	// --- Reibung §4
	bool  mUseStaticKineticFriction = true;
	bool  mUseRollingFriction = true;
	bool  mJacobiManifold = true;
	bool  mJacobiFriction = false;
	bool  mSharedFrictionDirection = false;
	bool  mSlipAlignedFriction = true;     // §4.1 gesaettigte Reibung exakt entgegen dem Schlupf
	float mSlipAlignedThreshold = 0.01f;   // ab dieser Schlupfgeschwindigkeit [m/s]
	uint  mTangentMassMode = 1;            // 0=pro Achse, 1=min, 2=Mittel (isotrope Reibung) // §4.1 gemeinsame Schlupfrichtung pro Manifold          // Reibungspunkte gemeinsam statt sequentiell          // Manifold-Punkte gemeinsam (Jacobi) statt sequentiell
	bool  mUseFrictionAnchors = true;      // §13.8 Reibungsanker (Diagnose-Schalter)
	bool  mStiffStaticContacts = true;     // Kontakte gegen statische Bodies doppelt steif
	bool  mUseSpinFriction = true;

	// --- Multithreading §6
	bool  mDeterministicSimulation = true;     // Z1
	uint  mLargeIslandSplitThreshold = 128;    // §6.4
	uint  mMaxConstraintColors = 24;           // §6.2

	// --- CCD §3.4
	bool  mUseSpeculativeContacts = true;
	float mLinearCastThreshold = 0.75f;        // Anteil des Innenradius pro Tick
	float mLinearCastMaxPenetration = 0.25f;

	// --- Gyroskopische Kraefte §11.1
	bool  mApplyGyroscopicForce = true;
	// Newton-Schritte auf der IMPLIZITEN Gleichung. 1 = Bullet-Standard.
	uint  mNumGyroscopicIterations = 1;   // mehr bringt nichts: der Fehler steckt im Splitting, nicht im Newton-Schritt
	// Drehimpulsbetrag nach dem Schritt exakt zurueckprojizieren (kraeftefreier
	// Koerper: |L| ist eine Erhaltungsgroesse, kein Naeherungswert).
	bool  mConserveAngularMomentum = true;

	// --- Constraint-Warm-Start
	// §3.3: Findet die Feature-ID keinen Partner, wird der geometrisch naechste
	// Punkt des Vorticks uebernommen — aber nur innerhalb dieses Anteils der
	// Manifold-Ausdehnung. Skaliert mit der Kontaktflaeche statt mit einer
	// absoluten Laenge.
	float mWarmStartMatchFraction = 0.2f;
	// §2.3/A22: Gelenke ziehen ihre Ankerpunkte zwischen den Substeps nach. Die
	// effektive Massenmatrix MUSS dabei mitgezogen werden, sonst wird der Impuls
	// mit neuen Hebelarmen und alter Masse skaliert -> Divergenz bei grossen
	// Hebeln und schneller Drehung (Fuzzing S15). false = altes Verhalten.
	bool  mRecalcJointEffectiveMass = true;
	// §11.1/A23: Die Clamps laufen bisher NUR in Schritt (a) jedes Substeps, also
	// VOR dem Solver. Was der Solver eintraegt, geht ungebremst in die
	// Positionsintegration (Fuzzing S15: bis 18.000 rad/s = 78 rad in EINEM
	// Substep). true = zusaetzlich unmittelbar vor IntegratePositions kappen.
	bool  mClampVelocitiesAfterSolve = true;
	float mMinVelocityForRestitution = 1.0f;
	uint  mMaxContactConstraints = 32768;
};

} // namespace Talos
