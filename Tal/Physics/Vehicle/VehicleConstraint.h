// Tal/Physics/Vehicle/VehicleConstraint.h — §8.5 / §18 S21: Fahrzeuge.
//
// Aufbau in drei Schichten, so wie es §8.5 vorgibt:
//
//   1. AUFHÄNGUNG  — pro Rad ein Shape-Cast nach unten (NICHT Raycast: ein
//      Raycast fällt in jede Bordsteinkante und übersieht Kanten seitlich der
//      Achse). Federkraft als weiches Constraint im SELBEN Solver wie alles
//      andere — sonst zappelt die Federung gegen die Kontakte (§8.3 Regel A1).
//
//   2. REIFEN      — Längskraft aus dem Slip Ratio, Querkraft aus dem Slip
//      Angle, beide über eine einfache Slip-Kurve. Kombiniert begrenzt der
//      Reibkreis: ein Reifen, der bereits voll bremst, kann nicht mehr lenken.
//
//      ⚠️ RELAXATION LENGTH ist Pflicht (§8.5). Slip Ratio ist bei v → 0
//      singulär (Division durch die Radgeschwindigkeit). Ohne die transiente
//      Dynamik oszilliert ein stehendes Fahrzeug. Der Slip wird deshalb nicht
//      direkt eingesetzt, sondern läuft mit einer Wegkonstante nach.
//
//   3. ANTRIEB     — Drehmomentkurve → Kupplung → Getriebe → Differential.
//
// Bewusst NICHT gebaut (§8.7 „explizit gestrichen"): volle Pacejka-Magic-Formula,
// Reifentemperatur und -verschleiß, Aquaplaning, Kettenfahrzeuge.
#pragma once
#include "../Constraints/Constraint.h"
#include "../PhysicsSystem.h"

namespace Talos {

struct WheelSettings
{
	Vec3  mPosition = Vec3::sZero();          // Radaufhängung im Chassis-Raum
	Vec3  mSuspensionDirection = Vec3(0, -1, 0);
	Vec3  mSteeringAxis = Vec3(0, 1, 0);
	Vec3  mWheelForward = Vec3(0, 0, 1);
	Vec3  mWheelRight = Vec3(1, 0, 0);
	float mRadius = 0.35f;
	float mWidth = 0.2f;
	float mSuspensionMinLength = 0.15f;
	float mSuspensionMaxLength = 0.45f;
	float mSuspensionFrequency = 1.5f;        // Hz
	float mSuspensionDamping = 0.5f;          // zeta
	float mMaxSteerAngle = 0.0f;              // 0 = nicht lenkbar
	float mMaxBrakeTorque = 1500.0f;
	float mMaxHandBrakeTorque = 0.0f;
	bool  mDriven = false;                    // vom Antrieb versorgt
	// Reifenkennlinie: bis mPeakSlip steigt der Kraftbeiwert linear auf
	// mPeakFriction, danach fällt er auf mSlideFriction ab. Das ist die
	// schlanke Variante der Slip-Kurve aus §8.5.
	float mPeakSlip = 0.12f;                  // longitudinal
	float mPeakSlipAngle = 0.14f;             // lateral (rad)
	float mPeakFriction = 1.3f;
	float mSlideFriction = 0.9f;
	float mRelaxationLength = 0.35f;          // Meter (§8.5, Pflicht)
	float mInertia = 0.9f;                    // Raddrehträgheit kg m^2
};

// Laufzeitzustand eines Rades. Alles hier ist Simulationszustand und geht in
// SaveState — sonst ist Rollback nicht bit-identisch.
struct Wheel
{
	WheelSettings mSettings;
	float mSuspensionLength = 0.45f;
	float mSteerAngle = 0.0f;
	float mAngularVelocity = 0.0f;            // Raddrehzahl (rad/s)
	float mRotationAngle = 0.0f;              // nur für die Darstellung
	float mLongitudinalSlip = 0.0f;           // transient (Relaxation)
	float mLateralSlip = 0.0f;                // transient (Relaxation)
	float mSuspensionImpulse = 0.0f;
	float mLongitudinalImpulse = 0.0f;
	float mLateralImpulse = 0.0f;
	bool  mHasContact = false;
	BodyID mContactBody;
	Vec3  mContactPosition = Vec3::sZero();
	Vec3  mContactNormal = Vec3::sAxisY();
	Vec3  mContactLongitudinal = Vec3::sAxisZ();
	Vec3  mContactLateral = Vec3::sAxisX();
	float mSuspensionForce = 0.0f;            // letzte Federkraft (Diagnose)

	bool  HasContact() const { return mHasContact; }
	float GetSuspensionLength() const { return mSuspensionLength; }
	float GetAngularVelocity() const { return mAngularVelocity; }
	float GetRotationAngle() const { return mRotationAngle; }
};

// §8.5 Antriebsstrang.
struct EngineSettings
{
	float mMaxTorque = 500.0f;                // Nm bei mPeakRPM
	float mMinRPM = 1000.0f;
	float mMaxRPM = 6000.0f;
	float mPeakRPM = 3500.0f;
	float mInertia = 0.5f;
	float mAngularDamping = 0.2f;
	// Drehmomentkurve: dreieckig um mPeakRPM. Reicht für Spielfahrzeuge; die
	// volle Kennfeldinterpolation ist §8.7 gestrichen.
	float TorqueAt(float inRPM) const;
};

struct TransmissionSettings
{
	std::vector<float> mGearRatios { 2.66f, 1.78f, 1.30f, 1.0f, 0.74f };
	float mReverseRatio = -2.90f;
	float mDifferentialRatio = 3.42f;
	float mClutchStrength = 10.0f;
	float mShiftUpRPM = 5000.0f;
	float mShiftDownRPM = 2000.0f;
	bool  mAutoShift = true;
	float mShiftTime = 0.3f;                  // Zugkraftunterbrechung
};

struct DifferentialSettings
{
	int   mLeftWheel = -1, mRightWheel = -1;
	float mDifferentialRatio = 1.0f;
	float mLeftRightSplit = 0.5f;
	float mEngineTorqueRatio = 1.0f;          // Anteil am Motormoment
	float mLimitedSlipRatio = 1.4f;           // Sperrwirkung
};

// §8.5 Anti-Roll-Bar: koppelt die Federwege zweier Räder einer Achse.
struct AntiRollBar
{
	int   mLeftWheel = -1, mRightWheel = -1;
	float mStiffness = 1000.0f;
};

struct VehicleSettings
{
	std::vector<WheelSettings> mWheels;
	std::vector<DifferentialSettings> mDifferentials;
	std::vector<AntiRollBar> mAntiRollBars;
	EngineSettings mEngine;
	TransmissionSettings mTransmission;
	Vec3 mUp = Vec3(0, 1, 0);
	Vec3 mForward = Vec3(0, 0, 1);
	float mMaxPitchRollAngle = cPi;           // ab hier greift der Antrieb nicht mehr
};

// Eingabe des Spielers. Bewusst ein eigener Typ: der Controller darf keine
// versteckten Zustände haben, sonst ist er nicht netcode-tauglich.
struct VehicleInput
{
	float mForward = 0.0f;                    // -1 .. 1
	float mSteer = 0.0f;                      // -1 .. 1
	float mBrake = 0.0f;                      // 0 .. 1
	float mHandBrake = 0.0f;                  // 0 .. 1
};

class VehicleConstraint final : public Constraint
{
public:
	VehicleConstraint(Body &inBody, const VehicleSettings &inSettings);

	// --- Steuerung
	void SetInput(const VehicleInput &inInput) { mInput = inInput; }
	const VehicleInput &GetInput() const { return mInput; }

	// --- Abfragen
	const Wheel &GetWheel(uint inIndex) const { return mWheels[inIndex]; }
	uint  GetNumWheels() const { return (uint)mWheels.size(); }
	float GetEngineRPM() const { return mEngineRPM; }
	int   GetCurrentGear() const { return mCurrentGear; }
	float GetSpeedKmh() const;
	Body *GetVehicleBody() const { return mBody; }

	// Muss VOR PhysicsSystem::Update aufgerufen werden: Aufhängung abtasten und
	// Antriebsmoment verteilen. Danach löst der normale Solver die Kräfte mit.
	void PreSimulate(float inDeltaTime, PhysicsSystem &inSystem);

	// §8.5: Der Schwerpunkt gehört tief. Damit das geht, OHNE die Aufhängung zu
	// verschieben, werden die Radpositionen im SHAPE-Raum angegeben (Ursprung des
	// Chassis-Shapes), nicht im COM-Raum. Ein OffsetCenterOfMassShape senkt dann
	// den Schwerpunkt, und die Räder bleiben, wo der Konstrukteur sie hingesetzt hat.
	RMat44 GetWheelBaseTransform() const;

	// --- Constraint-Interface (läuft im selben Substep wie alles andere)
	void SetupVelocityConstraint(float inDeltaTime) override;
	void WarmStartVelocityConstraint(float inWarmStartImpulseRatio) override;
	bool SolveVelocityConstraint(float inDeltaTime, bool inUseBias) override;
	bool SolvePositionConstraint(float inDeltaTime, float inBaumgarte) override;
	void ResetWarmStart() override;
	void GetBodies(Body *&outBody1, Body *&outBody2) const override { outBody1 = mBody; outBody2 = nullptr; }
	void DrawConstraint(DebugRenderer *inRenderer) const override;
	void SaveState(StreamOut &inStream) const override;
	void RestoreState(StreamIn &inStream) override;

private:
	void UpdateSuspension(float inDeltaTime, PhysicsSystem &inSystem);
	void UpdateDrivetrain(float inDeltaTime);
	void ApplyAntiRollBars();
	// Reifenkraftbeiwert aus dem Slip (die schlanke Slip-Kurve aus §8.5).
	float TireForceFactor(float inSlip, float inPeakSlip, float inPeak, float inSlide) const;

	Body *mBody;
	VehicleSettings mSettings;
	std::vector<Wheel> mWheels;
	VehicleInput mInput;

	float mEngineRPM = 1000.0f;
	float mEngineAngularVelocity = 0.0f;
	int   mCurrentGear = 1;                   // 0 = Leerlauf, <0 = Rückwärts
	float mShiftTimer = 0.0f;
	float mAntiRollTorque = 0.0f;
	float mDeltaTime = 1.0f / 60.0f;
	// A33: Das Bremsmoment gehoert IN den Substep. Hier steht, was der Fahrer
	// gerade verlangt; angewendet wird es im Solver, gemeinsam mit dem
	// Reifen-Constraint.
	std::vector<float> mBrakeTorque;
};

} // namespace Talos
