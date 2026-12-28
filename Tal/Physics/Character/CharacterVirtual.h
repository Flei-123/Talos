// Tal/Physics/Character/CharacterVirtual.h — §8.1 / §18 S20.
//
// Kinematischer "collide & slide"-Controller. Der Charakter ist KEIN Rigid Body:
// er wird nicht vom Solver bewegt, sondern schiebt sich selbst per Shape-Cast
// durch die Welt. Das ist der Grund, warum sich Spielfiguren in praktisch jeder
// Engine so verhalten — ein simulierter Körper fühlt sich falsch an (er kippt,
// rutscht, bleibt an Kanten hängen und reagiert verzögert auf Eingaben).
//
// REGEL FÜR NETCODE (§8.1): Update() ist eine reine Funktion
//     (Zustand, Eingabe, dt) -> Zustand.
// Kein Zugriff auf Uhrzeit, Zufall oder Renderzustand. Alles, was den nächsten
// Zustand bestimmt, steht in diesem Objekt und lässt sich per SaveState /
// RestoreState sichern — sonst ist Rollback-Netcode unmöglich.
//
// Was drin ist (§8.1):
//   - Kapsel-Sweep mit Depenetration
//   - Slide entlang Kontaktebenen, Multi-Plane-Solve für Kanten und Ecken
//   - Slope-Limit, Step-Up und Step-Down, Ground-Snap ("stick to floor")
//   - Mitnahme durch bewegte Plattformen über den relativen Frame
//   - Push-Objects: dynamische Körper werden angeschoben
//   - Character gegen Character
#pragma once
#include "../PhysicsSystem.h"
#include "../../Collision/Shape/ConvexShapes.h"

namespace Talos {

enum class EGroundState : uint8
{
	OnGround,       // steht auf einer Fläche innerhalb des Slope-Limits
	OnSteepGround,  // Kontakt, aber zu steil — der Charakter rutscht ab
	NotSupported,   // Kontakt, der nicht trägt (Wand)
	InAir,          // kein Bodenkontakt
};

struct CharacterSettings
{
	// Form: Kapsel ist der Standard. Alles Konvexe geht.
	Ref<Shape> mShape;
	float mMaxSlopeAngle = 0.7854f;        // 45 Grad
	float mMaxStepHeight = 0.4f;           // Stufe, die noch erstiegen wird
	float mStepDownDistance = 0.4f;        // Ground-Snap beim Bergablaufen
	float mCharacterPadding = 0.02f;       // Abstand, den der Controller hält
	float mPenetrationRecoverySpeed = 1.0f;// Anteil der Durchdringung pro Tick
	uint  mMaxSlideIterations = 5;         // Multi-Plane-Solve
	// §8.1 „Moving-Platform-Mitnahme über relativen Frame": Der Charakter wird
	// mit der VOLLEN Bewegung des Bodenkörpers mitgeführt — auch mit seiner
	// Drehung. Ohne das driftet er auf einem Karussell langsam nach aussen und
	// seine Blickrichtung bleibt stehen, waehrend sich alles um ihn dreht.
	bool  mFollowPlatformRotation = true;
	float mMass = 70.0f;                   // für Push-Objects
	float mMaxPushForce = 200.0f;          // Newton, die der Charakter aufbringt
	bool  mCanPushBodies = true;
	bool  mStickToFloor = true;
	ObjectLayer mLayer = 1;
};

// Kontakt, den der Controller während eines Updates gesehen hat.
struct CharacterContact
{
	BodyID mBodyID;
	Vec3   mPosition = Vec3::sZero();
	Vec3   mNormal = Vec3::sAxisY();       // zeigt AUF den Charakter zu
	Vec3   mSurfaceVelocity = Vec3::sZero();
	float  mDistance = 0.0f;
	bool   mIsWalkable = false;
	// The touched surface itself (not just the contact at an edge of it) rises
	// steeper than walkable: it may block the character but never lift it.
	bool   mOnSteepFace = false;
};

class CharacterVirtual : public RefTarget
{
public:
	CharacterVirtual(const CharacterSettings &inSettings, const RVec3 &inPosition, PhysicsSystem *inSystem);

	// --- Zustand
	const RVec3 &GetPosition() const { return mPosition; }
	void  SetPosition(const RVec3 &inPosition) { mPosition = inPosition; }
	const Quat &GetRotation() const { return mRotation; }
	void  SetRotation(const Quat &inRotation) { mRotation = inRotation; }
	Vec3  GetLinearVelocity() const { return mLinearVelocity; }
	void  SetLinearVelocity(const Vec3 &inVelocity) { mLinearVelocity = inVelocity; }
	EGroundState GetGroundState() const { return mGroundState; }
	bool  IsSupported() const { return mGroundState == EGroundState::OnGround; }
	const Vec3 &GetGroundNormal() const { return mGroundNormal; }
	BodyID GetGroundBodyID() const { return mGroundBody; }
	Vec3  GetGroundVelocity() const { return mGroundVelocity; }
	const Shape *GetShape() const { return mSettings.mShape.GetPtr(); }
	const CharacterSettings &GetSettings() const { return mSettings; }
	const std::vector<CharacterContact> &GetContacts() const { return mContacts; }

	// --- Der Tick. Reine Funktion von (Zustand, Eingabe, dt).
	void Update(float inDeltaTime, const Vec3 &inGravity);

	// Bequemer Eingabe-Weg: Wunschgeschwindigkeit in der Ebene + Sprung.
	// Setzt nur die Geschwindigkeit; die eigentliche Bewegung macht Update().
	void SetDesiredVelocity(const Vec3 &inHorizontalVelocity, bool inJump, float inJumpSpeed);

	// §8.1 Ducken: Shape zur Laufzeit tauschen, aber nur wenn es passt.
	// Liefert false, wenn das neue Shape kollidieren würde (Aufstehen unter
	// einer Decke) — dann bleibt das alte Shape stehen.
	bool SetShape(const Shape *inShape, bool inCheckOverlap = true);

	// §8.1 Netcode: der vollständige Zustand.
	void SaveState(StreamOut &inStream) const;
	void RestoreState(StreamIn &inStream);
	uint64 GetStateHash() const;

	// Für Character-gegen-Character: andere Controller, die als Hindernis gelten.
	void SetOtherCharacters(const std::vector<CharacterVirtual *> *inOthers) { mOthers = inOthers; }

private:
	// Sammelt alle Kontakte in der aktuellen Lage (inkl. anderer Charaktere).
	void CollectContacts(const RVec3 &inPosition, std::vector<CharacterContact> &outContacts) const;
	// Schiebt den Charakter aus Durchdringungen heraus.
	void ResolvePenetration();
	// Bewegt um inDisplacement, gleitet an Hindernissen entlang (Multi-Plane).
	void MoveAndSlide(const Vec3 &inDisplacement, float inDeltaTime);
	// Versucht, eine Stufe zu erklimmen. true, wenn es geklappt hat.
	bool TryStepUp(const Vec3 &inDisplacement);
	// Bodenkontakt bestimmen und ggf. am Boden "kleben".
	void UpdateGroundState(float inDeltaTime);
	// Dynamische Körper anschieben (§8.1 Push-Objects).
	void PushBodies(float inDeltaTime);
	// Ein Sweep gegen die Welt. Liefert die Bruchteil-Distanz und den Treffer.
	bool SweepShape(const RVec3 &inFrom, const Vec3 &inDisplacement, ShapeCastResult &outHit) const;
	bool IsWalkable(const Vec3 &inNormal) const { return inNormal.Dot(mUp) >= mCosMaxSlope; }

	CharacterSettings mSettings;
	PhysicsSystem    *mSystem;
	RVec3 mPosition;
	Quat  mRotation = Quat::sIdentity();
	Vec3  mLinearVelocity = Vec3::sZero();
	Vec3  mDesiredVelocity = Vec3::sZero();   // letzte Eingabe (fuer Push-Objects)
	Vec3  mUp = Vec3::sAxisY();
	float mCosMaxSlope = 0.7071f;

	EGroundState mGroundState = EGroundState::InAir;
	Vec3   mGroundNormal = Vec3::sAxisY();
	Vec3   mGroundVelocity = Vec3::sZero();
	BodyID mGroundBody;
	RVec3  mGroundContactPosition;
	// Transform des Bodenkoerpers am ENDE des letzten Ticks. Daraus wird die
	// Mitnahme als relativer Frame gerechnet, nicht aus v*dt.
	RMat44 mGroundTransform = RMat44::sIdentity();
	bool   mHasGroundTransform = false;

	std::vector<CharacterContact> mContacts;
	const std::vector<CharacterVirtual *> *mOthers = nullptr;
};

} // namespace Talos
