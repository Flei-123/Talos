// Tal/Physics/Ragdoll/Ragdoll.h — §18 S22: Ragdolls.
//
// Ein Ragdoll ist kein neues Physik-Konzept, sondern eine Verwaltungsschicht:
// ein Skelett aus benannten Gelenkpunkten, dazu je ein Körper und je ein
// Constraint. Der Wert steckt in den vier Dingen, die man sonst jedes Mal neu
// falsch macht:
//
//   1. STABILIZE()  — die Massenverhältnisse begradigen. Ein Kopf mit 300 g an
//      einem Rumpf mit 40 kg ist für einen iterativen Solver ein Verhältnis von
//      1:130; das Gelenk dazwischen zittert. Stabilize() hebt die Trägheit der
//      leichten Glieder an, bis das Verhältnis erträglich ist.
//   2. POSE          — eine Haltung (Position/Rotation je Glied) getrennt von den
//      Körpern. Damit lässt sich eine Animation einsetzen, ohne die Simulation
//      anzufassen.
//   3. DRIVE-TO-POSE — die Puppe per Motoren in eine Zielhaltung ziehen
//      (Animation trifft Physik) oder sie kinematisch dorthin setzen.
//   4. SKELETON-MAPPER — Animationsskelett und Physikskelett haben selten
//      dieselben Gelenke. Der Mapper überträgt zwischen beiden.
#pragma once
#include "../PhysicsSystem.h"
#include "../Constraints/AdvancedConstraints.h"
#include <string>

namespace Talos {

// --- Skelett: nur Struktur, keine Physik.
class Skeleton : public RefTarget
{
public:
	struct Joint
	{
		std::string mName;
		int   mParent = -1;              // Index, -1 = Wurzel
		Vec3  mPosition = Vec3::sZero(); // Ruhelage im Weltraum (Bind-Pose)
	};

	uint AddJoint(const std::string &inName, int inParent, const Vec3 &inPosition);
	uint GetJointCount() const { return (uint)mJoints.size(); }
	const Joint &GetJoint(uint inIndex) const { return mJoints[inIndex]; }
	int  FindJoint(const std::string &inName) const;
	// Sortiert Eltern vor Kinder. Ohne das ist jede Vorwärtskinematik falsch.
	bool AreParentsBeforeChildren() const;

private:
	std::vector<Joint> mJoints;
};

// --- Haltung: eine Momentaufnahme, unabhängig von den Körpern.
struct SkeletonPose
{
	std::vector<RVec3> mPositions;
	std::vector<Quat>  mRotations;

	void Resize(uint inCount) { mPositions.resize(inCount); mRotations.resize(inCount, Quat::sIdentity()); }
	uint Size() const { return (uint)mPositions.size(); }
	// Lineare Interpolation zwischen zwei Haltungen (Animationsblending).
	static SkeletonPose sLerp(const SkeletonPose &inA, const SkeletonPose &inB, float inT);
};

struct RagdollPart
{
	std::string mName;
	int   mParent = -1;
	Ref<Shape> mShape;
	RVec3 mPosition = RVec3(0, 0, 0);
	Quat  mRotation = Quat::sIdentity();
	float mMass = 1.0f;
	// Gelenk zum Elternteil (SwingTwist ist der Standard für Gliedmaßen).
	RVec3 mJointPosition = RVec3(0, 0, 0);
	Vec3  mTwistAxis = Vec3::sAxisY();
	Vec3  mPlaneAxis = Vec3::sAxisX();
	float mNormalHalfConeAngle = 0.5f;
	float mPlaneHalfConeAngle = 0.4f;
	float mTwistMinAngle = -0.3f, mTwistMaxAngle = 0.3f;
	float mMaxFrictionTorque = 0.0f;
};

struct RagdollSettings
{
	std::vector<RagdollPart> mParts;
	ObjectLayer mLayer = 1;
	// §18 S22: Stabilize(). Grenze für das Verhältnis der Trägheiten benachbarter
	// Glieder. 1:10 ist noch gutmütig, 1:100 zittert.
	float mMaxInertiaRatio = 10.0f;

	// Begradigt die Massenverhältnisse. Liefert true, wenn etwas geändert wurde.
	bool Stabilize();
};

class Ragdoll : public RefTarget
{
public:
	Ragdoll(const RagdollSettings &inSettings, PhysicsSystem &inSystem);
	~Ragdoll() override;

	void AddToPhysicsSystem(bool inActivate = true);
	void RemoveFromPhysicsSystem();

	uint GetPartCount() const { return (uint)mBodies.size(); }
	BodyID GetPartID(uint inIndex) const { return mBodies[inIndex]; }
	Body  *GetPart(uint inIndex) const { return mSystem->TryGetBody(mBodies[inIndex]); }
	Constraint *GetConstraint(uint inIndex) const { return inIndex < mConstraints.size() ? mConstraints[inIndex].GetPtr() : nullptr; }

	// --- Haltungen
	void GetPose(SkeletonPose &outPose) const;
	// Setzt die Körper hart auf die Haltung (kinematisch/Teleport).
	void SetPose(const SkeletonPose &inPose, bool inResetVelocities = true);
	// §18 S22 DriveToPose: zieht die Puppe per Motoren in die Zielhaltung.
	// inStiffness in Hz, inDamping als zeta. Muss pro Tick aufgerufen werden.
	void DriveToPose(const SkeletonPose &inPose, float inStiffness, float inDamping);

	// Alles auf einmal bewegen (z. B. beim Spawnen).
	void SetLinearVelocity(const Vec3 &inVelocity);
	Vec3 GetCenterOfMass() const;
	float GetTotalMass() const;

private:
	RagdollSettings mSettings;
	PhysicsSystem *mSystem;
	std::vector<BodyID> mBodies;
	std::vector<Ref<Constraint>> mConstraints;
	bool mAdded = false;
};

// §18 S22 SkeletonMapper: überträgt Haltungen zwischen zwei Skeletten, die
// nicht dieselben Gelenke haben (Animationsskelett vs. Physikskelett).
class SkeletonMapper
{
public:
	// Verbindet Gelenke gleichen Namens; alles ohne Partner bleibt unverändert.
	void Initialize(const Skeleton &inFrom, const Skeleton &inTo);
	void Map(const SkeletonPose &inFrom, SkeletonPose &ioTo) const;
	uint GetMappedCount() const { return (uint)mMap.size(); }

private:
	struct Pair { uint mFrom, mTo; };
	std::vector<Pair> mMap;
};

} // namespace Talos
