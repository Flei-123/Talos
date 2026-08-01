// Tal/Physics/SoftBody/SoftBody.h — §18 S23: Soft Bodies (schlanke Variante).
//
// EIN SOFT BODY IST KEIN RIGID BODY. Er hat keine Rotation, keinen
// Trägheitstensor und kein Manifold. Er ist eine Punktwolke mit Constraints,
// und genau deshalb läuft er NICHT durch den TGS-Solver der Welt, sondern durch
// einen eigenen XPBD-Pfad:
//
//   TGS (Rigid)                      XPBD (Soft)
//   löst GESCHWINDIGKEITEN           löst POSITIONEN
//   Warm Starting über Ticks         Lambda pro Substep
//   Masse + Trägheit je Körper       nur invMass je Vertex
//
// Der Grund für XPBD statt Federn: Federkonstanten sind nicht dimensionslos —
// eine Kette aus Federn mit k = 1000 verhält sich bei 60 Hz anders als bei
// 120 Hz und explodiert bei zu großem dt. XPBD parametrisiert stattdessen mit
// COMPLIANCE (m/N, der Kehrwert der Steifigkeit). alpha = compliance / h^2
// macht die Steifigkeit unabhängig von Substep-Weite und Iterationszahl.
// compliance = 0 heißt "unnachgiebig" — das ist der Grenzfall des klassischen
// PBD, aber ohne dessen versteckte dt-Abhängigkeit.
//
// Vier Constraint-Typen (§18 S23):
//   1. EDGE      — Abstand zweier Vertices. Hält das Netz zusammen.
//   2. DIHEDRAL  — Winkel zwischen zwei Dreiecken an einer gemeinsamen Kante.
//      Ohne ihn ist Stoff ein Fischernetz: er hält die Fläche, aber knickt
//      beliebig. Biegesteifigkeit ist der Unterschied zwischen Leder und Seide.
//   3. VOLUME    — Volumen eines Tetraeders. Das ist das, was einen Ball beim
//      Aufprall wieder rund macht; Kanten allein lassen ihn flach liegen.
//   4. DRUCK     — globales Volumen der geschlossenen Hülle (Gaskörper).
//
// KOLLISION gegen Rigid Bodies läuft asymmetrisch: der Soft Body weicht aus,
// der Rigid Body bekommt den Gegenimpuls. Beides im selben Schritt, sonst
// verletzt der Kontakt den Impulserhalt.
//
// SKINNING (§18 S23): Vertices dürfen an ein Animationsskelett gebunden sein.
// Der klassische Fall ist ein Umhang: die Schulterreihe folgt hart der
// Animation, der Rest ist frei — mit einer Maximaldistanz, damit der Stoff
// bei schneller Bewegung nicht durch die Figur schlägt.
//
// REGEL FÜR NETCODE (wie §8.1 beim Charakter): Update() ist eine reine
// Funktion (Zustand, dt) -> Zustand. Keine Uhr, kein Zufall, feste
// Reihenfolge; SaveState/RestoreState sichern alles.
#pragma once
#include "../PhysicsSystem.h"
#include "../../Collision/Shape/ConvexShapes.h"
#include <string>

namespace Talos {

// ---------------------------------------------------------------- Vertex
struct SoftBodyVertex
{
	// Position im LOKALEN Raum des Soft Bodies (Wurzel = SoftBody::GetPosition()).
	// Lokal, nicht Welt: sonst verliert der Double-Precision-Modus (§18 S25)
	// genau dort Genauigkeit, wo ein Stoff sie am nötigsten hat.
	Vec3  mPosition = Vec3::sZero();
	Vec3  mPrevPosition = Vec3::sZero();
	Vec3  mVelocity = Vec3::sZero();
	float mInvMass = 1.0f;              // 0 = fixiert (Aufhängung)
	uint32 mCollided = 0;               // Diagnose: Kontakte im letzten Tick
};

// ---------------------------------------------------------------- Shared Settings
// Die Ruhelage und die Topologie. Teilbar zwischen beliebig vielen Instanzen —
// 200 Umhänge kosten 200-mal die Vertices, aber nur EINMAL die Constraints.
class SoftBodySharedSettings : public RefTarget
{
public:
	struct Vertex
	{
		Vec3  mPosition = Vec3::sZero();
		float mInvMass = 1.0f;
	};
	struct Edge
	{
		uint32 mV[2] = { 0, 0 };
		float  mRestLength = 0.0f;
		float  mCompliance = 0.0f;      // m/N; 0 = starr
	};
	// x1,x2 = gemeinsame Kante, x3,x4 = die beiden freien Spitzen.
	struct DihedralBend
	{
		uint32 mV[4] = { 0, 0, 0, 0 };
		float  mRestAngle = 0.0f;       // rad, 0 = flach
		float  mCompliance = 0.0f;
	};
	struct Volume
	{
		uint32 mV[4] = { 0, 0, 0, 0 };
		float  mSixRestVolume = 0.0f;   // 6*V, weil die Determinante das liefert
		float  mCompliance = 0.0f;
	};
	struct Face
	{
		uint32 mV[3] = { 0, 0, 0 };
	};
	// Skinning: bis zu vier Gewichte je Vertex (der Standard in jeder Pipeline).
	struct SkinWeight
	{
		uint32 mJoint = 0;
		float  mWeight = 0.0f;
	};
	struct SkinnedVertex
	{
		uint32 mVertex = 0;
		SkinWeight mWeights[4];
		uint32 mNumWeights = 0;
		// Wie weit der Vertex vom animierten Ziel abweichen darf.
		// 0 = hart angebunden, FLT_MAX = frei.
		float  mMaxDistance = 0.0f;
	};

	std::vector<Vertex>        mVertices;
	std::vector<Edge>          mEdges;
	std::vector<DihedralBend>  mBendConstraints;
	std::vector<Volume>        mVolumeConstraints;
	std::vector<Face>          mFaces;
	std::vector<SkinnedVertex> mSkinnedVertices;

	uint AddVertex(const Vec3 &inPosition, float inInvMass = 1.0f);
	void AddFace(uint32 inV1, uint32 inV2, uint32 inV3);
	// Tetraeder: erzeugt einen Volume-Constraint aus der aktuellen Ruhelage.
	void AddTetrahedron(uint32 inV1, uint32 inV2, uint32 inV3, uint32 inV4, float inCompliance = 0.0f);
	void AddEdge(uint32 inV1, uint32 inV2, float inCompliance = 0.0f);

	// Kanten aus den Dreiecken ableiten, jede genau einmal (deterministisch
	// sortiert). Ohne die Deduplizierung wäre eine innere Kante doppelt so steif
	// wie eine Randkante — der Stoff bekäme ein Muster, das nicht im Netz steht.
	void CreateEdges(float inCompliance = 0.0f);
	// Biegung aus Dreieckspaaren mit gemeinsamer Kante. Ruhewinkel aus der
	// Ruhelage, damit eine bereits gefaltete Ruheform erhalten bleibt.
	void CreateDihedralBendConstraints(float inCompliance = 0.0f);
	// Massen aus der Dreiecksfläche (Stoff, kg/m^2). Fixe Vertices bleiben fix.
	void CalculateMassFromArea(float inDensityPerArea);
	// Massen aus dem Tetraedervolumen (Volumenkörper, kg/m^3).
	void CalculateMassFromVolume(float inDensity);
	// Ruhelängen/-volumen neu aus den Vertex-Positionen bestimmen.
	void CalculateRestState();

	// Signiertes Volumen der geschlossenen Hülle (aus mFaces).
	float CalculateVolume() const;
	AABox CalculateBounds() const;
	// §13.9: prüft Indizes, NaN, degenerierte Ruhelängen. Leer = in Ordnung.
	std::string Validate() const;
	uint64 GetContentHash() const;

	// --- Generatoren
	// Tuch in der XZ-Ebene. inFixMask: Bit0 = Ecke(0,0), Bit1 = Ecke(nx-1,0),
	// Bit2 = ganze Reihe z=0 (Wäscheleine).
	static Ref<SoftBodySharedSettings> sCreateCloth(uint inNumX, uint inNumZ, float inSpacing,
	                                                float inCompliance = 0.0f, float inBendCompliance = 1.0e-4f,
	                                                uint inFixMask = 0);
	// Geschlossener Quader aus 12 Dreiecken + 5 Tetraedern (Volumen-Erhalt).
	static Ref<SoftBodySharedSettings> sCreateBox(const Vec3 &inHalfExtent, float inCompliance = 0.0f,
	                                              float inVolumeCompliance = 0.0f);
	// Geschlossene Kugel (Oktaeder-Unterteilung) — der Testfall für Druck.
	static Ref<SoftBodySharedSettings> sCreateSphere(float inRadius, uint inSubdivisions = 1,
	                                                 float inCompliance = 0.0f);
};

// ---------------------------------------------------------------- Debug §12.1
struct SoftBodyDrawSettings
{
	bool mDrawFaces = true;
	bool mDrawEdges = false;
	bool mDrawFixedVertices = true;
	bool mDrawContacts = false;          // Vertices mit Kontakt im letzten Tick
};

// ---------------------------------------------------------------- Creation Settings
struct SoftBodyCreationSettings
{
	Ref<SoftBodySharedSettings> mSettings;
	RVec3 mPosition = RVec3(0, 0, 0);
	Quat  mRotation = Quat::sIdentity();
	ObjectLayer mLayer = 1;

	// Substeps je Tick. Wie beim Rigid-Solver (§2.2) ist Substepping wirksamer
	// als Iterieren: die Steifigkeit wächst, ohne dass alpha kleiner wird.
	uint  mNumSubsteps = 5;
	// Iterationen je Substep. 1 reicht bei genug Substeps.
	uint  mNumIterations = 1;

	float mLinearDamping = 0.05f;
	float mGravityFactor = 1.0f;
	float mMaxLinearVelocity = 500.0f;
	float mFriction = 0.5f;
	float mRestitution = 0.0f;
	// Radius jedes Vertex für die Kollision. 0 = Punkt (dünner Stoff tunnelt
	// dann durch Kanten — deshalb ist der Standard nicht 0).
	float mVertexRadius = 0.01f;
	// Druck als Verhältnis Zielvolumen/Ruhevolumen. 0 = aus, 1 = Volumen halten,
	// >1 = aufgeblasen.
	float mPressure = 0.0f;
	float mPressureCompliance = 0.0f;
	// Wurzel dem Schwerpunkt nachziehen (hält die lokalen Zahlen klein).
	bool  mUpdatePosition = true;
	// Reaktion auf dynamische Rigid Bodies (Impulserhalt).
	bool  mApplyReactionToRigidBodies = true;
};

// ---------------------------------------------------------------- SoftBody
class SoftBody : public RefTarget, public StepListener
{
public:
	SoftBody(const SoftBodyCreationSettings &inSettings, PhysicsSystem &inSystem);

	// Als StepListener registrieren -> läuft automatisch zu Beginn jedes
	// Collision-Steps, VOR Broadphase und Solver. Genau dort gehören die
	// Gegenimpulse hin: sie werden im selben Tick mitintegriert.
	void AddToPhysicsSystem();
	void OnStep(float inDeltaTime, PhysicsSystem &ioSystem) override { Update(inDeltaTime); }

	// Ein Tick. Reine Funktion (Zustand, dt) -> Zustand.
	void Update(float inDeltaTime);

	// --- Zustand
	const std::vector<SoftBodyVertex> &GetVertices() const { return mVertices; }
	std::vector<SoftBodyVertex> &GetVertices() { return mVertices; }
	uint  GetVertexCount() const { return (uint)mVertices.size(); }
	const RVec3 &GetPosition() const { return mPosition; }
	void  SetPosition(const RVec3 &inPosition) { mPosition = inPosition; }
	// Vertex in Weltkoordinaten.
	RVec3 GetVertexPosition(uint inIndex) const { return mPosition + mVertices[inIndex].mPosition; }
	Vec3  GetCenterOfMass() const;               // lokal
	RVec3 GetWorldCenterOfMass() const { return mPosition + GetCenterOfMass(); }
	Vec3  GetCenterOfMassVelocity() const;
	float GetTotalMass() const { return mTotalMass; }
	float GetVolume() const;
	AABox GetLocalBounds() const;
	AABox GetWorldBounds() const;

	void  SetLinearVelocity(const Vec3 &inVelocity);
	void  AddLinearVelocity(const Vec3 &inVelocity);
	// Kraft auf den GESAMTEN Körper (wirkt im nächsten Update, dann verbraucht).
	void  AddForce(const Vec3 &inForce) { mForce += inForce; }
	// Vertex fixieren/lösen.
	void  SetVertexInvMass(uint inIndex, float inInvMass);

	SoftBodyCreationSettings &GetSettings() { return mSettings; }
	const SoftBodyCreationSettings &GetSettings() const { return mSettings; }

	// --- Skinning (§18 S23)
	// inJointMatrices bilden die Ruhelage-Vertices in den LOKALEN Raum des Soft
	// Bodies ab (also Animationsmatrix mal Inverse-Bind, im Soft-Body-Frame).
	// inHardSkinAll setzt alle gebundenen Vertices hart auf das Ziel — der
	// Zustand, mit dem man einen Umhang beim Spawnen an die Figur legt.
	void SkinVertices(const Mat44 *inJointMatrices, uint inNumJoints, bool inHardSkinAll = false);
	const std::vector<Vec3> &GetSkinnedPositions() const { return mSkinnedPositions; }

	// --- Debug §12.1
	void Draw(DebugRenderer *inRenderer, const SoftBodyDrawSettings &inSettings = SoftBodyDrawSettings()) const;

	// --- Determinismus §5.4/§5.5
	uint64 GetStateHash() const;
	void   SaveState(StreamOut &inStream) const;
	bool   RestoreState(StreamIn &inStream);

	// --- Diagnose
	uint GetNumCollisions() const { return mNumCollisions; }
	uint GetNumCandidateBodies() const { return (uint)mCandidates.size(); }

private:
	void ApplyGravityAndPredict(float inSubDt);
	void SolveEdges(float inSubDt);
	void SolveBend(float inSubDt);
	void SolveVolumes(float inSubDt);
	void SolvePressure(float inSubDt);
	void SolveSkinConstraints();
	void CollectCandidates(float inDeltaTime);
	void SolveCollisions(float inSubDt);
	void UpdateVelocities(float inSubDt);

	SoftBodyCreationSettings    mSettings;
	PhysicsSystem              *mSystem = nullptr;
	SoftBodySharedSettings     *mShared = nullptr;
	std::vector<SoftBodyVertex> mVertices;
	RVec3 mPosition = RVec3(0, 0, 0);
	float mTotalMass = 0.0f;
	float mRestVolume = 0.0f;

	// XPBD-Lambdas, je Substep zurückgesetzt (§2.4-Analogon für Positionen).
	std::vector<float> mEdgeLambda, mBendLambda, mVolumeLambda;
	float mPressureLambda = 0.0f;

	std::vector<Vec3>   mSkinnedPositions;
	std::vector<Vec3>   mContactNormals;   // letzte Kontaktnormale je Vertex (Restitution)
	std::vector<Vec3>   mGradients;        // Arbeitspuffer Druck-Constraint (§6.6: kein malloc im Tick)
	Vec3                mForce = Vec3::sZero();
	std::vector<BodyID> mCandidates;
	Ref<Shape>          mVertexShape;      // Kugel für die Kontaktabfrage
	uint mNumCollisions = 0;
	bool mAdded = false;
	bool mHasFixedVertices = false;
};

} // namespace Talos
