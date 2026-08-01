// Tal/Physics/SoftBody/SoftBody.cpp — §18 S23: Soft Bodies, XPBD-Pfad.
#include "SoftBody.h"
#include "../../Core/Hash.h"
#include <algorithm>
#include <map>

namespace Talos {

// ================================================================ Hilfen
static TAL_INLINE float SixVolume(const Vec3 &a, const Vec3 &b, const Vec3 &c, const Vec3 &d)
{
	// 6*V eines Tetraeders. Vorzeichenbehaftet — die Orientierung MUSS erhalten
	// bleiben, sonst stülpt sich das Element beim Lösen um ("inverted element").
	return (b - a).Cross(c - a).Dot(d - a);
}

// ================================================================ SharedSettings
uint SoftBodySharedSettings::AddVertex(const Vec3 &inPosition, float inInvMass)
{
	Vertex v;
	v.mPosition = inPosition;
	v.mInvMass = inInvMass;
	mVertices.push_back(v);
	return (uint)mVertices.size() - 1;
}

void SoftBodySharedSettings::AddFace(uint32 inV1, uint32 inV2, uint32 inV3)
{
	Face f;
	f.mV[0] = inV1; f.mV[1] = inV2; f.mV[2] = inV3;
	mFaces.push_back(f);
}

void SoftBodySharedSettings::AddEdge(uint32 inV1, uint32 inV2, float inCompliance)
{
	Edge e;
	e.mV[0] = inV1; e.mV[1] = inV2;
	e.mCompliance = inCompliance;
	if (inV1 < mVertices.size() && inV2 < mVertices.size())
		e.mRestLength = (mVertices[inV1].mPosition - mVertices[inV2].mPosition).Length();
	mEdges.push_back(e);
}

void SoftBodySharedSettings::AddTetrahedron(uint32 inV1, uint32 inV2, uint32 inV3, uint32 inV4, float inCompliance)
{
	Volume v;
	v.mV[0] = inV1; v.mV[1] = inV2; v.mV[2] = inV3; v.mV[3] = inV4;
	v.mCompliance = inCompliance;
	if (inV1 < mVertices.size() && inV2 < mVertices.size() && inV3 < mVertices.size() && inV4 < mVertices.size())
		v.mSixRestVolume = SixVolume(mVertices[inV1].mPosition, mVertices[inV2].mPosition,
		                             mVertices[inV3].mPosition, mVertices[inV4].mPosition);
	mVolumeConstraints.push_back(v);
}

void SoftBodySharedSettings::CreateEdges(float inCompliance)
{
	// Jede Kante GENAU EINMAL. Eine doppelt eingetragene Kante ist doppelt so
	// steif — bei einem Gitter sind die inneren Kanten in zwei Dreiecken, die
	// Randkanten nur in einem. Ohne Deduplizierung bekommt der Stoff also am
	// Rand eine andere Steifigkeit als in der Mitte, ohne dass das jemand
	// angeordnet hätte.
	std::map<std::pair<uint32, uint32>, char> unique;
	for (const Face &f : mFaces)
		for (uint i = 0; i < 3; ++i)
		{
			uint32 a = f.mV[i], b = f.mV[(i + 1) % 3];
			if (a == b) continue;
			unique[{ Min(a, b), Max(a, b) }] = 1;
		}
	for (const auto &kv : unique)
		AddEdge(kv.first.first, kv.first.second, inCompliance);
}

void SoftBodySharedSettings::CreateDihedralBendConstraints(float inCompliance)
{
	// Dreieckspaare mit gemeinsamer Kante suchen. std::map, nicht unordered_map:
	// die Reihenfolge der Constraints bestimmt das Ergebnis eines Gauss-Seidel-
	// Solvers, und eine Hashreihenfolge ist nicht über Plattformen stabil (§5.1).
	struct Wing { uint32 mCount = 0; uint32 mOpposite[2] = { 0, 0 }; };
	std::map<std::pair<uint32, uint32>, Wing> edges;
	for (const Face &f : mFaces)
		for (uint i = 0; i < 3; ++i)
		{
			uint32 a = f.mV[i], b = f.mV[(i + 1) % 3], c = f.mV[(i + 2) % 3];
			if (a == b || b == c || a == c) continue;
			Wing &w = edges[{ Min(a, b), Max(a, b) }];
			if (w.mCount < 2) w.mOpposite[w.mCount] = c;
			++w.mCount;
		}

	for (const auto &kv : edges)
	{
		if (kv.second.mCount != 2) continue;          // Rand oder Non-Manifold
		DihedralBend d;
		d.mV[0] = kv.first.first;
		d.mV[1] = kv.first.second;
		d.mV[2] = kv.second.mOpposite[0];
		d.mV[3] = kv.second.mOpposite[1];
		d.mCompliance = inCompliance;
		mBendConstraints.push_back(d);
	}
	CalculateRestState();
}

void SoftBodySharedSettings::CalculateRestState()
{
	for (Edge &e : mEdges)
		e.mRestLength = (mVertices[e.mV[0]].mPosition - mVertices[e.mV[1]].mPosition).Length();
	for (Volume &v : mVolumeConstraints)
		v.mSixRestVolume = SixVolume(mVertices[v.mV[0]].mPosition, mVertices[v.mV[1]].mPosition,
		                             mVertices[v.mV[2]].mPosition, mVertices[v.mV[3]].mPosition);
	for (DihedralBend &d : mBendConstraints)
	{
		// Ruhewinkel aus der Ruhelage. Wer eine bereits gefaltete Form lädt (ein
		// Vorhang mit Falten), will sie behalten — nicht flachgebügelt bekommen.
		const Vec3 &p1 = mVertices[d.mV[0]].mPosition;
		Vec3 p2 = mVertices[d.mV[1]].mPosition - p1;
		Vec3 p3 = mVertices[d.mV[2]].mPosition - p1;
		Vec3 p4 = mVertices[d.mV[3]].mPosition - p1;
		Vec3 n1 = p2.Cross(p3), n2 = p2.Cross(p4);
		float l1 = n1.Length(), l2 = n2.Length();
		if (l1 < 1.0e-12f || l2 < 1.0e-12f) { d.mRestAngle = 0.0f; continue; }
		d.mRestAngle = ACos(Clamp((n1 / l1).Dot(n2 / l2), -1.0f, 1.0f));
	}
}

void SoftBodySharedSettings::CalculateMassFromArea(float inDensityPerArea)
{
	std::vector<float> mass(mVertices.size(), 0.0f);
	for (const Face &f : mFaces)
	{
		const Vec3 &a = mVertices[f.mV[0]].mPosition;
		const Vec3 &b = mVertices[f.mV[1]].mPosition;
		const Vec3 &c = mVertices[f.mV[2]].mPosition;
		float area = 0.5f * (b - a).Cross(c - a).Length();
		float third = area * inDensityPerArea / 3.0f;
		for (uint i = 0; i < 3; ++i) mass[f.mV[i]] += third;
	}
	for (uint i = 0; i < mVertices.size(); ++i)
	{
		if (mVertices[i].mInvMass == 0.0f) continue;   // fixiert bleibt fixiert
		mVertices[i].mInvMass = mass[i] > 1.0e-9f ? 1.0f / mass[i] : 1.0f;
	}
}

void SoftBodySharedSettings::CalculateMassFromVolume(float inDensity)
{
	std::vector<float> mass(mVertices.size(), 0.0f);
	for (const Volume &v : mVolumeConstraints)
	{
		float vol = Abs(SixVolume(mVertices[v.mV[0]].mPosition, mVertices[v.mV[1]].mPosition,
		                          mVertices[v.mV[2]].mPosition, mVertices[v.mV[3]].mPosition)) / 6.0f;
		float quarter = vol * inDensity / 4.0f;
		for (uint i = 0; i < 4; ++i) mass[v.mV[i]] += quarter;
	}
	for (uint i = 0; i < mVertices.size(); ++i)
	{
		if (mVertices[i].mInvMass == 0.0f) continue;
		mVertices[i].mInvMass = mass[i] > 1.0e-9f ? 1.0f / mass[i] : 1.0f;
	}
}

float SoftBodySharedSettings::CalculateVolume() const
{
	double sum = 0.0;
	for (const Face &f : mFaces)
	{
		const Vec3 &a = mVertices[f.mV[0]].mPosition;
		const Vec3 &b = mVertices[f.mV[1]].mPosition;
		const Vec3 &c = mVertices[f.mV[2]].mPosition;
		sum += (double)a.Dot(b.Cross(c));
	}
	return (float)(sum / 6.0);
}

AABox SoftBodySharedSettings::CalculateBounds() const
{
	AABox b;
	for (const Vertex &v : mVertices) b.Encapsulate(v.mPosition);
	return b;
}

std::string SoftBodySharedSettings::Validate() const
{
	uint32 n = (uint32)mVertices.size();
	if (n == 0) return "keine Vertices";
	for (const Vertex &v : mVertices)
	{
		if (!v.mPosition.IsFiniteV()) return "Vertex-Position ist nicht endlich";
		if (v.mInvMass < 0.0f) return "negative inverse Masse";
	}
	for (const Edge &e : mEdges)
	{
		if (e.mV[0] >= n || e.mV[1] >= n) return "Edge zeigt auf einen nicht vorhandenen Vertex";
		if (e.mV[0] == e.mV[1]) return "Edge mit identischen Enden";
		if (e.mRestLength < 0.0f) return "negative Ruhelaenge";
		if (e.mCompliance < 0.0f) return "negative Compliance";
	}
	for (const DihedralBend &d : mBendConstraints)
		for (uint i = 0; i < 4; ++i)
			if (d.mV[i] >= n) return "Bend zeigt auf einen nicht vorhandenen Vertex";
	for (const Volume &v : mVolumeConstraints)
		for (uint i = 0; i < 4; ++i)
			if (v.mV[i] >= n) return "Volume zeigt auf einen nicht vorhandenen Vertex";
	for (const Face &f : mFaces)
		for (uint i = 0; i < 3; ++i)
			if (f.mV[i] >= n) return "Face zeigt auf einen nicht vorhandenen Vertex";
	for (const SkinnedVertex &s : mSkinnedVertices)
	{
		if (s.mVertex >= n) return "Skinning zeigt auf einen nicht vorhandenen Vertex";
		if (s.mNumWeights > 4) return "mehr als vier Skinning-Gewichte";
	}
	return std::string();
}

uint64 SoftBodySharedSettings::GetContentHash() const
{
	uint64 h = cFNVOffsetBasis;
	for (const Vertex &v : mVertices)
	{
		h = HashFloat(v.mPosition.x, h); h = HashFloat(v.mPosition.y, h); h = HashFloat(v.mPosition.z, h);
		h = HashFloat(v.mInvMass, h);
	}
	for (const Edge &e : mEdges)
	{ h = HashU32(e.mV[0], h); h = HashU32(e.mV[1], h); h = HashFloat(e.mRestLength, h); h = HashFloat(e.mCompliance, h); }
	for (const DihedralBend &d : mBendConstraints)
	{ for (uint i = 0; i < 4; ++i) h = HashU32(d.mV[i], h); h = HashFloat(d.mRestAngle, h); }
	for (const Volume &v : mVolumeConstraints)
	{ for (uint i = 0; i < 4; ++i) h = HashU32(v.mV[i], h); h = HashFloat(v.mSixRestVolume, h); }
	for (const Face &f : mFaces)
		for (uint i = 0; i < 3; ++i) h = HashU32(f.mV[i], h);
	return h;
}

// ---------------------------------------------------------------- Generatoren
Ref<SoftBodySharedSettings> SoftBodySharedSettings::sCreateCloth(uint inNumX, uint inNumZ, float inSpacing,
                                                                 float inCompliance, float inBendCompliance,
                                                                 uint inFixMask)
{
	Ref<SoftBodySharedSettings> s = new SoftBodySharedSettings();
	inNumX = Max(2u, inNumX); inNumZ = Max(2u, inNumZ);
	float ox = -0.5f * (inNumX - 1) * inSpacing;
	float oz = -0.5f * (inNumZ - 1) * inSpacing;
	for (uint z = 0; z < inNumZ; ++z)
		for (uint x = 0; x < inNumX; ++x)
		{
			bool fixed = false;
			if ((inFixMask & 1) && x == 0 && z == 0) fixed = true;
			if ((inFixMask & 2) && x == inNumX - 1 && z == 0) fixed = true;
			if ((inFixMask & 4) && z == 0) fixed = true;
			s->AddVertex(Vec3(ox + x * inSpacing, 0.0f, oz + z * inSpacing), fixed ? 0.0f : 1.0f);
		}
	auto idx = [&](uint x, uint z) { return (uint32)(z * inNumX + x); };
	for (uint z = 0; z + 1 < inNumZ; ++z)
		for (uint x = 0; x + 1 < inNumX; ++x)
		{
			s->AddFace(idx(x, z), idx(x + 1, z), idx(x + 1, z + 1));
			s->AddFace(idx(x, z), idx(x + 1, z + 1), idx(x, z + 1));
		}
	s->CreateEdges(inCompliance);
	s->CreateDihedralBendConstraints(inBendCompliance);
	return s;
}

Ref<SoftBodySharedSettings> SoftBodySharedSettings::sCreateBox(const Vec3 &inHalfExtent, float inCompliance,
                                                               float inVolumeCompliance)
{
	Ref<SoftBodySharedSettings> s = new SoftBodySharedSettings();
	const float x = inHalfExtent.x, y = inHalfExtent.y, z = inHalfExtent.z;
	s->AddVertex(Vec3(-x, -y, -z)); // 0
	s->AddVertex(Vec3( x, -y, -z)); // 1
	s->AddVertex(Vec3( x, -y,  z)); // 2
	s->AddVertex(Vec3(-x, -y,  z)); // 3
	s->AddVertex(Vec3(-x,  y, -z)); // 4
	s->AddVertex(Vec3( x,  y, -z)); // 5
	s->AddVertex(Vec3( x,  y,  z)); // 6
	s->AddVertex(Vec3(-x,  y,  z)); // 7
	// Alle Normalen nach AUSSEN — sonst ist das Volumen negativ und der Druck
	// saugt statt zu blasen.
	s->AddFace(0, 1, 2); s->AddFace(0, 2, 3);      // unten (-Y)
	s->AddFace(4, 6, 5); s->AddFace(4, 7, 6);      // oben (+Y)
	s->AddFace(0, 4, 5); s->AddFace(0, 5, 1);      // vorne (-Z)
	s->AddFace(3, 2, 6); s->AddFace(3, 6, 7);      // hinten (+Z)
	s->AddFace(0, 3, 7); s->AddFace(0, 7, 4);      // links (-X)
	s->AddFace(1, 6, 2); s->AddFace(1, 5, 6);      // rechts (+X)
	s->CreateEdges(inCompliance);
	// 5-Tetraeder-Zerlegung: vier Ecktetraeder + ein zentrales. Die Ecken mit
	// gerader Paritaet ({0,2,5,7}) bilden das zentrale Element.
	s->AddTetrahedron(1, 0, 2, 5, inVolumeCompliance);
	s->AddTetrahedron(3, 0, 2, 7, inVolumeCompliance);
	s->AddTetrahedron(4, 0, 5, 7, inVolumeCompliance);
	s->AddTetrahedron(6, 2, 5, 7, inVolumeCompliance);
	s->AddTetrahedron(0, 2, 5, 7, inVolumeCompliance);
	// Diagonalen: ohne sie ist der Wuerfel ein Scherengitter (die Kanten allein
	// halten keinen Winkel).
	s->AddEdge(0, 2, inCompliance); s->AddEdge(0, 5, inCompliance); s->AddEdge(0, 7, inCompliance);
	s->AddEdge(2, 5, inCompliance); s->AddEdge(2, 7, inCompliance); s->AddEdge(5, 7, inCompliance);
	return s;
}

Ref<SoftBodySharedSettings> SoftBodySharedSettings::sCreateSphere(float inRadius, uint inSubdivisions, float inCompliance)
{
	Ref<SoftBodySharedSettings> s = new SoftBodySharedSettings();
	// Oktaeder als Basis (alle Dreiecke gleich orientiert, nach aussen).
	s->AddVertex(Vec3( inRadius, 0, 0)); s->AddVertex(Vec3(-inRadius, 0, 0));
	s->AddVertex(Vec3(0,  inRadius, 0)); s->AddVertex(Vec3(0, -inRadius, 0));
	s->AddVertex(Vec3(0, 0,  inRadius)); s->AddVertex(Vec3(0, 0, -inRadius));
	std::vector<Face> faces = {
		{{0, 2, 4}}, {{2, 1, 4}}, {{1, 3, 4}}, {{3, 0, 4}},
		{{2, 0, 5}}, {{1, 2, 5}}, {{3, 1, 5}}, {{0, 3, 5}},
	};
	for (uint it = 0; it < inSubdivisions; ++it)
	{
		std::map<std::pair<uint32, uint32>, uint32> midpoints;   // deterministische Reihenfolge
		auto mid = [&](uint32 a, uint32 b) -> uint32 {
			auto key = std::make_pair(Min(a, b), Max(a, b));
			auto f = midpoints.find(key);
			if (f != midpoints.end()) return f->second;
			Vec3 p = (s->mVertices[a].mPosition + s->mVertices[b].mPosition) * 0.5f;
			p = p.NormalizedOr(Vec3::sAxisY()) * inRadius;
			uint32 i = (uint32)s->AddVertex(p);
			midpoints[key] = i;
			return i;
		};
		std::vector<Face> next;
		for (const Face &f : faces)
		{
			uint32 a = mid(f.mV[0], f.mV[1]), b = mid(f.mV[1], f.mV[2]), c = mid(f.mV[2], f.mV[0]);
			next.push_back({{ f.mV[0], a, c }});
			next.push_back({{ a, f.mV[1], b }});
			next.push_back({{ c, b, f.mV[2] }});
			next.push_back({{ a, b, c }});
		}
		faces.swap(next);
	}
	s->mFaces = faces;
	s->CreateEdges(inCompliance);
	return s;
}

// ================================================================ SoftBody
SoftBody::SoftBody(const SoftBodyCreationSettings &inSettings, PhysicsSystem &inSystem)
	: mSettings(inSettings), mSystem(&inSystem), mPosition(inSettings.mPosition)
{
	mShared = mSettings.mSettings.GetPtr();
	if (mShared == nullptr) return;

	mVertices.resize(mShared->mVertices.size());
	for (uint i = 0; i < mVertices.size(); ++i)
	{
		// Die Drehung wandert EINMAL in die Vertices. Danach hat der Soft Body
		// keine Orientierung mehr — er hat keine, das ist der Punkt.
		Vec3 p = mSettings.mRotation * mShared->mVertices[i].mPosition;
		mVertices[i].mPosition = p;
		mVertices[i].mPrevPosition = p;
		mVertices[i].mInvMass = mShared->mVertices[i].mInvMass;
	}
	mTotalMass = 0.0f;
	mHasFixedVertices = false;
	for (const SoftBodyVertex &v : mVertices)
	{
		if (v.mInvMass > 0.0f) mTotalMass += 1.0f / v.mInvMass;
		else mHasFixedVertices = true;
	}

	mRestVolume = mShared->CalculateVolume();
	mEdgeLambda.resize(mShared->mEdges.size(), 0.0f);
	mBendLambda.resize(mShared->mBendConstraints.size(), 0.0f);
	mVolumeLambda.resize(mShared->mVolumeConstraints.size(), 0.0f);
	mContactNormals.resize(mVertices.size(), Vec3::sZero());
	mGradients.resize(mVertices.size(), Vec3::sZero());
	mVertexShape = new SphereShape(Max(mSettings.mVertexRadius, 1.0e-3f));
}

void SoftBody::AddToPhysicsSystem()
{
	if (mAdded || mSystem == nullptr) return;
	mSystem->AddStepListener(this);
	mAdded = true;
}

Vec3 SoftBody::GetCenterOfMass() const
{
	Vec3 sum = Vec3::sZero();
	float m = 0.0f;
	for (const SoftBodyVertex &v : mVertices)
	{
		if (v.mInvMass <= 0.0f) continue;
		float mi = 1.0f / v.mInvMass;
		sum += v.mPosition * mi;
		m += mi;
	}
	return m > 0.0f ? sum / m : Vec3::sZero();
}

Vec3 SoftBody::GetCenterOfMassVelocity() const
{
	Vec3 sum = Vec3::sZero();
	float m = 0.0f;
	for (const SoftBodyVertex &v : mVertices)
	{
		if (v.mInvMass <= 0.0f) continue;
		float mi = 1.0f / v.mInvMass;
		sum += v.mVelocity * mi;
		m += mi;
	}
	return m > 0.0f ? sum / m : Vec3::sZero();
}

float SoftBody::GetVolume() const
{
	if (mShared == nullptr) return 0.0f;
	double sum = 0.0;
	for (const SoftBodySharedSettings::Face &f : mShared->mFaces)
	{
		const Vec3 &a = mVertices[f.mV[0]].mPosition;
		const Vec3 &b = mVertices[f.mV[1]].mPosition;
		const Vec3 &c = mVertices[f.mV[2]].mPosition;
		sum += (double)a.Dot(b.Cross(c));
	}
	return (float)(sum / 6.0);
}

AABox SoftBody::GetLocalBounds() const
{
	AABox b;
	for (const SoftBodyVertex &v : mVertices) b.Encapsulate(v.mPosition);
	return b;
}

AABox SoftBody::GetWorldBounds() const
{
	AABox b = GetLocalBounds();
	Vec3 o = ToVec3(mPosition);
	return AABox(b.mMin + o, b.mMax + o);
}

void SoftBody::SetLinearVelocity(const Vec3 &inVelocity)
{
	for (SoftBodyVertex &v : mVertices) if (v.mInvMass > 0.0f) v.mVelocity = inVelocity;
}

void SoftBody::AddLinearVelocity(const Vec3 &inVelocity)
{
	for (SoftBodyVertex &v : mVertices) if (v.mInvMass > 0.0f) v.mVelocity += inVelocity;
}

void SoftBody::SetVertexInvMass(uint inIndex, float inInvMass)
{
	if (inIndex >= mVertices.size()) return;
	float old = mVertices[inIndex].mInvMass;
	if (old > 0.0f) mTotalMass -= 1.0f / old;
	mVertices[inIndex].mInvMass = Max(0.0f, inInvMass);
	if (mVertices[inIndex].mInvMass > 0.0f) mTotalMass += 1.0f / mVertices[inIndex].mInvMass;
	mHasFixedVertices = false;
	for (const SoftBodyVertex &v : mVertices) if (v.mInvMass <= 0.0f) { mHasFixedVertices = true; break; }
}

// ---------------------------------------------------------------- Update
void SoftBody::Update(float inDeltaTime)
{
	if (mShared == nullptr || mVertices.empty() || inDeltaTime <= 0.0f) return;

	mNumCollisions = 0;
	for (SoftBodyVertex &v : mVertices) { v.mCollided = 0; }

	CollectCandidates(inDeltaTime);

	uint substeps = Max(1u, mSettings.mNumSubsteps);
	float h = inDeltaTime / (float)substeps;
	uint iterations = Max(1u, mSettings.mNumIterations);

	for (uint s = 0; s < substeps; ++s)
	{
		// XPBD: die Lambdas gehören zum SUBSTEP, nicht zum Tick. Sie über
		// Substeps zu behalten wäre der Fehler, der aus XPBD wieder PBD macht.
		std::fill(mEdgeLambda.begin(), mEdgeLambda.end(), 0.0f);
		std::fill(mBendLambda.begin(), mBendLambda.end(), 0.0f);
		std::fill(mVolumeLambda.begin(), mVolumeLambda.end(), 0.0f);
		mPressureLambda = 0.0f;

		ApplyGravityAndPredict(h);
		for (uint it = 0; it < iterations; ++it)
		{
			SolveEdges(h);
			SolveBend(h);
			SolveVolumes(h);
			SolvePressure(h);
			SolveSkinConstraints();
		}
		SolveCollisions(h);
		UpdateVelocities(h);
	}

	mForce = Vec3::sZero();

	// Wurzel dem Schwerpunkt nachziehen. Rein kosmetisch für die Zahlen — die
	// Simulation ändert sich nicht, weil alles um denselben Vektor verschoben wird.
	// NICHT bei fixierten Vertices: die Wurzel zu verschieben lässt local + root
	// für die freien Vertices gleich, aber ein Vertex mit invMass 0 bewegt sich
	// LOKAL nie — sein Weltpunkt wandert also jeden Tick um den Schwerpunkt-
	// versatz mit. Ein an der Wand aufgehängter Vorhang rutschte damit langsam
	// die Wand hinunter.
	if (mSettings.mUpdatePosition && !mHasFixedVertices)
	{
		Vec3 com = GetCenterOfMass();
		if (!com.IsNearZero())
		{
			for (SoftBodyVertex &v : mVertices) { v.mPosition -= com; v.mPrevPosition -= com; }
			// Die Skinning-Ziele stehen im LOKALEN Raum und müssen mitwandern —
			// sonst zieht der harte Skin-Constraint den Vertex jeden Tick um den
			// Schwerpunktversatz daneben.
			for (Vec3 &sp : mSkinnedPositions) sp -= com;
			mPosition = mPosition + com;
		}
	}
}

void SoftBody::ApplyGravityAndPredict(float inSubDt)
{
	// F wirkt auf den GESAMTEN Körper: jeder Vertex bekommt dieselbe
	// BESCHLEUNIGUNG, nicht dieselbe Kraft — sonst flögen leichte Vertices davon
	// und der Stoff risse an den feinen Stellen auf.
	Vec3 g = mSystem->GetGravity() * mSettings.mGravityFactor;
	if (mTotalMass > 0.0f) g += mForce / mTotalMass;
	float damp = Max(0.0f, 1.0f - mSettings.mLinearDamping * inSubDt);
	float max_v = mSettings.mMaxLinearVelocity;
	for (SoftBodyVertex &v : mVertices)
	{
		v.mPrevPosition = v.mPosition;
		if (v.mInvMass <= 0.0f) { v.mVelocity = Vec3::sZero(); continue; }
		v.mVelocity = (v.mVelocity + g * inSubDt) * damp;
		float l = v.mVelocity.Length();
		if (l > max_v) v.mVelocity = v.mVelocity * (max_v / l);
		v.mPosition += v.mVelocity * inSubDt;
	}
}

void SoftBody::SolveEdges(float inSubDt)
{
	float inv_h2 = 1.0f / (inSubDt * inSubDt);
	const std::vector<SoftBodySharedSettings::Edge> &edges = mShared->mEdges;
	for (uint i = 0; i < edges.size(); ++i)
	{
		const SoftBodySharedSettings::Edge &e = edges[i];
		SoftBodyVertex &v1 = mVertices[e.mV[0]];
		SoftBodyVertex &v2 = mVertices[e.mV[1]];
		float w = v1.mInvMass + v2.mInvMass;
		if (w <= 0.0f) continue;
		Vec3 d = v1.mPosition - v2.mPosition;
		float len = d.Length();
		if (len < 1.0e-9f) continue;
		Vec3 n = d / len;
		float C = len - e.mRestLength;
		float alpha = e.mCompliance * inv_h2;
		float dl = (-C - alpha * mEdgeLambda[i]) / (w + alpha);
		mEdgeLambda[i] += dl;
		v1.mPosition += n * (v1.mInvMass * dl);
		v2.mPosition -= n * (v2.mInvMass * dl);
	}
}

void SoftBody::SolveBend(float inSubDt)
{
	// Dihedral-Constraint nach Müller et al. (PBD 2007), in XPBD-Form.
	// C = acos(n1·n2) - phi0. Der Faktor 1/sqrt(1-d^2) kommt aus der Kettenregel
	// des acos und ist zugleich die Singularität: bei d = ±1 (koplanare oder
	// ganz gefaltete Dreiecke) ist der Gradient nicht definiert.
	//
	// VORZEICHEN, numerisch nachgemessen (zentrale Differenzen gegen die Formel,
	// Verhältnis exakt -1 in allen 12 Komponenten): die q_i aus der Literatur
	// sind das NEGATIVE von dd/dp_i. Also gilt
	//     grad_i C = -(1/s) * dd/dp_i = +q_i / s.
	// Mit dem falschen Vorzeichen zieht der Constraint die Falte auf, statt sie
	// zu schließen — der Solver pumpt dann Energie hinein: ein aufgehängtes Tuch
	// flog in diesem Test auf 2,1e7 m.
	float inv_h2 = 1.0f / (inSubDt * inSubDt);
	const std::vector<SoftBodySharedSettings::DihedralBend> &bends = mShared->mBendConstraints;
	for (uint i = 0; i < bends.size(); ++i)
	{
		const SoftBodySharedSettings::DihedralBend &b = bends[i];
		SoftBodyVertex &x1 = mVertices[b.mV[0]];
		SoftBodyVertex &x2 = mVertices[b.mV[1]];
		SoftBodyVertex &x3 = mVertices[b.mV[2]];
		SoftBodyVertex &x4 = mVertices[b.mV[3]];
		float w_sum = x1.mInvMass + x2.mInvMass + x3.mInvMass + x4.mInvMass;
		if (w_sum <= 0.0f) continue;

		Vec3 p2 = x2.mPosition - x1.mPosition;
		Vec3 p3 = x3.mPosition - x1.mPosition;
		Vec3 p4 = x4.mPosition - x1.mPosition;
		Vec3 c23 = p2.Cross(p3), c24 = p2.Cross(p4);
		float l23 = c23.LengthSq(), l24 = c24.LengthSq();
		if (l23 < 1.0e-14f || l24 < 1.0e-14f) continue;
		l23 = Sqrt(l23); l24 = Sqrt(l24);
		Vec3 n1 = c23 / l23, n2 = c24 / l24;
		float d = Clamp(n1.Dot(n2), -1.0f, 1.0f);
		float s = Sqrt(Max(0.0f, 1.0f - d * d));
		if (s < 1.0e-6f) continue;                       // Singularität, siehe oben

		Vec3 q3 = (p2.Cross(n2) + n1.Cross(p2) * d) / l23;
		Vec3 q4 = (p2.Cross(n1) + n2.Cross(p2) * d) / l24;
		Vec3 q2 = -(p3.Cross(n2) + n1.Cross(p3) * d) / l23 - (p4.Cross(n1) + n2.Cross(p4) * d) / l24;
		Vec3 q1 = -q2 - q3 - q4;

		// grad_i = -q_i / s  =>  |grad_i|^2 = |q_i|^2 / s^2
		float denom = (x1.mInvMass * q1.LengthSq() + x2.mInvMass * q2.LengthSq()
		             + x3.mInvMass * q3.LengthSq() + x4.mInvMass * q4.LengthSq()) / (s * s);
		if (denom < 1.0e-12f) continue;
		float C = ACos(d) - b.mRestAngle;
		float alpha = b.mCompliance * inv_h2;
		float dl = (-C - alpha * mBendLambda[i]) / (denom + alpha);
		mBendLambda[i] += dl;
		float k = dl / s;                                // grad_i C = +q_i/s
		x1.mPosition += q1 * (x1.mInvMass * k);
		x2.mPosition += q2 * (x2.mInvMass * k);
		x3.mPosition += q3 * (x3.mInvMass * k);
		x4.mPosition += q4 * (x4.mInvMass * k);
	}
}

void SoftBody::SolveVolumes(float inSubDt)
{
	float inv_h2 = 1.0f / (inSubDt * inSubDt);
	const std::vector<SoftBodySharedSettings::Volume> &vols = mShared->mVolumeConstraints;
	for (uint i = 0; i < vols.size(); ++i)
	{
		const SoftBodySharedSettings::Volume &t = vols[i];
		SoftBodyVertex &x1 = mVertices[t.mV[0]];
		SoftBodyVertex &x2 = mVertices[t.mV[1]];
		SoftBodyVertex &x3 = mVertices[t.mV[2]];
		SoftBodyVertex &x4 = mVertices[t.mV[3]];

		// C = 6V - 6V0, Gradienten sind die Kreuzprodukte der Gegenflächen.
		Vec3 g1 = (x4.mPosition - x2.mPosition).Cross(x3.mPosition - x2.mPosition);
		Vec3 g2 = (x3.mPosition - x1.mPosition).Cross(x4.mPosition - x1.mPosition);
		Vec3 g3 = (x4.mPosition - x1.mPosition).Cross(x2.mPosition - x1.mPosition);
		Vec3 g4 = (x2.mPosition - x1.mPosition).Cross(x3.mPosition - x1.mPosition);
		float denom = x1.mInvMass * g1.LengthSq() + x2.mInvMass * g2.LengthSq()
		            + x3.mInvMass * g3.LengthSq() + x4.mInvMass * g4.LengthSq();
		if (denom < 1.0e-12f) continue;
		float C = SixVolume(x1.mPosition, x2.mPosition, x3.mPosition, x4.mPosition) - t.mSixRestVolume;
		float alpha = t.mCompliance * inv_h2;
		float dl = (-C - alpha * mVolumeLambda[i]) / (denom + alpha);
		mVolumeLambda[i] += dl;
		x1.mPosition += g1 * (x1.mInvMass * dl);
		x2.mPosition += g2 * (x2.mInvMass * dl);
		x3.mPosition += g3 * (x3.mInvMass * dl);
		x4.mPosition += g4 * (x4.mInvMass * dl);
	}
}

void SoftBody::SolvePressure(float inSubDt)
{
	if (mSettings.mPressure <= 0.0f || mShared->mFaces.empty()) return;
	// Ein Gaskörper ist EIN Constraint über ALLE Vertices: C = V - V_ziel.
	// Der Gradient an einem Vertex ist die Summe der Flächennormalen seiner
	// Dreiecke — genau das, was ein Druck physikalisch tut (Kraft = p * A * n).
	std::fill(mGradients.begin(), mGradients.end(), Vec3::sZero());
	double vol6 = 0.0;
	for (const SoftBodySharedSettings::Face &f : mShared->mFaces)
	{
		const Vec3 &a = mVertices[f.mV[0]].mPosition;
		const Vec3 &b = mVertices[f.mV[1]].mPosition;
		const Vec3 &c = mVertices[f.mV[2]].mPosition;
		vol6 += (double)a.Dot(b.Cross(c));
		mGradients[f.mV[0]] += b.Cross(c);
		mGradients[f.mV[1]] += c.Cross(a);
		mGradients[f.mV[2]] += a.Cross(b);
	}
	float C = (float)vol6 - 6.0f * mRestVolume * mSettings.mPressure;
	float denom = 0.0f;
	for (uint i = 0; i < mVertices.size(); ++i)
		denom += mVertices[i].mInvMass * mGradients[i].LengthSq();
	if (denom < 1.0e-12f) return;
	float alpha = mSettings.mPressureCompliance / (inSubDt * inSubDt);
	float dl = (-C - alpha * mPressureLambda) / (denom + alpha);
	mPressureLambda += dl;
	for (uint i = 0; i < mVertices.size(); ++i)
		if (mVertices[i].mInvMass > 0.0f)
			mVertices[i].mPosition += mGradients[i] * (mVertices[i].mInvMass * dl);
}

void SoftBody::SolveSkinConstraints()
{
	if (mSkinnedPositions.empty()) return;
	for (const SoftBodySharedSettings::SkinnedVertex &s : mShared->mSkinnedVertices)
	{
		if (s.mVertex >= mVertices.size()) continue;
		SoftBodyVertex &v = mVertices[s.mVertex];
		const Vec3 &target = mSkinnedPositions[s.mVertex];
		if (v.mInvMass <= 0.0f || s.mMaxDistance <= 0.0f)
		{
			v.mPosition = target;                       // hart angebunden
			continue;
		}
		Vec3 d = v.mPosition - target;
		float len = d.Length();
		if (len > s.mMaxDistance && len > 1.0e-9f)
			v.mPosition = target + d * (s.mMaxDistance / len);
	}
}

void SoftBody::CollectCandidates(float inDeltaTime)
{
	mCandidates.clear();
	if (mSystem == nullptr) return;
	if (mSystem->GetTick() == 0) mSystem->OptimizeBroadPhase();   // vor dem ersten Update ist der Baum leer

	// Die Broadphase-Bäume stehen auf dem Stand des VORIGEN Ticks (der
	// StepListener läuft davor). Deshalb der Rand: Vertexradius + die Strecke,
	// die der schnellste Vertex in diesem Tick zurücklegen kann.
	float max_speed = 0.0f;
	for (const SoftBodyVertex &v : mVertices) max_speed = Max(max_speed, v.mVelocity.Length());
	float margin = mSettings.mVertexRadius + max_speed * inDeltaTime + 0.1f;
	AABox box = GetWorldBounds();
	box.mMin -= Vec3::sReplicate(margin);
	box.mMax += Vec3::sReplicate(margin);

	mSystem->GetBroadPhase().CollideAABox(box, mCandidates, BroadPhaseLayerFilter());
	std::sort(mCandidates.begin(), mCandidates.end());            // Regel Q2
	mCandidates.erase(std::unique(mCandidates.begin(), mCandidates.end()), mCandidates.end());
}

void SoftBody::SolveCollisions(float inSubDt)
{
	if (mCandidates.empty()) return;
	CollideShapeSettings cs;
	cs.mActiveEdgeMode = EActiveEdgeMode::CollideOnlyWithActive;
	float radius = Max(mSettings.mVertexRadius, 1.0e-3f);

	for (uint vi = 0; vi < mVertices.size(); ++vi)
	{
		SoftBodyVertex &v = mVertices[vi];
		if (v.mInvMass <= 0.0f) continue;
		RVec3 world = mPosition + v.mPosition;
		Vec3 wp = ToVec3(world);
		AABox vbox(wp - Vec3::sReplicate(radius), wp + Vec3::sReplicate(radius));

		for (BodyID id : mCandidates)
		{
			Body *b = mSystem->TryGetBody(id);
			if (b == nullptr || b->IsSensor()) continue;
			if (!b->GetWorldSpaceBounds().Overlaps(vbox)) continue;   // billiger Vorfilter

			AllHitCollisionCollector<CollideShapeResult> collector;
			PhysicsSystem::CollideShapeVsShape(
				mVertexShape.GetPtr(), RMat44::sRotationTranslation(Quat::sIdentity(), world), Vec3::sOne(),
				b->GetShape(), b->GetWorldTransform(), b->GetScale(), cs, collector);

			// Tiefster Kontakt gewinnt — deterministisch, weil bei Gleichstand der
			// erste gefundene bleibt (stabile Auswahl).
			const CollideShapeResult *best = nullptr;
			for (const CollideShapeResult &r : collector.mHits)
				if (r.mPenetrationDepth > 0.0f && (best == nullptr || r.mPenetrationDepth > best->mPenetrationDepth))
					best = &r;
			if (best == nullptr) continue;

			// mPenetrationAxis zeigt von Shape 1 (Vertex) nach Shape 2 (Körper);
			// gebraucht wird die Normale, die AUF den Vertex zeigt.
			Vec3 n = (-best->mPenetrationAxis).NormalizedOr(Vec3::sAxisY());
			Vec3 pre = v.mPosition;                       // vor der Korrektur, für den Gegenimpuls
			Vec3 correction = n * best->mPenetrationDepth;
			v.mPosition += correction;

			// Reibung im Positionsraum (PBD): der tangentiale Anteil der
			// Relativbewegung wird um höchstens mu * Eindringtiefe zurückgenommen.
			Vec3 dx = v.mPosition - v.mPrevPosition;
			Vec3 body_dx = b->GetPointVelocity(ToRVec3(best->mContactPointOn2)) * inSubDt;
			Vec3 rel = dx - body_dx;
			Vec3 tang = rel - n * rel.Dot(n);
			float tlen = tang.Length();
			Vec3 fric = Vec3::sZero();
			if (tlen > 1.0e-9f)
			{
				float max_f = mSettings.mFriction * best->mPenetrationDepth;
				fric = -tang * Min(1.0f, max_f / tlen);
				v.mPosition += fric;
			}

			// Gegenimpuls auf den Rigid Body — aus der GESCHWINDIGKEIT, nicht aus
			// der Positionskorrektur. Das ist der Unterschied zwischen "richtig"
			// und "Kiste fliegt 8,7 m weit": die Korrektur enthält auch das
			// Auflösen bereits bestehender Durchdringung. Bei h = 1/300 s wird
			// aus 2 cm Überlappung ein Impuls von m*0,02/0,0033 — pro Vertex und
			// Substep. Der Impuls, der wirklich ausgetauscht wird, ist der, der
			// die ANNÄHERUNG stoppt; mehr Impuls hat der Vertex nicht.
			if (mSettings.mApplyReactionToRigidBodies && b->IsDynamic())
			{
				float m = 1.0f / v.mInvMass;
				Vec3 rel_v = (pre - v.mPrevPosition) * (1.0f / inSubDt) - body_dx * (1.0f / inSubDt);
				float vn = rel_v.Dot(n);
				if (vn < 0.0f)
				{
					float jn = -m * vn;                        // stoppt die Annäherung
					Vec3 tang_v = rel_v - n * vn;
					float tvl = tang_v.Length();
					Vec3 jt = Vec3::sZero();
					if (tvl > 1.0e-9f)
						jt = tang_v * (-Min(mSettings.mFriction * jn, m * tvl) / tvl);
					// Impuls auf den Vertex wäre n*jn + jt; der Körper bekommt das Gegenteil.
					b->AddImpulse(-(n * jn + jt), ToRVec3(best->mContactPointOn2));
				}
			}

			mContactNormals[vi] = n;
			++v.mCollided;
			++mNumCollisions;
		}
	}
}

void SoftBody::UpdateVelocities(float inSubDt)
{
	float inv_h = 1.0f / inSubDt;
	for (uint i = 0; i < mVertices.size(); ++i)
	{
		SoftBodyVertex &v = mVertices[i];
		if (v.mInvMass <= 0.0f) { v.mVelocity = Vec3::sZero(); continue; }
		v.mVelocity = (v.mPosition - v.mPrevPosition) * inv_h;
		if (v.mCollided != 0 && mSettings.mRestitution > 0.0f)
		{
			const Vec3 &n = mContactNormals[i];
			float vn = v.mVelocity.Dot(n);
			if (vn < 0.0f) v.mVelocity -= n * ((1.0f + mSettings.mRestitution) * vn);
		}
	}
}

// ---------------------------------------------------------------- Skinning
void SoftBody::SkinVertices(const Mat44 *inJointMatrices, uint inNumJoints, bool inHardSkinAll)
{
	if (mShared == nullptr || mShared->mSkinnedVertices.empty()) return;
	mSkinnedPositions.resize(mVertices.size());
	for (uint i = 0; i < mSkinnedPositions.size(); ++i)
		mSkinnedPositions[i] = mVertices[i].mPosition;

	for (const SoftBodySharedSettings::SkinnedVertex &s : mShared->mSkinnedVertices)
	{
		if (s.mVertex >= mVertices.size()) continue;
		const Vec3 &rest = mShared->mVertices[s.mVertex].mPosition;
		Vec3 pos = Vec3::sZero();
		float wsum = 0.0f;
		for (uint w = 0; w < s.mNumWeights && w < 4; ++w)
		{
			if (s.mWeights[w].mJoint >= inNumJoints) continue;
			pos += (inJointMatrices[s.mWeights[w].mJoint] * rest) * s.mWeights[w].mWeight;
			wsum += s.mWeights[w].mWeight;
		}
		// Nicht normierte Gewichte sind der häufigste Exportfehler. Lieber
		// normieren als den Vertex in den Ursprung fallen lassen.
		if (wsum > 1.0e-6f && Abs(wsum - 1.0f) > 1.0e-4f) pos = pos / wsum;
		else if (wsum <= 1.0e-6f) continue;
		mSkinnedPositions[s.mVertex] = pos;
		if (inHardSkinAll)
		{
			mVertices[s.mVertex].mPosition = pos;
			mVertices[s.mVertex].mPrevPosition = pos;
			mVertices[s.mVertex].mVelocity = Vec3::sZero();
		}
	}
}

// ---------------------------------------------------------------- Debug §12.1
void SoftBody::Draw(DebugRenderer *inRenderer, const SoftBodyDrawSettings &inSettings) const
{
	if (inRenderer == nullptr || mShared == nullptr) return;
	auto world = [&](uint32 i) { return mPosition + mVertices[i].mPosition; };

	if (inSettings.mDrawFaces)
		for (const SoftBodySharedSettings::Face &f : mShared->mFaces)
			inRenderer->DrawTriangle(world(f.mV[0]), world(f.mV[1]), world(f.mV[2]), Color::sCyan());

	if (inSettings.mDrawEdges)
		for (const SoftBodySharedSettings::Edge &e : mShared->mEdges)
		{
			// Farbe nach Dehnung: das macht ein ausleierndes Netz SICHTBAR,
			// statt es in einer Zahl zu verstecken.
			float len = (mVertices[e.mV[0]].mPosition - mVertices[e.mV[1]].mPosition).Length();
			float stretch = e.mRestLength > 1.0e-6f ? Abs(len - e.mRestLength) / e.mRestLength : 0.0f;
			inRenderer->DrawLine(world(e.mV[0]), world(e.mV[1]), stretch > 0.05f ? Color::sRed() : Color::sGreen());
		}

	if (inSettings.mDrawFixedVertices)
		for (uint i = 0; i < mVertices.size(); ++i)
			if (mVertices[i].mInvMass <= 0.0f)
				inRenderer->DrawMarker(world(i), Color::sYellow(), 0.05f);

	if (inSettings.mDrawContacts)
		for (uint i = 0; i < mVertices.size(); ++i)
			if (mVertices[i].mCollided != 0)
				inRenderer->DrawMarker(world(i), Color::sMagenta(), 0.03f);
}

// ---------------------------------------------------------------- Determinismus
uint64 SoftBody::GetStateHash() const
{
	uint64 h = cFNVOffsetBasis;
	Vec3 p = ToVec3(mPosition);
	h = HashFloat(p.x, h); h = HashFloat(p.y, h); h = HashFloat(p.z, h);
	for (const SoftBodyVertex &v : mVertices)
	{
		h = HashFloat(v.mPosition.x, h); h = HashFloat(v.mPosition.y, h); h = HashFloat(v.mPosition.z, h);
		h = HashFloat(v.mVelocity.x, h); h = HashFloat(v.mVelocity.y, h); h = HashFloat(v.mVelocity.z, h);
		h = HashFloat(v.mInvMass, h);
	}
	return h;
}

void SoftBody::SaveState(StreamOut &inStream) const
{
	uint32 n = (uint32)mVertices.size();
	inStream.Write(n);
	// Die Wurzel in VOLLER Weltgenauigkeit sichern. Sie als float zu schreiben
	// hat im Double-Modus den Rollback zerstoert: die Vertices kamen bitgenau
	// zurueck, die Wurzel gerundet — und damit jeder Weltpunkt (§13.2).
	inStream.Write(mPosition);
	for (const SoftBodyVertex &v : mVertices)
	{
		inStream.Write(v.mPosition);
		inStream.Write(v.mPrevPosition);
		inStream.Write(v.mVelocity);
		inStream.Write(v.mInvMass);
	}
}

bool SoftBody::RestoreState(StreamIn &inStream)
{
	uint32 n = 0;
	inStream.Read(n);
	if (n != mVertices.size()) { inStream.SetFailed(); return false; }   // §13.9
	inStream.Read(mPosition);
	mTotalMass = 0.0f;
	for (SoftBodyVertex &v : mVertices)
	{
		inStream.Read(v.mPosition);
		inStream.Read(v.mPrevPosition);
		inStream.Read(v.mVelocity);
		inStream.Read(v.mInvMass);
		if (v.mInvMass > 0.0f) mTotalMass += 1.0f / v.mInvMass;
	}
	return !inStream.IsFailed();
}

} // namespace Talos
