// Tal/Physics/Character/CharacterVirtual.cpp — §8.1 / §18 S20
#include "CharacterVirtual.h"
#include "../../Core/Hash.h"
#include <algorithm>

namespace Talos {

namespace {

// Filter, der genau EINEN Körper ausblendet (den Charakter selbst gibt es als
// Body gar nicht — gebraucht wird das für den Boden beim Step-Test).
class IgnoreBodyFilter final : public BodyFilter
{
public:
	BodyID mIgnore;
	bool ShouldCollide(const BodyID &inBodyID) const override { return !(inBodyID == mIgnore); }
};

} // namespace

CharacterVirtual::CharacterVirtual(const CharacterSettings &inSettings, const RVec3 &inPosition, PhysicsSystem *inSystem)
	: mSettings(inSettings), mSystem(inSystem), mPosition(inPosition)
{
	if (mSettings.mShape.GetPtr() == nullptr) mSettings.mShape = new CapsuleShape(0.9f, 0.3f);
	mCosMaxSlope = Cos(mSettings.mMaxSlopeAngle);
}

void CharacterVirtual::SetDesiredVelocity(const Vec3 &inHorizontalVelocity, bool inJump, float inJumpSpeed)
{
	// Horizontal wird direkt gesetzt (kinematischer Charakter), vertikal bleibt
	// die simulierte Geschwindigkeit erhalten — sonst gäbe es keinen Fall.
	float vertical = mLinearVelocity.Dot(mUp);
	Vec3 horizontal = inHorizontalVelocity - mUp * inHorizontalVelocity.Dot(mUp);
	mDesiredVelocity = horizontal;
	if (inJump && IsSupported()) vertical = inJumpSpeed;
	mLinearVelocity = horizontal + mUp * vertical;
}

bool CharacterVirtual::SweepShape(const RVec3 &inFrom, const Vec3 &inDisplacement, ShapeCastResult &outHit) const
{
	if (mSystem == nullptr || inDisplacement.LengthSq() < 1.0e-12f) return false;
	AllHitCollisionCollector<ShapeCastResult> collector;
	ShapeCastSettings settings;
	settings.mBackFaceMode = EBackFaceMode::IgnoreBackFaces;
	// §8.1: Auf Netzen MUSS die Behandlung innerer Kanten aktiv sein, sonst
	// bleibt der Charakter an jeder Dreieckskante hängen. Die Narrowphase
	// verwirft solche Kontakte seit A28 selbst.
	settings.mActiveEdgeMode = EActiveEdgeMode::CollideOnlyWithActive;
	mSystem->CastShape(mSettings.mShape.GetPtr(), Vec3::sOne(),
	                   RMat44::sRotationTranslation(mRotation, inFrom), inDisplacement,
	                   settings, collector, BroadPhaseLayerFilter(), ObjectLayerFilter(), BodyFilter());
	if (collector.mHits.empty()) return false;

	// WICHTIG: Ein Charakter BERUEHRT staendig etwas — den Boden, an dem er
	// steht. Ein Sweep meldet diese Beruehrung als Treffer mit Fraktion 0.
	// Naehme man einfach den naechsten Treffer, stuende der Charakter fuer
	// immer still (gemessen: er lief keinen Zentimeter). Ein Treffer zaehlt
	// deshalb nur, wenn seine Normale der Bewegung ENTGEGENSTEHT.
	Vec3 direction = inDisplacement.Normalized();
	bool found = false;
	float best = 2.0f;
	for (const ShapeCastResult &h : collector.mHits)
	{
		Vec3 normal = (-h.mPenetrationAxis).NormalizedOr(mUp);
		if (normal.Dot(direction) > -0.02f) continue;      // blockiert nicht
		if (h.mFraction < best)
		{
			best = h.mFraction;
			outHit = h;
			outHit.mPenetrationAxis = -normal;             // normalisiert zurueckgeben
			found = true;
		}
	}
	return found;
}

void CharacterVirtual::CollectContacts(const RVec3 &inPosition, std::vector<CharacterContact> &outContacts) const
{
	outContacts.clear();
	if (mSystem == nullptr) return;

	AllHitCollisionCollector<CollideShapeResult> collector;
	CollideShapeSettings settings;
	settings.mMaxSeparationDistance = mSettings.mCharacterPadding;
	settings.mActiveEdgeMode = EActiveEdgeMode::CollideOnlyWithActive;
	mSystem->CollideShape(mSettings.mShape.GetPtr(), Vec3::sOne(),
	                      RMat44::sRotationTranslation(mRotation, inPosition), settings, collector,
	                      BroadPhaseLayerFilter(), ObjectLayerFilter(), BodyFilter());

	for (const CollideShapeResult &r : collector.mHits)
	{
		CharacterContact c;
		c.mBodyID = r.mBodyID2;
		c.mPosition = r.mContactPointOn2;
		// mPenetrationAxis zeigt von Shape 1 (Charakter) nach Shape 2 (Welt);
		// der Controller rechnet mit der Normale, die AUF ihn zeigt.
		c.mNormal = (-r.mPenetrationAxis).NormalizedOr(mUp);
		c.mDistance = -r.mPenetrationDepth;
		c.mIsWalkable = IsWalkable(c.mNormal);
		const Body *b = mSystem->TryGetBody(r.mBodyID2);
		if (b != nullptr && b->GetMotionProperties() != nullptr)
		{
			// Geschwindigkeit der Oberfläche am Kontaktpunkt — das ist die
			// Grundlage der Mitnahme durch bewegte Plattformen.
			Vec3 r_com = c.mPosition - ToVec3(b->GetPosition());
			c.mSurfaceVelocity = b->GetLinearVelocity() + b->GetAngularVelocity().Cross(r_com);
		}
		outContacts.push_back(c);
	}

	// Character gegen Character (§8.1): andere Controller wie Hindernisse behandeln.
	if (mOthers != nullptr)
		for (CharacterVirtual *other : *mOthers)
		{
			if (other == this || other->mSystem == nullptr) continue;
			AllHitCollisionCollector<CollideShapeResult> cc;
			PhysicsSystem::CollideShapeVsShape(
				mSettings.mShape.GetPtr(), RMat44::sRotationTranslation(mRotation, inPosition), Vec3::sOne(),
				other->GetShape(), RMat44::sRotationTranslation(other->GetRotation(), other->GetPosition()), Vec3::sOne(),
				settings, cc);
			for (const CollideShapeResult &r : cc.mHits)
			{
				CharacterContact c;
				c.mPosition = r.mContactPointOn2;
				c.mNormal = (-r.mPenetrationAxis).NormalizedOr(mUp);
				c.mDistance = -r.mPenetrationDepth;
				c.mIsWalkable = false;             // auf Köpfen läuft niemand
				c.mSurfaceVelocity = other->GetLinearVelocity();
				outContacts.push_back(c);
			}
		}

	// Deterministische Reihenfolge (Regel Q2): Body-Index, dann Position.
	std::stable_sort(outContacts.begin(), outContacts.end(),
		[](const CharacterContact &a, const CharacterContact &b) {
			if (!(a.mBodyID == b.mBodyID)) return a.mBodyID < b.mBodyID;
			if (a.mDistance != b.mDistance) return a.mDistance < b.mDistance;
			return a.mPosition.x < b.mPosition.x;
		});
}

void CharacterVirtual::ResolvePenetration()
{
	// Depenetration in kleinen Schritten: alle überlappenden Kontakte gemeinsam
	// betrachten und entlang der Summe der Normalen herausschieben. Ein Schritt
	// pro Kontakt (sequentiell) würde in einer Ecke hin- und herschieben.
	for (uint iteration = 0; iteration < 4; ++iteration)
	{
		CollectContacts(mPosition, mContacts);
		Vec3 correction = Vec3::sZero();
		float worst = 0.0f;
		for (const CharacterContact &c : mContacts)
		{
			float overlap = -c.mDistance - mSettings.mCharacterPadding;
			if (overlap <= 0.0f) continue;
			correction += c.mNormal * overlap;
			worst = Max(worst, overlap);
		}
		if (worst <= 1.0e-5f) break;
		mPosition += RVec3(correction * mSettings.mPenetrationRecoverySpeed);
	}
}

bool CharacterVirtual::TryStepUp(const Vec3 &inDisplacement)
{
	if (mSettings.mMaxStepHeight <= 0.0f) return false;
	Vec3 horizontal = inDisplacement - mUp * inDisplacement.Dot(mUp);
	if (horizontal.LengthSq() < 1.0e-8f) return false;

	// Klassischer Dreisprung: hoch, vorwärts, wieder runter. Bleibt einer der
	// drei Schritte stecken, war es keine Stufe, sondern eine Wand.
	RVec3 start = mPosition;
	ShapeCastResult hit;

	Vec3 up_move = mUp * mSettings.mMaxStepHeight;
	RVec3 up_pos = mPosition;
	if (SweepShape(up_pos, up_move, hit)) up_pos += RVec3(up_move * hit.mFraction);
	else up_pos += RVec3(up_move);

	RVec3 fwd_pos = up_pos;
	if (SweepShape(fwd_pos, horizontal, hit))
	{
		if (hit.mFraction < 0.05f) { mPosition = start; return false; }   // Wand, keine Stufe
		fwd_pos += RVec3(horizontal * hit.mFraction);
	}
	else fwd_pos += RVec3(horizontal);

	Vec3 down_move = -mUp * (mSettings.mMaxStepHeight + mSettings.mStepDownDistance);
	RVec3 down_pos = fwd_pos;
	bool landed = false;
	if (SweepShape(down_pos, down_move, hit))
	{
		down_pos += RVec3(down_move * hit.mFraction);
		Vec3 normal = (-hit.mPenetrationAxis).NormalizedOr(mUp);
		landed = IsWalkable(normal);
	}
	if (!landed) { mPosition = start; return false; }

	// Nur akzeptieren, wenn es wirklich vorwärts UND aufwärts ging. Eine
	// Mindestforderung an den Vorwärtsanteil hat sich als zu streng erwiesen:
	// direkt vor einer Stufe ist der Restweg gross, der Gewinn pro Tick klein.
	Vec3 gained = ToVec3(down_pos - start);
	float forward = (gained - mUp * gained.Dot(mUp)).Length();
	if (forward < 1.0e-4f) { mPosition = start; return false; }
	mPosition = down_pos;
	return true;
}

void CharacterVirtual::MoveAndSlide(const Vec3 &inDisplacement, float inDeltaTime)
{
	Vec3 remaining = inDisplacement;
	// Gesammelte Kontaktebenen. An einer Kante zwischen zwei Wänden muss die
	// Bewegung BEIDE Ebenen erfüllen — sonst zittert der Charakter in der Ecke
	// oder schlüpft hindurch (Multi-Plane-Solve, §8.1).
	Vec3 planes[4];
	uint num_planes = 0;

	for (uint iteration = 0; iteration < mSettings.mMaxSlideIterations; ++iteration)
	{
		if (remaining.LengthSq() < 1.0e-10f) break;

		ShapeCastResult hit;
		if (!SweepShape(mPosition, remaining, hit))
		{
			mPosition += RVec3(remaining);
			return;
		}

		// Bis kurz vor den Treffer bewegen.
		float travel = Max(0.0f, hit.mFraction - 1.0e-4f);
		mPosition += RVec3(remaining * travel);
		remaining = remaining * (1.0f - travel);

		Vec3 normal = (-hit.mPenetrationAxis).NormalizedOr(mUp);

		// Stufe? Nur bei fast senkrechten Hindernissen probieren.
		if (!IsWalkable(normal) && Abs(normal.Dot(mUp)) < 0.5f
		    && (IsSupported() || mGroundState == EGroundState::OnSteepGround))
		{
			RVec3 before = mPosition;
			if (TryStepUp(remaining))
			{
				// Der Step-Up hat die Bewegung übernommen.
				(void)before;
				return;
			}
		}

		if (num_planes < 4) planes[num_planes++] = normal;

		// Gleiten: Anteil in Richtung der Normalen entfernen …
		remaining = remaining - normal * remaining.Dot(normal);
		// … und danach prüfen, ob die neue Richtung eine FRÜHERE Ebene verletzt.
		for (uint i = 0; i + 1 < num_planes; ++i)
			if (remaining.Dot(planes[i]) < 0.0f)
			{
				// Zwei Ebenen: entlang ihrer Schnittkante gehen.
				Vec3 crease = planes[i].Cross(normal);
				float len2 = crease.LengthSq();
				if (len2 > 1.0e-8f) remaining = crease * (remaining.Dot(crease) / len2);
				else remaining = Vec3::sZero();
				break;
			}

		// Auf einer zu steilen Fläche darf die Bewegung nicht bergauf gleiten.
		if (!IsWalkable(normal) && remaining.Dot(mUp) > 0.0f && normal.Dot(mUp) > 0.0f)
			remaining = remaining - mUp * remaining.Dot(mUp);
	}
	(void)inDeltaTime;
}

void CharacterVirtual::UpdateGroundState(float inDeltaTime)
{
	mGroundState = EGroundState::InAir;
	mGroundNormal = mUp;
	mGroundVelocity = Vec3::sZero();
	mGroundBody = BodyID();

	CollectContacts(mPosition, mContacts);
	float best = -1.0f;
	for (const CharacterContact &c : mContacts)
	{
		float dot = c.mNormal.Dot(mUp);
		if (dot <= 0.05f) continue;                     // Wand oder Decke
		if (dot > best)
		{
			best = dot;
			mGroundNormal = c.mNormal;
			mGroundBody = c.mBodyID;
			mGroundVelocity = c.mSurfaceVelocity;
			mGroundContactPosition = ToRVec3(c.mPosition);
			mGroundState = c.mIsWalkable ? EGroundState::OnGround : EGroundState::OnSteepGround;
		}
	}

	// Ground-Snap (§8.1 „stick to floor"): Beim Bergablaufen würde der Charakter
	// sonst bei jeder Kante abheben und in kleinen Sprüngen die Rampe hinunter
	// hüpfen. Nur nach unten und nur, wenn er vorher schon Boden hatte.
	if (mSettings.mStickToFloor && mGroundState == EGroundState::InAir
	    && mLinearVelocity.Dot(mUp) <= 0.0f && mSettings.mStepDownDistance > 0.0f)
	{
		ShapeCastResult hit;
		Vec3 down = -mUp * mSettings.mStepDownDistance;
		if (SweepShape(mPosition, down, hit))
		{
			Vec3 normal = (-hit.mPenetrationAxis).NormalizedOr(mUp);
			if (IsWalkable(normal))
			{
				mPosition += RVec3(down * hit.mFraction);
				mGroundNormal = normal;
				mGroundBody = hit.mBodyID2;
				mGroundState = EGroundState::OnGround;
				const Body *b = mSystem != nullptr ? mSystem->TryGetBody(hit.mBodyID2) : nullptr;
				if (b != nullptr && b->GetMotionProperties() != nullptr)
					mGroundVelocity = b->GetLinearVelocity();
			}
		}
	}
	(void)inDeltaTime;
}

void CharacterVirtual::PushBodies(float inDeltaTime)
{
	if (!mSettings.mCanPushBodies || mSystem == nullptr || inDeltaTime <= 0.0f) return;
	for (const CharacterContact &c : mContacts)
	{
		Body *b = mSystem->TryGetBody(c.mBodyID);
		if (b == nullptr || !b->IsDynamic()) continue;
		// Nur schieben, wenn der Charakter GEGEN den Körper läuft.
		Vec3 relative = mLinearVelocity - b->GetLinearVelocity();
		float approach = relative.Dot(-c.mNormal);
		// Der Charakter wird an einem Kontakt gebremst (Schritt 8), seine
		// Geschwindigkeit zeigt danach nicht mehr in den Koerper hinein. Deshalb
		// zaehlt hier die GEWOLLTE Bewegung, nicht die bereits korrigierte.
		if (approach <= 0.0f) approach = mDesiredVelocity.Dot(-c.mNormal);
		if (approach <= 0.0f) continue;
		// Impuls aus der begrenzten Kraft. Ohne Deckel schöbe ein Fußgänger
		// einen Lastwagen zur Seite.
		float impulse = Min(mSettings.mMaxPushForce * inDeltaTime, mSettings.mMass * approach);
		b->AddImpulse(-c.mNormal * impulse, ToRVec3(c.mPosition));
	}
}

bool CharacterVirtual::SetShape(const Shape *inShape, bool inCheckOverlap)
{
	if (inShape == nullptr) return false;
	if (inCheckOverlap && mSystem != nullptr)
	{
		// §8.1 Ducken/Aufstehen: das neue Shape darf nicht in der Welt stecken.
		AllHitCollisionCollector<CollideShapeResult> collector;
		CollideShapeSettings settings;
		mSystem->CollideShape(inShape, Vec3::sOne(), RMat44::sRotationTranslation(mRotation, mPosition),
		                      settings, collector, BroadPhaseLayerFilter(), ObjectLayerFilter(), BodyFilter());
		for (const CollideShapeResult &r : collector.mHits)
			if (r.mPenetrationDepth > mSettings.mCharacterPadding) return false;
	}
	mSettings.mShape = const_cast<Shape *>(inShape);
	return true;
}

void CharacterVirtual::Update(float inDeltaTime, const Vec3 &inGravity)
{
	if (inDeltaTime <= 0.0f) return;

	// 1. Schwerkraft — nur in der Luft oder auf zu steilem Grund.
	if (mGroundState != EGroundState::OnGround)
		mLinearVelocity += inGravity * inDeltaTime;
	else if (mLinearVelocity.Dot(mUp) < 0.0f)
		mLinearVelocity -= mUp * mLinearVelocity.Dot(mUp);   // nicht in den Boden drücken

	// 2. Mitnahme durch bewegte Plattformen (§8.1 relativer Frame).
	// NICHT ueber v*dt: bei einer DREHENDEN Plattform ist die Tangentialgeschwindigkeit
	// nur die Momentanrichtung, und wer sie geradeaus fortfuehrt, wandert pro Tick
	// ein Stueck nach aussen (gemessen: 2,51 -> 2,58 m Radius in 4 s auf einem
	// Karussell mit 1 rad/s). Richtig ist der relative Frame: die Lage des
	// Charakters IM Koerper festhalten und mit dessen neuem Transform wieder
	// aufloesen. Damit stimmt die Bahn exakt, auch bei Drehung.
	Vec3 displacement = mLinearVelocity * inDeltaTime;
	if (mGroundState == EGroundState::OnGround && mHasGroundTransform && mSystem != nullptr)
	{
		const Body *ground = mSystem->TryGetBody(mGroundBody);
		if (ground != nullptr)
		{
			RMat44 now = ground->GetCenterOfMassTransform();
			RVec3 local = mGroundTransform.InversedRotationTranslation() * mPosition;
			RVec3 carried = now * local;
			displacement += ToVec3(carried - mPosition);

			// Eigendrehung: nur die Komponente um die Up-Achse uebernehmen —
			// eine kippende Plattform darf den Charakter nicht umlegen.
			if (mSettings.mFollowPlatformRotation)
			{
				Quat delta = now.GetQuaternion() * mGroundTransform.GetQuaternion().Conjugated();
				float angle_about_up = 2.0f * ATan2(Vec3(delta.x, delta.y, delta.z).Dot(mUp), delta.w);
				if (Abs(angle_about_up) > 1.0e-6f)
					mRotation = (Quat::sRotation(mUp, angle_about_up) * mRotation).Normalized();
			}
		}
	}

	// 3. Aus Durchdringungen heraus (kann durch fremde Bewegung entstanden sein)
	ResolvePenetration();

	// 4. Bewegen und gleiten
	MoveAndSlide(displacement, inDeltaTime);

	// 5. Noch einmal aus Durchdringungen heraus. Der Sweep kennt nur Koerper der
	//    Welt — andere CHARAKTERE sind keine Koerper und tauchen erst hier auf.
	ResolvePenetration();

	// 6. Bodenzustand neu bestimmen, ggf. am Boden kleben
	UpdateGroundState(inDeltaTime);

	// 7. Dynamische Körper anschieben
	PushBodies(inDeltaTime);

	// Transform des Bodenkoerpers fuer den naechsten Tick sichern (relativer Frame).
	mHasGroundTransform = false;
	if (mGroundState == EGroundState::OnGround && mSystem != nullptr)
	{
		const Body *ground = mSystem->TryGetBody(mGroundBody);
		if (ground != nullptr)
		{
			mGroundTransform = ground->GetCenterOfMassTransform();
			mHasGroundTransform = true;
		}
	}

	// 8. Geschwindigkeit an die Realität anpassen: Was durch Gleiten und
	// Depenetration verhindert wurde, darf nicht in der Geschwindigkeit
	// stehenbleiben — sonst „klebt" der Charakter an Wänden.
	for (const CharacterContact &c : mContacts)
	{
		if (c.mDistance > mSettings.mCharacterPadding) continue;
		float into = mLinearVelocity.Dot(-c.mNormal);
		if (into > 0.0f) mLinearVelocity += c.mNormal * into;
	}
}

void CharacterVirtual::SaveState(StreamOut &inStream) const
{
	inStream.Write(mPosition);
	inStream.Write(mRotation);
	inStream.Write(mLinearVelocity);
	uint8 state = (uint8)mGroundState;
	inStream.Write(state);
	inStream.Write(mGroundNormal);
	inStream.Write(mGroundVelocity);
	uint32 ground = mGroundBody.GetIndexAndSequenceNumber();
	inStream.Write(ground);
}

void CharacterVirtual::RestoreState(StreamIn &inStream)
{
	inStream.Read(mPosition);
	inStream.Read(mRotation);
	inStream.Read(mLinearVelocity);
	mGroundState = (EGroundState)inStream.Read<uint8>();
	inStream.Read(mGroundNormal);
	inStream.Read(mGroundVelocity);
	mGroundBody = BodyID(inStream.Read<uint32>());
}

uint64 CharacterVirtual::GetStateHash() const
{
	uint64 h = cFNVOffsetBasis;
	h = HashFloat((float)mPosition.x, h); h = HashFloat((float)mPosition.y, h); h = HashFloat((float)mPosition.z, h);
	h = HashFloat(mLinearVelocity.x, h); h = HashFloat(mLinearVelocity.y, h); h = HashFloat(mLinearVelocity.z, h);
	h = HashU32((uint32)mGroundState, h);
	return h;
}

} // namespace Talos
