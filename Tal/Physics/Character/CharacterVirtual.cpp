// Tal/Physics/Character/CharacterVirtual.cpp: §8.1 / §18 S20
#include "CharacterVirtual.h"
#include "../../Core/Hash.h"
#include <algorithm>

namespace Talos {

namespace {

// Filter that hides exactly ONE body (the character is no body itself;
// this is needed for the ground in the step test).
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
	// Horizontal is set directly (kinematic character), vertical keeps the
	// simulated velocity, else there would be no falling.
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
	// §8.1: meshes need inner edge handling, else the character snags on every
	// triangle edge. The narrowphase drops such contacts itself since A28.
	settings.mActiveEdgeMode = EActiveEdgeMode::CollideOnlyWithActive;
	mSystem->CastShape(mSettings.mShape.GetPtr(), Vec3::sOne(),
	                   RMat44::sRotationTranslation(mRotation, inFrom), inDisplacement,
	                   settings, collector, BroadPhaseLayerFilter(), ObjectLayerFilter(), BodyFilter());
	if (collector.mHits.empty()) return false;

	// A character ALWAYS touches something, the floor it stands on, and a sweep
	// reports that as a hit at fraction 0. Taking the nearest hit would pin it
	// forever (measured: not one centimetre walked). A hit therefore counts only
	// if its normal OPPOSES the movement.
	Vec3 direction = inDisplacement.Normalized();
	bool found = false;
	float best = 2.0f;
	for (const ShapeCastResult &h : collector.mHits)
	{
		Vec3 normal = (-h.mPenetrationAxis).NormalizedOr(mUp);
		if (normal.Dot(direction) > -0.02f) continue;      // does not block
		if (h.mFraction < best)
		{
			best = h.mFraction;
			outHit = h;
			outHit.mPenetrationAxis = -normal;             // answer it normalised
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
		// mPenetrationAxis points from shape 1 (character) to shape 2 (world); the
		// controller works with the normal pointing AT itself.
		c.mNormal = (-r.mPenetrationAxis).NormalizedOr(mUp);
		c.mDistance = -r.mPenetrationDepth;
		c.mIsWalkable = IsWalkable(c.mNormal);
		const Body *b = mSystem->TryGetBody(r.mBodyID2);
		if (b != nullptr)
		{
			const Mat44 frame = ToMat44(b->GetCenterOfMassTransform());
			const Vec3 local = frame.InversedRotationTranslation() * c.mPosition;
			const Vec3 face = frame.Multiply3x3(b->GetShape()->GetSurfaceNormal(r.mSubShapeID2, local));
			c.mOnSteepFace = !c.mIsWalkable && face.Dot(mUp) > 0.0f && !IsWalkable(face);
		}
		if (b != nullptr && b->GetMotionProperties() != nullptr)
		{
			// Surface velocity at the contact point: the basis of riding moving
			// platforms.
			Vec3 r_com = c.mPosition - ToVec3(b->GetPosition());
			c.mSurfaceVelocity = b->GetLinearVelocity() + b->GetAngularVelocity().Cross(r_com);
		}
		outContacts.push_back(c);
	}

	// Character against character (§8.1): treat other controllers as obstacles.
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
				c.mIsWalkable = false;             // nobody walks on heads
				c.mSurfaceVelocity = other->GetLinearVelocity();
				outContacts.push_back(c);
			}
		}

	// Deterministic order (rule Q2): body index, then position.
	std::stable_sort(outContacts.begin(), outContacts.end(),
		[](const CharacterContact &a, const CharacterContact &b) {
			if (!(a.mBodyID == b.mBodyID)) return a.mBodyID < b.mBodyID;
			if (a.mDistance != b.mDistance) return a.mDistance < b.mDistance;
			return a.mPosition.x < b.mPosition.x;
		});
}

// Below this a normal is so close to up that a sideways push would explode.
static const float cMinSidewaysSq = 0.01f;

void CharacterVirtual::ResolvePenetration()
{
	// Depenetrate in small steps: take all overlapping contacts together and push
	// along the sum of their normals. One step per contact would ping-pong in a
	// corner.
	for (uint iteration = 0; iteration < 4; ++iteration)
	{
		CollectContacts(mPosition, mContacts);
		Vec3 correction = Vec3::sZero();
		float worst = 0.0f;
		for (const CharacterContact &c : mContacts)
		{
			float overlap = -c.mDistance - mSettings.mCharacterPadding;
			if (overlap <= 0.0f) continue;
			Vec3 push = c.mNormal * overlap;
			// Push out of a steep face sideways, just far enough to clear the same
			// overlap.
			const float up = c.mNormal.Dot(mUp);
			const Vec3 side = c.mNormal - mUp * up;
			if (c.mOnSteepFace && up > 0.0f && side.LengthSq() > cMinSidewaysSq)
				push = side * (overlap / side.LengthSq());
			correction += push;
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

	// The classic triple jump: up, forward, down again. If one of the three gets
	// stuck it was a wall, not a step.
	RVec3 start = mPosition;
	ShapeCastResult hit;

	Vec3 up_move = mUp * mSettings.mMaxStepHeight;
	RVec3 up_pos = mPosition;
	if (SweepShape(up_pos, up_move, hit)) up_pos += RVec3(up_move * hit.mFraction);
	else up_pos += RVec3(up_move);

	RVec3 fwd_pos = up_pos;
	if (SweepShape(fwd_pos, horizontal, hit))
	{
		if (hit.mFraction < 0.05f) { mPosition = start; return false; }   // a wall, not a step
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

	// Accept only a real gain forward AND up. Demanding a minimum forward share
	// proved too strict: right before a step the rest of the way is long and the
	// gain per tick small.
	Vec3 gained = ToVec3(down_pos - start);
	float forward = (gained - mUp * gained.Dot(mUp)).Length();
	if (forward < 1.0e-4f) { mPosition = start; return false; }
	mPosition = down_pos;
	return true;
}

void CharacterVirtual::MoveAndSlide(const Vec3 &inDisplacement, float inDeltaTime)
{
	Vec3 remaining = inDisplacement;
	// Collected contact planes. At the edge between two walls the movement has to
	// satisfy BOTH, else the character jitters in the corner or slips through
	// (multi plane solve, §8.1).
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

		// Move to just before the hit.
		float travel = Max(0.0f, hit.mFraction - 1.0e-4f);
		mPosition += RVec3(remaining * travel);
		remaining = remaining * (1.0f - travel);

		Vec3 normal = (-hit.mPenetrationAxis).NormalizedOr(mUp);

		// A step? Try only against nearly vertical obstacles.
		if (!IsWalkable(normal) && Abs(normal.Dot(mUp)) < 0.5f
		    && (IsSupported() || mGroundState == EGroundState::OnSteepGround))
		{
			RVec3 before = mPosition;
			if (TryStepUp(remaining))
			{
				// The step up has taken over the movement.
				(void)before;
				return;
			}
		}

		if (num_planes < 4) planes[num_planes++] = normal;

		// Slide: remove the part along the normal ...
		remaining = remaining - normal * remaining.Dot(normal);
		// ... then check whether the new direction violates an EARLIER plane.
		for (uint i = 0; i + 1 < num_planes; ++i)
			if (remaining.Dot(planes[i]) < 0.0f)
			{
				// Two planes: walk along their crease.
				Vec3 crease = planes[i].Cross(normal);
				float len2 = crease.LengthSq();
				if (len2 > 1.0e-8f) remaining = crease * (remaining.Dot(crease) / len2);
				else remaining = Vec3::sZero();
				break;
			}

		// On a too steep face the movement must not slide uphill.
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
		if (dot <= 0.05f) continue;                     // wall or ceiling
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

	// Ground snap (§8.1 "stick to floor"): walking downhill the character would
	// leave the floor at every edge and hop down the ramp. Downwards only, and
	// only if it had ground before.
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
		// Push only if the character walks AGAINST the body.
		Vec3 relative = mLinearVelocity - b->GetLinearVelocity();
		float approach = relative.Dot(-c.mNormal);
		// The character is stopped at a contact (step 8) and its velocity no longer
		// points into the body, so the WANTED movement counts here.
		if (approach <= 0.0f) approach = mDesiredVelocity.Dot(-c.mNormal);
		if (approach <= 0.0f) continue;
		// Impulse from the limited force. Uncapped, a pedestrian would push a truck
		// aside.
		float impulse = Min(mSettings.mMaxPushForce * inDeltaTime, mSettings.mMass * approach);
		b->AddImpulse(-c.mNormal * impulse, ToRVec3(c.mPosition));
	}
}

bool CharacterVirtual::SetShape(const Shape *inShape, bool inCheckOverlap)
{
	if (inShape == nullptr) return false;
	if (inCheckOverlap && mSystem != nullptr)
	{
		// §8.1 crouch / stand up: the new shape must not be stuck in the world.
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

	// 1. Gravity, only in the air or on too steep ground.
	if (mGroundState != EGroundState::OnGround)
		mLinearVelocity += inGravity * inDeltaTime;
	else if (mLinearVelocity.Dot(mUp) < 0.0f)
		mLinearVelocity -= mUp * mLinearVelocity.Dot(mUp);   // do not press into the ground

	// 2. Riding moving platforms (§8.1 relative frame). NOT by v*dt: on a TURNING
	// platform the tangential velocity is only the momentary direction, and going
	// straight on drifts outwards each tick (measured: 2.51 -> 2.58 m radius in 4 s
	// on a carousel at 1 rad/s). Instead keep the character's place IN the body
	// and resolve it with the body's new transform; the path is exact then.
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

			// Own rotation: take only the part about the up axis, a tipping platform must
			// not lay the character down.
			if (mSettings.mFollowPlatformRotation)
			{
				Quat delta = now.GetQuaternion() * mGroundTransform.GetQuaternion().Conjugated();
				float angle_about_up = 2.0f * ATan2(Vec3(delta.x, delta.y, delta.z).Dot(mUp), delta.w);
				if (Abs(angle_about_up) > 1.0e-6f)
					mRotation = (Quat::sRotation(mUp, angle_about_up) * mRotation).Normalized();
			}
		}
	}

	// 3. Get out of penetrations (other bodies' movement can cause them).
	ResolvePenetration();

	// 4. Move and slide.
	MoveAndSlide(displacement, inDeltaTime);

	// 5. Depenetrate again: the sweep knows only bodies of the world, other
	// CHARACTERS are no bodies and only show up here.
	ResolvePenetration();

	// 6. Find the ground state again, snap to the floor if due.
	UpdateGroundState(inDeltaTime);

	// 7. Push dynamic bodies.
	PushBodies(inDeltaTime);

	// Keep the ground body's transform for the next tick (relative frame).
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

	// 8. Match velocity to reality: what sliding and depenetration prevented must
	// not stay in the velocity, else the character sticks to walls.
	for (const CharacterContact &c : mContacts)
	{
		if (c.mDistance > mSettings.mCharacterPadding) continue;
		float into = mLinearVelocity.Dot(-c.mNormal);
		if (into <= 0.0f) continue;
		const float rising = Max(mLinearVelocity.Dot(mUp), 0.0f);
		mLinearVelocity += c.mNormal * into;
		// Deflecting off a face too steep to walk on must not add height, or
		// walking against it climbs it (same rule as in MoveAndSlide).
		const float gained = mLinearVelocity.Dot(mUp) - rising;
		if (c.mOnSteepFace && gained > 0.0f) mLinearVelocity -= mUp * gained;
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
