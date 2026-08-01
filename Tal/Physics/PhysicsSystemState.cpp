// SaveState/RestoreState (§5.5), Queries (§11.4), Debug-Draw (§12.1)
#include "PhysicsSystem.h"
#include "Constraints/Constraint.h"
#include "../Collision/CollisionDispatch.h"
#include "../Renderer/DebugRenderer.h"
#include <algorithm>
#include <cstdio>

namespace Talos {

// ---------------------------------------------------------------- SaveState §5.5
void PhysicsSystem::SaveState(StreamOut &inStream) const
{
	uint32 magic = 0x54414c03u;   // "TAL" + Version 3 (v3: mLocalPoint1 im Kontakt-Cache, A31)
	inStream.Write(magic);
	inStream.Write(mTick);

	std::vector<BodyID> ids;
	mBodyManager.GetBodyIDs(ids);
	uint32 num = (uint32)ids.size();
	inStream.Write(num);
	for (BodyID id : ids)
	{
		const Body *b = mBodyManager.TryGetBody(id);
		uint32 raw = id.GetIndexAndSequenceNumber();
		inStream.Write(raw);
		// 1. Body-State — Quaternion als exakte Bits, beim Restore NICHT renormalisieren
		inStream.Write(b->mPosition);
		inStream.Write(b->mRotation);
		uint8 has_mp = b->GetMotionProperties() != nullptr ? 1 : 0;
		inStream.Write(has_mp);
		if (has_mp) b->GetMotionProperties()->SaveState(inStream);
	}
	// 2. Active-Liste (Reihenfolge beeinflusst die Solver-Reihenfolge)
	const std::vector<BodyID> &active = mBodyManager.GetActiveBodies();
	uint32 na = (uint32)active.size();
	inStream.Write(na);
	for (BodyID id : active) { uint32 raw = id.GetIndexAndSequenceNumber(); inStream.Write(raw); }

	// 3. Contact-Manifold-Cache inkl. Feature-IDs, Warm-Start-Impulsen, Alter, sliding-Flag
	uint32 nc = (uint32)mContactCache.size();
	inStream.Write(nc);
	for (const CachedContact &c : mContactCache)
	{
		uint32 b1 = c.mKey.mBody1.GetIndexAndSequenceNumber(), b2 = c.mKey.mBody2.GetIndexAndSequenceNumber();
		uint32 s1 = c.mKey.mSubShape1.GetValue(), s2 = c.mKey.mSubShape2.GetValue();
		inStream.Write(b1); inStream.Write(b2); inStream.Write(s1); inStream.Write(s2);
		inStream.Write(c.mNumPoints);
		for (uint i = 0; i < cMaxContactPoints; ++i)
		{
			inStream.Write(c.mFeatureIDs[i]);
			inStream.Write(c.mNormalImpulse[i]);
			inStream.Write(c.mTangent1Impulse[i]);
			inStream.Write(c.mTangent2Impulse[i]);
			// §13.8: Die Reibungs-ANKER sind echter Simulationszustand (StoreImpulses
			// schreibt sie, das Warm-Starting im naechsten Schritt liest sie wieder).
			// Fehlten sie im Snapshot, war Rollback+Replay NICHT bit-identisch (Z2).
			inStream.Write(c.mFrictionAnchor1[i]);
			inStream.Write(c.mFrictionAnchor2[i]);
			inStream.Write(c.mHasFrictionAnchor[i]);
			// A31: die LOKALE LAGE jedes Punktes am Vortick. Sie ist die Grundlage
			// der geometrischen Rueckfall-Zuordnung (§3.3): findet eine Feature-ID
			// keinen Partner, wird der naechstgelegene Punkt des Vorticks genommen.
			// Ohne sie schlug diese Zuordnung nach jedem Restore fehl, der
			// Warm-Start-Impuls ging verloren und Rollback war ab ~200 Koerpern
			// nicht mehr bit-identisch — mit steigender Koerperzahl wird es
			// immer wahrscheinlicher, dass mindestens ein Kontakt sie braucht.
			inStream.Write(c.mLocalPoint1[i]);
		}
		inStream.Write(c.mRollingImpulse); inStream.Write(c.mSpinImpulse);
		uint8 sliding = c.mSliding ? 1 : 0;
		inStream.Write(sliding);           // §4.3 Regel F2
		inStream.Write(c.mAge);
	}
	// 4. Constraint-Zustand
	uint32 ncon = (uint32)mConstraints.size();
	inStream.Write(ncon);
	for (const Ref<Constraint> &c : mConstraints) c->SaveState(inStream);

	// 5. RNG: counter-based -> der Tick reicht (§5.5 Nr.5)
	// 6. Broadphase: NICHT serialisiert — dank Regel D1 aus der sortierten Body-Liste rekonstruierbar
	// 7. ID-Allokator
	std::vector<uint32> id_state;
	mBodyManager.SaveIDState(id_state);
	uint32 nid = (uint32)id_state.size();
	inStream.Write(nid);
	for (uint32 v : id_state) inStream.Write(v);

	uint64 hash = GetStateHash();
	inStream.Write(hash);
}

bool PhysicsSystem::RestoreState(StreamIn &inStream)
{
	uint32 magic = inStream.Read<uint32>();
	if (magic != 0x54414c03u) { ReportError(EError::CorruptData, "Snapshot-Magic passt nicht"); return false; }
	mTick = inStream.Read<uint32>();

	uint32 num = inStream.Read<uint32>();
	if (inStream.IsFailed() || num > 1u << 24) return false;
	// Erst alles einlesen, dann anwenden: das Wiederherstellen der Active-Liste
	// setzt mIndexInActiveBodies und die Sleep-Timer zurueck (§5.5 Nr.2).
	struct BodyRecord { BodyID mID; RVec3 mPosition; Quat mRotation; bool mHasMP; MotionProperties mMP; };
	std::vector<BodyRecord> records;
	records.reserve(num);
	for (uint32 i = 0; i < num; ++i)
	{
		BodyRecord r;
		r.mID = BodyID(inStream.Read<uint32>());
		inStream.Read(r.mPosition); inStream.Read(r.mRotation);
		r.mHasMP = inStream.Read<uint8>() != 0;
		if (r.mHasMP) r.mMP.RestoreState(inStream);
		records.push_back(r);
	}
	uint32 na = inStream.Read<uint32>();
	if (inStream.IsFailed() || na > 1u << 24) return false;
	std::vector<BodyID> active;
	for (uint32 i = 0; i < na; ++i) active.push_back(BodyID(inStream.Read<uint32>()));

	// Active-Liste exakt wiederherstellen (§5.5 Nr.2)
	{
		std::vector<BodyID> current = mBodyManager.GetActiveBodies();
		for (BodyID id : current)
		{
			Body *b = mBodyManager.TryGetBody(id);
			if (b != nullptr) mBodyManager.DeactivateBody(b);
		}
		for (BodyID id : active)
		{
			Body *b = mBodyManager.TryGetBody(id);
			if (b != nullptr) mBodyManager.ActivateBody(b);
		}
	}
	// Jetzt den Zustand anwenden — inkl. Sleep-Timer, prevVelocity und Island-Index
	for (const BodyRecord &r : records)
	{
		Body *b = mBodyManager.TryGetBody(r.mID);
		if (b == nullptr) continue;
		b->mPosition = r.mPosition;
		b->mRotation = r.mRotation;          // NICHT renormalisieren (§5.5 Nr.1)
		MotionProperties *mp = b->GetMotionProperties();
		if (r.mHasMP && mp != nullptr)
		{
			uint32 keep_index = mp->mIndexInActiveBodies;
			mp->mLinearVelocity = r.mMP.mLinearVelocity;
			mp->mAngularVelocity = r.mMP.mAngularVelocity;
			mp->mForce = r.mMP.mForce;
			mp->mTorque = r.mMP.mTorque;
			mp->mPrevLinearVelocity = r.mMP.mPrevLinearVelocity;
			mp->mPrevAngularVelocity = r.mMP.mPrevAngularVelocity;
			mp->mSleepTestTimer = r.mMP.mSleepTestTimer;
			for (uint i = 0; i < 3; ++i) mp->mSleepTestSpheres[i] = r.mMP.mSleepTestSpheres[i];
			mp->mIslandIndex = r.mMP.mIslandIndex;
			mp->mIndexInActiveBodies = keep_index;
		}
		b->CalculateWorldSpaceBounds();
	}

	uint32 nc = inStream.Read<uint32>();
	if (inStream.IsFailed() || nc > 1u << 24) return false;
	mContactCache.clear();
	for (uint32 i = 0; i < nc; ++i)
	{
		CachedContact c;
		c.mKey.mBody1 = BodyID(inStream.Read<uint32>());
		c.mKey.mBody2 = BodyID(inStream.Read<uint32>());
		c.mKey.mSubShape1.SetValue(inStream.Read<uint32>());
		c.mKey.mSubShape2.SetValue(inStream.Read<uint32>());
		c.mNumPoints = inStream.Read<uint32>();
		for (uint j = 0; j < cMaxContactPoints; ++j)
		{
			c.mFeatureIDs[j] = inStream.Read<uint32>();
			c.mNormalImpulse[j] = inStream.Read<float>();
			c.mTangent1Impulse[j] = inStream.Read<float>();
			c.mTangent2Impulse[j] = inStream.Read<float>();
			inStream.Read(c.mFrictionAnchor1[j]);
			inStream.Read(c.mFrictionAnchor2[j]);
			c.mHasFrictionAnchor[j] = inStream.Read<uint8>();
			inStream.Read(c.mLocalPoint1[j]);        // A31
		}
		c.mRollingImpulse = inStream.Read<float>();
		c.mSpinImpulse = inStream.Read<float>();
		c.mSliding = inStream.Read<uint8>() != 0;
		c.mAge = inStream.Read<uint32>();
		mContactCache.push_back(c);
	}
	uint32 ncon = inStream.Read<uint32>();
	for (uint32 i = 0; i < ncon && i < mConstraints.size(); ++i) mConstraints[i]->RestoreState(inStream);

	uint32 nid = inStream.Read<uint32>();
	if (inStream.IsFailed() || nid > 1u << 24) return false;
	std::vector<uint32> id_state(nid);
	for (uint32 i = 0; i < nid; ++i) id_state[i] = inStream.Read<uint32>();
	mBodyManager.RestoreIDState(id_state);

	uint64 hash = inStream.Read<uint64>();
	TAL_UNUSED(hash);
	return !inStream.IsFailed();
}

// ---------------------------------------------------------------- Queries §11.4
void PhysicsSystem::CastRay(const RRayCast &inRay, const RayCastSettings &inSettings, CollisionCollector<RayCastResult> &ioCollector,
                            const BroadPhaseLayerFilter &inBPFilter, const ObjectLayerFilter &inLayerFilter, const BodyFilter &inBodyFilter) const
{
	EnsureBroadPhase();
	std::vector<BodyID> hits;
	mBroadPhase.CastRay(ToVec3(inRay.mOrigin), inRay.mDirection, hits, inBPFilter);
	std::sort(hits.begin(), hits.end());     // Regel Q2
	for (BodyID id : hits)
	{
		const Body *b = mBodyManager.TryGetBody(id);
		if (b == nullptr) continue;
		if (!inLayerFilter.ShouldCollide(b->GetObjectLayer())) continue;
		if (!inBodyFilter.ShouldCollide(id) || !inBodyFilter.ShouldCollideLocked(*b)) continue;
		RMat44 inv = b->GetWorldTransform().InversedRotationTranslation();
		RayCast local(ToVec3(inv * inRay.mOrigin), inv.Multiply3x3(inRay.mDirection));
		ioCollector.SetContext(id);
		b->GetShape()->CastRay(local, inSettings, SubShapeIDCreator(), ioCollector);
		if (ioCollector.ShouldEarlyOut()) return;
	}
}
bool PhysicsSystem::CastRayClosest(const RRayCast &inRay, RayCastResult &outResult) const
{
	ClosestHitCollisionCollector<RayCastResult> collector;
	BroadPhaseLayerFilter bp; ObjectLayerFilter ol; BodyFilter bf;
	RayCastSettings settings;
	CastRay(inRay, settings, collector, bp, ol, bf);
	if (!collector.HadHit()) return false;
	outResult = collector.mHit;
	return true;
}
void PhysicsSystem::CollidePoint(const RVec3 &inPoint, CollisionCollector<CollidePointResult> &ioCollector,
                                 const BroadPhaseLayerFilter &inBPFilter, const ObjectLayerFilter &inLayerFilter, const BodyFilter &inBodyFilter) const
{
	EnsureBroadPhase();
	std::vector<BodyID> hits;
	mBroadPhase.CollidePoint(ToVec3(inPoint), hits, inBPFilter);
	std::sort(hits.begin(), hits.end());
	for (BodyID id : hits)
	{
		const Body *b = mBodyManager.TryGetBody(id);
		if (b == nullptr) continue;
		if (!inLayerFilter.ShouldCollide(b->GetObjectLayer())) continue;
		if (!inBodyFilter.ShouldCollide(id)) continue;
		RMat44 inv = b->GetWorldTransform().InversedRotationTranslation();
		ioCollector.SetContext(id);
		b->GetShape()->CollidePoint(ToVec3(inv * inPoint), SubShapeIDCreator(), ioCollector);
		if (ioCollector.ShouldEarlyOut()) return;
	}
}
void PhysicsSystem::CollideShape(const Shape *inShape, const Vec3 &inScale, const RMat44 &inTransform, const CollideShapeSettings &inSettings,
                                 CollisionCollector<CollideShapeResult> &ioCollector,
                                 const BroadPhaseLayerFilter &inBPFilter, const ObjectLayerFilter &inLayerFilter, const BodyFilter &inBodyFilter) const
{
	EnsureBroadPhase();
	AABox bounds = inShape->GetWorldSpaceBoundsSafe(inTransform, inScale);
	bounds.ExpandBy(Vec3::sReplicate(inSettings.mMaxSeparationDistance));
	std::vector<BodyID> hits;
	mBroadPhase.CollideAABox(bounds, hits, inBPFilter);
	std::sort(hits.begin(), hits.end());
	for (BodyID id : hits)
	{
		const Body *b = mBodyManager.TryGetBody(id);
		if (b == nullptr) continue;
		if (!inLayerFilter.ShouldCollide(b->GetObjectLayer())) continue;
		if (!inBodyFilter.ShouldCollide(id)) continue;
		ioCollector.SetContext(id);
		CollisionDispatch::sCollideShapeVsShapeQuery(inShape, inTransform, inScale, b->GetShape(), b->GetWorldTransform(), b->GetScale(),
		                                             SubShapeIDCreator(), SubShapeIDCreator(), inSettings, ioCollector);
		if (ioCollector.ShouldEarlyOut()) return;
	}
}
void PhysicsSystem::CastShape(const Shape *inShape, const Vec3 &inScale, const RMat44 &inTransform, const Vec3 &inDirection,
                              const ShapeCastSettings &inSettings, CollisionCollector<ShapeCastResult> &ioCollector,
                              const BroadPhaseLayerFilter &inBPFilter, const ObjectLayerFilter &inLayerFilter, const BodyFilter &inBodyFilter) const
{
	EnsureBroadPhase();
	AABox bounds = inShape->GetWorldSpaceBoundsSafe(inTransform, inScale);
	std::vector<BodyID> hits;
	mBroadPhase.CastAABox(bounds, inDirection, hits, inBPFilter);
	std::sort(hits.begin(), hits.end());
	for (BodyID id : hits)
	{
		const Body *b = mBodyManager.TryGetBody(id);
		if (b == nullptr) continue;
		if (!inLayerFilter.ShouldCollide(b->GetObjectLayer())) continue;
		if (!inBodyFilter.ShouldCollide(id)) continue;
		ioCollector.SetContext(id);
		CollisionDispatch::sCastShapeVsShape(inShape, inTransform, inScale, inDirection, b->GetShape(), b->GetWorldTransform(), b->GetScale(),
		                                     SubShapeIDCreator(), SubShapeIDCreator(), inSettings, ioCollector);
		if (ioCollector.ShouldEarlyOut()) return;
	}
}


// ---------------------------------------------------------------- §3.4 Linear Cast (CCD)
// Speculative Contacts (Default) loesen ~90 % der Faelle. Fuer schnelle KLEINE
// Objekte reicht das nicht: legt ein Projektil pro Tick mehr Weg zurueck als seine
// eigene Dicke, kann die Narrowphase es gar nicht sehen. Bodies mit
// EMotionQuality::LinearCast bekommen deshalb einen Shape-Sweep von der Lage VOR
// der Integration bis zur Lage danach; beim ersten Treffer wird der Koerper auf
// den Trefferpunkt zurueckgesetzt (abzueglich eines kleinen Restabstands), damit
// die Narrowphase im naechsten Tick einen normalen Kontakt erzeugt.
void PhysicsSystem::DoLinearCastCCD(float inDeltaTime)
{
	mNumCCDCasts = 0; mNumCCDHits = 0;
	if (mCCDBodies.empty()) return;
	float scale = GetLengthScale();
	float slop = mSettings.mLinearSlop * scale;

	for (size_t i = 0; i < mCCDBodies.size(); ++i)
	{
		Body *b = mBodyManager.TryGetBody(mCCDBodies[i]);
		if (b == nullptr || !b->IsDynamic()) continue;
		Vec3 start = ToVec3(mCCDPrevPositions[i]);
		Vec3 end = ToVec3(b->mPosition);
		Vec3 delta = end - start;
		float len = delta.Length();
		if (len <= 0.0f) continue;

		// §3.4: nur wenn der Weg einen relevanten Bruchteil der eigenen Dicke ueberschreitet
		float inner = b->GetShape()->GetInnerRadius() * b->GetScale().ReduceMax();
		if (inner > 0.0f && len < mSettings.mLinearCastThreshold * inner) continue;

		// Der Sweep laeuft mit der Rotation VOM ANFANG des Schritts (linear cast,
		// keine Rotationsinterpolation — bewusst, siehe §3.4 Tabelle).
		Quat rot = mCCDPrevRotations[i];
		RMat44 cast_from = RMat44::sRotationTranslation(rot, ToRVec3(start));
		AABox bounds = b->GetShape()->GetWorldSpaceBoundsSafe(RMat44::sRotationTranslation(rot, start), b->GetScale());

		std::vector<BodyID> hits;
		BroadPhaseLayerFilter bp_all;
		mBroadPhase.CastAABox(bounds, delta, hits, bp_all);
		std::sort(hits.begin(), hits.end());                    // Regel Q2
		++mNumCCDCasts;

		ShapeCastSettings settings;
		settings.mBackFaceMode = EBackFaceMode::IgnoreBackFaces;
		settings.mReturnDeepestPoint = false;

		float best_fraction = 1.0f;
		bool found = false;
		Vec3 best_normal = Vec3::sZero();
		for (BodyID other_id : hits)
		{
			if (other_id == b->GetID()) continue;
			const Body *other = mBodyManager.TryGetBody(other_id);
			if (other == nullptr || other->IsSensor()) continue;
			if (mObjectLayerPairFilter != nullptr && !mObjectLayerPairFilter->ShouldCollide(b->GetObjectLayer(), other->GetObjectLayer())) continue;
			if (!b->GetCollisionGroup().CanCollide(other->GetCollisionGroup())) continue;
			// Zwei bewegte CCD-Koerper: nur gegen den mit kleinerer ID casten,
			// sonst schieben sich beide gegenseitig (und die Reihenfolge entscheidet).
			if (other->IsDynamic() && other->GetMotionProperties() != nullptr
				&& other->GetMotionProperties()->mMotionQuality == EMotionQuality::LinearCast
				&& other->GetID() < b->GetID()) continue;

			ClosestHitCollisionCollector<ShapeCastResult> collector;
			CollisionDispatch::sCastShapeVsShape(b->GetShape(), cast_from, b->GetScale(), delta,
			                                     other->GetShape(), other->GetWorldTransform(), other->GetScale(),
			                                     SubShapeIDCreator(), SubShapeIDCreator(), settings, collector);
			if (!collector.HadHit()) continue;
			if (collector.mHit.mFraction < best_fraction)
			{
				best_fraction = collector.mHit.mFraction;
				best_normal = collector.mHit.mPenetrationAxis.NormalizedOr(Vec3::sZero());
				found = true;
			}
		}
		if (!found || best_fraction >= 1.0f) continue;

		// Auf den Trefferpunkt zuruecksetzen, einen Slop davor stehen bleiben.
		float back = len > 0.0f ? Min(slop / len, best_fraction) : 0.0f;
		float f = Max(0.0f, best_fraction - back);
		b->mPosition = ToRVec3(start + delta * f);
		b->CalculateWorldSpaceBounds();
		++mNumCCDHits;

		// Die Geschwindigkeit in Normalrichtung wegnehmen — sonst tunnelt der
		// Koerper im naechsten Tick doch noch durch, bevor der Kontakt greift.
		MotionProperties *mp = b->GetMotionProperties();
		if (mp != nullptr && best_normal != Vec3::sZero())
		{
			float vn = mp->mLinearVelocity.Dot(best_normal);
			if (vn > 0.0f) mp->mLinearVelocity -= best_normal * vn;
		}
	}
}

// ---------------------------------------------------------------- §11.4 GetTriangles
void PhysicsSystem::GetTriangles(const AABox &inBox, std::vector<Vec3> &outTriangles,
                                 const BroadPhaseLayerFilter &inBPFilter, const ObjectLayerFilter &inLayerFilter) const
{
	EnsureBroadPhase();
	outTriangles.clear();
	std::vector<BodyID> ids;
	mBroadPhase.CollideAABox(inBox, ids, inBPFilter);
	std::sort(ids.begin(), ids.end());                          // Regel Q2
	std::vector<Vec3> tris;
	for (BodyID id : ids)
	{
		const Body *b = mBodyManager.TryGetBody(id);
		if (b == nullptr) continue;
		if (!inLayerFilter.ShouldCollide(b->GetObjectLayer())) continue;
		tris.clear();
		b->GetShape()->GetTrianglesForDebug(tris, b->GetScale());
		RMat44 t = b->GetWorldTransform();
		for (const Vec3 &v : tris) outTriangles.push_back(ToVec3(t * ToRVec3(v)));
	}
}

// ---------------------------------------------------------------- §11.4 CollideShapeVsShape (ohne Welt)
void PhysicsSystem::CollideShapeVsShape(const Shape *inShape1, const RMat44 &inTransform1, const Vec3 &inScale1,
                                        const Shape *inShape2, const RMat44 &inTransform2, const Vec3 &inScale2,
                                        const CollideShapeSettings &inSettings, CollisionCollector<CollideShapeResult> &ioCollector)
{
	CollisionDispatch::sCollideShapeVsShapeQuery(inShape1, inTransform1, inScale1, inShape2, inTransform2, inScale2,
	                                             SubShapeIDCreator(), SubShapeIDCreator(), inSettings, ioCollector);
}

// ---------------------------------------------------------------- Debug §12.1
void PhysicsSystem::DrawBodies(DebugRenderer *inRenderer, const BodyDrawSettings &inSettings) const
{
	if (inRenderer == nullptr) return;
	std::vector<BodyID> ids;
	mBodyManager.GetBodyIDs(ids);
	std::vector<Vec3> lines;
	for (BodyID id : ids)
	{
		const Body *b = mBodyManager.TryGetBody(id);
		if (b == nullptr) continue;
		const MotionProperties *mp = b->GetMotionProperties();
		// S16: alles Folgende gehoert zu diesem Koerper (Filter im Viewer)
		inRenderer->SetDrawTag(id.GetIndex(), mp != nullptr ? mp->mIslandIndex : cInvalidIndex);

		// §12.1 Farbcodierung: statisch grau, schlafend blau, aktiv nach Island
		Color col = Color::sGrey();
		if (!b->IsStatic())
		{
			if (inSettings.mDrawSleepState && !b->IsActive()) col = Color::sBlue();
			else if (inSettings.mDrawIslandColor && mp != nullptr && mp->mIslandIndex != cInvalidIndex)
				col = Color::sGetDistinctColor(mp->mIslandIndex);
			else col = Color::sGreen();
		}
		if (inSettings.mDrawShape)
			b->GetShape()->DrawDebug(inRenderer, b->GetWorldTransform(), b->GetScale(), col, false, inSettings.mDrawShapeWireframe);

		// §12.1 Convex Radius separat: geschrumpfter Kern + Radius-Huelle
		if (inSettings.mDrawConvexRadius)
		{
			float cr = b->GetShape()->GetConvexRadiusForDebug();
			if (cr > 0.0f)
				inRenderer->DrawWireSphere(b->GetPosition(), cr, Color::sMagenta(), 1);
		}

		// §12.1 AABB, eingefaerbt nach Broadphase-Layer
		if (inSettings.mDrawBoundingBox)
		{
			Color bp_col = b->GetBroadPhaseLayer() == BroadPhaseLayers::STATIC
				? Color(80, 80, 160, 255) : Color(160, 160, 80, 255);
			inRenderer->DrawWireBox(b->GetWorldSpaceBounds(), bp_col);
		}

		// §12.1 COM vs. Shape-Origin
		if (inSettings.mDrawCenterOfMass)
		{
			inRenderer->DrawMarker(b->GetPosition(), Color::sRed(), 0.05f);
			RVec3 origin = b->GetShapeOrigin();
			inRenderer->DrawMarker(origin, Color::sYellow(), 0.03f);
			inRenderer->DrawLine(origin, b->GetPosition(), Color::sOrange());
		}

		if (mp != nullptr && b->IsDynamic())
		{
			// §12.1 Traegheitstensor als Ellipsoid
			if (inSettings.mDrawInertiaEllipsoid)
			{
				Vec3 inv = mp->mInvInertiaDiagonal;
				Vec3 half(inv.x > 0.0f ? Sqrt(1.0f / inv.x) : 0.0f,
				          inv.y > 0.0f ? Sqrt(1.0f / inv.y) : 0.0f,
				          inv.z > 0.0f ? Sqrt(1.0f / inv.z) : 0.0f);
				float m = mp->mInvMass > 0.0f ? 1.0f / mp->mInvMass : 1.0f;
				float sc = 1.0f / Sqrt(Max(m, 1.0e-6f));
				inRenderer->DrawInertiaEllipsoid(RMat44::sRotationTranslation(b->GetRotation() * mp->mInertiaRotation, b->GetPosition()),
				                                 half * sc, Color::sCyan());
			}
			// §12.1 Geschwindigkeit linear + angular am COM
			if (inSettings.mDrawVelocity)
			{
				Vec3 v = mp->mLinearVelocity, w = mp->mAngularVelocity;
				if (v.LengthSq() > 1.0e-8f) inRenderer->DrawArrow(b->GetPosition(), b->GetPosition() + RVec3(v * 0.1f), Color::sGreen(), 0.02f);
				if (w.LengthSq() > 1.0e-8f) inRenderer->DrawArrow(b->GetPosition(), b->GetPosition() + RVec3(w * 0.1f), Color::sPurple(), 0.02f);
			}
		}

		// §12.1 aktive Kanten bei Meshes
		if (inSettings.mDrawActiveEdges)
		{
			b->GetShape()->GetActiveEdgesForDebug(lines, b->GetScale());
			RMat44 t = b->GetWorldTransform();
			for (size_t k = 0; k + 1 < lines.size(); k += 2)
				inRenderer->DrawLine(t * ToRVec3(lines[k]), t * ToRVec3(lines[k + 1]), Color::sOrange());
		}
	}
}

// §12.1 CCD-Sweeps als Kapselspur
void PhysicsSystem::DrawCCDSweeps(DebugRenderer *inRenderer) const
{
	if (inRenderer == nullptr) return;
	for (size_t i = 0; i < mCCDBodies.size(); ++i)
	{
		const Body *b = mBodyManager.TryGetBody(mCCDBodies[i]);
		if (b == nullptr) continue;
		float r = b->GetShape()->GetInnerRadius() * b->GetScale().ReduceMax();
		inRenderer->DrawSweptSphere(mCCDPrevPositions[i], b->GetPosition(), Max(r, 0.01f), Color::sMagenta());
	}
}

void PhysicsSystem::DrawAll(DebugRenderer *inRenderer) const
{
	DrawBodies(inRenderer);
	inRenderer->ClearDrawTag();
	DrawConstraints(inRenderer);
	DrawContacts(inRenderer);
	inRenderer->ClearDrawTag();
	DrawBroadPhase(inRenderer);
	DrawCCDSweeps(inRenderer);
	inRenderer->ClearDrawTag();
}

void PhysicsSystem::DrawConstraints(DebugRenderer *inRenderer) const
{
	if (inRenderer == nullptr) return;
	for (const Ref<Constraint> &c : mConstraints) { c->DrawConstraint(inRenderer); c->DrawConstraintLimits(inRenderer); }
}
void PhysicsSystem::DrawContacts(DebugRenderer *inRenderer, const ContactDrawSettings &inSettings) const
{
	if (inRenderer == nullptr) return;
	for (const ContactConstraint &c : mContactConstraints)
	{
		// S16: Kontakt gehoert zum ERSTEN beteiligten Koerper (Filter im Viewer)
		inRenderer->SetDrawTag(c.mBody1 != nullptr ? c.mBody1->GetID().GetIndex() : cInvalidIndex, cInvalidIndex);
		// §12.1 Reibungszustand haftend/gleitend (TALOS-spezifisch, §4)
		Color state_col = inSettings.mDrawFrictionState
			? (c.mSliding ? Color::sRed() : Color::sGreen()) : Color::sYellow();
		for (uint i = 0; i < c.mNumPoints; ++i)
		{
			const ContactConstraint::Point &cp = c.mPoints[i];
			Vec3 p = ToVec3(c.mBody1->GetPosition()) + c.mBody1->GetRotation() * cp.mLocalAnchor1;
			if (inSettings.mDrawContactPoints) inRenderer->DrawMarker(ToRVec3(p), state_col, 0.02f);
			// §12.1 Normale
			if (inSettings.mDrawContactNormals)
				inRenderer->DrawArrow(ToRVec3(p), ToRVec3(p + c.mNormal * 0.15f), Color::sWhite(), 0.015f);
			// §12.1 Penetrationstiefe
			if (inSettings.mDrawPenetrationDepth && cp.mSeparation < 0.0f)
				inRenderer->DrawLine(ToRVec3(p), ToRVec3(p + c.mNormal * cp.mSeparation), Color::sRed());
			// §12.1 akkumulierte Normal- UND Reibungsimpulse als Laenge
			if (inSettings.mDrawImpulses)
			{
				inRenderer->DrawArrow(ToRVec3(p), ToRVec3(p + c.mNormal * (cp.mNormalImpulse * inSettings.mImpulseScale)),
				                      Color::sOrange(), 0.02f);
				Vec3 ft = c.mTangent1 * cp.mTangentImpulse1 + c.mTangent2 * cp.mTangentImpulse2;
				if (ft.LengthSq() > 1.0e-12f)
					inRenderer->DrawArrow(ToRVec3(p), ToRVec3(p + ft * inSettings.mImpulseScale), Color::sCyan(), 0.02f);
			}
		}
		// §12.1 Manifold-ID + Alter — macht Warm-Starting-Verlust sichtbar
		if (inSettings.mDrawManifoldInfo && c.mNumPoints > 0 && c.mCacheIndex < mContactCache.size())
		{
			const CachedContact &cache = mContactCache[c.mCacheIndex];
			Vec3 p = ToVec3(c.mBody1->GetPosition()) + c.mBody1->GetRotation() * c.mPoints[0].mLocalAnchor1;
			char buf[64];
			std::snprintf(buf, sizeof(buf), "#%u age=%u%s", c.mCacheIndex, cache.mAge, c.mSliding ? " slide" : " stick");
			inRenderer->DrawText3D(ToRVec3(p), buf, state_col, 0.08f);
		}
	}
}

void PhysicsSystem::DrawBroadPhase(DebugRenderer *inRenderer) const
{
	if (inRenderer == nullptr) return;
	std::vector<AABox> boxes; std::vector<uint> depths;
	mBroadPhase.GetDynamicTree().GetNodeBoxes(boxes, depths);
	for (size_t i = 0; i < boxes.size(); ++i) inRenderer->DrawWireBox(boxes[i], Color::sGetDistinctColor((uint)depths[i]));
	boxes.clear(); depths.clear();
	mBroadPhase.GetStaticTree().GetNodeBoxes(boxes, depths);
	for (size_t i = 0; i < boxes.size(); ++i) inRenderer->DrawWireBox(boxes[i], Color::sGrey());
}

} // namespace Talos
