// Die Tick-Pipeline aus §2.3.
#include "PhysicsSystem.h"
#include "Constraints/Constraint.h"
#include "../Collision/CollisionDispatch.h"
#include "../Core/Profiler.h"
#include "../Core/DetLog.h"
#include "../Core/Hash.h"
#include <algorithm>
#include <thread>

namespace Talos {

static constexpr uint32 cConstraintBit = 0x80000000u;


// ---------------------------------------------------------------- Islands §6.3
void PhysicsSystem::BuildIslands()
{
	TAL_PROFILE_FUNCTION();
	const std::vector<BodyID> &active = mBodyManager.GetActiveBodies();
	mIslandBuilder.Prepare((uint)active.size());
	auto ActiveIndex = [&](Body *b) -> uint32
	{
		if (b == nullptr || b->GetMotionProperties() == nullptr) return cInvalidIndex;
		return b->GetMotionProperties()->mIndexInActiveBodies;
	};
	for (uint32 i = 0; i < mContactConstraints.size(); ++i)
	{
		ContactConstraint &c = mContactConstraints[i];
		if (c.mIsSensor) continue;
		mIslandBuilder.LinkContact(i, ActiveIndex(c.mBody1), ActiveIndex(c.mBody2));
	}
	for (uint32 i = 0; i < mConstraints.size(); ++i)
	{
		if (!mConstraints[i]->IsActive()) continue;
		Body *b1, *b2;
		mConstraints[i]->GetBodies(b1, b2);
		mIslandBuilder.LinkConstraint(i, ActiveIndex(b1), ActiveIndex(b2));
	}
	mIslandBuilder.Finalize();
}

// ---------------------------------------------------------------- Graph-Coloring §6.2
void PhysicsSystem::BuildConstraintColors()
{
	TAL_PROFILE_FUNCTION();
	uint num_active = (uint)mBodyManager.GetActiveBodies().size();
	std::vector<uint32> body_color_mask(num_active, 0);
	// §6.6: assign() zerstoert die inneren Vektoren und gibt ihren Speicher frei.
	// Stattdessen nur leeren — die Kapazitaet bleibt ueber die Ticks erhalten.
	if (mColors.size() < mSettings.mMaxConstraintColors) mColors.resize(mSettings.mMaxConstraintColors);
	for (std::vector<uint32> &c : mColors) c.clear();
	mOverflowConstraints.clear();
	mNumColors = 0;

	auto ActiveIndex = [&](Body *b) -> uint32
	{
		// §6.2: Statische Bodies NIE ins Bitset — der Solver schreibt sie nicht.
		if (b == nullptr || b->GetMotionProperties() == nullptr || !b->IsDynamic()) return cInvalidIndex;
		return b->GetMotionProperties()->mIndexInActiveBodies;
	};
	auto Assign = [&](uint32 inItem, uint32 inA, uint32 inB)
	{
		uint32 mask = 0;
		if (inA != cInvalidIndex && inA < num_active) mask |= body_color_mask[inA];
		if (inB != cInvalidIndex && inB < num_active) mask |= body_color_mask[inB];
		for (uint c = 0; c < mSettings.mMaxConstraintColors; ++c)
			if ((mask & (1u << c)) == 0)
			{
				mColors[c].push_back(inItem);
				if (inA != cInvalidIndex && inA < num_active) body_color_mask[inA] |= (1u << c);
				if (inB != cInvalidIndex && inB < num_active) body_color_mask[inB] |= (1u << c);
				mNumColors = Max(mNumColors, c + 1);
				return;
			}
		// §6.2 Overflow-Farbe: seriell geloeste Restmenge
		mOverflowConstraints.push_back(inItem);
	};

	// Reihenfolge: erst Gelenke, dann Kontakte — beide in Island-Reihenfolge (Determinismus)
	for (uint32 i = 0; i < mConstraints.size(); ++i)
	{
		if (!mConstraints[i]->IsActive()) continue;
		Body *b1, *b2; mConstraints[i]->GetBodies(b1, b2);
		uint32 a1 = ActiveIndex(b1), a2 = ActiveIndex(b2);
		// WICHTIG: Ein Gelenk, dessen beide Enden SCHLAFEN (oder statisch sind),
		// hat nichts zu loesen — und darf vor allem nicht eingefaerbt werden.
		// ActiveIndex() liefert fuer schlafende Bodies cInvalidIndex; das Bitset
		// wird dann gar nicht konsultiert, und ALLE solchen Gelenke landen in
		// Farbtopf 0. Zwei Gelenke am selben schlafenden Koerper liefen damit
		// gleichzeitig auf verschiedenen Threads -> Datenrennen.
		// Gemessen (PerformanceTest/Benchmark, Szene "joints"): der State-Hash
		// wich zwischen seriell und parallel ab.
		if (a1 == cInvalidIndex && a2 == cInvalidIndex) continue;
		Assign(cConstraintBit | i, a1, a2);
	}
	for (uint32 i = 0; i < mContactConstraints.size(); ++i)
	{
		ContactConstraint &c = mContactConstraints[i];
		if (c.mIsSensor) continue;
		Assign(i, ActiveIndex(c.mBody1), ActiveIndex(c.mBody2));
	}
	mColorSizes.assign(mNumColors, 0);
	for (uint c = 0; c < mNumColors; ++c) mColorSizes[c] = (uint32)mColors[c].size();
}

// ---------------------------------------------------------------- Integration
void PhysicsSystem::IntegrateVelocities(float h)
{
	const std::vector<BodyID> &active = mBodyManager.GetActiveBodies();
	for (BodyID id : active)
	{
		Body *b = mBodyManager.TryGetBody(id);
		if (b == nullptr || !b->IsDynamic()) continue;
		MotionProperties *mp = b->GetMotionProperties();
		Vec3 accel = mGravity * mp->mGravityFactor + mp->mForce * mp->mInvMass;
		mp->mLinearVelocity += accel * h;
		if (mp->mInvInertiaDiagonal != Vec3::sZero())
			mp->mAngularVelocity += mp->MultiplyWorldSpaceInverseInertiaByVector(b->GetRotation(), mp->mTorque) * h;

		// §11.1 Gyroskopische Kraefte, IMPLIZIT geloest (Dzhanibekov).
		//
		// Vorher stand hier ein EXPLIZITER Schritt dw = -w x (I*w) * h * I^-1 mit
		// einem Notbremsen-Clamp. Gemessen (Samples/DiagGyro, freier Koerper,
		// I = 1/2/3, 30 s): Rotationsenergie +18.3 %, Drehimpuls +8.8 % — beides
		// muss bei einem kraeftefreien Koerper EXAKT erhalten bleiben. Genau davor
		// warnt §11.1 ("Instabil bei expliziter Integration -> implizit loesen").
		//
		// Jetzt ein Newton-Schritt auf der impliziten Gleichung (Bullet/Jolt):
		//     f(w1) = I*w1 - I*w + h * (w1 x I*w1) = 0
		//     J     = I + h * (skew(w1)*I - skew(I*w1))
		//     w1    = w - J^-1 * f(w)          mit Startwert w1 = w
		if (mSettings.mApplyGyroscopicForce && mp->mApplyGyroscopicForce)
		{
			Quat q = b->GetRotation() * mp->mInertiaRotation;
			Vec3 w = q.InverseRotate(mp->mAngularVelocity);          // Hauptachsensystem
			Vec3 inv_i = mp->mInvInertiaDiagonal;
			if (inv_i.x > 0.0f && inv_i.y > 0.0f && inv_i.z > 0.0f && w.LengthSq() > 1.0e-12f)
			{
				Vec3 inertia(1.0f / inv_i.x, 1.0f / inv_i.y, 1.0f / inv_i.z);
				Mat44 mat_i = Mat44::sScale(inertia);
				Vec3 w1 = w;
				for (uint it = 0; it < mSettings.mNumGyroscopicIterations; ++it)
				{
					Vec3 iw1 = w1 * inertia;
					Vec3 f = (w1 - w) * inertia + w1.Cross(iw1) * h;
					Mat44 jac = mat_i + (Mat44::sCrossProduct(w1) * mat_i - Mat44::sCrossProduct(iw1)) * h;
					jac.mCol[3] = Vec4(0, 0, 0, 1);
					Vec3 dw = jac.Inversed3x3().Multiply3x3(f * -1.0f);
					if (!dw.IsFiniteV()) break;
					w1 += dw;
				}
				// Der Drehimpuls eines kraeftefreien Koerpers ist EXAKT erhalten.
				// Der Newton-Schritt ist nur naeherungsweise erhaltend, deshalb wird
				// |I*w| am Ende auf den Ausgangswert zurueckprojiziert. Das erzwingt
				// die Erhaltungsgroesse statt sie langsam wegdriften zu lassen.
				if (mSettings.mConserveAngularMomentum)
				{
					float l0 = (w * inertia).Length(), l1 = (w1 * inertia).Length();
					if (l1 > 1.0e-12f && l0 > 0.0f) w1 *= l0 / l1;
				}
				if (w1.IsFiniteV()) mp->mAngularVelocity = q * w1;
			}
		}

		// Daempfung: exponentiell, deterministisch (keine libm-Exp im Sim-Pfad noetig)
		mp->mLinearVelocity  = mp->mLinearVelocity  * Max(0.0f, 1.0f - mp->mLinearDamping * h);
		mp->mAngularVelocity = mp->mAngularVelocity * Max(0.0f, 1.0f - mp->mAngularDamping * h);
		mp->ApplyDOFMask();
		mp->ClampVelocities();
		TAL_DET_LOG("integrate_vel", id.GetIndex(), mp->mLinearVelocity.x, mp->mLinearVelocity.y, mp->mLinearVelocity.z,
		            mp->mAngularVelocity.x, mp->mAngularVelocity.y, mp->mAngularVelocity.z);
	}
}

void PhysicsSystem::IntegratePositions(float h)
{
	const std::vector<BodyID> &active = mBodyManager.GetActiveBodies();
	for (BodyID id : active)
	{
		Body *b = mBodyManager.TryGetBody(id);
		if (b == nullptr || b->IsStatic()) continue;
		MotionProperties *mp = b->GetMotionProperties();
		b->mPosition += mp->mLinearVelocity * h;
		b->mRotation = b->GetRotation().IntegrateAngularVelocity(mp->mAngularVelocity, h);
		TAL_DET_LOG("integrate_pos", id.GetIndex(), (float)b->mPosition.x, (float)b->mPosition.y, (float)b->mPosition.z,
		            b->mRotation.x, b->mRotation.y, b->mRotation.z);
	}
}


// §6.4 Farbtopf-Laeufer: EINE Parallel-Region fuer alle Farbtoepfe.
// Batch-Claim per fetch_add, danach Spin-Barriere bis der Topf komplett ist.
// Die Reihenfolge INNERHALB eines Topfes ist egal (Graph-Coloring garantiert
// disjunkte Bodies, §6.2), zwischen den Toepfen nicht — daher die Barriere.
void PhysicsSystem::RunColors(JobSystem *inJobSystem, const std::function<void(uint32)> &inSolveItem)
{
	const uint32 grain = 64;
	uint num_colors = Min<uint>(mNumColors, cMaxRuntimeColors);

	uint32 total_items = 0;
	for (uint c = 0; c < num_colors; ++c) total_items += (uint32)mColors[c].size();

	// Zu wenig Arbeit oder kein Job-System: seriell, spart den Dispatch komplett.
	if (inJobSystem == nullptr || total_items < 256 || inJobSystem->GetMaxConcurrency() <= 1)
	{
		for (uint c = 0; c < num_colors; ++c)
			for (uint32 item : mColors[c]) inSolveItem(item);
		for (uint32 item : mOverflowConstraints) inSolveItem(item);
		return;
	}

	for (uint c = 0; c < num_colors; ++c)
	{
		mColorNextBatch[c].store(0, std::memory_order_relaxed);
		mColorDoneBatches[c].store(0, std::memory_order_relaxed);
	}

	uint32 workers = (uint32)inJobSystem->GetMaxConcurrency();
	inJobSystem->ParallelRegion(workers, [&](uint32)
	{
		for (uint c = 0; c < num_colors; ++c)
		{
			const std::vector<uint32> &items = mColors[c];
			uint32 count = (uint32)items.size();
			uint32 num_batches = (count + grain - 1) / grain;
			for (;;)
			{
				uint32 b = mColorNextBatch[c].fetch_add(1, std::memory_order_relaxed);
				if (b >= num_batches) break;
				uint32 begin = b * grain;
				uint32 end = begin + grain; if (end > count) end = count;
				for (uint32 i = begin; i < end; ++i) inSolveItem(items[i]);
				mColorDoneBatches[c].fetch_add(1, std::memory_order_release);
			}
			// Barriere: erst weiter, wenn dieser Topf komplett abgearbeitet ist
			while (mColorDoneBatches[c].load(std::memory_order_acquire) < num_batches)
				std::this_thread::yield();
		}
	});

	// §6.2 Overflow-Farbe: seriell, nach allen Toepfen
	for (uint32 item : mOverflowConstraints) inSolveItem(item);
}

void PhysicsSystem::WarmStartContacts(JobSystem *inJobSystem)
{
	// Rolling and spin friction are limited per substep by that substep's normal
	// impulse. Carrying the accumulated value over pinned it at the limit, and
	// from the second substep on nothing was applied at all.
	for (ContactConstraint &c : mContactConstraints) c.mRollingImpulse = c.mSpinImpulse = 0.0f;
	if (!mSettings.mUseWarmStarting) return;
	RunColors(inJobSystem, [this](uint32 item)
	{
		if (item & cConstraintBit) mConstraints[item & ~cConstraintBit]->WarmStartVelocityConstraint(1.0f);
		else WarmStartContact(mContactConstraints[item]);
	});
}

void PhysicsSystem::SolveVelocitySubstep(float h, bool inUseBias, JobSystem *inJobSystem)
{
	TAL_PROFILE_FUNCTION();
	RunColors(inJobSystem, [this, h, inUseBias](uint32 item)
	{
		if (item & cConstraintBit) mConstraints[item & ~cConstraintBit]->SolveVelocityConstraint(h, inUseBias);
		else SolveContact(mContactConstraints[item], h, inUseBias);
	});
}

void PhysicsSystem::SolvePositions(JobSystem *inJobSystem)
{
	if (mSettings.mNumPositionIterations == 0) return;
	TAL_PROFILE_FUNCTION();
	for (ContactConstraint &c : mContactConstraints)
		for (uint i = 0; i < c.mNumPoints; ++i) c.mPoints[i].mPositionImpulse = 0.0f;
	float baumgarte = mSettings.mBaumgarte;
	for (uint it = 0; it < mSettings.mNumPositionIterations; ++it)
		RunColors(inJobSystem, [this, baumgarte](uint32 item)
		{
			if (item & cConstraintBit) mConstraints[item & ~cConstraintBit]->SolvePositionConstraint(1.0f / 60.0f, baumgarte);
			else SolveContactPosition(mContactConstraints[item], baumgarte);
		});
}

// §2.3 Schritt 6: Restitution einmal am Ende, separat.
// Sonst multipliziert sie sich ueber die Substeps und Objekte springen hoeher als sie gefallen sind.
void PhysicsSystem::ApplyRestitution()
{
	if (!mSettings.mUseSeparateRestitutionPass) return;
	float threshold = mSettings.mMinVelocityForRestitution * GetLengthScale();
	for (ContactConstraint &c : mContactConstraints)
	{
		if (c.mRestitution <= 0.0f || c.mIsSensor) continue;
		Body *b1 = c.mBody1, *b2 = c.mBody2;
		MotionProperties *mp1 = b1->GetMotionProperties();
		MotionProperties *mp2 = b2->GetMotionProperties();
		bool dyn1 = mp1 && b1->IsDynamic(), dyn2 = mp2 && b2->IsDynamic();
		if (!dyn1 && !dyn2) continue;

		// JACOBI, NICHT GAUSS-SEIDEL - und das ist kein Geschmack.
		//
		// Sequenziell gelöst sieht Punkt 1 bereits die Geschwindigkeit, die
		// Punkt 0 gerade geändert hat. Bei einem flach aufschlagenden Würfel
		// sind alle vier Kontaktpunkte physikalisch gleichwertig, der erste
		// bekommt aber den größten Rückprallimpuls - das ergibt ein
		// Drehmoment aus dem Nichts. Gemessen: ein Würfel, der aus 4 m mit
		// restitution 0,5 senkrecht auf den Boden fällt, kippt und wandert
		// 22 cm zur Seite; die Kugel, die danach darauf fällt, rollt 16 m
		// weg. Nichts in der Szene bricht die Symmetrie - der Solver tut es.
		//
		// Alle Impulse aus DEMSELBEN Zustand berechnen und danach gemeinsam
		// anwenden hält gleiche Punkte gleich. Ein paar Iterationen holen
		// zurück, was Jacobi an Konvergenz kostet.
		const uint kRestitutionIterations = 4;
		for (uint iter = 0; iter < kRestitutionIterations; ++iter)
		{
			float applied[cMaxContactPoints];
			bool  any = false;
			for (uint i = 0; i < c.mNumPoints; ++i)
			{
				applied[i] = 0.0f;
				ContactConstraint::Point &cp = c.mPoints[i];
				if (cp.mRelativeVelocity > -threshold || cp.mNormalImpulse == 0.0f) continue;
				Vec3 r1 = cp.mArm1, r2 = cp.mArm2;
				Vec3 v1 = mp1 ? mp1->GetPointVelocityCOM(r1) : Vec3::sZero();
				Vec3 v2 = mp2 ? mp2->GetPointVelocityCOM(r2) : Vec3::sZero();
				float vn = (v2 - v1).Dot(c.mNormal);
				// Durch die Punktzahl geteilt: jeder Punkt löst den ganzen
				// Rückprall "für sich", und alle zusammen würden ihn sonst
				// n-fach anwenden - der Würfel spränge höher als er fiel.
				float impulse = -cp.mNormalMass * (vn + c.mRestitution * cp.mRelativeVelocity)
				              / float(c.mNumPoints);
				float new_impulse = Max(cp.mNormalImpulse + impulse, 0.0f);
				applied[i] = new_impulse - cp.mNormalImpulse;
				if (applied[i] != 0.0f) any = true;
				// NICHT hier akkumulieren: mit 4 Iterationen mal 4 Punkten summiert
				// sich der Warm-Start-Impuls der naechsten Substeps auf das
				// 16-fache der Ruhelast - die Unterlage sinkt ein und bricht dann
				// nach unten durch (gemessen: Kiste ruht auf dem Boden, Kugel
				// landet, BEIDE fallen durch). Solange der Impuls nicht in
				// StoreImpulses() zurueckgeschrieben wird, ist die Akkumulation
				// ohnehin lokal; es gibt nichts zu warten.
				cp.mNormalImpulse = 0.0f;
			}
			if (!any) break;
			for (uint i = 0; i < c.mNumPoints; ++i)
			{
				if (applied[i] == 0.0f) continue;
				ContactConstraint::Point &cp = c.mPoints[i];
				Vec3 r1 = cp.mArm1, r2 = cp.mArm2;
				Vec3 p = c.mNormal * applied[i];
				if (dyn1)
				{
					mp1->mLinearVelocity -= p * (mp1->mInvMass * c.mInvMassScale1);
					mp1->mAngularVelocity -= mp1->MultiplyWorldSpaceInverseInertiaByVector(b1->GetRotation(), r1.Cross(p)) * c.mInvInertiaScale1;
				}
				if (dyn2)
				{
					mp2->mLinearVelocity += p * (mp2->mInvMass * c.mInvMassScale2);
					mp2->mAngularVelocity += mp2->MultiplyWorldSpaceInverseInertiaByVector(b2->GetRotation(), r2.Cross(p)) * c.mInvInertiaScale2;
				}
			}
		}
	}
}

// §2.3 Schritt 7 + §5.5 Nr.3
void PhysicsSystem::StoreImpulses()
{
	mDiagNormalImpulse = 0.0f; mDiagFrictionImpulse = 0.0f; mDiagFrictionVector = Vec3::sZero(); mDiagNumPoints = 0;
	for (ContactConstraint &c : mContactConstraints)
	{
		for (uint i = 0; i < c.mNumPoints; ++i)
		{
			mDiagNormalImpulse += c.mPoints[i].mNormalImpulse;
			mDiagFrictionImpulse += Sqrt(c.mPoints[i].mTangentImpulse1 * c.mPoints[i].mTangentImpulse1
			                           + c.mPoints[i].mTangentImpulse2 * c.mPoints[i].mTangentImpulse2);
			mDiagFrictionVector += c.mTangent1 * c.mPoints[i].mTangentImpulse1 + c.mTangent2 * c.mPoints[i].mTangentImpulse2;
			if (mDiagNumPoints < 8) mDiagPoints[mDiagNumPoints++] = { c.mPoints[i].mNormalImpulse, c.mPoints[i].mTangentImpulse1, c.mPoints[i].mTangentImpulse2 };
		}
		if (c.mCacheIndex == cInvalidIndex || c.mCacheIndex >= mContactCache.size()) continue;
		CachedContact &cache = mContactCache[c.mCacheIndex];
		cache.mNumPoints = c.mNumPoints;
		for (uint i = 0; i < c.mNumPoints; ++i)
		{
			cache.mFeatureIDs[i] = c.mPoints[i].mFeatureID;
			cache.mNormalImpulse[i] = c.mPoints[i].mNormalImpulse;
			cache.mTangent1Impulse[i] = c.mPoints[i].mTangentImpulse1;
			cache.mTangent2Impulse[i] = c.mPoints[i].mTangentImpulse2;
			cache.mLocalPoint1[i] = c.mPoints[i].mLocalAnchor1;
			cache.mFrictionAnchor1[i] = c.mPoints[i].mFrictionAnchor1;
			cache.mFrictionAnchor2[i] = c.mPoints[i].mFrictionAnchor2;
			cache.mHasFrictionAnchor[i] = c.mPoints[i].mHasFrictionAnchor ? 1 : 0;
		}
		cache.mSliding = c.mSliding;
	}
}

// §4.3 Regel F3: reihenfolgeunabhaengig, in eigener Phase NACH dem Solve,
// in aufsteigender Reihenfolge des Kontaktpaar-Schluessels.
void PhysicsSystem::UpdateFrictionState()
{
	if (!mSettings.mUseStaticKineticFriction) return;
	std::vector<uint32> order(mContactConstraints.size());
	for (uint32 i = 0; i < order.size(); ++i) order[i] = i;
	std::stable_sort(order.begin(), order.end(), [&](uint32 a, uint32 b)
	{
		const CachedContact &ca = mContactCache[mContactConstraints[a].mCacheIndex];
		const CachedContact &cb = mContactCache[mContactConstraints[b].mCacheIndex];
		return ca.mKey < cb.mKey;
	});
	for (uint32 idx : order)
	{
		ContactConstraint &c = mContactConstraints[idx];
		Body *b1 = c.mBody1, *b2 = c.mBody2;
		const MotionProperties *mp1 = b1->GetMotionProperties();
		const MotionProperties *mp2 = b2->GetMotionProperties();
		// Regel F1: Geschwindigkeit vom ENDE des vorherigen Ticks, nicht die aktuelle.
		float vt_max = 0.0f;
		for (uint i = 0; i < c.mNumPoints; ++i)
		{
			Vec3 r1 = c.mPoints[i].mArm1, r2 = c.mPoints[i].mArm2;
			Vec3 v1 = mp1 ? mp1->mPrevLinearVelocity + mp1->mPrevAngularVelocity.Cross(r1) : Vec3::sZero();
			Vec3 v2 = mp2 ? mp2->mPrevLinearVelocity + mp2->mPrevAngularVelocity.Cross(r2) : Vec3::sZero();
			Vec3 vrel = v2 - v1 - c.mSurfaceVelocity;
			Vec3 vt = vrel - c.mNormal * vrel.Dot(c.mNormal);
			vt_max = Max(vt_max, vt.Length());
		}
		// §4.1 Hysterese
		if (!c.mSliding && vt_max > c.mFriction.mBreakVelocity * GetLengthScale()) c.mSliding = true;
		else if (c.mSliding && vt_max < c.mFriction.mStickVelocity * GetLengthScale()) c.mSliding = false;
		if (c.mCacheIndex < mContactCache.size()) mContactCache[c.mCacheIndex].mSliding = c.mSliding;
	}
}

// §4.2 Regel F1
void PhysicsSystem::UpdatePrevVelocities()
{
	for (BodyID id : mBodyManager.GetActiveBodies())
	{
		Body *b = mBodyManager.TryGetBody(id);
		if (b == nullptr || b->GetMotionProperties() == nullptr) continue;
		MotionProperties *mp = b->GetMotionProperties();
		mp->mPrevLinearVelocity = mp->mLinearVelocity;
		mp->mPrevAngularVelocity = mp->mAngularVelocity;
	}
}

// §11.3: Test auf Punktgeschwindigkeit an Shape-Extrempunkten, Island-weit
void PhysicsSystem::UpdateSleeping(float inDeltaTime)
{
	if (!mSettings.mAllowSleeping) return;
	TAL_PROFILE_FUNCTION();
	const std::vector<BodyID> &active = mBodyManager.GetActiveBodies();
	float max_movement = mSettings.mPointVelocitySleepThreshold * GetLengthScale() * mSettings.mTimeBeforeSleep;

	std::vector<uint8> can_sleep(active.size(), 1);
	for (uint32 i = 0; i < active.size(); ++i)
	{
		Body *b = mBodyManager.TryGetBody(active[i]);
		if (b == nullptr || b->GetMotionProperties() == nullptr) { can_sleep[i] = 0; continue; }
		if (!b->GetAllowSleeping() || b->IsKinematic()) { can_sleep[i] = 0; continue; }
		MotionProperties *mp = b->GetMotionProperties();
		bool reset = false;
		for (uint p = 0; p < 3; ++p)
		{
			Vec3 point = b->GetSleepTestPoint(p);
			MotionProperties::SleepSphere &s = mp->mSleepTestSpheres[p];
			if (mp->mSleepTestTimer == 0.0f && s.mRadius == 0.0f) { s.mCenter = point; s.mRadius = 0.0f; continue; }
			float d = (point - s.mCenter).Length();
			if (d > s.mRadius)
			{
				// Kugel waechst mit; wird sie zu gross, war die Bewegung zu stark
				s.mRadius = d;
				if (s.mRadius > max_movement) reset = true;
			}
		}
		if (reset)
		{
			mp->ResetSleepTimer();
			for (uint p = 0; p < 3; ++p) { mp->mSleepTestSpheres[p].mCenter = b->GetSleepTestPoint(p); mp->mSleepTestSpheres[p].mRadius = 0.0f; }
			can_sleep[i] = 0;
		}
		else
		{
			mp->mSleepTestTimer += inDeltaTime;
			if (mp->mSleepTestTimer < mSettings.mTimeBeforeSleep) can_sleep[i] = 0;
		}
	}

	// Island-weit: nur wenn ALLE Bodies schlafen koennen
	std::vector<BodyID> to_deactivate;
	for (uint island = 0; island < mIslandBuilder.GetNumIslands(); ++island)
	{
		const uint32 *begin, *end;
		mIslandBuilder.GetBodiesInIsland(island, begin, end);
		bool all = begin != end;
		for (const uint32 *it = begin; it != end && all; ++it) if (!can_sleep[*it]) all = false;
		if (!all) continue;
		for (const uint32 *it = begin; it != end; ++it) to_deactivate.push_back(active[*it]);
	}
	std::sort(to_deactivate.begin(), to_deactivate.end());
	for (auto it = to_deactivate.rbegin(); it != to_deactivate.rend(); ++it)
	{
		Body *b = mBodyManager.TryGetBody(*it);
		if (b != nullptr) mBodyManager.DeactivateBody(b);
	}
}

// §11.3 Deferred Event Queue: nie im Solve dispatchen, sortiert nach BodyID-Paar
void PhysicsSystem::DispatchDeferredEvents()
{
	if (mContactListener == nullptr) return;
	std::stable_sort(mEvents.begin(), mEvents.end(), [](const ContactEvent &a, const ContactEvent &b)
	{
		if (!(a.mKey == b.mKey)) return a.mKey < b.mKey;
		return a.mType < b.mType;
	});
	for (const ContactEvent &e : mEvents)
	{
		if (e.mType == 2) { mContactListener->OnContactRemoved(e.mKey); continue; }
		Body *b1 = mBodyManager.TryGetBody(e.mKey.mBody1);
		Body *b2 = mBodyManager.TryGetBody(e.mKey.mBody2);
		if (b1 == nullptr || b2 == nullptr || e.mManifoldIndex >= mManifolds.size()) continue;
		ContactSettings settings;
		settings.mCombinedFriction = Sqrt(b1->GetFriction() * b2->GetFriction());
		settings.mCombinedRestitution = Max(b1->GetRestitution(), b2->GetRestitution());
		// A29: Added/Persisted werden bereits beim Aufbau der Constraints
		// gemeldet — dort kann der Listener die ContactSettings noch WIRKSAM
		// veraendern. Hier bleibt nur, was echt nachtraeglich ist: Removed.
		(void)settings; (void)b1; (void)b2;
	}
	mEvents.clear();
}

// ---------------------------------------------------------------- Update §2.3
uint32 PhysicsSystem::Update(float inDeltaTime, uint inCollisionSteps, TempAllocator *inTempAllocator, JobSystem *inJobSystem)
{
	TAL_PROFILE_FUNCTION();
	mUpdateErrors = 0;
	if (inDeltaTime <= 0.0f || inCollisionSteps == 0) return mUpdateErrors;
	float step_dt = inDeltaTime / (float)inCollisionSteps;

	for (uint step = 0; step < inCollisionSteps; ++step)
	{
		TAL_DET_LOG_U64("tick", 0, mTick);
		DetLog::SetTick(mTick);

		for (StepListener *l : mStepListeners) l->OnStep(step_dt, *this);

		// 1. Broadphase-Update (Regel D1: single-threaded, feste Reihenfolge)
		mBroadPhase.UpdateStaticTree();
		mBroadPhase.UpdateDynamicTree(step_dt);
		mBroadPhaseValid = true;

		// 2. Narrowphase
		FindCollisions(step_dt, inJobSystem);

		// --- Kontakt-Cache aktualisieren (Warm Start ueber Feature-IDs, §3.3)
		mNumWarmStartMisses = 0; mNumWarmStartMatches = 0; mNumWarmStartRecovered = 0; mWorstWarmStartDistance = 0.0f;
		mPrevContactCache.swap(mContactCache);
		mContactCache.clear();
		mContactConstraints.clear();
		mEvents.clear();

		std::vector<uint32> manifold_order(mManifolds.size());
		for (uint32 i = 0; i < manifold_order.size(); ++i) manifold_order[i] = i;
		std::stable_sort(manifold_order.begin(), manifold_order.end(),
			[&](uint32 a, uint32 b) { return mManifoldKeys[a] < mManifoldKeys[b]; });

		for (uint32 mi : manifold_order)
		{
			const ContactManifold &m = mManifolds[mi];
			const SubShapeIDPair &key = mManifoldKeys[mi];
			Body *b1 = mBodyManager.TryGetBody(key.mBody1);
			Body *b2 = mBodyManager.TryGetBody(key.mBody2);
			if (b1 == nullptr || b2 == nullptr) continue;

			if (mContactListener != nullptr)
			{
				EValidateResult vr = mContactListener->OnContactValidate(*b1, *b2, b1->GetPosition(), m);
				if (vr == EValidateResult::RejectContact || vr == EValidateResult::RejectAllContactsForThisBodyPair) continue;
			}

			CachedContact cache;
			cache.mKey = key;
			cache.mNumPoints = m.mNumPoints;

			// Vorherigen Cache-Eintrag suchen (binaere Suche im sortierten Vektor)
			auto it = std::lower_bound(mPrevContactCache.begin(), mPrevContactCache.end(), cache);
			bool found = it != mPrevContactCache.end() && it->mKey == key;

			ContactConstraint c;
			c.mBody1 = b1; c.mBody2 = b2;
			PrepareContactConstraint(c, m, step_dt);
			if (found)
			{
				cache.mAge = it->mAge + 1;
				cache.mSliding = it->mSliding;
				c.mSliding = it->mSliding;
				// Warm Starting ueber Feature-IDs, NICHT ueber Punktpositionen (§3.3)
				uint32 used_prev = 0;                    // welche Vortick-Punkte schon vergeben sind
				for (uint i = 0; i < c.mNumPoints; ++i)
				{
					bool matched = false;
					for (uint j = 0; j < it->mNumPoints; ++j)
						if (it->mFeatureIDs[j] == c.mPoints[i].mFeatureID)
						{
							matched = true;
							used_prev |= (1u << j);
							c.mPoints[i].mNormalImpulse = it->mNormalImpulse[j];
							c.mPoints[i].mTangentImpulse1 = it->mTangent1Impulse[j];
							c.mPoints[i].mTangentImpulse2 = it->mTangent2Impulse[j];
							if (it->mHasFrictionAnchor[j])
							{
								c.mPoints[i].mFrictionAnchor1 = it->mFrictionAnchor1[j];
								c.mPoints[i].mFrictionAnchor2 = it->mFrictionAnchor2[j];
								c.mPoints[i].mHasFrictionAnchor = true;
							}
							break;
						}
					// §3.3/§13.7: Findet die Feature-ID keinen Partner, ist der Punkt
					// NEU — aber die Last, die er traegt, ist es nicht. Ohne Rueckfall
					// startet er mit Impuls 0, und die Stuetzkraft des Manifolds bricht
					// in EINEM Tick ein. Genau daran kippte ein 30-Block-Turm nach 5 s
					// aus dem Stand (A7, Samples/DiagManifold: Tick 306 = 0 Fehlschlaege,
					// Tick 307 = 3 Fehlschlaege, v springt 0.0013 -> 0.075).
					//
					// Die Regel "Warm Start ueber Feature-IDs, NICHT ueber Positionen"
					// (§3.3) bleibt: die ID ist weiterhin die PRIMAERE Zuordnung. Nur
					// wenn sie fehlschlaegt, wird der geometrisch naechste Vortick-Punkt
					// uebernommen — deterministisch (kleinster Abstand, bei Gleichstand
					// kleinster Index) und nur innerhalb einer engen Toleranz.
					if (!matched)
					{
						// Die Toleranz muss zur GROESSE des Manifolds passen, nicht zu einer
						// absoluten Laenge. Gemessen (A7): ein Punkt wandert 25 mm die
						// KANTE entlang weiter — dieselbe Flaeche, dieselbe Kante, nur ein
						// anderer Schnittpunkt. Physikalisch traegt er dieselbe Last, also
						// gehoert der akkumulierte Impuls uebertragen. Ein Sprung auf eine
						// ANDERE Ecke (bei einer 1-m-Flaeche ~1 m) bleibt ausgeschlossen.
						float extent2 = 0.0f;
						for (uint a = 0; a < it->mNumPoints; ++a)
							for (uint b2 = a + 1; b2 < it->mNumPoints; ++b2)
								extent2 = Max(extent2, (it->mLocalPoint1[a] - it->mLocalPoint1[b2]).LengthSq());
						const float tol = Max(4.0f * mSettings.mLinearSlop * GetLengthScale(),
						                      mSettings.mWarmStartMatchFraction * Sqrt(extent2));
						float best = cFloatMax;
						uint best_j = cInvalidIndex;
						for (uint j = 0; j < it->mNumPoints; ++j)
						{
							if (used_prev & (1u << j)) continue;         // schon per ID vergeben
							float d = (it->mLocalPoint1[j] - c.mPoints[i].mLocalAnchor1).LengthSq();
							if (d < best) { best = d; best_j = j; }
						}
						if (best_j != cInvalidIndex && best > tol * tol)
						{
							mWorstWarmStartDistance = Max(mWorstWarmStartDistance, Sqrt(best));
							best_j = cInvalidIndex;                      // ausserhalb der Toleranz
						}
						if (best_j != cInvalidIndex)
						{
							c.mPoints[i].mNormalImpulse = it->mNormalImpulse[best_j];
							c.mPoints[i].mTangentImpulse1 = it->mTangent1Impulse[best_j];
							c.mPoints[i].mTangentImpulse2 = it->mTangent2Impulse[best_j];
							used_prev |= (1u << best_j);
							++mNumWarmStartRecovered;
						}
					}
					if (matched) ++mNumWarmStartMatches; else ++mNumWarmStartMisses;
				}
				mEvents.push_back({ 1, key, mi });
			}
			else
			{
				mEvents.push_back({ 0, key, mi });
			}
			// §11.3 ContactSettings: Der Listener darf Reibung, Restitution,
			// Oberflaechengeschwindigkeit (Foerderbaender) und Massenskalierung
			// pro Kontakt ueberschreiben. Vorher wurde ihm ein frisch angelegtes
			// ContactSettings gereicht, das danach WEGGEWORFEN wurde — die ganze
			// Schnittstelle war wirkungslos (A29). Der Aufruf steht hier, weil
			// diese Schleife seriell und nach Manifold-Key sortiert laeuft: die
			// Reihenfolge ist damit deterministisch (Regel D1) und der Solver hat
			// noch nicht begonnen.
			if (mContactListener != nullptr)
			{
				ContactSettings settings;
				settings.mCombinedFriction = c.mFriction.mStaticFriction;
				settings.mCombinedRestitution = c.mRestitution;
				settings.mFriction = c.mFriction;
				settings.mIsSensor = c.mIsSensor;
				if (found) mContactListener->OnContactPersisted(*b1, *b2, m, settings);
				else mContactListener->OnContactAdded(*b1, *b2, m, settings);
				// Zurueckschreiben. mFriction (das vollstaendige Paar) hat Vorrang,
				// wenn es der Listener veraendert hat; sonst gilt mCombinedFriction.
				if (settings.mFriction.mStaticFriction != c.mFriction.mStaticFriction
				    || settings.mFriction.mKineticFriction != c.mFriction.mKineticFriction)
					c.mFriction = settings.mFriction;
				else if (settings.mCombinedFriction != c.mFriction.mStaticFriction)
				{
					c.mFriction.mStaticFriction = settings.mCombinedFriction;
					c.mFriction.mKineticFriction = settings.mCombinedFriction;
				}
				c.mRestitution = settings.mCombinedRestitution;
				c.mSurfaceVelocity = settings.mRelativeLinearSurfaceVelocity;
				c.mInvMassScale1 = settings.mInvMassScale1;
				c.mInvMassScale2 = settings.mInvMassScale2;
				c.mInvInertiaScale1 = settings.mInvInertiaScale1;
				c.mInvInertiaScale2 = settings.mInvInertiaScale2;
				c.mIsSensor = settings.mIsSensor;
				// Die Massenskalierung geht in die effektiven Massen ein, also
				// muessen die Constraint-Eigenschaften danach neu gerechnet werden.
				c.mSettingsFromListener = true;
				PrepareContactConstraint(c, m, step_dt);
			}

			// §5.4 Divergenz-Log: Herkunft und Warm-Start-Impuls jedes Kontakts.
			// Genau das braucht man, um eine Rollback-Abweichung einzukreisen —
			// die Koerpergeschwindigkeiten sind da noch identisch.
			TAL_DET_LOG("contact", key.mBody1.GetIndex() * 1000u + key.mBody2.GetIndex(),
			            (float)c.mNumPoints, c.mPoints[0].mNormalImpulse, c.mPoints[1].mNormalImpulse,
			            c.mNormal.x, c.mNormal.y, c.mNormal.z);

			c.mCacheIndex = (uint32)mContactCache.size();
			mContactCache.push_back(cache);
			mContactConstraints.push_back(c);

			// Schlafende Bodies aufwecken, wenn sie von einem aktiven getroffen werden
			if (b1->IsActive() && b2->GetMotionProperties() != nullptr && !b2->IsActive() && !b2->IsStatic()) mBodyManager.ActivateBody(b2);
			if (b2->IsActive() && b1->GetMotionProperties() != nullptr && !b1->IsActive() && !b1->IsStatic()) mBodyManager.ActivateBody(b1);
		}
		// Entfernte Kontakte melden (§11.3)
		for (const CachedContact &prev : mPrevContactCache)
		{
			CachedContact probe; probe.mKey = prev.mKey;
			auto it = std::lower_bound(mContactCache.begin(), mContactCache.end(), probe);
			if (it == mContactCache.end() || !(it->mKey == prev.mKey)) mEvents.push_back({ 2, prev.mKey, 0 });
		}
		// A30: Koerperpaare mit MEHR ALS EINEM Manifold (typisch Compound gegen
		// Compound) duerfen nicht im Jacobi-Modus geloest werden. Gemessen: ein
		// Stapel aus fuenf solchen Koerpern fiel auseinander (Endhoehen
		// 0.151/0.452/0.151/0.451/0.752), waehrend dieselbe Geometrie als eine
		// einzige Box sauber bis 1,347 m stapelte. Sequentiell (Gauss-Seidel)
		// geloest steht auch der Compound-Stapel: 0.150/0.449/0.749/1.049/1.349.
		// Die Constraints stehen bereits nach Manifold-Schluessel sortiert, und der
		// Schluessel vergleicht zuerst die beiden BodyIDs — Kontakte desselben
		// Paares liegen also zusammenhaengend. Ein linearer Durchlauf genuegt
		// (eine std::map kostete hier messbare 4-6 % pro Tick).
		for (size_t i = 0; i < mContactConstraints.size(); )
		{
			size_t j = i + 1;
			const ContactConstraint &first = mContactConstraints[i];
			while (j < mContactConstraints.size()
			       && mContactConstraints[j].mBody1 == first.mBody1
			       && mContactConstraints[j].mBody2 == first.mBody2) ++j;
			const bool single = (j - i) == 1;
			for (size_t k = i; k < j; ++k) mContactConstraints[k].mUseJacobi = single;
			i = j;
		}
		if (mContactConstraints.size() > mSettings.mMaxContactConstraints) mUpdateErrors |= EPhysicsUpdateError_ContactConstraintsFull;

		// §3.4: Lage VOR der Integration merken — der Linear Cast braucht die Strecke.
		mCCDBodies.clear(); mCCDPrevPositions.clear(); mCCDPrevRotations.clear();
		if (mSettings.mUseSpeculativeContacts || true)
			for (BodyID id : mBodyManager.GetActiveBodies())
			{
				Body *b = mBodyManager.TryGetBody(id);
				if (b == nullptr || !b->IsDynamic()) continue;
				const MotionProperties *mp = b->GetMotionProperties();
				if (mp == nullptr || mp->mMotionQuality != EMotionQuality::LinearCast) continue;
				mCCDBodies.push_back(id);
				mCCDPrevPositions.push_back(b->mPosition);
				mCCDPrevRotations.push_back(b->mRotation);
			}

		// §11.3: Ein Gelenk mit EINEM aktiven Ende muss das schlafende andere Ende
		// wecken — sonst haengt eine Kette an einem bewegten Koerper und reagiert nicht.
		for (Ref<Constraint> &c : mConstraints)
		{
			if (!c->IsActive()) continue;
			Body *b1, *b2; c->GetBodies(b1, b2);
			bool a1 = b1 != nullptr && b1->IsActive(), a2 = b2 != nullptr && b2->IsActive();
			if (a1 && b2 != nullptr && !a2 && b2->IsDynamic()) mBodyManager.ActivateBody(b2);
			else if (a2 && b1 != nullptr && !a1 && b1->IsDynamic()) mBodyManager.ActivateBody(b1);
		}

		// 3. Islands
		BuildIslands();
		// 4. Graph-Coloring
		BuildConstraintColors();

		// 5. Substep-Schleife (§2.3)
		uint num_sub = Max<uint>(1, mSettings.mNumSubSteps);
		float h = step_dt / (float)num_sub;
		mSolvedConstraints.clear();
		for (Ref<Constraint> &c : mConstraints)
		{
			Body *cb1, *cb2; c->GetBodies(cb1, cb2);
			bool any_active = (cb1 != nullptr && cb1->IsActive() && cb1->IsDynamic())
			               || (cb2 != nullptr && cb2->IsActive() && cb2->IsDynamic());
			if (c->IsActive() && any_active)
			{
				// §2.4: gleiche Stabilitaetskappe wie bei Kontakten (Feder <= 1/4 Substep-Rate)
				c->SetSolverSoftness(Min(mSettings.mJointHertz, 0.25f / Max(h, 1.0e-6f)), mSettings.mJointDampingRatio);
				c->SetRecalcEffectiveMass(mSettings.mRecalcJointEffectiveMass);
				c->SetupVelocityConstraint(h);
				mSolvedConstraints.push_back(c.GetPtr());
			}
		}
		auto clamp_all = [this]() {
			for (BodyID cid : mBodyManager.GetActiveBodies())
			{
				Body *cb = mBodyManager.TryGetBody(cid);
				if (cb != nullptr && cb->GetMotionProperties() != nullptr && !cb->IsStatic())
					cb->GetMotionProperties()->ClampVelocities();
			}
		};
		for (uint sub = 0; sub < num_sub; ++sub)
		{
			IntegrateVelocities(h);                                   // a
			WarmStartContacts(inJobSystem);                           // b
			for (Constraint *c : mSolvedConstraints) c->BeginSubstep();
			for (uint it = 0; it < mSettings.mNumVelocityIterations; ++it)
				SolveVelocitySubstep(h, true, inJobSystem);            // c  useBias = true
			// §11.1: Der Clamp in (a) begrenzt nur, was VOR dem Solver da war. Ohne
			// diesen zweiten Durchgang integriert (d) beliebig grosse Solver-
			// Geschwindigkeiten in die Lage — gemessen bis 78 rad in EINEM Substep.
			// Zweiter Aufruf nach dem Relax-Pass, damit die Zusicherung "am Ende
			// jedes Substeps gilt der Clamp" auch am Tick-Ende gilt (A23).
			if (mSettings.mClampVelocitiesAfterSolve) clamp_all();
			IntegratePositions(h);                                    // d
			for (uint it = 0; it < mSettings.mNumRelaxIterations; ++it)
				SolveVelocitySubstep(h, false, inJobSystem);           // e  Relax, Energie zurueckholen
			if (mSettings.mClampVelocitiesAfterSolve) clamp_all();
		}
		SolvePositions(inJobSystem);   // NGS-Positionskorrektur (ohne Energieeintrag)
		DoLinearCastCCD(step_dt);      // §3.4 opt-in CCD gegen Tunneling
		ApplyRestitution();     // 6
		// Der Restitutionspass laeuft NACH der Substep-Schleife und traegt noch
		// einmal Geschwindigkeit ein — ohne diesen Aufruf stuende der Tick-
		// Endzustand ueber dem Clamp (Fuzzing S15, A23).
		if (mSettings.mClampVelocitiesAfterSolve) clamp_all();
		StoreImpulses();        // 7
		UpdateFrictionState();  // §4.3

		// Bounds neu berechnen
		for (BodyID id : mBodyManager.GetActiveBodies())
		{
			Body *b = mBodyManager.TryGetBody(id);
			if (b != nullptr) b->CalculateWorldSpaceBounds();
		}
		// §12.2 Counter fuer diesen Tick
		Profiler::SetCounter(Profiler::Counter_ActiveBodies, mBodyManager.GetActiveBodies().size());
		Profiler::SetCounter(Profiler::Counter_Manifolds, mManifolds.size());
		{
			uint64 pts = 0;
			for (const ContactConstraint &c : mContactConstraints) pts += c.mNumPoints;
			Profiler::SetCounter(Profiler::Counter_ContactPoints, pts);
		}
		Profiler::AddCounter(Profiler::Counter_SolverIterations,
			(uint64)num_sub * (mSettings.mNumVelocityIterations + mSettings.mNumRelaxIterations) + mSettings.mNumPositionIterations);
		Profiler::AddCounter(Profiler::Counter_CCDHits, mNumCCDHits);
		Profiler::SetCounter(Profiler::Counter_Allocations, GetAllocationCount());
		{
			uint num_islands = mIslandBuilder.GetNumIslands();
			Profiler::SetCounter(Profiler::Counter_Islands, num_islands);
			uint largest = 0;
			for (uint is = 0; is < num_islands; ++is)
			{
				const uint32 *begin, *end;
				mIslandBuilder.GetBodiesInIsland(is, begin, end);
				uint sz = (uint)(end - begin);
				largest = Max(largest, sz);
				Profiler::AddIslandSize(sz);
			}
			Profiler::SetCounter(Profiler::Counter_LargestIsland, largest);
		}

		SanitizeActiveBodies();   // §13.1 letzte Verteidigungslinie
		UpdateSleeping(step_dt);  // 8
		UpdatePrevVelocities();   // Regel F1
		DispatchDeferredEvents(); // 9

		for (BodyID id : mBodyManager.GetActiveBodies())
		{
			Body *b = mBodyManager.TryGetBody(id);
			if (b != nullptr && b->GetMotionProperties() != nullptr)
			{
				b->GetMotionProperties()->mForce = Vec3::sZero();
				b->GetMotionProperties()->mTorque = Vec3::sZero();
			}
		}
		++mTick;
	}
	if (inTempAllocator != nullptr && inTempAllocator->HadOverflow()) mUpdateErrors |= EPhysicsUpdateError_ArenaOverflow;
	return mUpdateErrors;
}

// ---------------------------------------------------------------- Determinismus §5.4
uint64 PhysicsSystem::GetStateHash() const
{
	uint64 h = cFNVOffsetBasis;
	std::vector<BodyID> ids;
	mBodyManager.GetBodyIDs(ids);
	for (BodyID id : ids)
	{
		const Body *b = mBodyManager.TryGetBody(id);
		if (b == nullptr) continue;
		h = HashU32(id.GetIndexAndSequenceNumber(), h);
		h = HashFloat((float)b->GetPosition().x, h); h = HashFloat((float)b->GetPosition().y, h); h = HashFloat((float)b->GetPosition().z, h);
		h = HashFloat(b->GetRotation().x, h); h = HashFloat(b->GetRotation().y, h);
		h = HashFloat(b->GetRotation().z, h); h = HashFloat(b->GetRotation().w, h);
		const MotionProperties *mp = b->GetMotionProperties();
		if (mp != nullptr)
		{
			h = HashFloat(mp->mLinearVelocity.x, h); h = HashFloat(mp->mLinearVelocity.y, h); h = HashFloat(mp->mLinearVelocity.z, h);
			h = HashFloat(mp->mAngularVelocity.x, h); h = HashFloat(mp->mAngularVelocity.y, h); h = HashFloat(mp->mAngularVelocity.z, h);
			h = HashU32(mp->mIndexInActiveBodies == cInvalidIndex ? 0u : 1u, h);
		}
	}
	return h;
}


// ---------------------------------------------------------------- §13.1 Sanity
void PhysicsSystem::SanitizeActiveBodies()
{
	// Ein einziger NaN reicht: er wandert ueber Kontakte und Gelenke in die
	// Nachbarn, und zwei Ticks spaeter ist die Szene tot. Deshalb wird er hier
	// eingefangen, wo er entsteht — beim Erzeuger, nicht beim Opfer.
	const std::vector<BodyID> &active = mBodyManager.GetActiveBodies();
	std::vector<BodyID> broken;
	for (BodyID id : active)
	{
		Body *b = mBodyManager.TryGetBody(id);
		if (b == nullptr) continue;
		MotionProperties *mp = b->GetMotionProperties();
		bool ok = ToVec3(b->mPosition).IsFiniteV() && b->mRotation.IsFiniteQ()
		       && (mp == nullptr || (mp->mLinearVelocity.IsFiniteV() && mp->mAngularVelocity.IsFiniteV()));
		if (ok) continue;
		broken.push_back(id);
	}
	for (BodyID id : broken)
	{
		Body *b = mBodyManager.TryGetBody(id);
		if (b == nullptr) continue;
		ReportError(EErrorCategory::DebugWarning,
		            "Body %u hatte NaN/Inf nach der Integration und wurde deaktiviert (§13.1)",
		            (unsigned)id.GetIndex());
		if (MotionProperties *mp = b->GetMotionProperties())
		{
			mp->mLinearVelocity = Vec3::sZero();
			mp->mAngularVelocity = Vec3::sZero();
			mp->mForce = Vec3::sZero();
			mp->mTorque = Vec3::sZero();
		}
		if (!ToVec3(b->mPosition).IsFiniteV()) b->mPosition = RVec3(0, 0, 0);
		if (!b->mRotation.IsFiniteQ()) b->mRotation = Quat::sIdentity();
		b->CalculateWorldSpaceBounds();
		DeactivateBody(id);
		++mNumSanitizedBodies;
	}
}

// ---------------------------------------------------------------- §13.2 Floating Origin
void PhysicsSystem::ShiftWorld(const RVec3 &inOffset)
{
	if (inOffset == RVec3::sZero()) return;
	for (Body *b : mBodyManager.GetBodiesUnsafe())
	{
		if (b == nullptr) continue;
		b->mPosition -= inOffset;
		b->CalculateWorldSpaceBounds();
	}
	// Die CCD-Historie ist der einzige weitere ABSOLUTE Zustand im System.
	// Alles andere (Kontakt-Cache, Reibungsanker, Constraint-Anker) ist bereits
	// body-lokal — genau deshalb ist Floating Origin hier so billig.
	for (RVec3 &p : mCCDPrevPositions) p -= inOffset;
	mBroadPhase.MarkStaticDirty();
	OptimizeBroadPhase();
}

} // namespace Talos
