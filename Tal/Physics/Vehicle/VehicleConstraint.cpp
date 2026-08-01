// Tal/Physics/Vehicle/VehicleConstraint.cpp — §8.5 / §18 S21
#include "VehicleConstraint.h"
#include "../../Core/Hash.h"
#include "../../Collision/Shape/ConvexShapes.h"
#include "../Constraints/ConstraintParts.h"
#include <algorithm>

namespace Talos {

float EngineSettings::TorqueAt(float inRPM) const
{
	// Dreieckige Kennlinie um mPeakRPM: unter Leerlauf und über Nenndrehzahl
	// fällt das Moment ab. §8.7 streicht das volle Kennfeld ausdrücklich.
	float rpm = Clamp(inRPM, 0.0f, mMaxRPM * 1.2f);
	if (rpm <= mPeakRPM)
	{
		float t = mPeakRPM > 1.0f ? rpm / mPeakRPM : 0.0f;
		return mMaxTorque * (0.45f + 0.55f * t);        // schon unten Drehmoment
	}
	float t = (rpm - mPeakRPM) / Max(1.0f, mMaxRPM - mPeakRPM);
	return mMaxTorque * Max(0.0f, 1.0f - 0.55f * t);
}

VehicleConstraint::VehicleConstraint(Body &inBody, const VehicleSettings &inSettings)
	: Constraint(EConstraintSubType::Vehicle), mBody(&inBody), mSettings(inSettings)
{
	mWheels.resize(mSettings.mWheels.size());
	for (size_t i = 0; i < mWheels.size(); ++i)
	{
		mWheels[i].mSettings = mSettings.mWheels[i];
		mWheels[i].mSuspensionLength = mSettings.mWheels[i].mSuspensionMaxLength;
	}
}

RMat44 VehicleConstraint::GetWheelBaseTransform() const
{
	// Der Shape-Ursprung, nicht der Massenschwerpunkt: so bleibt die Aufhaengung
	// an ihrem Platz, auch wenn der Konstrukteur den COM absenkt (§8.5).
	if (mBody == nullptr) return RMat44::sIdentity();
	return mBody->GetWorldTransform();
}

float VehicleConstraint::GetSpeedKmh() const
{
	if (mBody == nullptr) return 0.0f;
	Vec3 forward = mBody->GetRotation() * mSettings.mForward;
	return mBody->GetLinearVelocity().Dot(forward) * 3.6f;
}

float VehicleConstraint::TireForceFactor(float inSlip, float inPeakSlip, float inPeak, float inSlide) const
{
	// Schlanke Slip-Kurve: linear bis zum Maximum, danach linear auf den
	// Gleitwert ab. Die volle Magic Formula ist §8.7 gestrichen.
	float s = Abs(inSlip);
	float sign = inSlip >= 0.0f ? 1.0f : -1.0f;
	if (s <= inPeakSlip)
		return sign * inPeak * (s / Max(1.0e-4f, inPeakSlip));
	float t = Min(1.0f, (s - inPeakSlip) / Max(1.0e-4f, inPeakSlip * 3.0f));
	return sign * (inPeak + (inSlide - inPeak) * t);
}

void VehicleConstraint::UpdateSuspension(float inDeltaTime, PhysicsSystem &inSystem)
{
	if (mBody == nullptr) return;
	// A33: Radpositionen im SHAPE-Raum. Sonst verschiebt jeder COM-Versatz die
	// ganze Aufhaengung mit — gemessen: mit 0,35 m tieferem Schwerpunkt sass das
	// Fahrzeug schief und beschleunigte nicht mehr.
	RMat44 body_transform = GetWheelBaseTransform();

	for (Wheel &w : mWheels)
	{
		const WheelSettings &s = w.mSettings;
		Vec3 up = mBody->GetRotation() * (-s.mSuspensionDirection);
		Vec3 direction = mBody->GetRotation() * s.mSuspensionDirection;
		RVec3 origin = body_transform * s.mPosition;

		// §8.5: ShapeCast statt Raycast. Ein Raycast fällt in jede Bordsteinkante
		// und übersieht Hindernisse seitlich der Achse; das Rad hat eine Breite.
		Ref<Shape> probe = new SphereShape(s.mRadius);
		float max_distance = s.mSuspensionMaxLength;
		ClosestHitCollisionCollector<ShapeCastResult> collector;
		ShapeCastSettings cast_settings;
		cast_settings.mBackFaceMode = EBackFaceMode::IgnoreBackFaces;
		IgnoreSingleBodyFilter filter(mBody->GetID());
		inSystem.CastShape(probe.GetPtr(), Vec3::sOne(), RMat44::sTranslation(origin),
		                   direction * max_distance, cast_settings, collector,
		                   BroadPhaseLayerFilter(), ObjectLayerFilter(), filter);

		w.mHasContact = false;
		if (collector.HadHit())
		{
			float distance = collector.mHit.mFraction * max_distance;
			if (distance <= s.mSuspensionMaxLength)
			{
				w.mHasContact = true;
				w.mContactBody = collector.mHit.mBodyID2;
				w.mContactPosition = collector.mHit.mContactPointOn2;
				// Die Orientierung der Durchdringungsachse haengt davon ab, welches
				// Shape der Dispatch als erstes gefuehrt hat. Gemessen: hier kam
				// sie NACH UNTEN zurueck — die "Federkraft" drueckte das Fahrzeug
				// dadurch in den Boden statt es zu tragen (das Chassis lag auf der
				// Strasse, alle vier Federn auf Anschlag, 56 kN Federkraft ohne
				// jede Wirkung). Deshalb wird sie hier ausdruecklich gegen die
				// Cast-Richtung orientiert, statt sich auf ein Vorzeichen zu verlassen.
				Vec3 normal = collector.mHit.mPenetrationAxis.NormalizedOr(up);
				if (normal.Dot(direction) > 0.0f) normal = -normal;
				w.mContactNormal = normal;
				w.mSuspensionLength = Max(s.mSuspensionMinLength, distance);

				// Radrichtungen aus der Lenkung, auf die Kontaktebene projiziert.
				Quat steer = Quat::sRotation(mBody->GetRotation() * s.mSteeringAxis, w.mSteerAngle);
				Vec3 forward = steer * (mBody->GetRotation() * s.mWheelForward);
				Vec3 lateral = steer * (mBody->GetRotation() * s.mWheelRight);
				w.mContactLongitudinal = (forward - w.mContactNormal * forward.Dot(w.mContactNormal)).NormalizedOr(forward);
				w.mContactLateral = w.mContactNormal.Cross(w.mContactLongitudinal).NormalizedOr(lateral);
			}
		}
		if (!w.mHasContact)
		{
			// Rad hängt frei: Feder fährt aus, kein Reifenschlupf.
			w.mSuspensionLength = s.mSuspensionMaxLength;
			w.mLongitudinalSlip = 0.0f;
			w.mLateralSlip = 0.0f;
			w.mSuspensionForce = 0.0f;
		}
		w.mRotationAngle += w.mAngularVelocity * inDeltaTime;
	}
}

void VehicleConstraint::UpdateDrivetrain(float inDeltaTime)
{
	const TransmissionSettings &t = mSettings.mTransmission;

	// --- Schaltautomatik (§8.5 Getriebe)
	if (mShiftTimer > 0.0f) mShiftTimer = Max(0.0f, mShiftTimer - inDeltaTime);
	if (t.mAutoShift && mShiftTimer <= 0.0f && mCurrentGear > 0)
	{
		if (mEngineRPM > t.mShiftUpRPM && mCurrentGear < (int)t.mGearRatios.size())
		{
			++mCurrentGear;
			mShiftTimer = t.mShiftTime;
		}
		else if (mEngineRPM < t.mShiftDownRPM && mCurrentGear > 1)
		{
			--mCurrentGear;
			mShiftTimer = t.mShiftTime;
		}
	}
	// Rückwärts, wenn im Stand rückwärts gedrückt wird
	if (mInput.mForward < -0.1f && Abs(GetSpeedKmh()) < 3.0f) mCurrentGear = -1;
	else if (mInput.mForward > 0.1f && mCurrentGear < 0) mCurrentGear = 1;

	float gear_ratio = 0.0f;
	if (mCurrentGear > 0 && mCurrentGear <= (int)t.mGearRatios.size()) gear_ratio = t.mGearRatios[mCurrentGear - 1];
	else if (mCurrentGear < 0) gear_ratio = t.mReverseRatio;
	float total_ratio = gear_ratio * t.mDifferentialRatio;

	// --- Motordrehzahl aus den angetriebenen Rädern (Kupplung geschlossen)
	float driven_speed = 0.0f;
	uint driven_count = 0;
	for (const Wheel &w : mWheels)
		if (w.mSettings.mDriven) { driven_speed += w.mAngularVelocity; ++driven_count; }
	if (driven_count > 0) driven_speed /= (float)driven_count;

	if (Abs(total_ratio) > 1.0e-3f && mShiftTimer <= 0.0f)
		mEngineAngularVelocity = driven_speed * total_ratio;
	mEngineRPM = Clamp(Abs(mEngineAngularVelocity) * 60.0f / (2.0f * cPi),
	                   mSettings.mEngine.mMinRPM, mSettings.mEngine.mMaxRPM);

	// --- Antriebsmoment verteilen
	float throttle = Clamp(Abs(mInput.mForward), 0.0f, 1.0f);
	// Während des Schaltvorgangs ist die Zugkraft unterbrochen — genau das macht
	// den Unterschied zwischen "Auto" und "Rakete auf Rädern".
	if (mShiftTimer > 0.0f) throttle = 0.0f;
	// Zu steile Lage: der Antrieb greift nicht mehr (§8.5).
	Vec3 up = mBody->GetRotation() * mSettings.mUp;
	if (up.Dot(mSettings.mUp) < Cos(mSettings.mMaxPitchRollAngle)) throttle = 0.0f;

	float engine_torque = mSettings.mEngine.TorqueAt(mEngineRPM) * throttle;
	float wheel_torque = engine_torque * total_ratio;

	if (!mSettings.mDifferentials.empty())
	{
		for (const DifferentialSettings &d : mSettings.mDifferentials)
		{
			if (d.mLeftWheel < 0 || d.mRightWheel < 0) continue;
			if (d.mLeftWheel >= (int)mWheels.size() || d.mRightWheel >= (int)mWheels.size()) continue;
			Wheel &left = mWheels[d.mLeftWheel];
			Wheel &right = mWheels[d.mRightWheel];
			float axle_torque = wheel_torque * d.mEngineTorqueRatio;

			// Sperrdifferential: Ein offenes Differential schickt sein Moment
			// dorthin, wo der geringste Widerstand ist — steht ein Rad in der
			// Luft, dreht es durch und das andere bekommt nichts. Die
			// Sperrwirkung begrenzt dieses Verhältnis.
			float left_share = d.mLeftRightSplit;
			float right_share = 1.0f - d.mLeftRightSplit;
			if (left.mHasContact != right.mHasContact)
			{
				float limit = 1.0f / (1.0f + d.mLimitedSlipRatio);
				if (left.mHasContact) { left_share = 1.0f - limit; right_share = limit; }
				else { left_share = limit; right_share = 1.0f - limit; }
			}
			left.mAngularVelocity += axle_torque * left_share / Max(0.01f, left.mSettings.mInertia) * inDeltaTime;
			right.mAngularVelocity += axle_torque * right_share / Max(0.01f, right.mSettings.mInertia) * inDeltaTime;
		}
	}
	else
	{
		// Ohne Differential: gleichmäßig auf alle angetriebenen Räder.
		if (driven_count > 0)
			for (Wheel &w : mWheels)
				if (w.mSettings.mDriven)
					w.mAngularVelocity += wheel_torque / (float)driven_count / Max(0.01f, w.mSettings.mInertia) * inDeltaTime;
	}

	// --- Bremsen: nur MERKEN. Angewendet wird das Moment im Solver, in JEDEM
	// Substep. Vorher stand es hier und wurde einmal pro Tick auf die Raddrehzahl
	// gerechnet — der Laengs-Constraint zog das Rad im Substep sofort wieder hoch.
	// Gemessen: Das Fahrzeug wurde beim Bremsen aus 54 km/h erst SCHNELLER
	// (88 km/h), bevor es nach sieben Sekunden stand (A33).
	mBrakeTorque.resize(mWheels.size());
	for (size_t i = 0; i < mWheels.size(); ++i)
		mBrakeTorque[i] = mInput.mBrake * mWheels[i].mSettings.mMaxBrakeTorque
		                + mInput.mHandBrake * mWheels[i].mSettings.mMaxHandBrakeTorque;

	// --- Lenkung
	for (Wheel &w : mWheels)
		w.mSteerAngle = mInput.mSteer * w.mSettings.mMaxSteerAngle;
}

void VehicleConstraint::ApplyAntiRollBars()
{
	// §8.5 Anti-Roll-Bar: koppelt die Federwege einer Achse. Ohne sie kippt ein
	// hoher Aufbau in der Kurve deutlich stärker.
	mAntiRollTorque = 0.0f;
	if (mBody == nullptr) return;
	for (const AntiRollBar &bar : mSettings.mAntiRollBars)
	{
		if (bar.mLeftWheel < 0 || bar.mRightWheel < 0) continue;
		if (bar.mLeftWheel >= (int)mWheels.size() || bar.mRightWheel >= (int)mWheels.size()) continue;
		const Wheel &l = mWheels[bar.mLeftWheel];
		const Wheel &r = mWheels[bar.mRightWheel];
		if (!l.mHasContact || !r.mHasContact) continue;
		float difference = l.mSuspensionLength - r.mSuspensionLength;
		float force = difference * bar.mStiffness;
		mAntiRollTorque += Abs(force);
		Vec3 up = mBody->GetRotation() * mSettings.mUp;
		RMat44 transform = GetWheelBaseTransform();
		mBody->AddForce(up * -force, transform * l.mSettings.mPosition);
		mBody->AddForce(up * force, transform * r.mSettings.mPosition);
	}
}

void VehicleConstraint::PreSimulate(float inDeltaTime, PhysicsSystem &inSystem)
{
	if (mBody == nullptr || inDeltaTime <= 0.0f) return;
	mDeltaTime = inDeltaTime;
	for (Wheel &w : mWheels)
	{
		// Akkumulierte Reifen- und Federimpulse gelten je Substep. Sie hier
		// zuruecksetzen und nicht in ResetWarmStart: der Solver ruft das nicht
		// jeden Tick.
		w.mLongitudinalImpulse = 0.0f;
		w.mLateralImpulse = 0.0f;
	}
	UpdateSuspension(inDeltaTime, inSystem);
	UpdateDrivetrain(inDeltaTime);
	ApplyAntiRollBars();
	if (!mBody->IsActive()) inSystem.GetBodyManager().ActivateBody(mBody);
}

void VehicleConstraint::SetupVelocityConstraint(float inDeltaTime)
{
	mDeltaTime = inDeltaTime;
}

void VehicleConstraint::WarmStartVelocityConstraint(float inWarmStartImpulseRatio)
{
	// Weder Feder noch Reifen werden warm gestartet: Die Federkraft wird in
	// jedem Substep aus Federweg und Geschwindigkeit neu gerechnet (explizites
	// Feder-Daempfer-Element), die Reifenimpulse haengen am Schlupf, der sich
	// mit jedem Substep aendert.
	(void)inWarmStartImpulseRatio;
	for (Wheel &w : mWheels)
	{
		w.mLongitudinalImpulse = 0.0f;
		w.mLateralImpulse = 0.0f;
	}
}

bool VehicleConstraint::SolveVelocityConstraint(float inDeltaTime, bool inUseBias)
{
	if (mBody == nullptr || mBody->GetMotionProperties() == nullptr) return false;
	MotionProperties *mp = mBody->GetMotionProperties();
	RMat44 transform = mBody->GetCenterOfMassTransform();
	Vec3 com = ToVec3(mBody->GetPosition());
	bool applied = false;

	for (Wheel &w : mWheels)
	{
		if (!w.mHasContact) continue;
		const WheelSettings &s = w.mSettings;
		Vec3 contact = w.mContactPosition;
		Vec3 r = contact - com;

		// ---------------------------------------------------------- Federung
		// Explizites Feder-Daempfer-Element statt Soft-Constraint. Beides waere
		// vertretbar, aber gemessen hat die Constraint-Fassung nicht getragen:
		// Bei 1,6 Hz und 4 Substeps liegt der Massenanteil (SoftParams::mMassScale)
		// bei rund 5 % pro Iteration — die Feder baut ihre Kraft in einem Substep
		// nie auf, das Fahrzeug sackte auf den Anschlag durch und lag mit dem
		// Chassis auf der Strasse. Die Federrate dagegen ist eine ECHTE Kraft und
		// braucht keine Iteration:
		//     k = m_rad * omega^2        (statische Einfederung = g / omega^2)
		//     c = 2 * zeta * sqrt(k * m_rad)
		// Damit steht ein 1,5-t-Fahrzeug bei 1,6 Hz genau 9,7 cm eingefedert —
		// nachrechenbar statt getuned.
		if (!inUseBias) continue;

		float compression = s.mSuspensionMaxLength - w.mSuspensionLength;
		float wheel_mass = Max(1.0f, (mp->mInvMass > 0.0f ? 1.0f / mp->mInvMass : 1000.0f) / Max<float>(1.0f, (float)mWheels.size()));
		float omega = 2.0f * cPi * s.mSuspensionFrequency;
		float k = wheel_mass * omega * omega;
		float c_damp = 2.0f * s.mSuspensionDamping * Sqrt(k * wheel_mass);

		Vec3 point_velocity = mp->mLinearVelocity + mp->mAngularVelocity.Cross(r);
		float velocity_along_normal = point_velocity.Dot(w.mContactNormal);

		float force = k * compression - c_damp * velocity_along_normal;
		force = Max(0.0f, force);                       // die Feder kann nur DRUECKEN
		// Der Anschlag darf nicht unendlich hart werden: bei voller Kompression
		// begrenzt die Federrate selbst, hier zusaetzlich gegen Ausreisser.
		force = Min(force, k * (s.mSuspensionMaxLength - s.mSuspensionMinLength) * 4.0f);

		float impulse = force * inDeltaTime;
		w.mSuspensionImpulse = impulse;
		w.mSuspensionForce = force;
		if (impulse > 0.0f)
		{
			Vec3 p = w.mContactNormal * impulse;
			mp->mLinearVelocity += p * mp->mInvMass;
			mp->mAngularVelocity += mp->MultiplyWorldSpaceInverseInertiaByVector(mBody->GetRotation(), r.Cross(p));
			applied = true;
		}

		// ---------------------------------------------------------- Reifen
		// §8.5 sagt ausdruecklich: "Reifen als Constraints im selben Solver".
		// Genau so ist es hier gebaut — und NICHT als Kraft, die pro Iteration
		// aufaddiert wird. Der Unterschied ist entscheidend: Der Solver ruft
		// diese Funktion mehrfach pro Substep auf. Eine Kraft wuerde dabei
		// mehrfach integriert (gemessen: das Fahrzeug liess sich nicht bremsen,
		// lenkte nicht und zitterte im Stand). Ein Constraint mit AKKUMULIERTEM,
		// begrenztem Impuls konvergiert dagegen sauber, genau wie ein Kontakt.
		// A33: Bremsmoment IM Substep, vor der Reifenrechnung. Damit sieht der
		// Laengs-Constraint die bereits gebremste Raddrehzahl und uebersetzt sie
		// in Verzoegerung des Fahrzeugs.
		size_t wheel_index = (size_t)(&w - &mWheels[0]);
		if (wheel_index < mBrakeTorque.size() && mBrakeTorque[wheel_index] > 0.0f)
		{
			float delta = mBrakeTorque[wheel_index] / Max(0.01f, s.mInertia) * inDeltaTime;
			if (Abs(w.mAngularVelocity) <= delta) w.mAngularVelocity = 0.0f;
			else w.mAngularVelocity -= delta * (w.mAngularVelocity > 0.0f ? 1.0f : -1.0f);
		}

		point_velocity = mp->mLinearVelocity + mp->mAngularVelocity.Cross(r);
		float v_long = point_velocity.Dot(w.mContactLongitudinal);
		float v_lat = point_velocity.Dot(w.mContactLateral);
		float wheel_speed = w.mAngularVelocity * s.mRadius;

		// §8.5 RELAXATION LENGTH / Low-Speed-Blending. Slip Ratio ist bei v -> 0
		// singulaer. Der EDD nennt als Alternative das Sticking-Modell, "was in
		// TALOS elegant ist, weil §4 die Haftreibung schon hat" — genau das wird
		// hier gemacht: Unterhalb der Relaxationsgeschwindigkeit ist das Ziel
		// schlicht Haften (Relativgeschwindigkeit null), darueber greift die
		// Slip-Kurve. Der Uebergang ist stetig.
		float relax_speed = Max(0.5f, s.mRelaxationLength * 4.0f);
		float blend = Clamp(Abs(v_long) / relax_speed, 0.0f, 1.0f);

		float reference = Max(Abs(v_long), relax_speed);
		float target_long_slip = (wheel_speed - v_long) / reference;
		float target_lat_slip = -ATan2(v_lat, Max(Abs(v_long), relax_speed));
		w.mLongitudinalSlip = target_long_slip;
		w.mLateralSlip = target_lat_slip;

		float load = Max(0.0f, w.mSuspensionForce);
		float mu = s.mPeakFriction;
		float max_force = mu * load;
		float max_impulse = max_force * inDeltaTime;

		// Effektive Massen in den beiden Reifenrichtungen
		Vec3 r_long = r.Cross(w.mContactLongitudinal);
		float inv_mass_long = mp->mInvMass + r_long.Dot(mp->MultiplyWorldSpaceInverseInertiaByVector(mBody->GetRotation(), r_long));
		Vec3 r_lat = r.Cross(w.mContactLateral);
		float inv_mass_lat = mp->mInvMass + r_lat.Dot(mp->MultiplyWorldSpaceInverseInertiaByVector(mBody->GetRotation(), r_lat));
		if (inv_mass_long <= 0.0f || inv_mass_lat <= 0.0f) continue;

		// Zielgeschwindigkeiten: laengs die Rollbedingung (Radumfang), quer null.
		// Bei hoher Geschwindigkeit wird die Slip-Kurve dazugemischt: sie begrenzt
		// den Kraftbeiwert und laesst den Reifen jenseits des Maximums gleiten.
		float slip_scale_long = 1.0f;
		float slip_scale_lat = 1.0f;
		if (blend > 0.0f)
		{
			float fx_factor = Abs(TireForceFactor(target_long_slip, s.mPeakSlip, s.mPeakFriction, s.mSlideFriction));
			float fy_factor = Abs(TireForceFactor(target_lat_slip, s.mPeakSlipAngle, s.mPeakFriction, s.mSlideFriction));
			slip_scale_long = 1.0f - blend + blend * Clamp(fx_factor / Max(1.0e-4f, mu), 0.0f, 1.0f);
			slip_scale_lat  = 1.0f - blend + blend * Clamp(fy_factor / Max(1.0e-4f, mu), 0.0f, 1.0f);
		}

		float long_target = wheel_speed;
		float lambda_long = (long_target - v_long) / inv_mass_long;
		float lambda_lat = (0.0f - v_lat) / inv_mass_lat;

		float new_long = w.mLongitudinalImpulse + lambda_long;
		float new_lat = w.mLateralImpulse + lambda_lat;

		// §8.5 Friction-Circle: laengs und quer teilen sich EINE Haftgrenze.
		// Ein Reifen, der bereits voll bremst, kann nicht mehr lenken.
		float limit_long = max_impulse * slip_scale_long;
		float limit_lat = max_impulse * slip_scale_lat;
		new_long = Clamp(new_long, -limit_long, limit_long);
		new_lat = Clamp(new_lat, -limit_lat, limit_lat);
		float combined = Sqrt(new_long * new_long + new_lat * new_lat);
		if (combined > max_impulse && combined > 1.0e-9f)
		{
			float scale = max_impulse / combined;
			new_long *= scale;
			new_lat *= scale;
		}

		float delta_long = new_long - w.mLongitudinalImpulse;
		float delta_lat = new_lat - w.mLateralImpulse;
		w.mLongitudinalImpulse = new_long;
		w.mLateralImpulse = new_lat;

		Vec3 tire_impulse = w.mContactLongitudinal * delta_long + w.mContactLateral * delta_lat;
		if (tire_impulse.LengthSq() > 0.0f)
		{
			mp->mLinearVelocity += tire_impulse * mp->mInvMass;
			mp->mAngularVelocity += mp->MultiplyWorldSpaceInverseInertiaByVector(mBody->GetRotation(), r.Cross(tire_impulse));
			applied = true;
		}

		// Rueckwirkung auf das Rad: Der Laengsimpuls bremst oder beschleunigt die
		// Raddrehung. Genau derselbe Impuls, der aufs Chassis ging — sonst ist die
		// Energiebilanz falsch und ein durchdrehendes Rad dreht ewig weiter.
		w.mAngularVelocity -= delta_long * s.mRadius / Max(0.01f, s.mInertia);
	}
	(void)transform;
	return applied;
}

bool VehicleConstraint::SolvePositionConstraint(float inDeltaTime, float inBaumgarte)
{
	(void)inDeltaTime;
	(void)inBaumgarte;
	return false;
}

void VehicleConstraint::ResetWarmStart()
{
	for (Wheel &w : mWheels)
	{
		w.mSuspensionImpulse = 0.0f;
		w.mLongitudinalImpulse = 0.0f;
		w.mLateralImpulse = 0.0f;
	}
}

void VehicleConstraint::DrawConstraint(DebugRenderer *inRenderer) const
{
	if (inRenderer == nullptr || mBody == nullptr) return;
	RMat44 transform = mBody->GetCenterOfMassTransform();
	for (const Wheel &w : mWheels)
	{
		RVec3 origin = transform * w.mSettings.mPosition;
		Vec3 direction = mBody->GetRotation() * w.mSettings.mSuspensionDirection;
		RVec3 wheel_center = origin + RVec3(direction * w.mSuspensionLength);
		inRenderer->DrawLine(origin, wheel_center, w.mHasContact ? Color::sGreen() : Color::sRed());
		inRenderer->DrawWireSphere(wheel_center, w.mSettings.mRadius, Color::sYellow(), 1);
		if (w.mHasContact)
		{
			inRenderer->DrawArrow(ToRVec3(w.mContactPosition),
			                      ToRVec3(w.mContactPosition + w.mContactLongitudinal * (w.mLongitudinalImpulse * 0.01f)),
			                      Color::sCyan(), 0.05f);
			inRenderer->DrawArrow(ToRVec3(w.mContactPosition),
			                      ToRVec3(w.mContactPosition + w.mContactLateral * (w.mLateralImpulse * 0.01f)),
			                      Color::sMagenta(), 0.05f);
		}
	}
}

void VehicleConstraint::SaveState(StreamOut &inStream) const
{
	Constraint::SaveState(inStream);
	inStream.Write(mEngineRPM);
	inStream.Write(mEngineAngularVelocity);
	inStream.Write(mCurrentGear);
	inStream.Write(mShiftTimer);
	for (const Wheel &w : mWheels)
	{
		inStream.Write(w.mSuspensionLength);
		inStream.Write(w.mSteerAngle);
		inStream.Write(w.mAngularVelocity);
		inStream.Write(w.mLongitudinalSlip);
		inStream.Write(w.mLateralSlip);
		inStream.Write(w.mSuspensionImpulse);
	}
}

void VehicleConstraint::RestoreState(StreamIn &inStream)
{
	Constraint::RestoreState(inStream);
	inStream.Read(mEngineRPM);
	inStream.Read(mEngineAngularVelocity);
	inStream.Read(mCurrentGear);
	inStream.Read(mShiftTimer);
	for (Wheel &w : mWheels)
	{
		inStream.Read(w.mSuspensionLength);
		inStream.Read(w.mSteerAngle);
		inStream.Read(w.mAngularVelocity);
		inStream.Read(w.mLongitudinalSlip);
		inStream.Read(w.mLateralSlip);
		inStream.Read(w.mSuspensionImpulse);
	}
}

} // namespace Talos
