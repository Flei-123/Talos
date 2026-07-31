// Tal/Physics/Constraints/ConstraintParts.h — §10.1 Die Constraint-Part-Bibliothek
//
// "Die Constraint-Typen sind duenne Kompositionen ueber wiederverwendbaren Teilen.
//  Wer die Teile nicht sauber baut, schreibt zwoelfmal denselben Bug."
//
// Alle Teile arbeiten in der Soft-Constraint-Formulierung aus §2.4:
//     lambda = -K * massScale * (Jv + bias) - impulseScale * lambda_total
// Mit frequency = 0 faellt das exakt auf den harten Constraint zurueck
// (massScale = 1, impulseScale = 0, bias = 0).
#pragma once
#include "Constraint.h"

namespace Talos {

// ---------------------------------------------------------------- SpringPart §2.4
// Weiche Constraints nach Catto ("Soft Constraints — Reinventing the Spring").
struct SoftParams
{
	float mBiasRate = 0.0f, mMassScale = 1.0f, mImpulseScale = 0.0f;

	static SoftParams sHard() { return SoftParams(); }

	static SoftParams sCreate(float inHertz, float inZeta, float inH)
	{
		SoftParams p;
		if (inHertz <= 0.0f || inH <= 0.0f) return p;
		float omega = 2.0f * cPi * inHertz;
		float a1 = 2.0f * inZeta + inH * omega;
		float a2 = inH * omega * a1;
		float a3 = 1.0f / (1.0f + a2);
		p.mBiasRate = omega / a1;
		p.mMassScale = a2 * a3;
		p.mImpulseScale = a3;
		return p;
	}

	// §10.2 Distance: Feder wahlweise ueber Steifigkeit/Daempfung statt Frequenz/Zeta.
	// k = m * omega^2  ->  omega = sqrt(k/m),  c = 2*m*omega*zeta  ->  zeta = c/(2*m*omega)
	static SoftParams sFromSettings(const SpringSettings &inSpring, float inEffectiveMass, float inH)
	{
		if (!inSpring.IsActive()) return sHard();
		if (inSpring.HasStiffness())
		{
			float m = Max(inEffectiveMass, 1.0e-8f);
			float omega = Sqrt(inSpring.mStiffness / m);
			float zeta = inSpring.mDamping > 0.0f ? inSpring.mDamping / (2.0f * m * Max(omega, 1.0e-8f)) : 1.0f;
			return sCreate(omega / (2.0f * cPi), zeta, inH);
		}
		return sCreate(inSpring.mFrequency, inSpring.mDamping, inH);
	}
};

// ---------------------------------------------------------------- gemeinsame Helfer
namespace ConstraintPartHelpers {

TAL_INLINE bool IsDyn(const Body *b) { return b != nullptr && b->IsDynamic() && b->GetMotionProperties() != nullptr; }
TAL_INLINE float InvMass(const Body *b) { return IsDyn(b) ? b->GetMotionProperties()->mInvMass : 0.0f; }
TAL_INLINE Vec3 LinVel(const Body *b) { return b != nullptr && b->GetMotionProperties() != nullptr ? b->GetMotionProperties()->mLinearVelocity : Vec3::sZero(); }
TAL_INLINE Vec3 AngVel(const Body *b) { return b != nullptr && b->GetMotionProperties() != nullptr ? b->GetMotionProperties()->mAngularVelocity : Vec3::sZero(); }

TAL_INLINE Vec3 InvIMul(const Body *b, const Vec3 &v)
{
	return IsDyn(b) ? b->GetMotionProperties()->MultiplyWorldSpaceInverseInertiaByVector(b->GetRotation(), v) : Vec3::sZero();
}
TAL_INLINE Mat44 InvI(const Body *b)
{
	if (!IsDyn(b)) return Mat44::sZero();
	return b->GetMotionProperties()->GetInverseInertiaForRotation(Mat44::sRotation(b->GetRotation()));
}
TAL_INLINE void ApplyLinAng(Body *b, float inSign, const Vec3 &inLinear, const Vec3 &inAngular)
{
	if (!IsDyn(b)) return;
	MotionProperties *mp = b->GetMotionProperties();
	mp->mLinearVelocity += inLinear * inSign;
	mp->mAngularVelocity += inAngular * inSign;
	mp->ApplyDOFMask();
}

} // namespace ConstraintPartHelpers

// ---------------------------------------------------------------- AxisConstraintPart
// 1 DOF entlang einer WELT-Achse zwischen zwei Ankerpunkten (r1/r2 relativ zum COM).
// Mit Limits, Motor und Feder — die Grundlage von Slider, Distance, Hinge-Motor, SixDOF.
class AxisConstraintPart
{
public:
	void Deactivate() { mEffectiveMass = 0.0f; mTotalLambda = 0.0f; }
	bool IsActive() const { return mEffectiveMass != 0.0f; }

	// inR1/inR2: Ankerpunkte relativ zum jeweiligen Massenschwerpunkt (Weltraum-Richtung).
	void CalculateConstraintProperties(const Body *inB1, const Vec3 &inR1, const Body *inB2, const Vec3 &inR2,
	                                   const Vec3 &inWorldSpaceAxis, const SoftParams &inSoft = SoftParams::sHard(),
	                                   float inC = 0.0f)
	{
		using namespace ConstraintPartHelpers;
		mR1xAxis = inR1.Cross(inWorldSpaceAxis);
		mR2xAxis = inR2.Cross(inWorldSpaceAxis);
		mInvI1_R1xAxis = InvIMul(inB1, mR1xAxis);
		mInvI2_R2xAxis = InvIMul(inB2, mR2xAxis);
		float k = InvMass(inB1) + InvMass(inB2) + mInvI1_R1xAxis.Dot(mR1xAxis) + mInvI2_R2xAxis.Dot(mR2xAxis);
		mEffectiveMass = k > 0.0f ? 1.0f / k : 0.0f;
		mSoft = inSoft;
		mBias = inSoft.mBiasRate * inC;
		mAxis = inWorldSpaceAxis;
	}

	void WarmStart(Body *inB1, Body *inB2, float inRatio)
	{
		mTotalLambda *= inRatio;
		ApplyLambda(inB1, inB2, mTotalLambda);
	}

	// Gibt true zurueck, wenn ein Impuls angewandt wurde.
	bool SolveVelocityConstraint(Body *inB1, Body *inB2, float inMinLambda, float inMaxLambda, bool inUseBias = true)
	{
		using namespace ConstraintPartHelpers;
		if (mEffectiveMass == 0.0f) return false;
		float jv = (LinVel(inB2) - LinVel(inB1)).Dot(mAxis) + AngVel(inB2).Dot(mR2xAxis) - AngVel(inB1).Dot(mR1xAxis);
		float bias = inUseBias ? mBias : 0.0f;
		float mass_scale = inUseBias ? mSoft.mMassScale : 1.0f;
		float impulse_scale = inUseBias ? mSoft.mImpulseScale : 0.0f;
		float lambda = -mEffectiveMass * mass_scale * (jv + bias) - impulse_scale * mTotalLambda;
		float total = Clamp(mTotalLambda + lambda, inMinLambda, inMaxLambda);
		lambda = total - mTotalLambda;
		mTotalLambda = total;
		if (lambda == 0.0f) return false;
		ApplyLambda(inB1, inB2, lambda);
		return true;
	}

	// Motor mit Ziel-Geschwindigkeit: loest Jv = inTargetVelocity statt Jv = 0.
	bool SolveVelocityConstraintWithTargetVelocity(Body *inB1, Body *inB2, float inTargetVelocity,
	                                               float inMinLambda, float inMaxLambda)
	{
		using namespace ConstraintPartHelpers;
		if (mEffectiveMass == 0.0f) return false;
		float jv = (LinVel(inB2) - LinVel(inB1)).Dot(mAxis) + AngVel(inB2).Dot(mR2xAxis) - AngVel(inB1).Dot(mR1xAxis);
		float lambda = -mEffectiveMass * (jv - inTargetVelocity);
		float total = Clamp(mTotalLambda + lambda, inMinLambda, inMaxLambda);
		lambda = total - mTotalLambda;
		mTotalLambda = total;
		if (lambda == 0.0f) return false;
		ApplyLambda(inB1, inB2, lambda);
		return true;
	}

	// Harte Lagekorrektur (NGS) — beruehrt die Geschwindigkeiten nicht.
	bool SolvePositionConstraint(Body *inB1, Body *inB2, float inC, float inBaumgarte)
	{
		if (mEffectiveMass == 0.0f || inC == 0.0f) return false;
		float lambda = -mEffectiveMass * inBaumgarte * inC;
		ApplyPositionLambda(inB1, inB2, lambda);
		return true;
	}

	// Achse/Anker/Fehler pro Substep nachfuehren (die Koerper bewegen sich).
	void UpdateC(float inC) { mBias = mSoft.mBiasRate * inC; }
	void UpdateAxis(const Body *inB1, const Vec3 &inR1, const Body *inB2, const Vec3 &inR2, const Vec3 &inAxis)
	{
		using namespace ConstraintPartHelpers;
		mAxis = inAxis;
		mR1xAxis = inR1.Cross(inAxis); mR2xAxis = inR2.Cross(inAxis);
		mInvI1_R1xAxis = InvIMul(inB1, mR1xAxis); mInvI2_R2xAxis = InvIMul(inB2, mR2xAxis);
	}
	float GetTotalLambda() const { return mTotalLambda; }
	void  SetTotalLambda(float inV) { mTotalLambda = inV; }
	const Vec3 &GetAxis() const { return mAxis; }
	float GetEffectiveMass() const { return mEffectiveMass; }
	void  SaveState(StreamOut &s) const { s.Write(mTotalLambda); }
	void  RestoreState(StreamIn &s) { s.Read(mTotalLambda); }

private:
	void ApplyLambda(Body *b1, Body *b2, float inLambda)
	{
		using namespace ConstraintPartHelpers;
		Vec3 p = mAxis * inLambda;
		if (IsDyn(b1)) ApplyLinAng(b1, -1.0f, p * InvMass(b1), mInvI1_R1xAxis * inLambda);
		if (IsDyn(b2)) ApplyLinAng(b2, +1.0f, p * InvMass(b2), mInvI2_R2xAxis * inLambda);
	}
	void ApplyPositionLambda(Body *b1, Body *b2, float inLambda)
	{
		using namespace ConstraintPartHelpers;
		Vec3 p = mAxis * inLambda;
		if (IsDyn(b1))
		{
			b1->mPosition -= RVec3(p * InvMass(b1));
			b1->mRotation = b1->GetRotation().IntegrateAngularVelocity(-(mInvI1_R1xAxis * inLambda), 1.0f);
		}
		if (IsDyn(b2))
		{
			b2->mPosition += RVec3(p * InvMass(b2));
			b2->mRotation = b2->GetRotation().IntegrateAngularVelocity(mInvI2_R2xAxis * inLambda, 1.0f);
		}
	}

	Vec3  mAxis = Vec3::sAxisX();
	Vec3  mR1xAxis = Vec3::sZero(), mR2xAxis = Vec3::sZero();
	Vec3  mInvI1_R1xAxis = Vec3::sZero(), mInvI2_R2xAxis = Vec3::sZero();
	SoftParams mSoft;
	float mBias = 0.0f;
	float mEffectiveMass = 0.0f;
	float mTotalLambda = 0.0f;
};

// ---------------------------------------------------------------- AngleConstraintPart
// 1 Rotations-DOF um eine Welt-Achse (Hinge-Limit/-Motor, Twist, Gear).
class AngleConstraintPart
{
public:
	void Deactivate() { mEffectiveMass = 0.0f; mTotalLambda = 0.0f; }
	bool IsActive() const { return mEffectiveMass != 0.0f; }

	void CalculateConstraintProperties(const Body *inB1, const Body *inB2, const Vec3 &inWorldSpaceAxis,
	                                   const SoftParams &inSoft = SoftParams::sHard(), float inC = 0.0f)
	{
		using namespace ConstraintPartHelpers;
		mInvI1_Axis = InvIMul(inB1, inWorldSpaceAxis);
		mInvI2_Axis = InvIMul(inB2, inWorldSpaceAxis);
		float k = mInvI1_Axis.Dot(inWorldSpaceAxis) + mInvI2_Axis.Dot(inWorldSpaceAxis);
		mEffectiveMass = k > 0.0f ? 1.0f / k : 0.0f;
		mSoft = inSoft;
		mBias = inSoft.mBiasRate * inC;
		mAxis = inWorldSpaceAxis;
	}

	void WarmStart(Body *inB1, Body *inB2, float inRatio) { mTotalLambda *= inRatio; ApplyLambda(inB1, inB2, mTotalLambda); }

	bool SolveVelocityConstraint(Body *inB1, Body *inB2, float inMinLambda, float inMaxLambda, bool inUseBias = true)
	{
		using namespace ConstraintPartHelpers;
		if (mEffectiveMass == 0.0f) return false;
		float jv = (AngVel(inB2) - AngVel(inB1)).Dot(mAxis);
		float bias = inUseBias ? mBias : 0.0f;
		float mass_scale = inUseBias ? mSoft.mMassScale : 1.0f;
		float impulse_scale = inUseBias ? mSoft.mImpulseScale : 0.0f;
		float lambda = -mEffectiveMass * mass_scale * (jv + bias) - impulse_scale * mTotalLambda;
		float total = Clamp(mTotalLambda + lambda, inMinLambda, inMaxLambda);
		lambda = total - mTotalLambda;
		mTotalLambda = total;
		if (lambda == 0.0f) return false;
		ApplyLambda(inB1, inB2, lambda);
		return true;
	}

	bool SolveVelocityConstraintWithTargetVelocity(Body *inB1, Body *inB2, float inTargetVelocity,
	                                               float inMinLambda, float inMaxLambda)
	{
		using namespace ConstraintPartHelpers;
		if (mEffectiveMass == 0.0f) return false;
		float jv = (AngVel(inB2) - AngVel(inB1)).Dot(mAxis);
		float lambda = -mEffectiveMass * (jv - inTargetVelocity);
		float total = Clamp(mTotalLambda + lambda, inMinLambda, inMaxLambda);
		lambda = total - mTotalLambda;
		mTotalLambda = total;
		if (lambda == 0.0f) return false;
		ApplyLambda(inB1, inB2, lambda);
		return true;
	}

	bool SolvePositionConstraint(Body *inB1, Body *inB2, float inC, float inBaumgarte)
	{
		using namespace ConstraintPartHelpers;
		if (mEffectiveMass == 0.0f || inC == 0.0f) return false;
		float lambda = -mEffectiveMass * inBaumgarte * inC;
		if (IsDyn(inB1)) inB1->mRotation = inB1->GetRotation().IntegrateAngularVelocity(-(mInvI1_Axis * lambda), 1.0f);
		if (IsDyn(inB2)) inB2->mRotation = inB2->GetRotation().IntegrateAngularVelocity(mInvI2_Axis * lambda, 1.0f);
		return true;
	}

	void  UpdateC(float inC) { mBias = mSoft.mBiasRate * inC; }
	void  UpdateAxis(const Body *inB1, const Body *inB2, const Vec3 &inAxis)
	{
		using namespace ConstraintPartHelpers;
		mAxis = inAxis; mInvI1_Axis = InvIMul(inB1, inAxis); mInvI2_Axis = InvIMul(inB2, inAxis);
	}
	float GetTotalLambda() const { return mTotalLambda; }
	void  SetTotalLambda(float inV) { mTotalLambda = inV; }
	float GetEffectiveMass() const { return mEffectiveMass; }
	void  SaveState(StreamOut &s) const { s.Write(mTotalLambda); }
	void  RestoreState(StreamIn &s) { s.Read(mTotalLambda); }

private:
	void ApplyLambda(Body *b1, Body *b2, float inLambda)
	{
		using namespace ConstraintPartHelpers;
		if (IsDyn(b1)) ApplyLinAng(b1, -1.0f, Vec3::sZero(), mInvI1_Axis * inLambda);
		if (IsDyn(b2)) ApplyLinAng(b2, +1.0f, Vec3::sZero(), mInvI2_Axis * inLambda);
	}
	Vec3  mAxis = Vec3::sAxisX();
	Vec3  mInvI1_Axis = Vec3::sZero(), mInvI2_Axis = Vec3::sZero();
	SoftParams mSoft;
	float mBias = 0.0f;
	float mEffectiveMass = 0.0f;
	float mTotalLambda = 0.0f;
};

// ---------------------------------------------------------------- PointConstraintPart
// 3 translatorische DOF (Kugelgelenk). 3x3-Effektivmasse, exakt geloest.
class PointConstraintPart
{
public:
	void Deactivate() { mActive = false; mTotalLambda = Vec3::sZero(); }
	bool IsActive() const { return mActive; }

	void CalculateConstraintProperties(const Body *inB1, const Vec3 &inR1, const Body *inB2, const Vec3 &inR2)
	{
		using namespace ConstraintPartHelpers;
		mR1 = inR1; mR2 = inR2;
		mInvI1 = InvI(inB1); mInvI2 = InvI(inB2);
		float sum_inv_m = InvMass(inB1) + InvMass(inB2);
		// K = (m1^-1 + m2^-1) * I  -  r1x * I1^-1 * r1x  -  r2x * I2^-1 * r2x
		Mat44 r1x = Mat44::sCrossProduct(inR1), r2x = Mat44::sCrossProduct(inR2);
		Mat44 k = Mat44::sScale(Vec3::sReplicate(sum_inv_m));
		k = k - r1x * mInvI1 * r1x - r2x * mInvI2 * r2x;
		k.mCol[3] = Vec4(0, 0, 0, 1);
		mEffectiveMass = k.Inversed3x3();
		float trace = mEffectiveMass.mCol[0].x + mEffectiveMass.mCol[1].y + mEffectiveMass.mCol[2].z;
		mActive = IsFinite(trace) && (sum_inv_m > 0.0f || Abs(trace) > 0.0f);
	}

	void WarmStart(Body *inB1, Body *inB2, float inRatio) { mTotalLambda *= inRatio; ApplyLambda(inB1, inB2, mTotalLambda); }

	// inC = aktueller Lagefehler. Mit weichem Bias (§2.4) zieht das Gelenk schon
	// WAEHREND der Substeps in die Sollage zurueck — ohne den Bias muss der
	// separate NGS-Pass am Ende alles allein richten, und eine lange Kette
	// konvergiert dann nicht (gemessen: 40-Glied-Kette sackte 24 m durch).
	bool SolveVelocityConstraint(Body *inB1, Body *inB2, const Vec3 &inC = Vec3::sZero(),
	                             const SoftParams &inSoft = SoftParams::sHard(), bool inUseBias = false)
	{
		using namespace ConstraintPartHelpers;
		if (!mActive) return false;
		// Anker aus der AKTUELLEN Lage — die Koerper drehen sich zwischen den Substeps.
		Vec3 jv = (LinVel(inB2) + AngVel(inB2).Cross(mR2)) - (LinVel(inB1) + AngVel(inB1).Cross(mR1));
		Vec3 bias = inUseBias ? inC * inSoft.mBiasRate : Vec3::sZero();
		float mass_scale = inUseBias ? inSoft.mMassScale : 1.0f;
		float impulse_scale = inUseBias ? inSoft.mImpulseScale : 0.0f;
		Vec3 lambda = mEffectiveMass.Multiply3x3((jv + bias) * -mass_scale) - mTotalLambda * impulse_scale;
		mTotalLambda += lambda;
		if (lambda == Vec3::sZero()) return false;
		ApplyLambda(inB1, inB2, lambda);
		return true;
	}
	// Anker und effektive Masse gehoeren ZUSAMMEN. Frueher wurden zwischen den
	// Substeps nur mR1/mR2 nachgezogen, mEffectiveMass aber blieb der Wert aus
	// SetupVelocityConstraint (einmal pro Tick). Der Impuls wurde also mit den
	// NEUEN Hebelarmen aufgebracht und mit der ALTEN Massenmatrix skaliert —
	// bei kraeftigen Drehungen zwischen den Substeps ist der Verstaerkungsfaktor
	// dieses Schrittes > 1 und das Gelenk divergiert (vom Fuzzing gefunden, A22).
	// inRecalcMass = false stellt das alte Verhalten fuer Messungen wieder her.
	void UpdateAnchors(const Body *inB1, const Vec3 &inR1, const Body *inB2, const Vec3 &inR2, bool inRecalcMass = true)
	{
		if (inRecalcMass) CalculateConstraintProperties(inB1, inR1, inB2, inR2);
		else { mR1 = inR1; mR2 = inR2; }
	}

	bool SolvePositionConstraint(Body *inB1, Body *inB2, const Vec3 &inC, float inBaumgarte)
	{
		using namespace ConstraintPartHelpers;
		if (!mActive || inC == Vec3::sZero()) return false;
		Vec3 lambda = mEffectiveMass.Multiply3x3(inC * -inBaumgarte);
		if (IsDyn(inB1))
		{
			inB1->mPosition -= RVec3(lambda * InvMass(inB1));
			inB1->mRotation = inB1->GetRotation().IntegrateAngularVelocity(-mInvI1.Multiply3x3(mR1.Cross(lambda)), 1.0f);
		}
		if (IsDyn(inB2))
		{
			inB2->mPosition += RVec3(lambda * InvMass(inB2));
			inB2->mRotation = inB2->GetRotation().IntegrateAngularVelocity(mInvI2.Multiply3x3(mR2.Cross(lambda)), 1.0f);
		}
		return true;
	}

	const Vec3 &GetTotalLambda() const { return mTotalLambda; }
	void SaveState(StreamOut &s) const { s.Write(mTotalLambda); }
	void RestoreState(StreamIn &s) { s.Read(mTotalLambda); }

private:
	void ApplyLambda(Body *b1, Body *b2, const Vec3 &inLambda)
	{
		using namespace ConstraintPartHelpers;
		if (IsDyn(b1)) ApplyLinAng(b1, -1.0f, inLambda * InvMass(b1), mInvI1.Multiply3x3(mR1.Cross(inLambda)));
		if (IsDyn(b2)) ApplyLinAng(b2, +1.0f, inLambda * InvMass(b2), mInvI2.Multiply3x3(mR2.Cross(inLambda)));
	}
	Vec3  mR1 = Vec3::sZero(), mR2 = Vec3::sZero();
	Mat44 mInvI1 = Mat44::sZero(), mInvI2 = Mat44::sZero();
	Mat44 mEffectiveMass = Mat44::sZero();
	Vec3  mTotalLambda = Vec3::sZero();
	bool  mActive = false;
};

// ---------------------------------------------------------------- RotationEulerConstraintPart
// Volle Rotationsfixierung (Fixed-Joint). Fehler ueber die Quaternion-Differenz.
class RotationEulerConstraintPart
{
public:
	void Deactivate() { mActive = false; mTotalLambda = Vec3::sZero(); }
	bool IsActive() const { return mActive; }

	// Fehlerwinkel als Rotationsvektor: q_err = q2 * q_ref^-1 * q1^-1  (klein -> 2*imag)
	static Vec3 sGetRotationError(const Quat &inQ1, const Quat &inQ2, const Quat &inConstraintToBody1,
	                              const Quat &inConstraintToBody2)
	{
		Quat target = inQ1 * inConstraintToBody1 * inConstraintToBody2.Conjugated();
		Quat diff = inQ2 * target.Conjugated();
		if (diff.w < 0.0f) diff = diff * -1.0f;           // kuerzester Weg
		return Vec3(diff.x, diff.y, diff.z) * 2.0f;
	}

	void CalculateConstraintProperties(const Body *inB1, const Body *inB2)
	{
		using namespace ConstraintPartHelpers;
		mInvI1 = InvI(inB1); mInvI2 = InvI(inB2);
		Mat44 k = mInvI1 + mInvI2;
		k.mCol[3] = Vec4(0, 0, 0, 1);
		float trace = k.mCol[0].x + k.mCol[1].y + k.mCol[2].z;
		mActive = trace > 0.0f;
		mEffectiveMass = mActive ? k.Inversed3x3() : Mat44::sZero();
	}

	void WarmStart(Body *inB1, Body *inB2, float inRatio) { mTotalLambda *= inRatio; ApplyLambda(inB1, inB2, mTotalLambda); }

	bool SolveVelocityConstraint(Body *inB1, Body *inB2, const Vec3 &inC = Vec3::sZero(),
	                             const SoftParams &inSoft = SoftParams::sHard(), bool inUseBias = false)
	{
		using namespace ConstraintPartHelpers;
		if (!mActive) return false;
		Vec3 jv = AngVel(inB2) - AngVel(inB1);
		Vec3 bias = inUseBias ? inC * inSoft.mBiasRate : Vec3::sZero();
		float mass_scale = inUseBias ? inSoft.mMassScale : 1.0f;
		float impulse_scale = inUseBias ? inSoft.mImpulseScale : 0.0f;
		Vec3 lambda = mEffectiveMass.Multiply3x3((jv + bias) * -mass_scale) - mTotalLambda * impulse_scale;
		mTotalLambda += lambda;
		if (lambda == Vec3::sZero()) return false;
		ApplyLambda(inB1, inB2, lambda);
		return true;
	}

	bool SolvePositionConstraint(Body *inB1, Body *inB2, const Vec3 &inC, float inBaumgarte)
	{
		using namespace ConstraintPartHelpers;
		if (!mActive || inC == Vec3::sZero()) return false;
		Vec3 lambda = mEffectiveMass.Multiply3x3(inC * -inBaumgarte);
		if (IsDyn(inB1)) inB1->mRotation = inB1->GetRotation().IntegrateAngularVelocity(-mInvI1.Multiply3x3(lambda), 1.0f);
		if (IsDyn(inB2)) inB2->mRotation = inB2->GetRotation().IntegrateAngularVelocity(mInvI2.Multiply3x3(lambda), 1.0f);
		return true;
	}

	const Vec3 &GetTotalLambda() const { return mTotalLambda; }
	void SaveState(StreamOut &s) const { s.Write(mTotalLambda); }
	void RestoreState(StreamIn &s) { s.Read(mTotalLambda); }

private:
	void ApplyLambda(Body *b1, Body *b2, const Vec3 &inLambda)
	{
		using namespace ConstraintPartHelpers;
		if (IsDyn(b1)) ApplyLinAng(b1, -1.0f, Vec3::sZero(), mInvI1.Multiply3x3(inLambda));
		if (IsDyn(b2)) ApplyLinAng(b2, +1.0f, Vec3::sZero(), mInvI2.Multiply3x3(inLambda));
	}
	Mat44 mInvI1 = Mat44::sZero(), mInvI2 = Mat44::sZero();
	Mat44 mEffectiveMass = Mat44::sZero();
	Vec3  mTotalLambda = Vec3::sZero();
	bool  mActive = false;
};

// ---------------------------------------------------------------- HingeRotationConstraintPart
// Sperrt 2 von 3 Rotations-DOF: die Hinge-Achsen beider Koerper muessen parallel bleiben.
class HingeRotationConstraintPart
{
public:
	void Deactivate() { mActive = false; mTotalLambda = Vec3::sZero(); }
	bool IsActive() const { return mActive; }

	void CalculateConstraintProperties(const Body *inB1, const Vec3 &inWorldAxis1, const Body *inB2, const Vec3 &inWorldAxis2)
	{
		using namespace ConstraintPartHelpers;
		// Zwei zur Achse senkrechte Richtungen sperren.
		inWorldAxis1.GetNormalizedPerpendiculars(mA, mB);
		mAxis1 = inWorldAxis1; mAxis2 = inWorldAxis2;
		mInvI1 = InvI(inB1); mInvI2 = InvI(inB2);
		// 2x2-Effektivmasse ueber die beiden Sperrachsen
		Vec3 ia_a = (mInvI1 + mInvI2).Multiply3x3(mA);
		Vec3 ia_b = (mInvI1 + mInvI2).Multiply3x3(mB);
		float k00 = mA.Dot(ia_a), k01 = mA.Dot(ia_b), k11 = mB.Dot(ia_b);
		float det = k00 * k11 - k01 * k01;
		mActive = Abs(det) > 1.0e-20f;
		if (mActive)
		{
			float inv_det = 1.0f / det;
			mK00 = k11 * inv_det; mK01 = -k01 * inv_det; mK11 = k00 * inv_det;
		}
	}

	void WarmStart(Body *inB1, Body *inB2, float inRatio) { mTotalLambda *= inRatio; ApplyLambda(inB1, inB2, mTotalLambda); }

	bool SolveVelocityConstraint(Body *inB1, Body *inB2, const SoftParams &inSoft = SoftParams::sHard(), bool inUseBias = false)
	{
		using namespace ConstraintPartHelpers;
		if (!mActive) return false;
		Vec3 w = AngVel(inB2) - AngVel(inB1);
		Vec3 err = inUseBias ? mAxis1.Cross(mAxis2) * inSoft.mBiasRate : Vec3::sZero();
		float mass_scale = inUseBias ? inSoft.mMassScale : 1.0f;
		float impulse_scale = inUseBias ? inSoft.mImpulseScale : 0.0f;
		float jv0 = (w + err).Dot(mA), jv1 = (w + err).Dot(mB);
		float lt0 = mTotalLambda.Dot(mA), lt1 = mTotalLambda.Dot(mB);
		float l0 = -mass_scale * (mK00 * jv0 + mK01 * jv1) - impulse_scale * lt0;
		float l1 = -mass_scale * (mK01 * jv0 + mK11 * jv1) - impulse_scale * lt1;
		Vec3 lambda = mA * l0 + mB * l1;
		mTotalLambda += lambda;
		if (lambda == Vec3::sZero()) return false;
		ApplyLambda(inB1, inB2, lambda);
		return true;
	}

	// inC: Fehler = Achse1 x Achse2 (zeigt in die Korrekturrichtung)
	bool SolvePositionConstraint(Body *inB1, Body *inB2, float inBaumgarte)
	{
		using namespace ConstraintPartHelpers;
		if (!mActive) return false;
		Vec3 err = mAxis1.Cross(mAxis2);
		float c0 = err.Dot(mA), c1 = err.Dot(mB);
		if (c0 == 0.0f && c1 == 0.0f) return false;
		float l0 = -inBaumgarte * (mK00 * c0 + mK01 * c1);
		float l1 = -inBaumgarte * (mK01 * c0 + mK11 * c1);
		Vec3 lambda = mA * l0 + mB * l1;
		if (IsDyn(inB1)) inB1->mRotation = inB1->GetRotation().IntegrateAngularVelocity(-mInvI1.Multiply3x3(lambda), 1.0f);
		if (IsDyn(inB2)) inB2->mRotation = inB2->GetRotation().IntegrateAngularVelocity(mInvI2.Multiply3x3(lambda), 1.0f);
		return true;
	}

	void UpdateAxes(const Vec3 &inAxis1, const Vec3 &inAxis2) { mAxis1 = inAxis1; mAxis2 = inAxis2; }
	const Vec3 &GetTotalLambda() const { return mTotalLambda; }
	void SaveState(StreamOut &s) const { s.Write(mTotalLambda); }
	void RestoreState(StreamIn &s) { s.Read(mTotalLambda); }

private:
	void ApplyLambda(Body *b1, Body *b2, const Vec3 &inLambda)
	{
		using namespace ConstraintPartHelpers;
		if (IsDyn(b1)) ApplyLinAng(b1, -1.0f, Vec3::sZero(), mInvI1.Multiply3x3(inLambda));
		if (IsDyn(b2)) ApplyLinAng(b2, +1.0f, Vec3::sZero(), mInvI2.Multiply3x3(inLambda));
	}
	Vec3  mA = Vec3::sAxisX(), mB = Vec3::sAxisZ();
	Vec3  mAxis1 = Vec3::sAxisY(), mAxis2 = Vec3::sAxisY();
	Mat44 mInvI1 = Mat44::sZero(), mInvI2 = Mat44::sZero();
	float mK00 = 0.0f, mK01 = 0.0f, mK11 = 0.0f;
	Vec3  mTotalLambda = Vec3::sZero();
	bool  mActive = false;
};

// ---------------------------------------------------------------- DualAxisConstraintPart
// 2 translatorische DOF gleichzeitig (Slider-Querrichtung).
class DualAxisConstraintPart
{
public:
	void Deactivate() { mActive = false; mTotalLambda1 = mTotalLambda2 = 0.0f; }
	bool IsActive() const { return mActive; }

	void CalculateConstraintProperties(const Body *inB1, const Vec3 &inR1, const Body *inB2, const Vec3 &inR2,
	                                   const Vec3 &inN1, const Vec3 &inN2,
	                                   const SoftParams &inSoft = SoftParams::sHard(), float inC1 = 0.0f, float inC2 = 0.0f)
	{
		mPart1.CalculateConstraintProperties(inB1, inR1, inB2, inR2, inN1, inSoft, inC1);
		mPart2.CalculateConstraintProperties(inB1, inR1, inB2, inR2, inN2, inSoft, inC2);
		mActive = mPart1.IsActive() || mPart2.IsActive();
	}
	void WarmStart(Body *inB1, Body *inB2, float inRatio) { mPart1.WarmStart(inB1, inB2, inRatio); mPart2.WarmStart(inB1, inB2, inRatio); }
	bool SolveVelocityConstraint(Body *inB1, Body *inB2, bool inUseBias = false)
	{
		bool a = mPart1.SolveVelocityConstraint(inB1, inB2, -cFloatMax, cFloatMax, inUseBias);
		bool b = mPart2.SolveVelocityConstraint(inB1, inB2, -cFloatMax, cFloatMax, inUseBias);
		return a || b;
	}
	bool SolvePositionConstraint(Body *inB1, Body *inB2, float inC1, float inC2, float inBaumgarte)
	{
		bool a = mPart1.SolvePositionConstraint(inB1, inB2, inC1, inBaumgarte);
		bool b = mPart2.SolvePositionConstraint(inB1, inB2, inC2, inBaumgarte);
		return a || b;
	}
	struct Vec2Lambda { float mX, mY; };
	Vec2Lambda GetTotalLambda() const { return { mPart1.GetTotalLambda(), mPart2.GetTotalLambda() }; }
	void SaveState(StreamOut &s) const { mPart1.SaveState(s); mPart2.SaveState(s); }
	void RestoreState(StreamIn &s) { mPart1.RestoreState(s); mPart2.RestoreState(s); }
private:
	AxisConstraintPart mPart1, mPart2;
	float mTotalLambda1 = 0.0f, mTotalLambda2 = 0.0f;
	bool  mActive = false;
};

// ---------------------------------------------------------------- IndependentAxisConstraintPart
// Achse ohne Kopplung an einen Ankerpunkt: J = [-n1, -r1xn1, n2, r2xn2] mit
// unabhaengigen Achsen pro Koerper. Basis fuer Pulley und RackAndPinion.
class IndependentAxisConstraintPart
{
public:
	void Deactivate() { mEffectiveMass = 0.0f; mTotalLambda = 0.0f; }
	bool IsActive() const { return mEffectiveMass != 0.0f; }

	void CalculateConstraintProperties(const Body *inB1, const Vec3 &inR1, const Vec3 &inN1,
	                                   const Body *inB2, const Vec3 &inR2, const Vec3 &inN2, float inRatio)
	{
		using namespace ConstraintPartHelpers;
		mN1 = inN1; mN2 = inN2 * inRatio;
		mR1xN1 = inR1.Cross(mN1);
		mR2xN2 = inR2.Cross(mN2);
		mInvI1_R1xN1 = InvIMul(inB1, mR1xN1);
		mInvI2_R2xN2 = InvIMul(inB2, mR2xN2);
		float k = InvMass(inB1) * mN1.LengthSq() + InvMass(inB2) * mN2.LengthSq()
		        + mInvI1_R1xN1.Dot(mR1xN1) + mInvI2_R2xN2.Dot(mR2xN2);
		mEffectiveMass = k > 0.0f ? 1.0f / k : 0.0f;
	}
	void WarmStart(Body *inB1, Body *inB2, float inRatio) { mTotalLambda *= inRatio; ApplyLambda(inB1, inB2, mTotalLambda); }
	bool SolveVelocityConstraint(Body *inB1, Body *inB2, float inMin, float inMax)
	{
		using namespace ConstraintPartHelpers;
		if (mEffectiveMass == 0.0f) return false;
		float jv = -LinVel(inB1).Dot(mN1) - AngVel(inB1).Dot(mR1xN1) + LinVel(inB2).Dot(mN2) + AngVel(inB2).Dot(mR2xN2);
		float lambda = -mEffectiveMass * jv;
		float total = Clamp(mTotalLambda + lambda, inMin, inMax);
		lambda = total - mTotalLambda;
		mTotalLambda = total;
		if (lambda == 0.0f) return false;
		ApplyLambda(inB1, inB2, lambda);
		return true;
	}
	bool SolvePositionConstraint(Body *inB1, Body *inB2, float inC, float inBaumgarte)
	{
		using namespace ConstraintPartHelpers;
		if (mEffectiveMass == 0.0f || inC == 0.0f) return false;
		float lambda = -mEffectiveMass * inBaumgarte * inC;
		if (IsDyn(inB1))
		{
			inB1->mPosition -= RVec3(mN1 * (lambda * InvMass(inB1)));
			inB1->mRotation = inB1->GetRotation().IntegrateAngularVelocity(-(mInvI1_R1xN1 * lambda), 1.0f);
		}
		if (IsDyn(inB2))
		{
			inB2->mPosition += RVec3(mN2 * (lambda * InvMass(inB2)));
			inB2->mRotation = inB2->GetRotation().IntegrateAngularVelocity(mInvI2_R2xN2 * lambda, 1.0f);
		}
		return true;
	}
	float GetTotalLambda() const { return mTotalLambda; }
	void SaveState(StreamOut &s) const { s.Write(mTotalLambda); }
	void RestoreState(StreamIn &s) { s.Read(mTotalLambda); }

private:
	void ApplyLambda(Body *b1, Body *b2, float inLambda)
	{
		using namespace ConstraintPartHelpers;
		if (IsDyn(b1)) ApplyLinAng(b1, -1.0f, mN1 * (inLambda * InvMass(b1)), mInvI1_R1xN1 * inLambda);
		if (IsDyn(b2)) ApplyLinAng(b2, +1.0f, mN2 * (inLambda * InvMass(b2)), mInvI2_R2xN2 * inLambda);
	}
	Vec3  mN1 = Vec3::sAxisX(), mN2 = Vec3::sAxisX();
	Vec3  mR1xN1 = Vec3::sZero(), mR2xN2 = Vec3::sZero();
	Vec3  mInvI1_R1xN1 = Vec3::sZero(), mInvI2_R2xN2 = Vec3::sZero();
	float mEffectiveMass = 0.0f;
	float mTotalLambda = 0.0f;
};

// ---------------------------------------------------------------- GenericJacobianPart
// Ein DOF mit FREI vorgegebener Jacobi-Zeile J = [l1, a1, l2, a2]:
//   Jv = l1.v1 + a1.w1 + l2.v2 + a2.w2
// Damit lassen sich Kopplungen ausdruecken, die nicht auf einen Ankerpunkt passen
// (RackAndPinion koppelt eine DREHUNG von Koerper 1 mit einer VERSCHIEBUNG von Koerper 2).
class GenericJacobianPart
{
public:
	void Deactivate() { mEffectiveMass = 0.0f; mTotalLambda = 0.0f; }
	bool IsActive() const { return mEffectiveMass != 0.0f; }

	void CalculateConstraintProperties(const Body *inB1, const Vec3 &inL1, const Vec3 &inA1,
	                                   const Body *inB2, const Vec3 &inL2, const Vec3 &inA2)
	{
		using namespace ConstraintPartHelpers;
		mL1 = inL1; mA1 = inA1; mL2 = inL2; mA2 = inA2;
		mInvI1_A1 = InvIMul(inB1, inA1);
		mInvI2_A2 = InvIMul(inB2, inA2);
		float k = InvMass(inB1) * inL1.LengthSq() + InvMass(inB2) * inL2.LengthSq()
		        + mInvI1_A1.Dot(inA1) + mInvI2_A2.Dot(inA2);
		mEffectiveMass = k > 0.0f ? 1.0f / k : 0.0f;
	}
	void WarmStart(Body *inB1, Body *inB2, float inRatio) { mTotalLambda *= inRatio; ApplyLambda(inB1, inB2, mTotalLambda); }
	bool SolveVelocityConstraint(Body *inB1, Body *inB2, float inMin, float inMax)
	{
		using namespace ConstraintPartHelpers;
		if (mEffectiveMass == 0.0f) return false;
		float jv = LinVel(inB1).Dot(mL1) + AngVel(inB1).Dot(mA1) + LinVel(inB2).Dot(mL2) + AngVel(inB2).Dot(mA2);
		float lambda = -mEffectiveMass * jv;
		float total = Clamp(mTotalLambda + lambda, inMin, inMax);
		lambda = total - mTotalLambda;
		mTotalLambda = total;
		if (lambda == 0.0f) return false;
		ApplyLambda(inB1, inB2, lambda);
		return true;
	}
	float GetTotalLambda() const { return mTotalLambda; }
	void SaveState(StreamOut &s) const { s.Write(mTotalLambda); }
	void RestoreState(StreamIn &s) { s.Read(mTotalLambda); }

private:
	void ApplyLambda(Body *b1, Body *b2, float inLambda)
	{
		using namespace ConstraintPartHelpers;
		if (IsDyn(b1)) ApplyLinAng(b1, +1.0f, mL1 * (inLambda * InvMass(b1)), mInvI1_A1 * inLambda);
		if (IsDyn(b2)) ApplyLinAng(b2, +1.0f, mL2 * (inLambda * InvMass(b2)), mInvI2_A2 * inLambda);
	}
	Vec3 mL1 = Vec3::sZero(), mA1 = Vec3::sZero(), mL2 = Vec3::sZero(), mA2 = Vec3::sZero();
	Vec3 mInvI1_A1 = Vec3::sZero(), mInvI2_A2 = Vec3::sZero();
	float mEffectiveMass = 0.0f;
	float mTotalLambda = 0.0f;
};

// ---------------------------------------------------------------- GearConstraintPart
// Koppelt zwei Rotationen ueber ein Uebersetzungsverhaeltnis: w1*a1 = -ratio * w2*a2
class GearConstraintPart
{
public:
	void Deactivate() { mEffectiveMass = 0.0f; mTotalLambda = 0.0f; }
	bool IsActive() const { return mEffectiveMass != 0.0f; }

	void CalculateConstraintProperties(const Body *inB1, const Vec3 &inAxis1, const Body *inB2, const Vec3 &inAxis2, float inRatio)
	{
		using namespace ConstraintPartHelpers;
		mAxis1 = inAxis1; mAxis2 = inAxis2 * inRatio;
		mInvI1_Axis1 = InvIMul(inB1, mAxis1);
		mInvI2_Axis2 = InvIMul(inB2, mAxis2);
		float k = mInvI1_Axis1.Dot(mAxis1) + mInvI2_Axis2.Dot(mAxis2);
		mEffectiveMass = k > 0.0f ? 1.0f / k : 0.0f;
	}
	void WarmStart(Body *inB1, Body *inB2, float inRatio) { mTotalLambda *= inRatio; ApplyLambda(inB1, inB2, mTotalLambda); }
	bool SolveVelocityConstraint(Body *inB1, Body *inB2)
	{
		using namespace ConstraintPartHelpers;
		if (mEffectiveMass == 0.0f) return false;
		float jv = AngVel(inB1).Dot(mAxis1) + AngVel(inB2).Dot(mAxis2);
		float lambda = -mEffectiveMass * jv;
		mTotalLambda += lambda;
		if (lambda == 0.0f) return false;
		ApplyLambda(inB1, inB2, lambda);
		return true;
	}
	bool SolvePositionConstraint(Body *inB1, Body *inB2, float inC, float inBaumgarte)
	{
		using namespace ConstraintPartHelpers;
		if (mEffectiveMass == 0.0f || inC == 0.0f) return false;
		float lambda = -mEffectiveMass * inBaumgarte * inC;
		if (IsDyn(inB1)) inB1->mRotation = inB1->GetRotation().IntegrateAngularVelocity(mInvI1_Axis1 * lambda, 1.0f);
		if (IsDyn(inB2)) inB2->mRotation = inB2->GetRotation().IntegrateAngularVelocity(mInvI2_Axis2 * lambda, 1.0f);
		return true;
	}
	float GetTotalLambda() const { return mTotalLambda; }
	void SaveState(StreamOut &s) const { s.Write(mTotalLambda); }
	void RestoreState(StreamIn &s) { s.Read(mTotalLambda); }

private:
	void ApplyLambda(Body *b1, Body *b2, float inLambda)
	{
		using namespace ConstraintPartHelpers;
		if (IsDyn(b1)) ApplyLinAng(b1, +1.0f, Vec3::sZero(), mInvI1_Axis1 * inLambda);
		if (IsDyn(b2)) ApplyLinAng(b2, +1.0f, Vec3::sZero(), mInvI2_Axis2 * inLambda);
	}
	Vec3  mAxis1 = Vec3::sAxisX(), mAxis2 = Vec3::sAxisX();
	Vec3  mInvI1_Axis1 = Vec3::sZero(), mInvI2_Axis2 = Vec3::sZero();
	float mEffectiveMass = 0.0f;
	float mTotalLambda = 0.0f;
};

// ---------------------------------------------------------------- SwingTwistConstraintPart
// §10.1: Swing/Twist-Zerlegung mit getrennten Limits. Ragdoll-Kernstueck.
enum class ESwingType : uint8 { Cone, Pyramid };

class SwingTwistConstraintPart
{
public:
	void SetLimits(float inTwistMin, float inTwistMax, float inSwingYMin, float inSwingYMax,
	               float inSwingZMin, float inSwingZMax, ESwingType inSwingType)
	{
		mTwistMin = inTwistMin; mTwistMax = inTwistMax;
		mSwingYMin = inSwingYMin; mSwingYMax = inSwingYMax;
		mSwingZMin = inSwingZMin; mSwingZMax = inSwingZMax;
		mSwingType = inSwingType;
	}

	// inQ: Rotation von Koerper 1 nach Koerper 2 im Constraint-Raum.
	// Twist-Achse ist X (Konvention wie Jolt).
	void CalculateConstraintProperties(const Body *inB1, const Body *inB2, const Quat &inConstraintRotation,
	                                   const Quat &inWorldToConstraint, const SoftParams &inSoft = SoftParams::sHard())
	{
		Quat swing, twist;
		inConstraintRotation.DecomposeSwingTwist(Vec3::sAxisX(), swing, twist);

		mTwistAngle = 2.0f * ATan2(twist.x, twist.w);
		if (mTwistAngle > cPi) mTwistAngle -= 2.0f * cPi;
		if (mTwistAngle < -cPi) mTwistAngle += 2.0f * cPi;

		// Swing als zwei Winkel um Y und Z
		mSwingYAngle = 2.0f * ATan2(swing.y, swing.w);
		mSwingZAngle = 2.0f * ATan2(swing.z, swing.w);

		mTwistClamped = ClampAngle(mTwistAngle, mTwistMin, mTwistMax, mTwistError);
		if (mSwingType == ESwingType::Pyramid)
		{
			mSwingYClamped = ClampAngle(mSwingYAngle, mSwingYMin, mSwingYMax, mSwingYError);
			mSwingZClamped = ClampAngle(mSwingZAngle, mSwingZMin, mSwingZMax, mSwingZError);
		}
		else
		{
			// Kegel: elliptischer Halbwinkel
			float ay = Max(Abs(mSwingYMin), Abs(mSwingYMax));
			float az = Max(Abs(mSwingZMin), Abs(mSwingZMax));
			float ny = ay > 0.0f ? mSwingYAngle / ay : 0.0f;
			float nz = az > 0.0f ? mSwingZAngle / az : 0.0f;
			float r = Sqrt(ny * ny + nz * nz);
			mSwingYError = mSwingZError = 0.0f;
			mSwingYClamped = mSwingZClamped = false;
			if (r > 1.0f && r > 0.0f)
			{
				float scale = 1.0f - 1.0f / r;
				mSwingYError = mSwingYAngle * scale;
				mSwingZError = mSwingZAngle * scale;
				mSwingYClamped = mSwingZClamped = true;
			}
		}

		// Die Limit-Achse muss die Achse sein, UM die der Winkel gemessen wurde.
		// (Vorher waren Y und Z vertauscht — dadurch begrenzte gar nichts.)
		Vec3 twist_axis = inWorldToConstraint * Vec3::sAxisX();
		Vec3 y_axis = inWorldToConstraint * Vec3::sAxisY();
		Vec3 z_axis = inWorldToConstraint * Vec3::sAxisZ();
		if (mTwistClamped) mTwistPart.CalculateConstraintProperties(inB1, inB2, twist_axis, inSoft, mTwistError);
		else mTwistPart.Deactivate();
		if (mSwingYClamped) mSwingYPart.CalculateConstraintProperties(inB1, inB2, y_axis, inSoft, mSwingYError);
		else mSwingYPart.Deactivate();
		if (mSwingZClamped) mSwingZPart.CalculateConstraintProperties(inB1, inB2, z_axis, inSoft, mSwingZError);
		else mSwingZPart.Deactivate();
	}

	void WarmStart(Body *inB1, Body *inB2, float inRatio)
	{
		mTwistPart.WarmStart(inB1, inB2, inRatio);
		mSwingYPart.WarmStart(inB1, inB2, inRatio);
		mSwingZPart.WarmStart(inB1, inB2, inRatio);
	}
	bool SolveVelocityConstraint(Body *inB1, Body *inB2, bool inUseBias = false)
	{
		bool r = false;
		if (mTwistClamped)  r |= LimitSolve(mTwistPart, inB1, inB2, mTwistError, inUseBias);
		if (mSwingYClamped) r |= LimitSolve(mSwingYPart, inB1, inB2, mSwingYError, inUseBias);
		if (mSwingZClamped) r |= LimitSolve(mSwingZPart, inB1, inB2, mSwingZError, inUseBias);
		return r;
	}
	bool SolvePositionConstraint(Body *inB1, Body *inB2, float inBaumgarte)
	{
		bool r = false;
		if (mTwistClamped)  r |= mTwistPart.SolvePositionConstraint(inB1, inB2, mTwistError, inBaumgarte);
		if (mSwingYClamped) r |= mSwingYPart.SolvePositionConstraint(inB1, inB2, mSwingYError, inBaumgarte);
		if (mSwingZClamped) r |= mSwingZPart.SolvePositionConstraint(inB1, inB2, mSwingZError, inBaumgarte);
		return r;
	}
	void SaveState(StreamOut &s) const { mTwistPart.SaveState(s); mSwingYPart.SaveState(s); mSwingZPart.SaveState(s); }
	void RestoreState(StreamIn &s) { mTwistPart.RestoreState(s); mSwingYPart.RestoreState(s); mSwingZPart.RestoreState(s); }

	float GetTwistAngle() const { return mTwistAngle; }
	float GetSwingYAngle() const { return mSwingYAngle; }
	float GetSwingZAngle() const { return mSwingZAngle; }
	Vec3  GetTotalLambda() const { return Vec3(mTwistPart.GetTotalLambda(), mSwingYPart.GetTotalLambda(), mSwingZPart.GetTotalLambda()); }

private:
	static bool ClampAngle(float inAngle, float inMin, float inMax, float &outError)
	{
		if (inAngle < inMin) { outError = inAngle - inMin; return true; }
		if (inAngle > inMax) { outError = inAngle - inMax; return true; }
		outError = 0.0f;
		return false;
	}
	// Einseitige Limits: der Impuls darf nur in die Richtung wirken, die zurueck ins Limit fuehrt.
	static bool LimitSolve(AngleConstraintPart &ioPart, Body *inB1, Body *inB2, float inError, bool inUseBias)
	{
		if (inError < 0.0f) return ioPart.SolveVelocityConstraint(inB1, inB2, 0.0f, cFloatMax, inUseBias);
		return ioPart.SolveVelocityConstraint(inB1, inB2, -cFloatMax, 0.0f, inUseBias);
	}

	AngleConstraintPart mTwistPart, mSwingYPart, mSwingZPart;
	float mTwistMin = -cPi, mTwistMax = cPi;
	float mSwingYMin = -cPi, mSwingYMax = cPi;
	float mSwingZMin = -cPi, mSwingZMax = cPi;
	ESwingType mSwingType = ESwingType::Cone;
	float mTwistAngle = 0.0f, mSwingYAngle = 0.0f, mSwingZAngle = 0.0f;
	float mTwistError = 0.0f, mSwingYError = 0.0f, mSwingZError = 0.0f;
	bool  mTwistClamped = false, mSwingYClamped = false, mSwingZClamped = false;
};

} // namespace Talos
