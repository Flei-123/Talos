// Tal/Collision/MassProperties.h — Masse + Traegheitstensor (§14.5)
#pragma once
#include "../Math/Math.h"

namespace Talos {

class MassProperties
{
public:
	float mMass = 0.0f;
	Mat44 mInertia = Mat44::sZero();   // 3x3 relativ zum Massenschwerpunkt

	// Steiner (parallel axis theorem) — §14.5 / §18 S10
	void Translate(const Vec3 &inTranslation)
	{
		// I' = I + m * (|d|^2 * E - d d^T)
		float d2 = inTranslation.LengthSq();
		Mat44 outer = Mat44::sOuterProduct(inTranslation, inTranslation);
		Mat44 add = Mat44::sIdentity();
		add.mCol[0] = Vec4(d2, 0, 0, 0); add.mCol[1] = Vec4(0, d2, 0, 0); add.mCol[2] = Vec4(0, 0, d2, 0);
		add.mCol[3] = Vec4(0, 0, 0, 0);
		Mat44 delta = (add - outer) * mMass;
		for (uint c = 0; c < 3; ++c) for (uint r = 0; r < 3; ++r) mInertia(r, c) += delta(r, c);
		mInertia.mCol[3] = Vec4(0, 0, 0, 1);
	}
	void Rotate(const Mat44 &inRotation)
	{
		Mat44 r = inRotation.GetRotation();
		Mat44 res = r * mInertia.GetRotation() * r.Transposed3x3();
		mInertia = res;
		mInertia.mCol[3] = Vec4(0, 0, 0, 1);
	}
	void Scale(const Vec3 &inScale);
	void ScaleToMass(float inMass)
	{
		if (mMass > 0.0f)
		{
			float f = inMass / mMass;
			for (uint c = 0; c < 3; ++c) for (uint r = 0; r < 3; ++r) mInertia(r, c) *= f;
			mMass = inMass;
		}
	}
	void Add(const MassProperties &inOther)
	{
		mMass += inOther.mMass;
		for (uint c = 0; c < 3; ++c) for (uint r = 0; r < 3; ++r) mInertia(r, c) += inOther.mInertia(r, c);
	}

	void SetMassAndInertiaOfSolidBox(const Vec3 &inBoxSize, float inDensity)
	{
		mMass = inBoxSize.x * inBoxSize.y * inBoxSize.z * inDensity;
		float f = mMass / 12.0f;
		Vec3 s2(inBoxSize.x * inBoxSize.x, inBoxSize.y * inBoxSize.y, inBoxSize.z * inBoxSize.z);
		mInertia = Mat44::sZero();
		mInertia(0, 0) = f * (s2.y + s2.z);
		mInertia(1, 1) = f * (s2.x + s2.z);
		mInertia(2, 2) = f * (s2.x + s2.y);
		mInertia.mCol[3] = Vec4(0, 0, 0, 1);
	}
	// Traegheitstensor diagonalisieren (Jacobi) — fuer Hauptachsen
	bool DecomposePrincipalMomentsOfInertia(Mat44 &outRotation, Vec3 &outDiagonal) const;
};

} // namespace Talos
