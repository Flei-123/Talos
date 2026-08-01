// TalTools/AssetPipeline.cpp — §18 S18/S19
#include "AssetPipeline.h"
#include "../Tal/Core/Hash.h"
#include <cstdio>

namespace Talos {

uint64 AssetPipeline::ContentHash(const std::vector<Vec3> &inVertices, const std::vector<IndexedTriangle> &inTriangles,
                                  const AssetBuildSettings &inSettings)
{
	uint64 h = cFNVOffsetBasis;
	for (const Vec3 &v : inVertices) { h = HashFloat(v.x, h); h = HashFloat(v.y, h); h = HashFloat(v.z, h); }
	for (const IndexedTriangle &t : inTriangles)
	{
		h = HashU32(t.mIdx[0], h); h = HashU32(t.mIdx[1], h); h = HashU32(t.mIdx[2], h);
	}
	// Alles, was das ERGEBNIS beeinflusst, gehoert in den Schluessel — sonst
	// liefert der Cache ein Shape, das mit anderen Parametern gebacken wurde.
	h = HashU32((uint32)inSettings.mTarget, h);
	h = HashU32(inSettings.mIntendedDynamic ? 1u : 0u, h);
	h = HashFloat(inSettings.mClean.mWeldToleranceRelative, h);
	h = HashFloat(inSettings.mClean.mDegenerateAreaEpsilon, h);
	h = HashU32(inSettings.mClean.mFixWinding ? 1u : 0u, h);
	h = HashU32(inSettings.mDecomposition.mMaxHulls, h);
	h = HashU32(inSettings.mDecomposition.mMaxVerticesPerHull, h);
	h = HashU32(inSettings.mDecomposition.mMaxRecursionDepth, h);
	h = HashFloat(inSettings.mDecomposition.mConcavityThreshold, h);
	return h;
}

Result<AssetBuildResult> AssetPipeline::Build(std::vector<Vec3> inVertices, std::vector<IndexedTriangle> inTriangles,
                                              const AssetBuildSettings &inSettings, ShapeCache *inCache,
                                              Decomposer *inDecomposer)
{
	using R = Result<AssetBuildResult>;
	AssetBuildResult out;
	if (inVertices.empty() || inTriangles.empty())
		return R::Fail(EError::InvalidArgument, "leeres Mesh");

	out.mContentHash = ContentHash(inVertices, inTriangles, inSettings);

	// --- Auto-Rebuild (§14.7): unveraendertes Mesh kommt aus dem Cache.
	if (inSettings.mUseCache && inCache != nullptr)
	{
		const Shape *cached = inCache->Lookup(out.mContentHash);
		if (cached != nullptr)
		{
			out.mShape = const_cast<Shape *>(cached);
			out.mFromCache = true;
			out.mTargetName = "aus dem Cache";
			return R(out);
		}
	}

	// --- 1. Aufbereiten (§14.3). Die ROHDATEN bleiben erhalten: die Warnungen aus
	// §14.7 richten sich an den Kuenstler und muessen deshalb vom UNBEREINIGTEN
	// Mesh kommen. Nach dem Clean ist alles sauber — dann warnt niemand mehr,
	// und der Fehler bleibt im Quell-Asset stehen.
	std::vector<Vec3> raw_vertices = inVertices;
	std::vector<IndexedTriangle> raw_triangles = inTriangles;
	MeshCleaner::Clean(inVertices, inTriangles, inSettings.mClean, out.mCleanReport);
	if (inTriangles.empty())
		return R::Fail(EError::DegenerateGeometry, "nach der Bereinigung ist kein Dreieck uebrig");

	// --- 2. Ziel bestimmen
	EAssetTarget target = inSettings.mTarget;
	if (target == EAssetTarget::Auto)
		target = inSettings.mIntendedDynamic ? EAssetTarget::ConvexDecompose : EAssetTarget::StaticMesh;

	// --- 3. Bauen
	switch (target)
	{
	case EAssetTarget::StaticMesh:
	{
		Result<Ref<MeshShape>> m = MeshShape::sCreate(inVertices, inTriangles);
		if (!m.IsValid()) return R::Fail(m.GetError(), m.GetMessage());
		out.mShape = Ref<Shape>(m.Get().GetPtr());
		out.mTargetName = "statisches Dreiecksnetz";
		break;
	}
	case EAssetTarget::ConvexHull:
	{
		Result<Ref<ConvexHullShape>> h = ConvexHullShape::sCreate(inVertices, 0.0f, 1000.0f, 1.0e-3f);
		if (!h.IsValid()) return R::Fail(h.GetError(), h.GetMessage());
		out.mShape = Ref<Shape>(h.Get().GetPtr());
		out.mTargetName = "konvexe Huelle";
		break;
	}
	default:
	{
		SplitDecomposer fallback;
		Decomposer *d = inDecomposer != nullptr ? inDecomposer : &fallback;
		Result<DecompositionResult> dec = d->Decompose(inVertices, inTriangles, inSettings.mDecomposition);
		if (!dec.IsValid()) return R::Fail(dec.GetError(), dec.GetMessage());
		out.mDecomposition = dec.Get();
		Result<Ref<StaticCompoundShape>> comp = BuildCompoundFromDecomposition(out.mDecomposition);
		if (!comp.IsValid()) return R::Fail(comp.GetError(), comp.GetMessage());
		out.mShape = Ref<Shape>(comp.Get().GetPtr());
		out.mTargetName = std::string("konvexe Zerlegung (") + d->GetName() + ")";
		break;
	}
	}

	// --- 4. Validieren (§14.7) — nach dem Bau, damit Shape und Zerlegung mit hineinfliessen
	AssetValidationInput vin;
	vin.mVertices = &raw_vertices;
	vin.mTriangles = &raw_triangles;
	vin.mShape = out.mShape.GetPtr();
	vin.mIntendedScale = inSettings.mIntendedScale;
	// „Mesh als dynamischer Body" ist nur dann eine Beanstandung, wenn wirklich
	// ein NETZ herauskommt — eine Zerlegung ist ja genau die Loesung dafuer.
	vin.mIntendedDynamic = inSettings.mIntendedDynamic && target == EAssetTarget::StaticMesh;
	if (!out.mDecomposition.mHulls.empty()) vin.mDecomposition = &out.mDecomposition;
	out.mIssues = AssetValidator::Validate(vin);

	// --- 5. Cachen
	if (inSettings.mUseCache && inCache != nullptr && out.mShape.GetPtr() != nullptr)
		inCache->Store(out.mContentHash, out.mShape.GetPtr());

	return R(out);
}

std::string AssetBuildResult::ToString() const
{
	std::string out;
	char buf[256];
	std::snprintf(buf, sizeof(buf), "Ziel: %s   Content-Hash %016llx%s\n",
		mTargetName.c_str(), (unsigned long long)mContentHash, mFromCache ? "  [Cache-Treffer]" : "");
	out += buf;
	if (!mFromCache)
	{
		out += mCleanReport.ToString();
		out += "\n";
		if (!mDecomposition.mHulls.empty()) out += mDecomposition.ToString() + "\n";
		out += AssetValidator::Report(mIssues);
	}
	return out;
}

} // namespace Talos
