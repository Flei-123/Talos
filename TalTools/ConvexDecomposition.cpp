// TalTools/ConvexDecomposition.cpp — §14.2 / §18 S18
#include "ConvexDecomposition.h"
#include "MeshCleaner.h"
#include <algorithm>
#include <cstdio>

namespace Talos {

namespace {

struct Part
{
	std::vector<Vec3> mPoints;
	std::vector<IndexedTriangle> mTriangles;   // nur fuer das Volumenmass
	uint mDepth = 0;
};

float PartVolume(const Part &inPart)
{
	// Fuer offene Teile ist das signierte Volumen nicht aussagekraeftig; der
	// Betrag reicht als Vergleichsmass gegen die Huelle.
	return Abs(MeshCleaner::SignedVolume(inPart.mPoints, inPart.mTriangles));
}

float HullVolumeOf(const std::vector<Vec3> &inPoints, uint inMaxVertices, Ref<ConvexHullShape> *outShape)
{
	Result<Ref<ConvexHullShape>> r = ConvexHullShape::sCreate(inPoints, 0.0f, 1000.0f, 1.0e-3f);
	if (!r.IsValid()) return 0.0f;
	if (r.Get()->GetNumPoints() > inMaxVertices)
	{
		// §14.1: Vertex-Limit. Der Builder hat bereits koplanare Flaechen
		// zusammengefasst; bleibt es zu viel, wird die Wolke ausgeduennt.
		std::vector<Vec3> reduced;
		uint step = (r.Get()->GetNumPoints() + inMaxVertices - 1) / inMaxVertices;
		for (uint i = 0; i < r.Get()->GetNumPoints(); i += step) reduced.push_back(r.Get()->GetPoint(i));
		Result<Ref<ConvexHullShape>> r2 = ConvexHullShape::sCreate(reduced, 0.0f, 1000.0f, 1.0e-3f);
		if (r2.IsValid()) r = r2;
	}
	if (outShape != nullptr) *outShape = r.Get();
	return r.Get()->GetVolume();
}

// Teilt ein Teil an der laengsten Achse durch den Median seiner Punkte.
// Deterministisch: der Median kommt aus einer stabilen Sortierung.
bool SplitPart(const Part &inPart, Part &outA, Part &outB)
{
	if (inPart.mTriangles.size() < 2) return false;
	AABox box;
	for (const Vec3 &p : inPart.mPoints) box.Encapsulate(p);
	Vec3 size = box.mMax - box.mMin;
	uint axis = size.GetHighestComponentIndex();

	// Dreiecke nach dem Schwerpunkt auf der Achse sortieren und in der Mitte teilen.
	std::vector<std::pair<float, uint32>> order;
	order.reserve(inPart.mTriangles.size());
	for (uint32 i = 0; i < inPart.mTriangles.size(); ++i)
	{
		const IndexedTriangle &t = inPart.mTriangles[i];
		Vec3 c = (inPart.mPoints[t.mIdx[0]] + inPart.mPoints[t.mIdx[1]] + inPart.mPoints[t.mIdx[2]]) * (1.0f / 3.0f);
		order.push_back({ c[axis], i });
	}
	std::stable_sort(order.begin(), order.end(),
		[](const std::pair<float, uint32> &a, const std::pair<float, uint32> &b)
		{ return a.first != b.first ? a.first < b.first : a.second < b.second; });

	size_t half = order.size() / 2;
	if (half == 0 || half == order.size()) return false;

	auto build = [&](size_t from, size_t to, Part &out) {
		std::vector<uint32> remap(inPart.mPoints.size(), cInvalidIndex);
		for (size_t i = from; i < to; ++i)
		{
			IndexedTriangle t = inPart.mTriangles[order[i].second];
			for (uint k = 0; k < 3; ++k)
			{
				uint32 old = t.mIdx[k];
				if (remap[old] == cInvalidIndex)
				{
					remap[old] = (uint32)out.mPoints.size();
					out.mPoints.push_back(inPart.mPoints[old]);
				}
				t.mIdx[k] = remap[old];
			}
			out.mTriangles.push_back(t);
		}
		out.mDepth = inPart.mDepth + 1;
	};
	build(0, half, outA);
	build(half, order.size(), outB);
	return !outA.mTriangles.empty() && !outB.mTriangles.empty();
}

} // namespace

Result<DecompositionResult> SplitDecomposer::Decompose(const std::vector<Vec3> &inVertices,
                                                       const std::vector<IndexedTriangle> &inTriangles,
                                                       const DecompositionSettings &inSettings)
{
	using R = Result<DecompositionResult>;
	if (inVertices.empty() || inTriangles.empty())
		return R::Fail(EError::InvalidArgument, "leeres Mesh");

	DecompositionResult out;
	out.mSourceVolume = Abs(MeshCleaner::SignedVolume(inVertices, inTriangles));

	Part root;
	root.mPoints = inVertices;
	root.mTriangles = inTriangles;

	// Arbeitsliste statt Rekursion: die Reihenfolge ist damit explizit und
	// reproduzierbar, und die Huellenzahl laesst sich hart begrenzen.
	std::vector<Part> open;
	open.push_back(root);
	std::vector<Part> done;

	while (!open.empty())
	{
		Part part = open.front();
		open.erase(open.begin());

		Ref<ConvexHullShape> shape;
		float hull_volume = HullVolumeOf(part.mPoints, inSettings.mMaxVerticesPerHull, &shape);
		float part_volume = PartVolume(part);

		const bool small_enough = out.mSourceVolume > 0.0f
			&& part_volume < out.mSourceVolume * inSettings.mMinPartVolumeFraction;
		const bool convex_enough = hull_volume <= part_volume * (1.0f + inSettings.mConcavityThreshold);
		const bool budget_left = done.size() + open.size() + 1 < inSettings.mMaxHulls;
		const bool depth_left = part.mDepth < inSettings.mMaxRecursionDepth;

		if (convex_enough || small_enough || !budget_left || !depth_left)
		{
			if (shape.GetPtr() != nullptr && hull_volume > 0.0f)
			{
				DecompositionHull h;
				h.mPoints = part.mPoints;
				h.mShape = shape;
				h.mVolume = hull_volume;
				out.mHulls.push_back(h);
				out.mHullVolume += hull_volume;
			}
			done.push_back(part);
			continue;
		}

		Part a, b;
		if (!SplitPart(part, a, b))
		{
			if (shape.GetPtr() != nullptr && hull_volume > 0.0f)
			{
				DecompositionHull h;
				h.mPoints = part.mPoints;
				h.mShape = shape;
				h.mVolume = hull_volume;
				out.mHulls.push_back(h);
				out.mHullVolume += hull_volume;
			}
			done.push_back(part);
			continue;
		}
		open.push_back(a);
		open.push_back(b);
	}

	if (out.mHulls.empty()) return R::Fail(EError::DegenerateGeometry, "keine brauchbare Huelle erzeugt");
	return R(out);
}

Result<Ref<StaticCompoundShape>> BuildCompoundFromDecomposition(const DecompositionResult &inResult)
{
	using R = Result<Ref<StaticCompoundShape>>;
	if (inResult.mHulls.empty()) return R::Fail(EError::InvalidArgument, "Zerlegung ist leer");
	std::vector<CompoundShape::SubShape> subs;
	subs.reserve(inResult.mHulls.size());
	for (const DecompositionHull &h : inResult.mHulls)
	{
		if (h.mShape.GetPtr() == nullptr) continue;
		CompoundShape::SubShape s;
		s.mShape = Ref<Shape>(h.mShape.GetPtr());
		subs.push_back(s);
	}
	if (subs.empty()) return R::Fail(EError::DegenerateGeometry, "keine gueltige Huelle");
	return StaticCompoundShape::sCreate(subs);
}

std::string DecompositionResult::ToString() const
{
	char buf[512];
	std::snprintf(buf, sizeof(buf),
		"%zu Huellen, Volumen %.6g (Original %.6g, Abweichung %+.1f %%)",
		mHulls.size(), (double)mHullVolume, (double)mSourceVolume, (double)VolumeError() * 100.0);
	return buf;
}

} // namespace Talos
