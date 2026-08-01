// TalTools/MeshCleaner.cpp — §14.3 / §18 S18
#include "MeshCleaner.h"
#include "../Tal/Core/Hash.h"
#include <algorithm>
#include <cstdio>
#include <map>

namespace Talos {

namespace {

// Kantenschluessel, richtungsunabhaengig.
inline uint64 EdgeKey(uint32 a, uint32 b) { return a < b ? ((uint64)a << 32) | b : ((uint64)b << 32) | a; }

// Spatial-Hash-Zelle. Deterministisch: die Zellkoordinate kommt aus einer
// Ganzzahl-Division, nicht aus einer Hashtabellen-Reihenfolge.
struct Cell { int32 x, y, z; };
inline uint64 CellKey(const Cell &c)
{
	return HashCombine(HashCombine(HashU32((uint32)c.x, cFNVOffsetBasis), (uint64)(uint32)c.y), (uint64)(uint32)c.z);
}

} // namespace

float MeshCleaner::SignedVolume(const std::vector<Vec3> &inVertices, const std::vector<IndexedTriangle> &inTriangles)
{
	// Divergenzsatz: V = 1/6 * sum( a . (b x c) ). Fuer ein geschlossenes Mesh mit
	// nach aussen zeigenden Normalen ist das positiv.
	double v = 0.0;
	for (const IndexedTriangle &t : inTriangles)
	{
		if (t.mIdx[0] >= inVertices.size() || t.mIdx[1] >= inVertices.size() || t.mIdx[2] >= inVertices.size()) continue;
		const Vec3 &a = inVertices[t.mIdx[0]];
		const Vec3 &b = inVertices[t.mIdx[1]];
		const Vec3 &c = inVertices[t.mIdx[2]];
		v += (double)a.Dot(b.Cross(c));
	}
	return (float)(v / 6.0);
}

void MeshCleaner::Clean(std::vector<Vec3> &ioVertices, std::vector<IndexedTriangle> &ioTriangles,
                        const MeshCleanSettings &inSettings, MeshCleanReport &outReport)
{
	outReport = MeshCleanReport();
	outReport.mInputVertices = (uint)ioVertices.size();
	outReport.mInputTriangles = (uint)ioTriangles.size();
	if (ioVertices.empty() || ioTriangles.empty()) return;

	// ---------------------------------------------------------------- 1. Welding
	AABox bounds;
	for (const Vec3 &v : ioVertices) bounds.Encapsulate(v);
	float diagonal = (bounds.mMax - bounds.mMin).Length();
	float tol = Max(inSettings.mWeldToleranceMin, diagonal * inSettings.mWeldToleranceRelative);

	std::vector<uint32> remap(ioVertices.size());
	std::vector<Vec3> welded;
	welded.reserve(ioVertices.size());
	{
		// Spatial Hash mit Zellgroesse = Toleranz. Nachbarzellen werden mitgeprueft,
		// damit zwei Punkte knapp beiderseits einer Zellgrenze zusammenfinden.
		std::map<uint64, std::vector<uint32>> grid;      // sortiert = deterministisch
		const float inv_cell = 1.0f / Max(tol, 1.0e-20f);
		for (uint32 i = 0; i < ioVertices.size(); ++i)
		{
			const Vec3 &p = ioVertices[i];
			Cell c { (int32)Floor(p.x * inv_cell), (int32)Floor(p.y * inv_cell), (int32)Floor(p.z * inv_cell) };
			uint32 found = cInvalidIndex;
			for (int dz = -1; dz <= 1 && found == cInvalidIndex; ++dz)
				for (int dy = -1; dy <= 1 && found == cInvalidIndex; ++dy)
					for (int dx = -1; dx <= 1 && found == cInvalidIndex; ++dx)
					{
						Cell n { c.x + dx, c.y + dy, c.z + dz };
						auto it = grid.find(CellKey(n));
						if (it == grid.end()) continue;
						for (uint32 candidate : it->second)
							if ((welded[candidate] - p).LengthSq() <= tol * tol) { found = candidate; break; }
					}
			if (found != cInvalidIndex)
			{
				remap[i] = found;
				++outReport.mWeldedVertices;
			}
			else
			{
				remap[i] = (uint32)welded.size();
				grid[CellKey(c)].push_back((uint32)welded.size());
				welded.push_back(p);
			}
		}
	}
	for (IndexedTriangle &t : ioTriangles)
		for (uint k = 0; k < 3; ++k) t.mIdx[k] = remap[t.mIdx[k]];
	ioVertices.swap(welded);

	// ---------------------------------------------------------------- 2. Degenerate
	std::vector<IndexedTriangle> kept;
	kept.reserve(ioTriangles.size());
	for (const IndexedTriangle &t : ioTriangles)
	{
		if (t.mIdx[0] == t.mIdx[1] || t.mIdx[1] == t.mIdx[2] || t.mIdx[0] == t.mIdx[2])
		{
			++outReport.mDegenerateRemoved;
			continue;
		}
		const Vec3 &a = ioVertices[t.mIdx[0]];
		const Vec3 &b = ioVertices[t.mIdx[1]];
		const Vec3 &c = ioVertices[t.mIdx[2]];
		if ((b - a).Cross(c - a).LengthSq() < inSettings.mDegenerateAreaEpsilon)
		{
			++outReport.mDegenerateRemoved;      // Flaeche ~ 0 oder kollinear
			continue;
		}
		kept.push_back(t);
	}
	ioTriangles.swap(kept);

	// ---------------------------------------------------------------- 3. Duplikate
	if (inSettings.mRemoveDuplicateTriangles)
	{
		std::map<uint64, uint32> seen;               // sortierte Indexmenge -> Anzahl
		std::vector<IndexedTriangle> unique;
		unique.reserve(ioTriangles.size());
		for (const IndexedTriangle &t : ioTriangles)
		{
			uint32 s[3] = { t.mIdx[0], t.mIdx[1], t.mIdx[2] };
			std::sort(s, s + 3);
			uint64 key = HashCombine(HashCombine(HashU32(s[0], cFNVOffsetBasis), s[1]), s[2]);
			if (seen.find(key) != seen.end()) { ++outReport.mDuplicatesRemoved; continue; }
			seen[key] = 1;
			unique.push_back(t);
		}
		ioTriangles.swap(unique);
	}

	// ---------------------------------------------------------------- 4./5. Adjazenz
	// Kantentabelle: Kante -> beteiligte Dreiecke. Daraus kommen Winding-Korrektur,
	// Non-Manifold-Erkennung, offene Kanten und die Zusammenhangskomponenten.
	std::map<uint64, std::vector<uint32>> edge_to_tris;
	for (uint32 i = 0; i < ioTriangles.size(); ++i)
		for (uint k = 0; k < 3; ++k)
			edge_to_tris[EdgeKey(ioTriangles[i].mIdx[k], ioTriangles[i].mIdx[(k + 1) % 3])].push_back(i);

	for (const auto &kv : edge_to_tris)
	{
		if (kv.second.size() == 1) ++outReport.mOpenEdges;
		else if (kv.second.size() > 2) ++outReport.mNonManifoldEdges;
	}
	outReport.mIsClosed = outReport.mOpenEdges == 0;

	if (inSettings.mFixWinding && !ioTriangles.empty())
	{
		// BFS ueber den Adjazenzgraphen: Eine geteilte Kante muss von den beiden
		// Nachbarn in ENTGEGENGESETZTER Richtung durchlaufen werden. Stimmt das
		// nicht, wird der Nachbar gedreht. Non-Manifold-Kanten (>2 Dreiecke)
		// werden uebersprungen — dort ist "der Nachbar" nicht definiert.
		std::vector<uint8> visited(ioTriangles.size(), 0);
		std::vector<uint32> stack;
		for (uint32 seed = 0; seed < ioTriangles.size(); ++seed)
		{
			if (visited[seed]) continue;
			++outReport.mDisconnectedParts;
			visited[seed] = 1;
			stack.push_back(seed);
			while (!stack.empty())
			{
				uint32 ti = stack.back();
				stack.pop_back();
				for (uint k = 0; k < 3; ++k)
				{
					uint32 a = ioTriangles[ti].mIdx[k], b = ioTriangles[ti].mIdx[(k + 1) % 3];
					auto it = edge_to_tris.find(EdgeKey(a, b));
					if (it == edge_to_tris.end() || it->second.size() != 2) continue;
					uint32 other = it->second[0] == ti ? it->second[1] : it->second[0];
					if (visited[other]) continue;
					// Durchlaufrichtung der geteilten Kante im Nachbarn suchen
					bool same_direction = false;
					for (uint m = 0; m < 3; ++m)
						if (ioTriangles[other].mIdx[m] == a && ioTriangles[other].mIdx[(m + 1) % 3] == b)
							same_direction = true;
					if (same_direction)
					{
						std::swap(ioTriangles[other].mIdx[1], ioTriangles[other].mIdx[2]);
						++outReport.mFlippedTriangles;
					}
					visited[other] = 1;
					stack.push_back(other);
				}
			}
		}

		// Globale Orientierung: signiertes Volumen muss positiv sein.
		outReport.mSignedVolume = SignedVolume(ioVertices, ioTriangles);
		if (outReport.mIsClosed && outReport.mSignedVolume < 0.0f)
		{
			for (IndexedTriangle &t : ioTriangles) std::swap(t.mIdx[1], t.mIdx[2]);
			outReport.mFlippedTriangles += (uint)ioTriangles.size();
			outReport.mWasGloballyInverted = true;
			outReport.mSignedVolume = -outReport.mSignedVolume;
		}
	}
	else
	{
		outReport.mSignedVolume = SignedVolume(ioVertices, ioTriangles);
	}

	// ---------------------------------------------------------------- 6. unbenutzte Vertices
	if (inSettings.mDropUnusedVertices)
	{
		std::vector<uint32> used(ioVertices.size(), cInvalidIndex);
		std::vector<Vec3> compact;
		compact.reserve(ioVertices.size());
		for (IndexedTriangle &t : ioTriangles)
			for (uint k = 0; k < 3; ++k)
			{
				uint32 old = t.mIdx[k];
				if (used[old] == cInvalidIndex)
				{
					used[old] = (uint32)compact.size();
					compact.push_back(ioVertices[old]);
				}
				t.mIdx[k] = used[old];
			}
		outReport.mUnusedVerticesRemoved = (uint)(ioVertices.size() - compact.size());
		ioVertices.swap(compact);
	}

	outReport.mOutputVertices = (uint)ioVertices.size();
	outReport.mOutputTriangles = (uint)ioTriangles.size();
}

MeshCleanReport MeshCleaner::Analyze(const std::vector<Vec3> &inVertices, const std::vector<IndexedTriangle> &inTriangles,
                                     const MeshCleanSettings &inSettings)
{
	std::vector<Vec3> v = inVertices;
	std::vector<IndexedTriangle> t = inTriangles;
	MeshCleanReport r;
	Clean(v, t, inSettings, r);
	return r;
}

std::string MeshCleanReport::ToString() const
{
	char buf[1024];
	std::snprintf(buf, sizeof(buf),
		"Vertices %u -> %u (verschweisst %u, unbenutzt %u)\n"
		"Dreiecke %u -> %u (degeneriert %u, Duplikate %u, gedreht %u)\n"
		"Kanten: offen %u, non-manifold %u   Teile: %u   Volumen %.6g   %s%s",
		mInputVertices, mOutputVertices, mWeldedVertices, mUnusedVerticesRemoved,
		mInputTriangles, mOutputTriangles, mDegenerateRemoved, mDuplicatesRemoved, mFlippedTriangles,
		mOpenEdges, mNonManifoldEdges, mDisconnectedParts, (double)mSignedVolume,
		mIsClosed ? "geschlossen" : "OFFEN",
		mWasGloballyInverted ? ", global invertiert (korrigiert)" : "");
	return buf;
}

} // namespace Talos
