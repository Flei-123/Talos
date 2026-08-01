// TalTools/AssetValidator.cpp — §14.7 / §18 S19
#include "AssetValidator.h"
#include <cstdio>
#include <cstdarg>

namespace Talos {

namespace {

AssetIssue Make(EAssetIssue inIssue, EAssetSeverity inSeverity, const std::string &inWhat,
                const std::string &inWhy, const std::string &inFix)
{
	AssetIssue i;
	i.mIssue = inIssue;
	i.mSeverity = inSeverity;
	i.mWhat = inWhat;
	i.mWhy = inWhy;
	i.mFix = inFix;
	return i;
}

std::string Fmt(const char *inFormat, ...)
{
	char buf[512];
	va_list args;
	va_start(args, inFormat);
	std::vsnprintf(buf, sizeof(buf), inFormat, args);
	va_end(args);
	return buf;
}

} // namespace

std::vector<AssetIssue> AssetValidator::Validate(const AssetValidationInput &in)
{
	std::vector<AssetIssue> out;
	if (in.mVertices == nullptr || in.mTriangles == nullptr) return out;

	MeshCleanReport report = MeshCleaner::Analyze(*in.mVertices, *in.mTriangles);

	// --- Offene Kanten
	if (report.mOpenEdges > 0)
		out.push_back(Make(EAssetIssue::OpenEdges, EAssetSeverity::Warning,
			Fmt("%u offene Kanten, das Mesh ist nicht geschlossen", report.mOpenEdges),
			"Masse und Traegheitstensor kommen aus dem Divergenzsatz — ohne geschlossene "
			"Oberflaeche ist das Volumen und damit die Masse falsch.",
			"Loecher im DCC schliessen, oder das Mesh nur STATISCH verwenden (dann wird "
			"keine Masse gebraucht)."));

	// --- Winding
	if (report.mWasGloballyInverted)
		out.push_back(Make(EAssetIssue::InvertedWinding, EAssetSeverity::Warning,
			Fmt("Winding global invertiert (signiertes Volumen war negativ)"),
			"Nach innen zeigende Normalen bedeuten Kollision von innen: Koerper fallen "
			"durch die Aussenseite und stossen sich an der Innenseite.",
			"Normalen im DCC umdrehen (Flip Normals). Die Pipeline korrigiert es automatisch, "
			"aber im Original bleibt der Fehler."));
	if (report.mFlippedTriangles > report.mOutputTriangles / 2 && !report.mWasGloballyInverted)
		out.push_back(Make(EAssetIssue::InvertedWinding, EAssetSeverity::Info,
			Fmt("%u von %u Dreiecken hatten inkonsistentes Winding", report.mFlippedTriangles, report.mOutputTriangles),
			"Gemischtes Winding fuehrt zu widerspruechlichen Flaechennormalen.",
			"Im DCC 'Recalculate Normals / Unify' laufen lassen."));

	// --- Degenerierte Dreiecke
	if (report.mDegenerateRemoved > 0)
		out.push_back(Make(EAssetIssue::DegenerateTriangles, EAssetSeverity::Warning,
			Fmt("%u degenerierte Dreiecke (Flaeche ~ 0 oder doppelte Indizes)", report.mDegenerateRemoved),
			"Ein Dreieck ohne Flaeche hat keine definierte Normale — die Narrowphase kann "
			"daran keine Kontaktrichtung bestimmen (§13.1).",
			"Im DCC 'Degenerate Faces' entfernen. Die Pipeline wirft sie ohnehin weg, "
			"aber sie deuten meist auf einen kaputten Export hin."));

	// --- Non-Manifold
	if (report.mNonManifoldEdges > 0)
		out.push_back(Make(EAssetIssue::NonManifoldEdges, EAssetSeverity::Warning,
			Fmt("%u Kanten mit mehr als zwei Dreiecken (non-manifold)", report.mNonManifoldEdges),
			"An solchen Kanten ist 'innen' und 'aussen' nicht definiert; die "
			"Winding-Korrektur und die Active-Edge-Berechnung koennen dort nicht arbeiten.",
			"Im DCC nach non-manifold Geometrie suchen und die Stellen auftrennen."));

	// --- mehrere Teile
	if (report.mDisconnectedParts > 1)
		out.push_back(Make(EAssetIssue::DisconnectedParts, EAssetSeverity::Info,
			Fmt("%u getrennte Teile im selben Mesh", report.mDisconnectedParts),
			"Getrennte Teile sind erlaubt, aber die Massenberechnung behandelt sie als "
			"einen Koerper — meist ist eine Zerlegung in mehrere Shapes gewollt.",
			"Pruefen, ob die Teile eigene Koerper sein sollen."));

	// --- Vertex-Limit
	if (in.mVertices->size() > in.mVertexLimitPerHull && in.mDecomposition == nullptr)
		out.push_back(Make(EAssetIssue::VertexCountOverLimit, EAssetSeverity::Warning,
			Fmt("%zu Vertices, Grenze fuer eine konvexe Huelle ist %u", in.mVertices->size(), in.mVertexLimitPerHull),
			"Eine konvexe Huelle mit sehr vielen Punkten macht jede Support-Abfrage teuer "
			"(§14.1) — und die meisten Punkte liegen ohnehin im Inneren.",
			"Konvex zerlegen (Decompose) oder die Huelle mit Toleranz vereinfachen."));

	// --- kleine Dreiecke
	{
		uint below = 0;
		float tol2 = in.mCollisionTolerance * in.mCollisionTolerance;
		for (const IndexedTriangle &t : *in.mTriangles)
		{
			if (t.mIdx[0] >= in.mVertices->size() || t.mIdx[1] >= in.mVertices->size() || t.mIdx[2] >= in.mVertices->size()) continue;
			const Vec3 &a = (*in.mVertices)[t.mIdx[0]];
			const Vec3 &b = (*in.mVertices)[t.mIdx[1]];
			const Vec3 &c = (*in.mVertices)[t.mIdx[2]];
			float longest = Max((b - a).LengthSq(), Max((c - b).LengthSq(), (a - c).LengthSq()));
			if (longest < tol2) ++below;
		}
		if (below > 0)
			out.push_back(Make(EAssetIssue::TrianglesBelowTolerance, EAssetSeverity::Warning,
				Fmt("%u Dreiecke kleiner als die Kollisionstoleranz (%.4g m)", below, (double)in.mCollisionTolerance),
				"Solche Dreiecke liegen unter dem linearen Slop und tragen faktisch nichts "
				"zur Kollision bei — sie kosten nur Speicher und BVH-Tiefe.",
				"Mesh vereinfachen (Decimate) oder die Details in die Textur verlegen."));
	}

	// --- Mesh als dynamischer Body
	if (in.mIntendedDynamic)
		out.push_back(Make(EAssetIssue::MeshAsDynamicBody, EAssetSeverity::Error,
			"Dreiecksnetz soll ein DYNAMISCHER Koerper werden",
			"Ein Netz hat keine Innenseite: die Narrowphase kann fuer Netz gegen Netz keine "
			"Durchdringungstiefe bestimmen. Deshalb sind Meshes nur statisch (oder kinematisch) zulaessig.",
			"Konvex zerlegen und als Compound aus konvexen Huellen verwenden — genau dafuer "
			"ist die Zerlegung da."));

	// --- Skalierung
	{
		const Vec3 &s = in.mIntendedScale;
		bool non_uniform = Abs(s.x - s.y) > 1.0e-4f || Abs(s.y - s.z) > 1.0e-4f;
		bool negative = s.x < 0.0f || s.y < 0.0f || s.z < 0.0f;
		if (in.mShape != nullptr && !in.mShape->IsValidScale(s))
			out.push_back(Make(EAssetIssue::InvalidScaleForShape, EAssetSeverity::Error,
				Fmt("Skalierung (%.3f, %.3f, %.3f) ist fuer dieses Shape ungueltig", (double)s.x, (double)s.y, (double)s.z),
				"Kugeln und Kapseln duerfen nur uniform skaliert werden (§9.1/§9.2) — sonst "
				"waere die Stuetzfunktion keine Kugel mehr.",
				"Shape::MakeScaleValid() benutzen oder eine Huelle statt einer Kapsel verwenden."));
		else if (negative || (non_uniform && in.mShape == nullptr))
			out.push_back(Make(EAssetIssue::InvalidScaleForShape, EAssetSeverity::Info,
				Fmt("Skalierung (%.3f, %.3f, %.3f)%s%s", (double)s.x, (double)s.y, (double)s.z,
					negative ? " ist gespiegelt" : "", non_uniform ? " und nicht uniform" : ""),
				"Eine Spiegelung dreht die Umlaufrichtung der Flaechen (A27) — das ist erlaubt, "
				"aber jede Stelle im Code muss es beruecksichtigen.",
				"Wenn moeglich im DCC 'Freeze Transform' und ohne Spiegelung exportieren."));
	}

	// --- Zerlegungsqualitaet
	if (in.mDecomposition != nullptr)
	{
		float dev = in.mDecomposition->VolumeError();
		if (Abs(dev) > in.mMaxHullVolumeDeviation)
			out.push_back(Make(EAssetIssue::HullVolumeDeviation, EAssetSeverity::Warning,
				Fmt("Huellenvolumen weicht um %+.1f %% vom Original ab (%zu Huellen)",
					(double)dev * 100.0, in.mDecomposition->mHulls.size()),
				"Zu grobe Zerlegung: die Kollisionsform ist deutlich dicker als das sichtbare "
				"Modell — Spieler bleiben an Luft haengen.",
				"mMaxHulls erhoehen oder mConcavityThreshold senken; fuer Props lohnt CoACD."));
	}

	// --- Traegheit
	if (in.mShape != nullptr)
	{
		MassProperties mp = in.mShape->GetMassProperties();
		float ix = mp.mInertia(0, 0), iy = mp.mInertia(1, 1), iz = mp.mInertia(2, 2);
		float mn = Min(ix, Min(iy, iz)), mx = Max(ix, Max(iy, iz));
		if (mn > 0.0f && mx / mn > in.mMaxInertiaRatio)
			out.push_back(Make(EAssetIssue::ExtremeInertiaRatio, EAssetSeverity::Warning,
				Fmt("Traegheits-Eigenwertverhaeltnis %.1f (Grenze %.0f)", (double)(mx / mn), (double)in.mMaxInertiaRatio),
				"Sehr langgestreckte oder duenne Koerper sind numerisch heikel: der Solver "
				"muss sehr unterschiedliche Groessenordnungen in einer Matrix mischen (§13.4).",
				"Koerper gedrungener modellieren, oder mInertiaScale/OverrideMassProperties "
				"benutzen und die Traegheit bewusst begrenzen."));
	}

	return out;
}

std::string AssetValidator::Report(const std::vector<AssetIssue> &inIssues)
{
	if (inIssues.empty()) return "Keine Beanstandungen.\n";
	std::string out;
	for (const AssetIssue &i : inIssues) out += i.ToString();
	return out;
}

bool AssetValidator::HasErrors(const std::vector<AssetIssue> &inIssues)
{
	for (const AssetIssue &i : inIssues) if (i.mSeverity == EAssetSeverity::Error) return true;
	return false;
}

std::string AssetIssue::ToString() const
{
	const char *tag = mSeverity == EAssetSeverity::Error ? "FEHLER " : (mSeverity == EAssetSeverity::Warning ? "WARNUNG" : "HINWEIS");
	std::string out = std::string("[") + tag + "] " + mWhat + "\n";
	out += "          Warum: " + mWhy + "\n";
	out += "          Fix:   " + mFix + "\n";
	return out;
}

} // namespace Talos
