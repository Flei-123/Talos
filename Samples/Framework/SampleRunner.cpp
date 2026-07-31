// Samples/Framework/SampleRunner.cpp — §18 S17.
//
// Abnahmekriterium des EDD: "Jedes Sample laeuft headless im CI mit
// SaveState/Restore-Hash-Vergleich." Genau das macht der Runner:
//
//   ./build/talsamples --list                Katalog (ausfuehrbare Doku)
//   ./build/talsamples --run <name>          ein Sample
//   ./build/talsamples --all                 ALLE, mit voller Pruefkette
//   ./build/talsamples --category Constraints
//   ./build/talsamples --record <name> out.talrec [ticks]   fuer den Viewer (S16)
//
// Pruefkette je Sample:
//   1. Lauf A       -> Hash, Gesundheitspruefung nach jedem Tick
//   2. Lauf B       -> Hash muss gleich A sein (Z1 Determinismus)
//   3. Rollback     -> SaveState bei der Haelfte, danach RestoreState und noch
//                      einmal bis zum Ende: Hash muss wieder A sein (Z2)
//   4. Erwartung    -> der Check des Samples
#include "Sample.h"
#include "../../TalViewer/Recorder.h"
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <map>

using namespace Talos;

std::vector<Sample> &Talos::GetSamples() { static std::vector<Sample> s; return s; }

namespace {

// Gesundheit: gilt fuer JEDES Sample, unabhaengig von seiner Erwartung.
std::string CheckHealth(SampleContext &ctx, uint inTick)
{
	std::vector<BodyID> ids;
	ctx.mSystem.GetBodyManager().GetBodyIDs(ids);
	for (BodyID id : ids)
	{
		const Body *b = ctx.mSystem.TryGetBody(id);
		if (b == nullptr) continue;
		const RVec3 &p = b->GetPosition();
		char buf[256];
		auto bad = [&](const char *what) {
			std::snprintf(buf, sizeof(buf), "Tick %u, Body %u: %s", inTick, (unsigned)id.GetIndex(), what);
			return std::string(buf);
		};
		if (!IsFinite((float)p.x) || !IsFinite((float)p.y) || !IsFinite((float)p.z)) return bad("Position nicht endlich");
		if (!b->GetRotation().IsFiniteQ()) return bad("Rotation nicht endlich");
		if (Abs(b->GetRotation().LengthSq() - 1.0f) > 1.0e-3f) return bad("Rotation nicht normalisiert");
		if (Abs((float)p.x) > 1.0e4f || Abs((float)p.y) > 1.0e4f || Abs((float)p.z) > 1.0e4f) return bad("aus der Welt geflogen");
		const MotionProperties *mp = b->GetMotionProperties();
		if (mp == nullptr) continue;
		if (!b->GetLinearVelocity().IsFiniteV() || !b->GetAngularVelocity().IsFiniteV()) return bad("Geschwindigkeit nicht endlich");
		if (b->GetLinearVelocity().Length() > mp->mMaxLinearVelocity * 1.01f) return bad("linearer Clamp verletzt");
		if (b->GetAngularVelocity().Length() > mp->mMaxAngularVelocity * 1.01f) return bad("Winkel-Clamp verletzt");
	}
	return std::string();
}

struct RunResult
{
	uint64 mHash = 0;
	std::string mError;
	double mMs = 0.0;
	uint   mBodies = 0;
};

RunResult RunOnce(const Sample &inSample, bool inRollback)
{
	RunResult r;
	SampleContext ctx;
	inSample.mBuild(ctx);
	r.mBodies = ctx.mSystem.GetBodyManager().GetNumBodies();

	// Rollback braucht mindestens einen Tick VOR und einen NACH dem Snapshot.
	// Mit save_at = 0 (bei mTicks == 1) wurde nie gespeichert und RestoreState
	// scheiterte auf einem leeren Puffer — das sah wie ein Serialisierungsfehler
	// aus, war aber der Runner selbst.
	const uint save_at = Max<uint>(1, inSample.mTicks / 2);
	const bool rollback = inRollback && inSample.mTicks >= 2 && inSample.mSkipRollback == nullptr;
	StreamOutBuffer snapshot;
	for (uint t = 0; t < inSample.mTicks; ++t)
	{
		ctx.Step(1);
		std::string health = CheckHealth(ctx, t);
		if (!health.empty()) { r.mError = health; return r; }
		if (rollback && t + 1 == save_at) ctx.mSystem.SaveState(snapshot);
	}
	r.mHash = ctx.mSystem.GetStateHash();

	if (inSample.mCheck)
	{
		std::string e = inSample.mCheck(ctx);
		if (!e.empty()) { r.mError = "Erwartung verletzt -> " + e; return r; }
	}

	if (rollback)
	{
		StreamInBuffer in(snapshot.mData);
		if (!ctx.mSystem.RestoreState(in)) { r.mError = "RestoreState fehlgeschlagen"; return r; }
		for (uint t = save_at; t < inSample.mTicks; ++t) ctx.Step(1);
		if (ctx.mSystem.GetStateHash() != r.mHash) r.mError = "Rollback-Hash weicht ab (Z2)";
	}
	return r;
}

int RunSample(const Sample &s, bool inVerbose)
{
	RunResult a = RunOnce(s, true);
	if (!a.mError.empty())
	{
		std::printf("  %-14s %-42s FEHLER  %s\n", s.mCategory, s.mName, a.mError.c_str());
		return 1;
	}
	RunResult b = RunOnce(s, false);
	if (!b.mError.empty())
	{
		std::printf("  %-14s %-42s FEHLER  (2. Lauf) %s\n", s.mCategory, s.mName, b.mError.c_str());
		return 1;
	}
	if (a.mHash != b.mHash)
	{
		std::printf("  %-14s %-42s FEHLER  Determinismus (Z1): %016llx != %016llx\n",
			s.mCategory, s.mName, (unsigned long long)a.mHash, (unsigned long long)b.mHash);
		return 1;
	}
	if (inVerbose)
		std::printf("  %-14s %-42s ok   %4u Koerper, %4u Ticks, Hash %016llx%s%s\n",
			s.mCategory, s.mName, a.mBodies, s.mTicks, (unsigned long long)a.mHash,
			s.mSkipRollback != nullptr ? "  [ohne Rollback: " : "",
			s.mSkipRollback != nullptr ? s.mSkipRollback : "");
	return 0;
}

const Sample *Find(const char *inName)
{
	for (const Sample &s : GetSamples())
		if (std::strcmp(s.mName, inName) == 0) return &s;
	return nullptr;
}

void List()
{
	std::map<std::string, std::vector<const Sample *>> by_cat;
	for (const Sample &s : GetSamples()) by_cat[s.mCategory].push_back(&s);
	std::printf("TALOS Samples — %zu Stueck in %zu Kategorien\n", GetSamples().size(), by_cat.size());
	for (const auto &kv : by_cat)
	{
		std::printf("\n%s (%zu)\n", kv.first.c_str(), kv.second.size());
		for (const Sample *s : kv.second)
			std::printf("  %-40s %s\n", s->mName, s->mWhat);
	}
}

// Ein Sample fuer den Viewer aufzeichnen — die Bruecke zu S16.
int Record(const Sample &s, const char *inPath, uint inTicks)
{
	SampleContext ctx;
	s.mBuild(ctx);
	StreamOutFile file(inPath);
	DebugRendererRecorder rec(file);
	BodyDrawSettings lean;
	lean.mDrawInertiaEllipsoid = false;
	lean.mDrawConvexRadius = false;
	uint ticks = inTicks > 0 ? inTicks : s.mTicks;
	for (uint t = 0; t < ticks; ++t)
	{
		ctx.Step(1);
		rec.BeginFrame((float)t / 60.0f);
		ctx.mSystem.DrawBodies(&rec, lean);
		rec.ClearDrawTag();
		ctx.mSystem.DrawConstraints(&rec);
		ctx.mSystem.DrawContacts(&rec);
		rec.EndFrame();
	}
	rec.Finish();
	std::printf("Sample '%s': %u Frames, %u Geometrien -> %s (%.2f MiB)\n",
		s.mName, rec.GetNumFrames(), rec.GetNumGeometries(), inPath, rec.GetBytesWritten() / 1048576.0);
	return 0;
}

} // namespace

int main(int argc, char **argv)
{
	std::vector<Sample> &samples = GetSamples();
	if (argc < 2 || std::strcmp(argv[1], "--list") == 0) { List(); return 0; }

	if (std::strcmp(argv[1], "--run") == 0 && argc >= 3)
	{
		const Sample *s = Find(argv[2]);
		if (s == nullptr) { std::printf("Kein Sample '%s' (siehe --list)\n", argv[2]); return 2; }
		std::printf("%s / %s — %s\n", s->mCategory, s->mName, s->mWhat);
		return RunSample(*s, true);
	}

	if (std::strcmp(argv[1], "--record") == 0 && argc >= 4)
	{
		const Sample *s = Find(argv[2]);
		if (s == nullptr) { std::printf("Kein Sample '%s'\n", argv[2]); return 2; }
		return Record(*s, argv[3], argc >= 5 ? (uint)std::atoi(argv[4]) : 0);
	}

	const char *only_category = nullptr;
	if (std::strcmp(argv[1], "--category") == 0 && argc >= 3) only_category = argv[2];
	else if (std::strcmp(argv[1], "--all") != 0) { std::printf("Unbekannte Option %s\n", argv[1]); return 2; }

	std::printf("TALOS Samples — %zu Stueck, headless mit Determinismus- und Rollback-Pruefung\n", samples.size());
	uint failed = 0, run = 0;
	std::string last_cat;
	for (const Sample &s : samples)
	{
		if (only_category != nullptr && std::strcmp(s.mCategory, only_category) != 0) continue;
		if (last_cat != s.mCategory) { std::printf("\n=== %s ===\n", s.mCategory); last_cat = s.mCategory; }
		failed += (uint)RunSample(s, true);
		++run;
		std::fflush(stdout);
	}
	std::printf("\n-------------------------------------------------------------\n");
	std::printf("Samples: %u gelaufen, %u Fehler\n", run, failed);
	return failed == 0 ? 0 : 1;
}
