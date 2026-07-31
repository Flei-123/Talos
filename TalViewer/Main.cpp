// TalViewer/Main.cpp — §18 S16: der eigenstaendige Viewer.
//
// Abnahmekriterium des EDD: "Aufgezeichnete Session rueckwaerts abspielbar."
// Deshalb ist `--verify` hier kein Nebenbefehl, sondern der Kern: er spielt die
// Aufzeichnung vorwaerts, rueckwaerts und per Zufallszugriff ab und vergleicht
// die Frame-Hashes.
//
// Aufrufe:
//   talviewer --info datei.talrec
//   talviewer --play datei.talrec [--reverse] [--from N] [--to M] [--ascii]
//   talviewer --step datei.talrec              Einzelschritt (Enter = weiter, r = Richtung)
//   talviewer --shot datei.talrec N bild.ppm [--width 960 --height 540]
//                                              [--yaw 0.6 --pitch 0.45 --dist 30]
//                                              [--body 7 | --island 2] [--keep-untagged]
//   talviewer --verify datei.talrec            Abnahme S16
//   talviewer --serve PORT datei.talrec        Live-Stream empfangen und mitschreiben
#include "Session.h"
#include "SoftRender.h"
#include "Recorder.h"
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <string>
#include <vector>

using namespace Talos;

namespace {

void Usage()
{
	std::printf(
		"TALOS Viewer (S16)\n"
		"  --info   <datei>                        Ueberblick\n"
		"  --play   <datei> [--reverse] [--from N] [--to M] [--ascii]\n"
		"  --step   <datei> [--reverse]            Einzelschritt (Enter weiter, r Richtung, q Ende)\n"
		"  --shot   <datei> <frame> <bild.ppm>     Standbild rendern\n"
		"  --verify <datei>                        Abnahme: rueckwaerts == vorwaerts\n"
		"  --serve  <port> <datei>                 Live-Stream empfangen und mitschreiben\n"
		"Optionen: --width --height --yaw --pitch --dist --body --island --keep-untagged --solid\n");
}

struct Options
{
	uint  mWidth = 960, mHeight = 540;
	float mYaw = 0.6f, mPitch = 0.45f, mDist = -1.0f;
	RecordFilter mFilter;
	bool  mAscii = false;
	bool  mSolid = false;        // Instanzen gefuellt statt Wireframe zeichnen
	bool  mReverse = false;
	long  mFrom = -1, mTo = -1;
};

Options ParseOptions(int argc, char **argv, int inStart)
{
	Options o;
	for (int i = inStart; i < argc; ++i)
	{
		auto next_f = [&]() { return i + 1 < argc ? (float)std::atof(argv[++i]) : 0.0f; };
		auto next_i = [&]() { return i + 1 < argc ? std::atol(argv[++i]) : 0L; };
		if (!std::strcmp(argv[i], "--width")) o.mWidth = (uint)next_i();
		else if (!std::strcmp(argv[i], "--height")) o.mHeight = (uint)next_i();
		else if (!std::strcmp(argv[i], "--yaw")) o.mYaw = next_f();
		else if (!std::strcmp(argv[i], "--pitch")) o.mPitch = next_f();
		else if (!std::strcmp(argv[i], "--dist")) o.mDist = next_f();
		else if (!std::strcmp(argv[i], "--body")) o.mFilter.mBody = (uint32)next_i();
		else if (!std::strcmp(argv[i], "--island")) o.mFilter.mIsland = (uint32)next_i();
		else if (!std::strcmp(argv[i], "--keep-untagged")) o.mFilter.mKeepUntagged = true;
		else if (!std::strcmp(argv[i], "--ascii")) o.mAscii = true;
		else if (!std::strcmp(argv[i], "--solid")) o.mSolid = true;
		else if (!std::strcmp(argv[i], "--reverse")) o.mReverse = true;
		else if (!std::strcmp(argv[i], "--from")) o.mFrom = next_i();
		else if (!std::strcmp(argv[i], "--to")) o.mTo = next_i();
	}
	return o;
}

bool Load(const char *inPath, RecordSession &outSession)
{
	std::string err;
	if (outSession.LoadFile(inPath, err)) return true;
	std::printf("Konnte %s nicht laden: %s\n", inPath, err.c_str());
	return false;
}

void PrintFrameLine(const RecFrame &inFrame)
{
	std::printf("  Frame %5u  t=%8.3f s  %5zu Linien  %5zu Dreiecke  %4zu Instanzen  %3zu Texte  Hash %016llx\n",
		inFrame.mIndex, (double)inFrame.mTime, inFrame.mLines.size(), inFrame.mTriangles.size(),
		inFrame.mInstances.size(), inFrame.mTexts.size(), (unsigned long long)inFrame.Hash());
}

int CmdInfo(const char *inPath)
{
	RecordSession s;
	if (!Load(inPath, s)) return 2;
	std::printf("Aufzeichnung %s\n", inPath);
	std::printf("  Frames        %u\n", s.GetNumFrames());
	std::printf("  Geometrien    %u (dedupliziert)\n", s.GetNumGeometries());
	std::printf("  Dauer         %.3f s\n", (double)s.GetDuration());
	std::printf("  Groesse       %.2f MiB (%.1f KiB/Frame)\n",
		s.GetSizeBytes() / 1048576.0, s.GetNumFrames() ? s.GetSizeBytes() / 1024.0 / s.GetNumFrames() : 0.0);
	std::printf("  Index         %s\n", s.HadIndex() ? "vorhanden" : "fehlt (beim Laden rekonstruiert)");
	RecFrame f;
	if (s.GetFrame(0, f)) { std::printf("  erster Frame:\n"); PrintFrameLine(f); }
	if (s.GetNumFrames() > 1 && s.GetFrame(s.GetNumFrames() - 1, f)) { std::printf("  letzter Frame:\n"); PrintFrameLine(f); }
	return 0;
}

int CmdPlay(const char *inPath, const Options &inOpt)
{
	RecordSession s;
	if (!Load(inPath, s)) return 2;
	Timeline tl(s);
	tl.Restart(inOpt.mReverse);
	if (inOpt.mFrom >= 0) tl.Seek((uint32)inOpt.mFrom);
	uint32 stop = inOpt.mTo >= 0 ? (uint32)inOpt.mTo : (inOpt.mReverse ? 0 : s.GetNumFrames() - 1);

	std::printf("Abspielen %s (%s), Frames %u..%u\n", inPath, inOpt.mReverse ? "rueckwaerts" : "vorwaerts",
		tl.GetPosition(), stop);
	RecFrame f;
	while (tl.Step(f))
	{
		uint32 pos = f.mIndex;
		RecFrame shown = ApplyFilter(f, inOpt.mFilter);
		PrintFrameLine(shown);
		if (inOpt.mAscii)
		{
			Framebuffer fb(inOpt.mWidth / 8, inOpt.mHeight / 8);
			fb.Clear(Color::sBlack());
			AABox b = FrameBounds(shown, s);
			ViewCamera cam = b.IsValid() ? ViewCamera::sFrame(b, inOpt.mYaw, inOpt.mPitch) : ViewCamera();
			SoftRenderer r(fb, cam);
			r.DrawFrame(shown, s);
			std::printf("%s", fb.ToAscii(78, 24).c_str());
		}
		if ((!inOpt.mReverse && pos >= stop) || (inOpt.mReverse && pos <= stop)) break;
	}
	return 0;
}

int CmdStep(const char *inPath, const Options &inOpt)
{
	RecordSession s;
	if (!Load(inPath, s)) return 2;
	Timeline tl(s);
	tl.Restart(inOpt.mReverse);
	std::printf("Einzelschritt. Enter = naechster Frame, r = Richtung umkehren, q = Ende.\n");
	RecFrame f;
	while (tl.Step(f))
	{
		RecFrame shown = ApplyFilter(f, inOpt.mFilter);
		PrintFrameLine(shown);
		Framebuffer fb(120, 60);
		fb.Clear(Color::sBlack());
		AABox b = FrameBounds(shown, s);
		ViewCamera cam = b.IsValid() ? ViewCamera::sFrame(b, inOpt.mYaw, inOpt.mPitch) : ViewCamera();
		SoftRenderer r(fb, cam);
		r.DrawFrame(shown, s);
		std::printf("%s", fb.ToAscii(78, 24).c_str());
		int c = std::getchar();
		if (c == 'q') break;
		if (c == 'r') { tl.SetReverse(!tl.IsReverse()); std::printf("Richtung: %s\n", tl.IsReverse() ? "rueckwaerts" : "vorwaerts"); }
		while (c != '\n' && c != EOF) c = std::getchar();
	}
	return 0;
}

int CmdShot(const char *inPath, uint32 inFrame, const char *inOut, const Options &inOpt)
{
	RecordSession s;
	if (!Load(inPath, s)) return 2;
	RecFrame f;
	if (!s.GetFrame(inFrame, f)) { std::printf("Frame %u gibt es nicht (0..%u)\n", inFrame, s.GetNumFrames() - 1); return 2; }
	RecFrame shown = ApplyFilter(f, inOpt.mFilter);
	// Die Aufzeichnung haelt fest, WIE gezeichnet wurde (Debug-Draw ist per
	// Default Wireframe). Fuer ein Standbild ist gefuellt oft lesbarer.
	if (inOpt.mSolid) for (RecInstance &i : shown.mInstances) i.mDrawMode = (uint8)EDrawMode::Solid;

	Framebuffer fb(inOpt.mWidth, inOpt.mHeight);
	fb.Clear(Color(16, 18, 24));
	AABox b = FrameBounds(shown, s);
	ViewCamera cam;
	if (b.IsValid())
	{
		cam = ViewCamera::sFrame(b, inOpt.mYaw, inOpt.mPitch);
		if (inOpt.mDist > 0.0f) cam = ViewCamera::sOrbit(b.GetCenter(), inOpt.mDist, inOpt.mYaw, inOpt.mPitch);
	}
	SoftRenderer r(fb, cam);
	r.DrawFrame(shown, s);
	if (!fb.WritePPM(inOut)) { std::printf("Konnte %s nicht schreiben\n", inOut); return 2; }
	std::printf("Frame %u -> %s  (%u Dreiecke, %u Linien, %.1f %% der Flaeche bedeckt)\n",
		inFrame, inOut, r.GetDrawnTriangles(), r.GetDrawnLines(), (double)fb.CoveredFraction() * 100.0);
	for (const RecText &t : shown.mTexts)
		std::printf("    Text @ (%.2f, %.2f, %.2f): %s\n", (double)t.mPosition.x, (double)t.mPosition.y, (double)t.mPosition.z, t.mText.c_str());
	return 0;
}

// Die S16-Abnahme. Drei Wege durch dieselbe Aufzeichnung muessen dieselben
// Frames liefern: vorwaerts, rueckwaerts, und Zufallszugriff (Scrubbing).
int CmdVerify(const char *inPath)
{
	RecordSession s;
	if (!Load(inPath, s)) return 2;
	uint32 n = s.GetNumFrames();
	std::printf("Abnahme S16 an %s (%u Frames)\n", inPath, n);

	Timeline tl(s);
	std::vector<uint64> forward, backward;
	RecFrame f;
	tl.Restart(false);
	while (tl.Step(f)) forward.push_back(f.Hash());
	tl.Restart(true);
	while (tl.Step(f)) backward.push_back(f.Hash());

	bool ok = forward.size() == n && backward.size() == n;
	if (ok)
		for (uint32 i = 0; i < n; ++i)
			if (forward[i] != backward[n - 1 - i]) { ok = false; std::printf("  Abweichung bei Frame %u\n", i); break; }
	std::printf("  vorwaerts %zu Frames, rueckwaerts %zu Frames -> %s\n",
		forward.size(), backward.size(), ok ? "identisch" : "UNTERSCHIEDLICH");

	// Scrubbing: jeden 7. Frame direkt anspringen
	bool scrub_ok = true;
	for (uint32 i = 0; i < n; i += 7)
	{
		if (!s.GetFrame(i, f) || f.Hash() != forward[i]) { scrub_ok = false; std::printf("  Sprung zu Frame %u weicht ab\n", i); break; }
	}
	std::printf("  Zufallszugriff (jeder 7. Frame) -> %s\n", scrub_ok ? "identisch" : "UNTERSCHIEDLICH");
	bool all = ok && scrub_ok;
	std::printf("%s\n", all ? "ABNAHME BESTANDEN" : "ABNAHME NICHT BESTANDEN");
	return all ? 0 : 1;
}

// Live-Empfang: nimmt eine Verbindung an, schreibt den Stream 1:1 in eine Datei
// und meldet den Fortschritt. Danach ist die Datei eine normale Aufzeichnung.
int CmdServe(uint16 inPort, const char *inOut)
{
	TcpSource src;
	if (!src.Listen(inPort)) { std::printf("Port %u nicht belegbar\n", (unsigned)inPort); return 2; }
	std::printf("Warte auf Recorder auf Port %u ...\n", (unsigned)src.GetBoundPort());
	if (!src.Accept(60000)) { std::printf("Keine Verbindung innerhalb von 60 s\n"); return 2; }
	std::printf("Verbunden. Schreibe nach %s\n", inOut);

	std::FILE *out = std::fopen(inOut, "wb");
	if (out == nullptr) { std::printf("Konnte %s nicht schreiben\n", inOut); return 2; }
	uint64 total = 0;
	uint8 buf[65536];
	while (!src.IsEOF())
	{
		size_t n = src.ReadSome(buf, sizeof(buf));
		if (n == 0) break;
		std::fwrite(buf, 1, n, out);
		total += n;
		if ((total >> 20) != ((total - n) >> 20))
			std::printf("  ... %llu MiB empfangen\n", (unsigned long long)(total >> 20));
		std::fflush(stdout);
	}
	std::fclose(out);
	std::printf("Empfangen: %llu Bytes -> %s\n", (unsigned long long)total, inOut);
	return 0;
}

} // namespace

int main(int argc, char **argv)
{
	if (argc < 2) { Usage(); return 1; }
	const std::string cmd = argv[1];
	if (cmd == "--info" && argc >= 3) return CmdInfo(argv[2]);
	if (cmd == "--play" && argc >= 3) return CmdPlay(argv[2], ParseOptions(argc, argv, 3));
	if (cmd == "--step" && argc >= 3) return CmdStep(argv[2], ParseOptions(argc, argv, 3));
	if (cmd == "--verify" && argc >= 3) return CmdVerify(argv[2]);
	if (cmd == "--shot" && argc >= 5) return CmdShot(argv[2], (uint32)std::atol(argv[3]), argv[4], ParseOptions(argc, argv, 5));
	if (cmd == "--serve" && argc >= 4) return CmdServe((uint16)std::atoi(argv[2]), argv[3]);
	Usage();
	return 1;
}
