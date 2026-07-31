# TALOS Viewer (S16)

Der eigenständige Debug-Viewer. Kein GL-Kontext, kein Fenster — er läuft dort,
wo die Fehler passieren: auf dem Buildserver, im CI, über SSH.

> Determinismus-Bugs und Tunneling debuggt man nicht im Spiel-Renderer. Man
> braucht die Aufzeichnung, weil der Fehler in Frame 4.712 passiert und man ihn
> 200 Frames vorher schon sehen will. — EDD §12.1

## Aufzeichnen

```cpp
#include "TalViewer/Recorder.h"

StreamOutFile file("session.talrec");
DebugRendererRecorder rec(file);

for (uint t = 0; t < ticks; ++t)
{
    system.Update(1.0f / 60.0f, 1, &temp, &jobs);
    rec.BeginFrame((float)t / 60.0f, camera);
    system.DrawBodies(&rec, settings);   // oder DrawAll(&rec)
    rec.EndFrame();
}
rec.Finish();                            // schreibt Index + Trailer
```

Live an einen laufenden Viewer statt in eine Datei:

```cpp
TcpSink sink;
sink.Connect("127.0.0.1", 9000);
DebugRendererRecorder rec(sink);
// ... pro Frame einmal sink.Flush()
```

Fertiges Beispiel: `Samples/RecordDemo.cpp`
(`./build/RecordDemo out.talrec 240` bzw. `--tcp 127.0.0.1 9000`).

## Abspielen

```
./build/talviewer --info    session.talrec
./build/talviewer --play    session.talrec [--reverse] [--from N] [--to M] [--ascii]
./build/talviewer --step    session.talrec          # Enter = weiter, r = Richtung, q = Ende
./build/talviewer --shot    session.talrec 120 bild.ppm --width 960 --height 540 --solid
./build/talviewer --verify  session.talrec          # Abnahme S16
./build/talviewer --serve   9000 live.talrec        # Live-Stream mitschreiben
```

Kamera: `--yaw`, `--pitch`, `--dist` (ohne Angabe wird die Szene automatisch
eingerahmt). Filter: `--body <index>`, `--island <index>`, `--keep-untagged`.

## Was der Viewer kann

| Punkt aus §12.4 | Umsetzung |
|---|---|
| Recorder-Stream | `DebugRendererRecorder` → Datei oder TCP, Geometrie per Content-Hash dedupliziert |
| Netzwerk-Streaming | `TcpSink` / `TcpSource`, `--serve` schreibt live mit |
| Zeitleisten-Scrubbing | `RecordSession::GetFrame(N)` über die Offset-Tabelle, ohne Vorlauf |
| vorwärts **und rückwärts** | `Timeline::Restart(reverse)` + `Step()` |
| Einzelschritt | `--step` |
| Shape-Isolation, Filter nach BodyID/Island | `Tag`-Chunks + `RecordFilter` |
| Freikamera | `ViewCamera::sOrbit` / `sFrame`, im CLI `--yaw/--pitch/--dist` |
| Standbild | Software-Rasterizer mit Z-Buffer → PPM, plus ASCII-Vorschau fürs Terminal |

## Abnahme

`--verify` spielt die Aufzeichnung auf **drei** Wegen ab — vorwärts, rückwärts
und per Zufallszugriff — und vergleicht **Frame-Hashes**, nicht Bilder:

```
Abnahme S16 an session.talrec (240 Frames)
  vorwaerts 240 Frames, rueckwaerts 240 Frames -> identisch
  Zufallszugriff (jeder 7. Frame) -> identisch
ABNAHME BESTANDEN
```

Dieselben Prüfungen laufen als Unit-Tests (`UnitTests/ViewerTests.cpp`, Suite
„S16 Viewer") und in `ci.sh`.

## Datenrate

| Aufzeichnung | Größe (240 Frames) | pro Frame |
|---|---|---|
| `DrawAll()` vor A25 (Linien pro Frame) | 88,8 MiB | 379 KiB |
| `DrawAll()` mit persistenten Batches (A25) | 42,6 MiB | 182 KiB |
| schlanke Auswahl (ohne Trägheitsellipsoid, Convex-Radius, Broadphase) | **5,4 MiB** | **23 KiB** |

Wer lange Sessions aufzeichnet, schaltet die teuren Punkte ab — `DrawAll()` ist
der Diagnose-Maximalfall, nicht die Standardeinstellung. Kompression und
Delta-Kodierung zwischen Frames gibt es bewusst nicht (A26).

## Grenzen

- **Kein Text im Bild.** `DrawText3D` wird aufgezeichnet und im CLI ausgegeben,
  aber nicht gerastert — ein Bitmap-Font gehört nicht in eine Physik-Engine.
- **PPM statt PNG.** Kein Kompressions-Abhängigkeit im Kern; `pnmtopng`,
  ImageMagick oder drei Zeilen Python wandeln es um.
- **Der Rasterizer ist ein Diagnosewerkzeug**, kein Renderer: flaches
  Lambert-Shading, keine Schatten, keine Transparenz, kein Anti-Aliasing.
