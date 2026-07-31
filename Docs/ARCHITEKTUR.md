# TALOS — Architektur

## Verzeichnisse

| Pfad | Inhalt |
|---|---|
| `Tal/Core` | Grundtypen, Speicher, Jobs, Profiler, Streams, Hash, Determinismus-Log |
| `Tal/Math` | Vec3/Vec4/Mat44/Quat, eigene Trigonometrie, `Real` (float oder double) |
| `Tal/Geometry` | AABox, Ebene, Dreiecks-Hilfen |
| `Tal/Collision` | Broadphase, Narrowphase, Shapes, Collectors, Dispatch |
| `Tal/Physics` | Bodies, MotionProperties, Solver, Islands, Constraints |
| `Tal/Renderer` | Debug-Visualisierung (§12.1) |
| `TalC` | C-API (§18 S24, noch leer) |
| `TalTools` | Asset-Werkzeuge (ConvexHullBuilder) |
| `TalViewer` | Aufzeichnungsformat, Recorder, Session, Software-Rasterizer, `talviewer` |
| `Samples` | 105 Samples + Runner (`talsamples`) + Diagnoseprogramme |
| `UnitTests` | 104 Testfälle, eigenes Mini-Framework |
| `PerformanceTest` | Benchmark mit Baseline-Vergleich |

## Ein Tick von oben nach unten

`PhysicsSystem::Update(dt, steps, temp, jobs)` — pro Kollisionsschritt:

1. **Broadphase aktualisieren** — statischer und dynamischer Baum. Seriell und in
   fester Reihenfolge (Regel D1); AABBs werden um `4·v·dt` aufgeblasen.
2. **Paare finden** — Baum gegen Baum, Ergebnis deterministisch sortiert.
3. **Narrowphase** — pro Paar Manifolds. Konvex/Konvex über SAT mit
   Gauss-Map-Pruning, sonst GJK/EPA. Netz und HeightField sammeln Dreiecke aus
   dem BVH; Kontakte an inaktiven Kanten werden verworfen (A28).
4. **Constraints aufbauen** — Manifolds nach Schlüssel sortiert, Warm-Start-Impulse
   aus dem Kontakt-Cache über Feature-IDs (§3.3), `ContactListener` darf hier die
   `ContactSettings` verändern (A29).
5. **Islands bilden** — Union-Find über Kontakte und Gelenke, Graph-Coloring für
   die parallele Ausführung (§6.2).
6. **Solver** — pro Substep: Geschwindigkeiten integrieren → Warm-Start →
   Velocity-Iterationen mit Bias → Positionen integrieren → Relax-Pass ohne Bias.
   Danach NGS-Positionskorrektur, CCD, Restitution, Impulse speichern.
7. **Nachlauf** — Bounds neu berechnen, Profiler-Zähler, Sleeping, Events.

## Der Solver in einem Satz

TGS Soft mit Substeps: Kleine Schritte schlagen viele Iterationen. Gemessen bei
gleicher Gesamtarbeit — 8 Substeps × 1 Iteration hält einen Turm länger stabil
als 4 Substeps × 2 Iterationen (BEFUNDE §4).

## Determinismus (Z1)

Eigenschaft der Datenstrukturen, nicht der Rechenreihenfolge:

- Graph-Coloring statt Float-Atomics, Atomic-Min beim Union-Find
- Index-IDs statt Zeiger in allen Sortierschlüsseln
- eigene Trigonometrie (`Tal/Math/Trig.cpp`), keine libm im Sim-Pfad
- deterministischer Broadphase-Rebuild, sortierte Query-Ergebnisse (Regel Q2)
- `-ffp-contract=off`, feste Baseline `x86-64-v2`, kein `-ffast-math`

Belegt: bit-identisch über 1–16 Threads, SSE-Pfad == skalarer Pfad
(`talsamples`/`HashProbe`). **Nicht** belegt: gcc gegen clang (A24).

## Speicher

- `TempAllocator` — linearer Scratch-Allokator, pro Tick zurückgesetzt.
  Im eingeschwungenen Zustand: **0 Allokationen pro Tick** (§6.6, mit
  Allokator-Hook belegt).
- Bodies und MotionProperties liegen in eigenen Arrays, Zugriff über `BodyID`
  (Index + Generation) — nie über rohe Zeiger.

## Erweitern

| Aufgabe | Ort |
|---|---|
| Neuer Shape-Typ | `Tal/Collision/Shape/`, `CollisionDispatch` erweitern |
| Neues Gelenk | `Tal/Physics/Constraints/`, Bausteine aus `ConstraintParts.h` |
| Neues Debug-Bild | `DebugRenderer` ableiten — der Recorder ist genau das |
| Neues Sample | `Samples/Samples*.cpp`, ein `REGISTER_SAMPLE` |
