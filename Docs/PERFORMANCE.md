# TALOS — Performance-Guide

Alle Zahlen gemessen auf dem Entwicklungsserver (4 Kerne, gcc-12, `-O2`,
`x86-64-v2`), `PerformanceTest/Benchmark.cpp`, 60 Ticks nach 60 Ticks Warmlauf,
Minimum aus zwei Wiederholungen.

## Referenzwerte

| Szene | Was sie misst | ms/Tick (seriell) |
|---|---|---|
| `stack` — 144 Türme à 14 Blöcke (2016 Körper) | ruhende Kontakte, Solver | **3,58** |
| `pyramid` — 990 Blöcke in EINEM Island | Graph-Coloring, Solver | **109,6** |
| `joints` — 300 Ketten à 6 Gelenke | reine Constraints | **2,70** |
| `falling` — 2000 Kugeln | Broadphase (Gegenprobe) | **10,6** |

Regression prüfen:

```bash
./build/Benchmark --check PerformanceTest/baseline_ci.txt --tol 0.30
```

Der **State-Hash** wird hart verglichen, die Zeit mit Toleranz. Eine Änderung,
die den Hash verschiebt, ist eine Verhaltensänderung — die will man sehen.

## Was wirklich hilft

1. **Sleeping anlassen.** Ruhende Körper kosten sonst jeden Tick vollen Solve.
   Gemessen an einer Gelenkszene: 10,6 → 2,7 ms/Tick, nachdem schlafende Ketten
   nicht mehr durchgerechnet wurden (A19) — Faktor **4**.
2. **Shape-Cache benutzen.** Ein Mesh mit 16.200 Dreiecken zu backen kostet
   16,2 ms, aus dem Cache zu laden 0,78 ms (**21×**). Eine ConvexHull aus 2000
   Punkten: 19,6 ms gegen 0,02 ms (**1282×**).
3. **Substeps statt Iterationen.** Bei gleicher Gesamtarbeit sind mehr Substeps
   stabiler *und* nicht teurer: 8×1 hält länger als 4×2 (BEFUNDE §4).
4. **Debug-Draw sparsam konfigurieren.** `DrawAll()` ist der Diagnose-Maximalfall.
   Trägheitsellipsoide und Convex-Radius-Kugeln sind je eine Wireframe-Kugel
   **pro Körper und Frame**: in der Aufzeichnung 182 KiB/Frame gegen 23 KiB/Frame
   ohne sie (A25).
5. **Threads nur bei großen Islands.** Siehe `THREADING.md` — bei kleinen Islands
   ist seriell schneller.

## Was nicht hilft

- **Mehr Velocity-Iterationen** gegen einen kippenden Turm. Gemessen: Substeps
  wirken, Iterationen kaum.
- **Härtere Kontaktfedern** über die Stabilitätsgrenze `0.25/h` hinaus. Der
  Solver kappt intern; `mContactHertz = 60` ist bei 4 Substeps @ 60 Hz genau
  dieser Wert (A1).
- **Mehr Gyroskop-Newton-Schritte.** Der Restfehler steckt im Splitting, nicht im
  Newton-Schritt (A6).

## Stellschrauben in `PhysicsSettings`

| Feld | Default | Wirkung |
|---|---|---|
| `mNumSubSteps` | 4 | der wichtigste Hebel für Stabilität; Kosten ~linear |
| `mNumVelocityIterations` | 1 | pro Substep |
| `mNumPositionIterations` | 3 | NGS-Pass gegen Durchdringung, ohne Energieeintrag |
| `mContactHertz` | 60 | Kontaktsteifigkeit; Ruhe-Durchdringung ~ 1/hertz² |
| `mAllowSleeping` | true | siehe oben |
| `mLargeIslandSplitThreshold` | 128 | ab wann ein Island aufgeteilt wird |
| `mUseSpeculativeContacts` | true | verhindert Tunneln ohne echtes CCD |
| `mRecalcJointEffectiveMass` | true | **nicht abschalten** — sonst divergieren Gelenke (A22) |
| `mClampVelocitiesAfterSolve` | true | **nicht abschalten** — sonst integriert der Solver 78 rad in einem Substep (A23) |

## Messen statt raten

```bash
./build/Benchmark --scene pyramid --threads 8      # Speedup einer Szene
./build/talsamples --run col_stack_10              # ein Sample mit Hash
TAL_TEST_RSS=1 ./build/test_talos                  # Speicher pro Test
```

Der Profiler (`Tal/Core/Profiler.h`) liefert Phasenzeiten und Zähler
(aktive Bodies, Manifolds, Kontaktpunkte, Iterationen, **Allokationen — muss 0
sein**) sowie einen Chrome-Trace-Export.

## Grenzen, die gemessen sind

- **Serielle Gelenkketten**: 10 Glieder 1,64 m Fehler, 20 Glieder 3,67 m,
  40 Glieder 29,96 m. Ein kompakter Verbund aus 41 Körpern und 40 Gelenken
  dagegen: 0,00067 m bei 4,08 ms/Tick. Für lange Ketten bräuchte es Featherstone
  (§17.1) — bewusst nicht gebaut (A4).
- **Turm ohne Sleeping**: 20 Blöcke stehen ab 8 Substeps über 60 s. Ab 30 Blöcken
  kippt er nach 660–960 Ticks (A7, offen).
- **Compound gegen Compound**: Paare mit mehreren Manifolds werden sequentiell
  statt im Jacobi-Modus gelöst (A30). Kosten im Rauschen, Nutzen: der Stapel
  steht.
