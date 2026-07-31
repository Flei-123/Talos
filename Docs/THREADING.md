# TALOS — Threading-Contract

Was garantiert ist, was verboten ist, und was gemessen wurde.

## Garantien

| Garantie | Belegt durch |
|---|---|
| **Bit-identische Ergebnisse bei 1 bis 16 Threads** | Test „S12 Threads / Bit-identisch bei 1..16 Threads (Z1)" |
| Keine Datenrennen im Solver | ThreadSanitizer-Lauf über die gesamte Testsuite, 0 Warnungen |
| Keine Allokation im eingeschwungenen Tick | Allokator-Hook, Zähler `Counter_Allocations` |
| Query-Ergebnisse deterministisch sortiert | Regel Q2, Sample `query_ray_all_sorted` |

Determinismus kommt **nicht** aus Glück oder aus Locks, sondern aus der
Datenstruktur: Graph-Coloring statt Float-Atomics, Atomic-Min statt „wer zuerst
kommt" beim Union-Find, Index-IDs statt Zeigeradressen in Sortierschlüsseln.

## Was parallel läuft

| Phase | Parallel? | Begründung |
|---|---|---|
| Broadphase-Update | nein | Regel D1: fester Baumaufbau, sonst driftet die Reihenfolge |
| Paarsuche | nein | dito |
| Narrowphase | **ja** | pro Paar unabhängig, Ergebnisse werden danach sortiert |
| Constraint-Aufbau | nein | seriell und sortiert — hier greift auch der ContactListener |
| Velocity-/Position-Solver | **ja** | über Farbtöpfe (Graph-Coloring), eine Parallel-Region je Tick |
| Integration | nein | billig, hält die Reihenfolge fest |
| Sleeping, Events | nein | Reihenfolge ist Teil des Ergebnisses |

Die Parallelregion arbeitet mit **Batch-Claim** (`fetch_add` auf einem
64-Bit-Zähler) und einer Spin-Barriere je Farbtopf. Ein Job **pro Batch** statt
pro Farbtopf war messbar langsamer als seriell (0,86×) — der Aufbau ist deshalb
eine einzige Region über alle Töpfe.

## Regeln für den Aufrufer

1. **`Update()` ist nicht wiedereintrittsfähig.** Ein `PhysicsSystem` gehört
   während des Ticks genau einem Thread.
2. **Kein Body-Zugriff während `Update()`.** Lesen und Schreiben nur davor oder
   danach — die Solver-Phasen verschieben denselben Speicher.
3. **`ContactListener`-Rückrufe kommen seriell** und in deterministischer
   Reihenfolge (nach Manifold-Schlüssel sortiert), also darf der Listener eigenen
   Zustand ohne Sperre führen. `OnContactRemoved` kommt am Tick-Ende aus der
   verzögerten Warteschlange.
4. **`StepListener::OnStep`** läuft am Anfang jedes Kollisionsschritts, seriell.
5. **Der `TempAllocator` gehört einem Thread.** Wer zwei Welten parallel
   simuliert, braucht zwei Allokatoren.
6. **Queries sind lesend und thread-sicher**, solange kein `Update()` läuft.

## Messwerte (4 Kerne, Server)

| Szene | seriell | parallel | Speedup |
|---|---|---|---|
| `pyramid` — 990 Körper in EINEM Island | 109,8 ms | 66,5 ms | **1,65×** |
| `stack` — 144 Türme, viele kleine Islands | 3,61 ms | 3,79 ms | 0,95× |
| `joints` — 300 Ketten | 2,73 ms | 3,12 ms | 0,87× |
| `falling` — 2000 Kugeln (broadphase-dominiert) | 15,6 ms | 17,0 ms | 0,92× |

**Ehrlich dazu:** Parallelisierung hilft nur, wenn ein Island groß genug ist.
Bei kleinen Islands kostet die Synchronisation mehr, als sie einbringt. Die
EDD-Forderung „≥5× auf 8 Kernen" ist auf diesem 4-Kern-Server nicht prüfbar
(A12) — das steht als offener Punkt in `ABWEICHUNGEN.md`, nicht als erfüllt.

## Fallstricke aus der Praxis

- **Gelenke zwischen schlafenden Körpern**: Ein Constraint, dessen Körper
  `cInvalidIndex` als aktiven Index haben, bekam vom Graph-Coloring keinen Topf
  und landete in Topf 0 — zwei solche Gelenke am selben Körper liefen dann
  gleichzeitig (A19). Heute werden sie übersprungen; ein Gelenk mit einem
  aktiven Ende weckt das andere.
- **Diagnosezähler**: Alles, was aus der parallelen Narrowphase gezählt wird,
  muss `std::atomic` sein — auch wenn der Wert „nur Statistik" ist (A20).
  Float-Atomics bleiben verboten (§6.5).
