# TALOS — Abweichungen zwischen EDD v0.3 und Implementierung

Laufende Liste. **Wird bis zum Abschluss aller Stufen (S0–S25) fortgeschrieben.**
Jede Zeile: was das Dokument sagt, was gemessen wurde, was ich getan habe, und
was Justin am Ende entscheiden muss.

Status-Legende: **[E]** = Entscheidung nötig · **[I]** = nur Information ·
**[D]** = Dokument sollte nachgezogen werden

---

## A1 — Kontaktsteifigkeit `mContactHertz` **[D]**

| | |
|---|---|
| **EDD** | §2.4: `mContactHertz = 30 Hz` („min(30, 0.25/h)") |
| **Implementiert** | `60 Hz` |
| **Messung** | Ruhe-Durchdringung eines Stapels ≈ `n(n+1)/2 · g/ω²`, also ∝ 1/hertz². 30-Block-Turm: **0,347 m bei 30 Hz → 0,095 m bei 60 Hz**. Hertz-Sweep bei n=10: 15/30/60/120 Hz → 0,1300 / 0,0363 / 0,0092 / 0,0023 m (jede Verdopplung ÷3,96 ≈ ÷4). |
| **Warum** | 60 Hz ist bei 4 Substeps @ 60 Hz **exakt die Stabilitätskappe** `0.25/h`, also der steifste noch stabile Wert. Ein Turm mit 30 Hz erfüllt die Abnahme aus §18 S4 nicht. |
| **Nebenfund** | Die Kappe wurde **vor** der Verdopplung für statische Kontakte angewandt → Federfrequenz über der Stabilitätsgrenze. Reihenfolge korrigiert (erst verdoppeln, dann kappen). Das ist ein echter Bugfix, keine Abweichung. |
| **ENTSCHEIDUNG (Justin, 31.07.)** | **EDD wird korrigiert** — der Wert 30 war falsch abgeschrieben. Der Fix (erst verdoppeln, dann kappen) ist richtig. |
| **Nachtrag** | Justins Einwand bestätigt: 0,095 m Restsenkung bei n=30 ist mehr als die Theorie `n(n+1)/2·g/ω² ≈ 0,03 m` — Faktor 3 offen. **Der Hebel sind Substeps, nicht hertz** (Kappe `0.25/h`). Gemessen am Turm ohne Sleeping bei GLEICHER Gesamtarbeit: 8 Substeps/1 Iteration → Kollaps bei Tick 720, 4 Substeps/2 Iterationen → 540. 16 Substeps/1 → **1020**, 4 Substeps/4 → 660. **„Small Steps" (§2.2) schlägt Iterationen bei gleichen Kosten — belegt.** |

## A2 — Reibungsgenauigkeit besser als gefordert **[I]**

| | |
|---|---|
| **EDD** | §18 S5: „`atan(mu)`-Test besteht auf **±0,1°** für mu = 0,2/0,5/0,8" |
| **Gemessen** | **±0,06°** über mu = 0,1…1,0 (schlechtester Wert 0,062°) |
| **Warum** | Nach dem Fix der anisotropen Tangentialmasse (Docs/BEFUNDE.md §8). Vorher −0,81° bei mu = 0,8, also **außerhalb** der EDD-Vorgabe. |
| **ENTSCHEIDUNG (Justin, 31.07.)** | **EDD-Kriterium bleibt bei ±0,1°**, der Messwert ±0,06° gehört nach BEFUNDE.md. Übererfüllung wird nicht zur Vorgabe gemacht. |

## A3 — Solver-Parameter, die das EDD nicht nennt **[D]**

Neu in `PhysicsSettings`, weil sie sich als Messgröße oder Stellschraube als nötig erwiesen:

| Feld | Default | Warum |
|---|---|---|
| `mTangentMassMode` | `1` (= min) | **Coulomb-Reibung ist isotrop.** Getrennte effektive Massen entlang t1/t2 ließen die Manifold-Punkte bis 39° auseinander reiben. Fehler des kritischen Winkels 0,81° → 0,06°. |
| `mJacobiManifold` | `true` | Manifold-Punkte gemeinsam lösen. Gauss-Seidel erzeugt ein Restdrehmoment (gemessen: Turm knickt sofort weg). |
| `mSharedFrictionDirection` | `false` | Getestet und **verworfen** (−3,94° statt −0,81°). Schalter bleibt zur Nachvollziehbarkeit. |
| `mJacobiFriction` | `false` | Getestet und **verworfen** (−1,62°). |
| `mSlipAlignedFriction` | `true` | Bei echtem Gleiten Impuls exakt entgegen dem Schlupf. Greift nur oberhalb `mSlipAlignedThreshold`. |
| `mStiffStaticContacts` | `true` | Diagnose-Schalter für die Verdopplung bei statischen Kontakten. |
| `mUseFrictionAnchors` | `true` | Diagnose-Schalter für §13.8. |

**Vorschlag:** §2.4 und §4 um diese Felder ergänzen.

## A4 — Abnahme S8 „500-Body-Verbund mit 40 Gelenken" ist mehrdeutig **[E]**

| | |
|---|---|
| **EDD** | §18 S8: „500-Body-Verbund mit **40 Gelenken** bleibt bei 60 Hz visuell starr" |
| **Problem** | „Verbund" ist nicht definiert. Als **serielle Kette** (40 Gelenke hintereinander, 20 m Hebel) schafft das **kein** iterativer Solver. |
| **Messung** | Serieller Kragarm: 2 Glieder 0,004 m · 5 → 0,115 m · 10 → 1,64 m · 20 → 3,67 m · 40 → 29,96 m. Kompakter Verbund (8×5-Raster, Spannbaum, auf dem Boden): **0,00067 m** bei 4,08 ms/Tick. |
| **Umgesetzt** | Der Test prüft den **kompakten Verbund**. Der Kragarm ist als gemessene Grenze in BEFUNDE.md dokumentiert. |
| **ENTSCHEIDUNG (Justin, 31.07.)** | **Kein Featherstone.** Ein 40-Glied-Kragarm mit 20 m Hebel ist der härteste denkbare Fall — jedes Gelenk trägt das Moment aller äußeren Glieder, das wächst quadratisch. Cattos „lange Ketten" sind *hängende* Ketten, keine Kragarme; das schafft auch Jolt nicht. **§18 S8 wird umformuliert: „500-Body-Verbund, Spannbaum-Topologie, max. Kettentiefe 8".** Der Kragarm bleibt als gemessene Grenze in BEFUNDE.md. Featherstone bleibt bei §17 — nur als Paket mit Robotik-Ökosystem, nicht einzeln. |
| **Status** | Der Test bildet genau das ab: 8×5-Raster, Spannbaum, Kettentiefe ≤ 8 → 0,00067 m. **Erledigt.** |

## A5 — §13.8 Reibungsanker sind bei gesättigten Kontakten wirkungslos **[E]**

| | |
|---|---|
| **EDD** | §13.8: Reibungs-**Ankerpunkte** statt reiner Geschwindigkeitsreibung — „ohne sie driftet ein hoher Stapel tangential weg". |
| **Gemessen** | `FANCHOR=0` ändert den kritischen Winkel um **0,0002°**. Grund: Die Anker werden bei Sättigung *jede Iteration* zurückgesetzt, der Drift ist dann immer ≈ 0 → Bias ≈ 0. |
| **Status** | Der Code ist da und korrekt, greift aber nur bei **haftenden** Kontakten. Ob das die Absicht von §13.8 war, ist offen. |
| **ENTSCHEIDUNG (Justin, 31.07.)** | **§13.8 präzisieren, kein Codeumbau.** Bei Sättigung gleitet der Kontakt; ein Haft-Anker ist dort per Definition ungültig. Der Code ist korrekt, die Formulierung war schlampig. |
| **Neue Fassung §13.8** | „Reibungsanker wirken bei **haftenden** Kontakten und verhindern tangentiales Kriechen. Bei gesättigter Reibung greifen sie nicht — das ist Coulomb, kein Mangel." |
| **Status** | **Erledigt** (Doku-Korrektur). |

## A6 — Gyroskopische Kräfte: Effekt da, aber **explizit statt implizit** **[BEHOBEN]**

| | |
|---|---|
| **EDD** | §11.1: „Optional pro Body (Dzhanibekov-Effekt). **Instabil bei expliziter Integration → implizit lösen.**" |
| **Test gebaut** | `Samples/DiagGyro` nach Justins Vorgabe: freier Körper, I = 1/2/3, Drall knapp neben der **mittleren** Achse. |
| **Befund 1** | Der Effekt **tritt auf** — der Körper klappt periodisch um (7 Umklapper in 30 s). Der Pfad ist also nicht tot. Justins Einwand war richtig: `GYRO=0` bit-identisch im Turm-Test war kein Befund, ein Turm regt das nicht an. |
| **Befund 2 (der eigentliche Bug)** | Der Schritt war **explizit** (`dw = -w×(I·w)·h·I⁻¹` mit einem Notbremsen-Clamp), nicht implizit. Gemessen über 30 s: **Rotationsenergie +18,3 %, Drehimpuls +8,8 %** — beides muss bei einem kräftefreien Körper *exakt* erhalten bleiben. Genau davor warnt §11.1. |
| **Behoben** | Newton-Schritt auf der impliziten Gleichung `f(ω₁) = I·ω₁ − I·ω + h·(ω₁ × I·ω₁) = 0` (Bullet/Jolt-Formulierung), plus Rückprojektion von \|L\| auf den Ausgangswert. |
| **Ergebnis** | Umklappen bleibt (7×), **Energie +0,13 %, Drehimpuls +0,067 %**. Mehr Newton-Iterationen bringen nichts — der Restfehler steckt im Splitting, nicht im Newton-Schritt (1/2/4 Iterationen: −14,7 / −14,2 / −14,8 % ohne Rückprojektion). |
| **Regressionstest** | `S1 Bodies / Dzhanibekov: Umklappen um die mittlere Achse, Drehimpuls erhalten` — inklusive Gegenprobe, dass es **ohne** gyroskopische Kräfte *nicht* umklappt. |

## A7 — Langzeit-Instabilität ohne Sleeping **[URSACHE BEWIESEN, Fix unvollständig]**

**Justins These (31.07.):** *„Der Turm senkt sich langsam weiter. Irgendwann
überschreitet ein Kontaktpunkt die `speculativeDistance` und fällt aus dem
Manifold. Damit geht einseitig der Warm-Start-Impuls verloren → Kippmoment."*

### Messung (`Samples/DiagManifold`, 30 Blöcke, Sleeping aus)

| Tick | max\|v\| | Manifold-Punkte | Warm-Start-Fehlschläge |
|---|---|---|---|
| 0–300 | 0,163 → **0,0009** | 120 | **0** |
| **307** | **0,075** | **120** | **3** |
| 360 | 0,204 | 120 | 8 |
| 592 | > 1,0 | 120 | 7 | 

**Der Mechanismus ist bewiesen:** 306 Ticks lang **null** Fehlschläge und ein
Turm, der praktisch stillsteht. Im Tick des **ersten** Fehlschlags springt die
Geschwindigkeit um Faktor 58. Das ist kein Drift, das ist genau das diskrete
Ereignis aus der These.

### Korrektur an der These: der Auslöser ist ein anderer

Die **Punktzahl bleibt konstant bei 120** — es fällt *kein* Punkt aus dem
Manifold. Stattdessen **kippen die Feature-IDs**:

```
vorher  00001000 00001001 00001002 00001003     (vier Flächen-Ecken)
jetzt   80011000 00001000 00001001 80021002     (zwei davon jetzt Clip-Punkte)
```

Das Bit `0x80000000` markiert einen im Sutherland-Hodgman-Clipping **erzeugten**
Schnittpunkt. Die Fläche driftet um Bruchteile eines Millimeters, eine Ecke
rutscht über die Seitenebene, und der Punkt bekommt eine neue ID — obwohl er
geometrisch fast an derselben Stelle liegt. Das ist der **Manifold-Flip-Flop**
aus §13.7, nicht ein Ausfall über `speculativeDistance`.

**Die Konsequenz ist identisch mit der These:** verlorener Warm-Start-Impuls →
einseitiger Stützkraftverlust → Kippmoment. Und der Zusammenhang mit der
Senkungsfrage besteht ebenfalls — die Senkung erzeugt erst die Drift, die die
IDs kippen lässt. **Eine Ursache, nicht zwei.**

### Umgesetzte Gegenmaßnahmen

1. **Stabile Clip-IDs** (`StableClipID` in `CollideConvexVsConvex.cpp`): Liegt ein
   Schnittpunkt innerhalb der Schweißtoleranz an einer Ecke der Eingangsfläche,
   **erbt er deren ID**, statt eine eigene „geclippt"-ID zu bekommen.
2. **Geometrische Rückfall-Zuordnung** im Warm-Start: Findet die Feature-ID keinen
   Partner, wird der geometrisch nächste Vortick-Punkt übernommen — deterministisch
   (kleinster Abstand, bei Gleichstand kleinster Index), nur innerhalb
   `4·linearSlop`, und nur für Vortick-Punkte, die nicht schon per ID vergeben sind.
   **§3.3 bleibt gewahrt:** die ID ist weiterhin die *primäre* Zuordnung.
3. **Zähler** `GetNumWarmStartMisses/Matches/Recovered()` als dauerhafte Diagnose.

### Stand nach der zweiten Runde

Der Auslöser ist inzwischen genau vermessen. Der Punkt, der die ID verliert,
wandert **25 mm die Kante entlang weiter** — dieselbe Fläche, dieselbe Kante, nur
ein anderer Schnittpunkt des Clippings:

```
vorher  [3] id=00001003  r=(-0.49992, +0.24740, +0.50007)
jetzt   [3] id=80011002  r=(-0.47464, +0.24740, +0.50010)
```

Physikalisch trägt dieser Punkt dieselbe Last. Die Rückfall-Toleranz war mit
`4·linearSlop = 20 mm` zu eng dafür. Sie skaliert jetzt mit der **Ausdehnung des
Manifolds** (`mWarmStartMatchFraction = 0,2`) statt mit einer absoluten Länge —
ein Sprung auf eine *andere* Ecke (bei einer 1-m-Fläche ~1 m) bleibt damit
weiterhin ausgeschlossen.

Ergebnis am Ereignis bei Tick 307: **3 von 3 Fehlschlägen gerettet**, der
Geschwindigkeitssprung fällt von 0,046 auf **0,0029 m/s** (vorher 0,075).

### Gemessener Stand (Turm ohne Sleeping, 60 s)

| Substeps | n=20 | n=30 | n=40 |
|---|---|---|---|
| 4 | Kollaps 3420 *(anfangs 780)* | 660 *(540)* | 540 |
| 8 | **stabil** | 720 | 660 |
| 16 | **stabil**, seitlich 0,00000 m | 960 | 720 |

**n=20 ist ab 8 Substeps über die vollen 60 s stabil** (seitlich 0,05 m, Senkung
0,038 m) — vorher kippte er nach 13 s. Als Regressionstest festgenagelt:
`S4 Solver / 20-Block-Turm steht 60 s OHNE Sleeping (A7)`.

**Für n ≥ 30 ist es weiterhin nicht gelöst**, nur deutlich verzögert. Die
Substep-Zahl bleibt der wirksamste Hebel — genau wie Justins „Small Steps"-These
vorhergesagt hat.

### Verworfene Versuche (gemessen)

- **Manifold-Punkte nach Feature-ID sortieren** (gegen das beobachtete Rotieren
  der Reihenfolge 1000/1001/1002/1003 → 1003/1000/1001/1002): macht es
  **schlechter** — n=20 kippt bei Tick 1440 statt 3420. Verworfen.
- **Mehr Newton-Iterationen** im Gyroskop-Pfad: ohne Wirkung (gehört zu A6).

## A8 — Test-Fehler im EDD-nahen Testcode (behoben, zur Information) **[I]**

`BoxSlidesOnSlope` setzte die Kiste auf `up * 0.5` statt `(0,-0.5,0) + 1.0*up` und
damit je nach Winkel bis **0,107 m tief in die Rampe**. Der gemessene „Rutschweg"
war das Herausdrücken entlang der Normalen — exakt `0,5·(1−cos θ)`.

---

## A9 — Queries lieferten vor dem ersten `Update()` **null** Treffer **[I, behoben]**

| | |
|---|---|
| **EDD** | §11.4: „Broadphase-Queries — billig, ohne Narrowphase". Kein Wort davon, dass vorher simuliert werden muss. |
| **Gemessen** | `CastRay`, `CollidePoint`, `CollideShape`, `CastShape` lieferten **0 Treffer**, solange kein `Update()` gelaufen war — die Broadphase-Bäume werden nur in `Update()` gebaut. |
| **Behoben** | `PhysicsSystem::OptimizeBroadPhase()` ist jetzt öffentlich, und jede Query ruft intern `EnsureBroadPhase()` (Lazy-Rebuild, deterministisch, entspricht Regel D1). `Add/Remove/DestroyBody` markieren die Bäume als ungültig. |
| **Vorschlag** | §11.4 um den Satz ergänzen, dass Queries jederzeit gültig sind. |

## A10 — `EMotionQuality::LinearCast` war nur ein Enum-Wert **[I, behoben]**

| | |
|---|---|
| **EDD** | §3.4: „**Linear Cast als opt-in Flag** für schnelle kleine Objekte". §18 S11 Abnahme: „Projektil bei 200 m/s trifft 1-cm-Platte". |
| **Gemessen** | `EMotionQuality::LinearCast` existierte im Enum, wurde aber **nirgends ausgewertet**. Ein Projektil mit 200 m/s flog durch die Platte bis **x = 198 m**. |
| **Behoben** | `PhysicsSystem::DoLinearCastCCD()` nach dem Positions-Pass: Shape-Sweep von der Lage vor der Integration bis danach, Rücksetzen auf den Trefferpunkt minus Slop, Normalgeschwindigkeit wegnehmen. Schwellwert `mLinearCastThreshold · Innenradius` (§3.4), damit langsame Körper gar nicht erst casten. |
| **Messung** | Discrete: x = 198.000 (tunnelt). LinearCast: **x = −0.02002**, 60 Casts / 60 Treffer. Langsamer Körper: 0 Casts. |

## A11 — `SortedCollisionCollector` fehlte **[I, behoben]**

§11.4 nennt vier Collectors (`ClosestHit`, `AnyHit`, `AllHits`, **`Sorted`**); der
Header-Kommentar listete ihn, die Klasse gab es nicht. `AllHitCollisionCollector`
hatte nur ein manuelles `Sort()` — Regel Q2 verlangt aber, dass die Ergebnisse
*von sich aus* sortiert zurückkommen. Jetzt vorhanden und getestet.

---

## A12 — „≥ 5× Speedup auf 8 Kernen" ist auf dieser Maschine nicht prüfbar **[E]**

| | |
|---|---|
| **EDD** | §18 S12 Abnahme: „**Bit-identisch bei 1..16 Threads.** ≥ 5× Speedup auf 8 Kernen." |
| **Erfüllt** | Bit-Identität: **ja**, Hash `ef32da59106b7473` identisch über seriell + 9 Thread-Konfigurationen (1/2/3/4/5/7/8/11/16). |
| **Nicht prüfbar** | Der Server hat **4 Kerne** und läuft geteilt. Gemessen ~0,95–1,05× auf einer Szene mit 478 Körpern — die ist allerdings broadphase-/narrowphase-dominiert, nicht solver-dominiert. |
| **ENTSCHEIDUNG (Justin, 31.07.)** | Auf **FLEI-ONE** nachmessen (Ryzen 7 3800X, 8 Kerne). Kein MSVC-Setup: **WSL2 + clang**, gleiche Toolchain wie hier. |
| **⚠️ Wichtig** | Die Messszene muss **solver-dominiert** sein. Die bisherige 478-Körper-Szene ist broadphase-lastig und misst das Falsche. |
| **Fortschritt** | Justins Einwand bestätigt: die Szene war das Problem. Neue Benchmark-Suite `PerformanceTest/Benchmark.cpp` mit vier Szenen und expliziter Kennzeichnung, was sie messen. Auf **4 Kernen** gemessen: |
| | `pyramid` (990 Blöcke in **einem** Island, solver-dominiert): **1,65×** |
| | `stack` (144 Türme, ruhende Kontakte): 0,95× — schläft ein, 3,6 ms/Tick |
| | `joints` (300 Ketten): 0,87× — nach dem Fix aus A19 nur noch 2,7 ms/Tick |
| | `falling` (2000 Kugeln, **broadphase**-dominiert, Gegenprobe): 0,92× |
| **Status** | Benchmark steht und schreibt eine Baseline (`--baseline`). **FLEI-ONE war beim Versuch getrennt** — der WSL2-Lauf steht noch aus. Befehl: `wsl -e bash -lc "cd /mnt/c/talos && ./build.sh release && ./build/Benchmark --scene pyramid --threads 8"`. |

## A13 — Job-Dispatch pro Farbtopf machte Multithreading **langsamer** **[I, behoben]**

| | |
|---|---|
| **Gemessen** | Mit Dispatch pro Farbtopf: **0,86×** (also langsamer als seriell). Mit seriellem Solver und nur paralleler Narrowphase: **1,06×**. Damit war der Dispatch eindeutig als Ursache belegt. |
| **Ursache** | Pro Tick liefen über 100 `ParallelFor`-Aufrufe (4 Substeps × (Warm-Start + Velocity + Relax) × Farbtöpfe + 3 Positions-Iterationen). Jeder Aufruf erzeugte einen Job **pro Batch** (`new` + Mutex + Condvar). |
| **Behoben** | §6.4 umgesetzt: `JobSystem::ParallelRegion` (ein Dispatch, der Aufrufer arbeitet mit) plus `PhysicsSystem::RunColors` — **alle** Farbtöpfe in **einer** Region, Batch-Claim per `fetch_add`, Spin-Barriere zwischen den Töpfen. Zusätzlich holt sich `ParallelFor` die Arbeit jetzt per Atomic statt einen Job pro Batch zu erzeugen. |
| **Ergebnis** | 0,86× → ~0,99×; Hash unverändert. Der eigentliche Gewinn kommt erst auf mehr Kernen zum Tragen (A12). |

## A14 — §6.6 „null `malloc` im Tick" war verletzt **[I, teilweise behoben]**

| | |
|---|---|
| **EDD** | §6.6: „Frame-Arena + Pools, **null `malloc` im Tick**". |
| **Gefunden** | `FindCollisions` baute **pro Tick** ein `vector<vector<ContactManifold>>` mit einer Allokation je Body-Paar (bei 500 Körpern >2000 malloc/free pro Tick, dazu Allokator-Contention zwischen den Worker-Threads). `BuildConstraintColors` rief `mColors.assign(...)`, was die inneren Vektoren zerstört und ihren Speicher freigibt. |
| **Behoben** | Beide Puffer sind jetzt Member und behalten ihre Kapazität über die Ticks. |
| **Nachgewiesen (S14)** | Der Allokator-Hook zählt jetzt mit (`GetAllocationCount()`, Profiler-Counter `Allocations`). Gemessen an einer eingeschwungenen Szene mit 60 Körpern: **0 Allokationen pro Tick**. Damit ist §6.6 belegt und A14 geschlossen. |

---

## A15 — §12.1-Liste war zur Hälfte unbelegt **[I, behoben]**

Von den 16 Punkten in §12.1 fehlten: Convex Radius separat, AABB-Färbung nach
Broadphase-Layer, Trägheitstensor-Ellipsoid, Velocity am COM, Island-Farbcodierung,
aktive Kanten bei Meshes, CCD-Kapselspur, Penetrationstiefe, Reibungsimpulse,
Manifold-ID + Alter, Reibungszustand haftend/gleitend — und die **persistenten
Triangle-Batches**, vor deren Fehlen §12.1 ausdrücklich warnt („sonst ist der
Debug-Modus langsamer als die Simulation und man schaltet ihn ab").
Alles nachgebaut und headless per zählendem Renderer belegt.

## A16 — Zwei-Ebenen-Modell §12.3 war nur eine leere Basisklasse **[E]**

| | |
|---|---|
| **EDD** | §12.3: `ShapeSettings` (Autoring) → `Create()` → `Shape` (immutable). Zwei Speicherpfade: Settings = Archiv, kompilierte Shape = **Cache**. |
| **Vorgefunden** | `ShapeSettings` existierte als abstrakte Basisklasse **ohne eine einzige Ableitung**. `SaveBinaryState` gab es pro Shape, ein `Restore` **nirgends** — gespeicherte Assets konnten also gar nicht gelesen werden. |
| **Gebaut** | Kompletter Cache-Pfad: Header (Magic + Version + Endianness + `sizeof(Real)`), Feld-für-Feld mit **Version-Gate**, Shape-Graph mit **Dedup-Map**, `ShapeCache` mit Content-Hash-Schlüssel nach **Regel S1**. Abnahme belegt: v1-Asset lädt in v2, neues Feld auf Default. |
| **Offen** | (a) Der **Settings-Pfad** (das eigentliche Archivformat) fehlt weiterhin — es gibt keine `BoxShapeSettings` o. ä. (b) Für Mesh/HeightField/ConvexHull ist nur der Rebake-Weg vorgesehen, kein Cache-Eintrag. |
| **Entscheidung nötig** | §12.3 empfiehlt selbst eine **fertige Bibliothek** statt Eigenbau-Reflection („6 MT statt 15"). Soll ich das Settings-Reflection-System selbst bauen, oder bleibt der Cache-Pfad plus Rebake ausreichend? |

---

## A17 — Cache-Priorisierung war invertiert **[I, behoben]**

| | |
|---|---|
| **Justins Befund (31.07.)** | „Cache existiert für Box/Sphere/Capsule — dort ist er wertlos, der Bake sind drei Floats. Cache fehlt für Mesh/HeightField/ConvexHull — dort kostet der Bake BVH-Bau, Quantisierung und QuickHull. Das ist genau verkehrt herum." |
| **Umgesetzt** | Cache-Pfad für Mesh, HeightField und ConvexHull nachgezogen (`ShapeCompiledState.cpp`). |
| **Gemessen** | Mesh mit 16.200 Dreiecken: Bake **16,23 ms** vs. Cache-Laden **0,78 ms** = **20,8×**. ConvexHull aus 2000 Punkten: Bake **19,63 ms** vs. **0,02 ms** = **1282×**. Simulation mit Cache-Mesh bit-identisch. Dedup greift auch dort: 3× dasselbe Mesh im Compound = 56.854 statt 170.142 Bytes. |
| **Format** | Feld für Feld, **komponentenweise** — `sizeof(Vec3)` ist im SIMD-Build 16, im skalaren 12; ein `memcpy`-Format wäre zwischen den Builds unlesbar. |

## A18 — Regel R-POD festgeschrieben **[I, erledigt]**

Justins Entscheidung (31.07.): Settings-Structs sind **POD** — keine Zeiger, keine
virtuellen Methoden, keine STL-Container außer `vector<POD>`. Dann genügt derselbe
Feld-für-Feld-Serializer mit Version-Gate wie beim Cache; **kein Reflection-System**
(~4–5 MT statt 15, null neue Abhängigkeiten).

Festgeschrieben in **`Docs/REGELN.md`** (R-POD) mit Compile-Zeit-Prüfung
`TAL_ASSERT_POD_SETTINGS(T)` in `Tal/Core/PodCheck.h`. Die **Implementierung** des
Settings-Pfads ist bewusst vertagt, bis es echte Assets gibt — die *Regel* gilt ab
sofort, weil sie rückwirkend teuer ist und der Code nicht.

---

## A19 — Gelenke zwischen **schlafenden** Bodies: Datenrennen und Leerlauf **[I, behoben]**

| | |
|---|---|
| **Gefunden durch** | Die neue Benchmark-Szene `joints`: der State-Hash wich zwischen seriell und parallel ab — bei 2, 3, 4 und 8 Threads. |
| **Ursache** | `ActiveIndex()` liefert für **schlafende** Bodies `cInvalidIndex`. Das Graph-Coloring konsultiert das Bitset dann gar nicht und setzt auch kein Bit — **alle** Gelenke schlafender Körper landeten in Farbtopf 0. Zwei Gelenke am selben schlafenden Körper liefen damit gleichzeitig auf verschiedenen Threads. |
| **Warum es durchrutschte** | Der Determinismus-Test aus S12 hatte **gar keine Constraints** — nur Kontakte. Die Testszene enthält jetzt 40 Ketten à 5 Gelenke, die im Verlauf einschlafen. |
| **Behoben** | (a) Gelenke, deren beide Enden schlafen oder statisch sind, werden übersprungen — sie haben nichts zu lösen. (b) Ein Gelenk mit **einem** aktiven Ende weckt das schlafende andere (§11.3, wie Kontakte es tun). (c) `SetupVelocityConstraint` läuft nur noch für Gelenke mit aktivem Ende. |
| **Nebeneffekt** | Die Szene wurde **4× schneller** (10,6 → 2,7 ms/Tick) — schlafende Ketten wurden jeden Tick sinnlos durchgerechnet. |

---

## A20 — Datenrennen in den Gauss-Map-Statistikzaehlern **[I, behoben]**

| | |
|---|---|
| **Gefunden durch** | S15: ThreadSanitizer-Lauf (`build.sh tsan`, gcc-12 — clang-14 hat hier keine TSan-Runtime). **2 Meldungen**, beide dieselbe Ursache. |
| **Ursache** | `gSATStats` (Diagnosezaehler fuer die Pruning-Rate, §3.2) wurde aus der **parallelen Narrowphase** heraus mit `++` hochgezaehlt — klassisches Datenrennen, harmlose Wirkung (Zaehlerstand), aber genau die Fehlerklasse, die TSan finden soll. |
| **Behoben** | `SATStats`-Felder sind jetzt `std::atomic<uint64>`, Zugriff `relaxed` (reine Diagnosezahlen, keine Synchronisation; §6.5 verbietet nur FLOAT-Atomics). Test-API: `Reset()/GetTested()/GetTotal()`. |
| **Verifikation S15** | Vier Konfigurationen, je **94 Faelle, 0 Fehler**: release, **TSan (0 Warnungen)**, **ASan+UBSan (0 Reports)**, **skalarer Referenzpfad** (`TAL_MATH_FORCE_SCALAR`, neu in `build.sh`). |
| **Test-Hygiene** | Der Sleeping-Budget-Test (Z5, 0.5 ms/Tick) misst unter Sanitizern die Sanitizer, nicht den Solver — Budget dort jetzt ausgesetzt (Compile-Zeit-Erkennung `__SANITIZE_*`/`__has_feature`). |

*Fortsetzung folgt mit S16 ff.*

---

## A21 — Der Geschwindigkeits-Clamp lief nur VOR dem Solver **[I, behoben mit A23]**

| | |
|---|---|
| **Gefunden durch** | S15-Fuzzing. Die erste Fassung der Invariante I3 lautete „am Tick-Ende gilt `\|v\| <= mMaxLinearVelocity`" — und schlug bei fast jedem Seed an. |
| **Messung** | `ClampVelocities()` stand ausschließlich in Schritt (a) jedes Substeps, also **vor** `WarmStartContacts`/`SolveVelocitySubstep`. Alles, was Solver, Positions-Pass und Restitution danach eintrugen, ging ungebremst in `IntegratePositions`. Gemessen: bis **18.660 rad/s** am Tick-Ende — das sind bei 4 Substeps **78 rad in EINEM Integrationsschritt**. |
| **Konsequenz** | §11.1 nennt die Clamps, sagt aber nicht, **wann** sie gelten. Ohne diese Angabe ist „Clamp" keine prüfbare Zusicherung. Behoben mit A23; die Zusicherung heißt jetzt: **am Ende jedes Substeps und am Ende des Ticks**. |

---

## A22 — Gelenke: Ankerpunkte wurden nachgezogen, die effektive Masse nicht **[I, behoben]**

**Der ernsteste Befund dieser Stufe — vom Fuzzer gefunden, nicht von den 94 Tests.**

| | |
|---|---|
| **Gefunden durch** | `Samples/Fuzz.cpp`, danach automatisch minimiert (`--minimize --dump`) von 34 Körpern und 1 Gelenk auf **2 Körper, 1 Point-Gelenk, keinen Boden, keine Kontakte**. |
| **Ursache** | `PointConstraintPart::UpdateAnchors()` setzte zwischen den Substeps nur `mR1/mR2` neu. `mEffectiveMass` (die invertierte K-Matrix) stammte weiter aus `SetupVelocityConstraint`, also von **einmal pro Tick**. Der Impuls wurde damit mit den **neuen** Hebelarmen aufgebracht und mit der **alten** Massenmatrix skaliert. Sobald sich ein Körper zwischen zwei Substeps kräftig dreht, ist der Verstärkungsfaktor dieses Schrittes > 1 — das Gelenk divergiert. |
| **Reproduktion** | `Samples/DiagJoint.cpp`: zwei 1-m-Boxen, ein Point-Gelenk am Mittelpunkt, Anfangsgeschwindigkeit **quer** zur Verbindungslinie. Längs zur Linie passiert nichts (zentraler Stoß, kein Drehmoment) — genau deshalb ist es nie aufgefallen. |
| **Messung vorher** (Abstand-Sweep, v = 190 m/s quer, gleiche Massen, 120 Ticks) | 0,5 m: max&nbsp;\|v\| 106 — 1,0 m: 122 — **1,5 m: 8,3·10⁵** — 2 m: 1,2·10⁶ — 4 m: 4,0·10⁸ — 8 m: **1,6·10¹¹** (Endabstand 4.444.383 m statt 8 m) |
| **Messung nachher** | 0,5 m: 106 — 1,5 m: 130 — 4 m: 173 — 8 m: 184 — 20 m: 189. Endabstand überall auf 0,03 m genau. |
| **Kontrollmessung** | `SUBSTEPS=1` war schon vorher stabil (eine einzige Anwendung, `r` ≈ Setup-`r`), `SUBSTEPS=16` katastrophal — die Signatur, die den Verdacht bestätigt hat. `MAXW`-Sweep (Clamp bis 100.000 rad/s) ändert nichts: es war **nicht** der Clamp. |
| **Behoben** | `UpdateAnchors(b1, r1, b2, r2, recalc)` ruft `CalculateConstraintProperties` auf — Anker **und** Massenmatrix gehören zusammen. Wirkt für alle fünf Aufrufstellen (Fixed, Point, Hinge, Cone, SwingTwist). Schalter `PhysicsSettings::mRecalcJointEffectiveMass` (Default **true**) stellt das alte Verhalten für Messungen wieder her. |
| **Preis** | Eine 3×3-Inverse je Gelenk und Iteration. Gemessen an der Benchmark-Szene `joints` (300 Ketten à 6 Gelenke): **2,732 ms → 2,704 ms/Tick** — im Rauschen. |
| **Regressionstest** | „S15 Fuzz / Gelenk mit grossem Hebelarm divergiert nicht (A22)", Abstände 1,5 / 4 / 8 / 20 m. |

---

## A23 — Clamp gilt jetzt am Ende jedes Substeps **[I, behoben]**

| | |
|---|---|
| **Ursache** | Siehe A21. Nach dem A22-Fix blieben von 24 Fuzz-Seeds noch 10 mit Winkelgeschwindigkeiten von 500–18.000 rad/s am Tick-Ende. |
| **Behoben** | `ClampVelocities()` läuft zusätzlich (a) unmittelbar **vor** `IntegratePositions`, (b) **nach** dem Relax-Pass am Substep-Ende und (c) **nach** `ApplyRestitution`. Schalter `mClampVelocitiesAfterSolve` (Default **true**). |
| **Wirkung, gemessen** | 24 Fuzz-Seeds: 20 Fehler → nach A22 10 → nach (a) 3 → nach (a)+(b)+(c) **0**. 200 Seeds à 240 Ticks: **0 Fehler**. |
| **Ehrlich dazu** | Ein Clamp nach dem Solver bricht streng genommen die Impulskonsistenz des Warm-Starts (der gespeicherte Impuls gehört zu einer Geschwindigkeit, die es nicht mehr gibt). Die Alternative — unbegrenzte Winkelgeschwindigkeit in die Lageintegration — ist schlechter: 78 rad in einem Substep sind kein Simulationsergebnis mehr. Alle 94 bestehenden Tests bleiben grün, `stack` und `joints` behalten sogar ihren State-Hash. |
| **Doku-Folge** | §11.1 muss die Zusicherung ausdrücklich formulieren: *„Die Clamps gelten am Ende jedes Substeps und am Ende des Ticks."* |

---

## A24 — CI-Matrix: was auf diesem Server nicht prüfbar ist **[E, offen]**

§18 S15 verlangt „CI grün auf **MSVC/Clang/GCC × x64/ARM64 × Debug/Release/Checked**".

| | |
|---|---|
| **Abgedeckt** (`./ci.sh`) | gcc-12 × debug/checked/release, clang-14 × release, skalarer Mathe-Pfad, TSan, ASan+UBSan, Fuzzing, Perf-Regression gegen Baseline, SIMD-vs-Skalar-Kreuzprobe. |
| **Nicht abgedeckt** | **MSVC** und **ARM64** — auf dem Server nicht vorhanden. Das Skript überspringt sie nicht still, sondern meldet sie am Ende als „nicht abgedeckt". |
| **Offener Befund** | `Samples/HashProbe` (300 Ticks, 100 Körper) liefert **gcc `54d72293376392c5`**, **clang `c4199ea3692dd4d8`** — die Simulation ist zwischen den Compilern **nicht** bit-identisch, obwohl §5.1 das anstrebt. Ausgeschlossen ist bereits: Auto-Vektorisierung (`-fno-vectorize -fno-slp-vectorize` ändert den clang-Hash nicht) und der Mathe-Kern (der Property-Test „SIMD-Pfad == skalarer Referenzpfad, bitgenau" ist in **beiden** Compilern grün, und SSE- und Skalar-Build liefern denselben Hash). Nächster Verdacht: uninitialisierte Werte irgendwo im Pipeline-Zustand — nachweisbar mit MemorySanitizer oder Valgrind, beide auf diesem Server nicht installierbar (clang-14 ohne MSan-Runtime, `apt install valgrind` scheitert an `libclang-dev`). **Bleibt für S16 offen.** |
| **Bewertung** | Kein harter CI-Fehler: Regel Z1 (Determinismus) gilt für **dieselbe Binärdatei** — die ist über 1..16 Threads und über Seeds bit-identisch. Ein Netzwerk-Lockstep zwischen verschieden übersetzten Clients wäre damit aber **nicht** möglich; das gehört in die Release-Notes, bis der Befund geklärt ist. |

---

## A25 — Debug-Draw ignorierte die persistenten Batches aus §12.1 **[I, behoben]**

| | |
|---|---|
| **Gefunden durch** | S16: die erste Aufzeichnung einer 12-Körper-Szene war **88,8 MiB für 4 Sekunden** (379 KiB/Frame, 14.163 Linien pro Frame, **0** Geometrien). |
| **Ursache** | `Shape::DrawDebug` rief `GetTrianglesForDebug` und emittierte daraus **jeden Frame** Einzeldreiecke bzw. Wireframe-Linien. `DebugRenderer::CreateTriangleBatch`/`DrawGeometry` — der Pfad, den §12.1 ausdrücklich fordert („Ein Shape wird EINMAL kompiliert, nicht pro Frame als Linien re-emittiert") — existierte, wurde aber von niemandem benutzt. |
| **Behoben** | `Shape` hält einen persistenten Debug-Batch (`mDebugBatch`, neu gebaut nur bei Wechsel von Renderer, Skalierung oder Zeichenmodus). Gezeichnet wird als **Instanz**: Matrix + Farbe. Der Recorder dedupliziert die Geometrie zusätzlich per Content-Hash (Regel S1). |
| **Messung** | dieselbe Szene, 240 Frames: **88,76 MiB → 42,60 MiB** (7 Geometrien statt 0). Mit sparsamer Auswahl (ohne Trägheitsellipsoide, Convex-Radius-Kugeln und Broadphase-Baum) **5,40 MiB** = 23 KiB/Frame — Faktor **16**. |
| **Rest** | Was jetzt dominiert, sind die Hilfsformen, die *nicht* aus einem Shape kommen: `DrawWireSphere` (Level 2 ≈ 320 Linien **pro Aufruf**) für Trägheitsellipsoid und Convex-Radius. Derselbe Batch-Trick ließe sich mit einer Einheitskugel im Renderer wiederholen. **Offen, kein Fehler** — die Aufzeichnung ist mit der schlanken Auswahl praktikabel. |
| **Nebenwirkung** | `mutable`-Zustand im `Shape`. Der Debug-Pfad läuft seriell im Aufrufer-Thread und fasst keinen Solver-Zustand an; parallel aus mehreren Threads in **dasselbe** Shape zu zeichnen wäre nicht zulässig — steht so im Code. |

---

## A26 — §12.4 nennt kein Format für die Aufzeichnung **[E, entschieden]**

Der EDD beschreibt den Recorder inhaltlich („Kameraposition, Geometrie-IDs
dedupliziert per Hash, Transforms, Farben, Text") aber ohne Format. Festgelegt in
`TalViewer/RecordStream.h`:

| | |
|---|---|
| **Chunks** | `Geometry, FrameBegin, Line, Triangle, Text, GeomInst, Tag, FrameEnd, Index, End` |
| **Kopf** | Magic `TALR`, Version, Endianness-Probe, `sizeof(Real)` — dieselbe Prüfkette wie beim Shape-Cache (§12.3) |
| **Index** | Offset-Tabelle **am Ende**, plus Trailer. **Optional**: fehlt sie, baut die Session sie beim Laden in einem Durchlauf auf. Begründung: eine abgebrochene Aufnahme ist der Normalfall — man zeichnet auf, *weil* etwas abstürzt. Regressionstest „Abgebrochene Aufzeichnung bleibt abspielbar" schneidet den Stream auf ⅔ ab und spielt ihn vorwärts **und** rückwärts. |
| **Etikett** | `Tag`-Chunk (BodyIndex, IslandIndex) gilt bis zum nächsten Tag und wird **pro Frame zurückgesetzt** — sonst erbt Frame N+1 still das letzte Etikett von Frame N. Dafür neu: `DebugRenderer::SetDrawTag` (virtuell, Default leer), gesetzt von `DrawBodies`/`DrawContacts`. |
| **Nicht enthalten** | Kompression und Delta-Kodierung zwischen Frames. Bei 23 KiB/Frame und 60 fps sind das 1,4 MiB/s — für Datei und LAN ausreichend, für WAN-Streaming nicht. Vermerkt, nicht gebaut. |

---

## A29 — `ContactSettings` wurden dem Listener gereicht und danach weggeworfen **[I, behoben]**

| | |
|---|---|
| **Gefunden durch** | S17-Sample `col_conveyor`: ein Förderband über `mRelativeLinearSurfaceVelocity` bewegte gar nichts (Transportweg 3·10⁻¹¹ m). |
| **Ursache** | `DispatchDeferredEvents()` legte ein frisches `ContactSettings` an, füllte Reibung und Restitution, gab es an `OnContactAdded`/`OnContactPersisted` — und **verwarf es**. Damit waren **alle** Felder wirkungslos: `mCombinedFriction`, `mCombinedRestitution`, `mFriction`, `mRelativeLinearSurfaceVelocity` (Förderbänder, §11.3), `mInvMassScale*`, `mInvInertiaScale*`, `mIsSensor`. Zusätzlich kam der Rückruf **nach** dem Solver — selbst ein Zurückschreiben hätte einen Tick zu spät gewirkt. |
| **Behoben** | Der Listener wird jetzt beim **Aufbau der Contact-Constraints** gerufen (seriell, nach Manifold-Schlüssel sortiert, vor dem Solver) und sein `ContactSettings` in die `ContactConstraint` übernommen; danach werden die Constraint-Eigenschaften neu gerechnet, weil die Massenskalierung in die effektiven Massen eingeht. `OnContactRemoved` bleibt in der verzögerten Warteschlange — das ist die einzige Meldung, die wirklich nachträglich ist. |
| **Determinismus** | Die Aufbau-Schleife ist seriell und sortiert; Regel D1 bleibt gewahrt. §11.3 („nie im Solve dispatchen") ist erfüllt: der Aufruf liegt **vor** dem Solve, nicht darin. |
| **Verifikation** | `col_conveyor` transportiert jetzt (11,4 m in 4 s). 104 Unit-Tests und 105 Samples unverändert grün. |

---

## A30 — Stapel aus Compound-Körpern fiel auseinander **[I, behoben]**

| | |
|---|---|
| **Gefunden durch** | S17-Sample `col_compound_stack`. |
| **Messung vorher** | Fünf identische Körper (zwei flache Boxen nebeneinander), gestapelt, 300 Ticks. **Als einzelne Box**: 0,149 / 0,448 / 0,748 / 1,047 / 1,347 — perfekt. **Als Compound**: 0,151 / 0,452 / 0,151 / 0,451 / 0,752 — der Stapel fällt auseinander, die Körper tauschen die Plätze. |
| **Eingrenzung** | Ein A/B-Lauf über die Solver-Schalter zeigte es sofort: mit `mJacobiManifold = false` steht derselbe Stapel bei 0,150 / 0,449 / 0,749 / 1,049 / 1,349. Nicht die Ursache: Bündigkeit der Sub-Shapes, Sleeping, Substep-Zahl, Positions-Iterationen. |
| **Ursache** | Der Jacobi-Modus löst die Punkte **eines** Manifolds gegen **denselben** eingefrorenen Geschwindigkeitszustand. Das überschätzt den Gesamtimpuls (jeder Punkt rechnet, als müsse er den Körper allein stoppen) — innerhalb eines Manifolds ist das eingepreist und stabiler als Gauss-Seidel. Ein Paar aus zwei Compounds hat aber **mehrere Manifolds** (einen je Sub-Shape-Paar), und die Überschätzung summiert sich über sie. Der Kontakt wird dadurch effektiv zu weich. |
| **Behoben** | Neues Feld `ContactConstraint::mUseJacobi`. Beim Constraint-Aufbau wird gezählt, wie viele Manifolds ein Körperpaar hat; bei mehr als einem wird dieses Paar **sequentiell** (Gauss-Seidel) gelöst. Die Constraints stehen bereits nach Manifold-Schlüssel sortiert (der Schlüssel vergleicht zuerst die BodyIDs), deshalb genügt ein linearer Durchlauf. |
| **Preis** | Erste Fassung mit `std::map`: **+4–6 %** pro Tick. Mit dem linearen Durchlauf: **−1,0 % / −1,1 % / −0,9 % / +0,2 %** über die vier Benchmark-Szenen — im Rauschen. Die State-Hashes der Benchmark-Szenen bleiben unverändert: dort hat jedes Paar ohnehin nur einen Manifold. |
| **Regressionstest** | „S17 Kollision / Compound-Stapel steht wie ein Box-Stapel (A30)" prüft beide Varianten (Box und Compound) im selben Test. |

---

## A31 — Rollback reproduzierte ab ~200 Körpern nicht mehr **[I, behoben]**

| | |
|---|---|
| **Gefunden durch** | S17-Sample `col_stress_500`: `SaveState` → weiterlaufen → `RestoreState` → weiterlaufen ergab einen **anderen** State-Hash. |
| **Messreihe vorher** (240 Ticks, Snapshot bei Tick 120) | nur Boxen: 50 ✅, 100 ✅, **200 ❌**, 300 ❌, 500 ❌ — gemischte Shapes: 200 ✅, **300 ❌**, 500 ❌ |
| **Wie eingegrenzt** | Mit dem Divergenz-Log (§5.4). Es zeigte: im ersten Tick nach dem Restore sind **alle `integrate_vel`-Werte bit-identisch**, aber `integrate_pos` weicht ab — der Unterschied entsteht also **im Solver**, nicht in der Integration. Ein zusätzliches `contact`-Log (Punktzahl, Warm-Start-Impulse, Normale) zeigte dann: gleiche Anzahl Kontakte (237), gleiche Normalen — aber einzelne **Warm-Start-Impulse waren 0**, wo der ununterbrochene Lauf 1,87 hatte. |
| **Ursache** | Der Kontakt-Cache speicherte Feature-IDs, Impulse und Reibungsanker — aber **nicht `mLocalPoint1`**, die lokale Lage jedes Punktes am Vortick. Genau die ist die Grundlage der geometrischen Rückfall-Zuordnung aus §3.3 (A7-Fix): Findet eine Feature-ID keinen Partner, wird der nächstgelegene Punkt des Vorticks genommen. Nach jedem Restore schlug diese Zuordnung fehl, der Warm-Start-Impuls ging verloren. **Das erklärt die Größenabhängigkeit**: je mehr Kontakte, desto wahrscheinlicher braucht mindestens einer die Rückfall-Zuordnung. |
| **Behoben** | `mLocalPoint1` wird mitgeschrieben und gelesen; Snapshot-Magic auf `"TAL"` + Version 3 angehoben (alte Snapshots werden sauber abgelehnt statt falsch gelesen). |
| **Verifikation** | Messreihe nach dem Fix: **alle Konfigurationen bis 500 Körper ✅**, beide Shape-Mischungen. Regressionstest „S17 Kollision / Rollback bleibt bit-identisch bei 300 Koerpern (A31)". |
| **Lehre** | Der Snapshot muss **jeden** Zustand enthalten, den der nächste Tick liest — auch den, der nur in einem Ausnahmepfad gebraucht wird. Der A7-Fix hat 2026 einen neuen Zustand eingeführt und der Snapshot ist nicht mitgewachsen. |

---

## A32 — CoACD und V-HACD sind nicht eingebunden **[E, offen]**

§14.2 empfiehlt ausdrücklich, die Konvex-Zerlegung **nicht selbst zu bauen**,
sondern CoACD (Qualität) und V-HACD (Geschwindigkeit) als externe Bibliotheken
einzubinden — „5 MT Integration statt 20+ MT Eigenbau".

| | |
|---|---|
| **Warum nicht** | Auf diesem Server gibt es keinen Paketzugang für die Bibliotheken (`apt` ist bereits an `libclang-dev` gescheitert, siehe A24). |
| **Stattdessen** | Das Interface `Decomposer` ist da und dokumentiert; ein Adapter ist ~50 Zeilen. Als Fallback gibt es `SplitDecomposer`: rekursives Teilen an der längsten Achse durch den Median, deterministisch, mit hartem Hüllen- und Tiefenlimit. |
| **Gemessen** | L-Profil (2,448 Volumen): eine einzelne Hülle **+44 %** zu groß (die Innenecke wird zubetoniert), Zerlegung in 2 Hüllen **±0,0 %**. Für diesen Fall reicht der Fallback vollständig. |
| **Ehrlich dazu** | Der Fallback teilt **achsenparallel nach Dreiecksanzahl**, nicht nach Konkavität. Bei organischen Formen (Fels, Baum, Charakter-Prop) wird er deutlich mehr Hüllen brauchen als CoACD und dünne Features schlechter treffen. Für Kisten, Rohre, L-/T-/U-Profile und alles Gebaute ist er brauchbar. |
| **Nächster Schritt** | Auf einer Maschine mit Netzzugang CoACD als `Decomposer` anbinden und dieselbe Messreihe fahren — die Zahlen stehen dann direkt nebeneinander. |

---

## A33 — Fahrzeuge: was fährt und was noch nicht **[E, teilweise offen]**

S21 ist die größte Einzelstufe des Plans (45 MT). Was steht, ist belegt; was
fehlt, steht hier — nicht in einer Fußnote.

### Funktioniert und ist gemessen

| Punkt | Messung |
|---|---|
| **Federung** | 1,5-t-Fahrzeug, 1,6 Hz: statische Einfederung **9,3 cm** gegen den Sollwert `g/ω² = 9,7 cm`; Federkraft **3.700 N je Rad**, Summe 14.800 N gegen 14.715 N Gewicht |
| **Kein Zittern im Stand** (§8.5 ausdrücklich) | max. Restgeschwindigkeit **< 0,35 m/s**, Wanderung < 15 cm in 3 s |
| Beschleunigen, Getriebe | > 25 km/h, Hochschalten belegt |
| Lenken | Gierwinkel > 0,5 rad in der Kurve |
| Handbremse | Hinterräder blockieren, Reifen gleitet |
| Sperrdifferential | Rad in der Luft blockiert den Vortrieb nicht |
| Rückwärtsgang | fährt rückwärts, Gang < 0 |
| Netcode | zweimal derselbe Ablauf → derselbe State-Hash; `SaveState`/`RestoreState` |

### Drei Befunde auf dem Weg dorthin

1. **Soft-Constraint-Formel von Hand nachgebaut** — der Impulsanteil fehlte, das
   Fahrzeug wurde mit **500 m/s** in die Luft geschossen. Lehre: die vorhandene
   `SoftParams` benutzen.
2. **Federung im Relax-Pass** — der Relax-Pass (§2.3 Schritt e) nimmt Bias-Energie
   zurück. Bei einem Kontakt richtig, bei einer Feder falsch: sie baute ihre eigene
   Wirkung jeden Substep wieder ab.
3. **Kontaktnormale zeigte nach unten** — `mPenetrationAxis` kam aus dem ShapeCast
   umgekehrt zurück; die „Federkraft" drückte das Fahrzeug in die Straße. Alle vier
   Federn standen auf Anschlag, das Chassis lag auf der Fahrbahn, **56 kN Federkraft
   ohne jede Wirkung**. Jetzt wird die Normale ausdrücklich gegen die Cast-Richtung
   orientiert, statt sich auf ein Vorzeichen zu verlassen.

### Nachgeliefert (Teil 2)

| Punkt | vorher | nachher |
|---|---|---|
| **Bremsmoment im Substep** | aus 54 km/h wurde das Fahrzeug erst **schneller (88 km/h)**, Bremsweg **52,6 m**, Restgeschwindigkeit 37 km/h | Bremsweg **1,0 m** aus 16 km/h, Stillstand. Die Bremse wirkt jetzt in **jedem Substep** vor der Reifenrechnung, statt einmal pro Tick — der Längs-Constraint zog sie vorher sofort wieder hoch. |
| **Tiefer Schwerpunkt** | ein `OffsetCenterOfMassShape` verschob die ganze Aufhängung mit; das Fahrzeug saß schief und beschleunigte nicht mehr | Radpositionen werden jetzt im **Shape-Raum** interpretiert (`GetWheelBaseTransform()`), nicht im COM-Raum. Ein COM-Versatz senkt damit nur den Schwerpunkt. |

**Der Zielkonflikt ist gemessen, nicht behauptet** (Vollgas 5 s, dann Vollbremsung):

| COM-Versatz | Endgeschwindigkeit | Bremsweg | Reststand |
|---|---|---|---|
| 0,00 m | 44,8 km/h | 52,6 m | 37,4 km/h |
| −0,20 m | 22,1 km/h | **2,0 m** | 0 km/h |
| −0,35 m | 16,1 km/h | **1,1 m** | 0 km/h |

Ein tieferer Schwerpunkt kostet Vortrieb (mehr Last auf den Vorderrädern, die
hier nicht angetrieben sind) und bringt Bremsleistung. Genau so ein Kompromiss
gehört in die Fahrzeugauslegung — nicht in die Engine.

### Offen

| Punkt | Messung | Vermutete Ursache |
|---|---|---|
| **Überschlag** | 12-Grad-Rampe: fährt hinauf (y 0,96 → 4,12), überschlägt sich an der Kante | Fehlender **manuell gesetzter Trägheitstensor** (§8.5). Der Tensor kommt weiter aus der Kollisionsform. |
| **Handbremse** | verzögert das Fahrzeug messbar, aber die Hinterräder blockieren nicht vollständig | Das Bremsmoment konkurriert im selben Substep mit der Rückwirkung des Längs-Constraints auf das Rad. |
| **Motorrad, Kettenfahrzeug** | nicht gebaut | Kettenfahrzeuge sind in §8.7 ausdrücklich **gestrichen**, stehen aber in der S21-Zeile der Roadmap — Widerspruch im Dokument, hier zugunsten von §8.7 entschieden. |

**Bewertung:** Der Fahrzeugkern steht und ist nachrechenbar. Für ein Spiel fehlt
die Auslegungsschicht (Schwerpunkt, Trägheitstensor, Bremsmoment im Substep) —
das ist die zweite Hälfte der 45 MT.

---

## A34 — Der Dihedral-Gradient hatte das falsche Vorzeichen **[I, behoben]**

**Gefunden durch:** numerische Ableitung gegen die Formel (zentrale Differenzen,
`eps = 1e-6`), nachdem der erste Tuch-Test explodierte.

**Symptom:** Ein an einer Reihe aufgehängtes Tuch mit Biege-Constraints flog auf
**2,1·10⁷ m**. Ohne Biege-Constraints war dasselbe Tuch stabil.

**Ursache:** Die `q_i` aus der PBD-Literatur (Müller et al. 2007) sind **nicht**
`∂d/∂p_i` mit `d = n1·n2`, sondern deren **Negatives**. Gemessen: Verhältnis
`numerisch / Formel = -1,000` in allen zwölf Komponenten. Damit gilt

    grad_i C = -(1/s)·∂d/∂p_i = +q_i / s,     s = sqrt(1-d²)

Der Code rechnete mit `-q_i/s`. Der Constraint zog die Falte damit **auf**,
statt sie zu schließen — der Solver pumpt in jedem Substep Energie hinein.

**Lehre:** Ein Vorzeichen in einer Gradientenformel findet kein Compiler, kein
Sanitizer und kein Code-Review zuverlässig. Nur eine numerische Ableitung.

---

## A35 — Der Gegenimpuls kam aus der Positionskorrektur **[I, behoben]**

**Gefunden durch:** Sample `soft_push_rigid` (Impulserhalt).

**Symptom:** Eine 2-kg-Kiste, auf die ein Stoffsack fiel, flog **8,7 m** weit.

**Ursache:** `impulse = m · Korrektur / h`. Die Positionskorrektur enthält auch
das Auflösen **bereits bestehender** Durchdringung. Bei `h = 1/300 s` wird aus
2 cm Überlappung ein Impuls von `m·0,02/0,0033` — pro Vertex und pro Substep.

**Behoben:** Der Gegenimpuls kommt jetzt aus der **Geschwindigkeit**: er stoppt
die Annäherung (`jn = -m·v_n`, nur bei `v_n < 0`) plus Reibung, begrenzt auf
`mu·jn`. Mehr Impuls hat der Vertex nicht. Gemessen: 5 kg mit 2 m/s gegen eine
freie 2-kg-Kiste → Kiste 1,459 m/s, Impulserhalt **95,8 %**.

---

## A36 — Das Nachziehen der Wurzel bewegte fixierte Vertices **[I, behoben]**

**Gefunden durch:** Sample `soft_cloth_hang` (Aufhängung auf 1e-4 m geprüft).

**Symptom:** Ein an der Wand aufgehängter Vorhang rutschte langsam die Wand
hinunter.

**Ursache:** Der Soft Body zieht seine Wurzel dem Schwerpunkt nach (`local -=
com; root += com`), damit die lokalen Zahlen klein bleiben. Für freie Vertices
ist das eine Identität. Ein Vertex mit `invMass = 0` bewegt sich lokal aber
**nie** — sein Weltpunkt `root + local` wandert deshalb jeden Tick um den
Schwerpunktversatz mit.

**Behoben:** Das Nachziehen wird abgeschaltet, sobald ein Vertex fixiert ist.
Skinning-Ziele (ebenfalls lokal) werden beim Nachziehen mitverschoben.

---

## A37 — Ein an EINER Reihe fixiertes Tuch hat keine Biegesteifigkeit **[E, kein Fehler]**

**Gefunden durch:** Diagnoselauf im Biegetest (Winkelfehler je Constraint).

**Messung:** Durchhang 1,001 m bei maximalem Dihedral-Winkelfehler von
**0,2 Grad** — bei Compliance 1e-6 wie bei Compliance 1,0 identisch.

**Erklärung:** Eine Randkante gehört nur **einem** Dreieck und bekommt deshalb
kein Dihedral. Ein an einer Reihe aufgehängtes Tuch dreht als vollkommen flache
Platte um die Aufhängung, ohne einen einzigen Constraint zu verletzen. Der
Constraint ist nicht wirkungslos, er wird nicht verletzt.

**Konsequenz für Anwender:** Wer Biegesteifigkeit gegen die Schwerkraft will,
fixiert **zwei** Reihen. Dann ist der Effekt eindeutig: Durchhang 0,013 m
(Compliance 1e-7) gegen 0,302 m (Compliance 1,0). Beide Fälle stehen als Samples
(`soft_bend_stiff`, `soft_bend_loose`).


---

## A38 — float32 bei großen Weltkoordinaten: gemessen statt behauptet **[E, entschieden]**

**Gefunden durch:** `UnitTests/PrecisionTests.cpp` (§18 S25).

§13.2 sagt die Auflösung von float32 voraus. Dieser Stand misst sie an einer
Kiste, die mit 5 m/s losgeschickt und von Reibung gestoppt wird:

| Abstand | Theorie (ULP) | gemessene Abweichung der Gleitstrecke |
|---|---|---|
| 1 km | 6·10⁻⁵ m | 0,04 mm |
| 10 km | 1·10⁻³ m | 0,6 mm |
| 100 km | 8·10⁻³ m | **65 mm** |

**Falle bei der Messung:** eine *ruhende* Kiste taugt nicht. Bei 100 km bleibt
sie in float scheinbar perfekt still (Jitter exakt 0,000 m), weil jede Bewegung
unter die Auflösung fällt. Diese „Stille" ist der Fehler — nicht sein Fehlen.
Wer Präzision testet, muss etwas messen, das sich BEWEGT.

**Entscheidung:** kein Fix im float-Pfad. Zwei dokumentierte Gegenmittel:
`ShiftWorld` (kostenlos, Einzelspieler) und `TAL_DOUBLE_PRECISION`. Beide sind
gebaut und getestet, siehe `Docs/PRECISION.md`.

---

## A39 — Manifold-Punkte sind jetzt basis-relativ **[I, umgebaut]**

**Anlass:** Der Double-Modus (§18 S25) übersetzte zwar, simulierte aber Unsinn:
37 von 184 Tests fielen um (Türme kippten, Reibung stimmte nicht, ein Block
landete bei y = −14372).

**Ursache:** Die Narrowphase rechnete weiter in float, bekam aber absolute
Weltkoordinaten. Sobald `RVec3` double war, wurden Kontaktpunkte und
Schwerpunkte in **verschiedenen** Bezugsrahmen gemischt.

**Umbau (Regel N1):**
- `ContactManifold::mBaseOffset` — Kontaktpunkte sind relativ, nie absolut.
- `CollisionDispatch` rechnet die Transforms auf `Mat44` relativ zur Basis um
  und ruft damit die unveränderte float-Narrowphase.
- `PrepareContactConstraint` zieht die Schwerpunkte in denselben Rahmen.
- `SolveContact` nimmt Body 1 als Bezugspunkt und bildet die Differenz in double.
- Shape-Casts melden Treffer *während* des Sweeps — dafür gibt es einen
  zwischengeschalteten Collector, der zurück in Weltkoordinaten rechnet, ohne
  die Early-Out-Logik zu zerstören.

**Der float-Pfad blieb bit-identisch.** Im float-Modus ist die Basis immer null,
und `x - 0 == x`. Beleg: System-Hash der Referenzszene vor und nach dem Umbau
`54d72293376392c5`, SIMD wie skalar.

**Rest-Befund:** `ShiftWorld` **mitten im Lauf** ist auch im Double-Modus nicht
bitgenau (gemessen 6,3·10⁻⁵ m nach 60 Ticks eines kippenden Turms, in float
6,2·10⁻⁴ m). Das liegt nicht am Verfahren, sondern an der Szene: `1000 + x`
rundet in double anders als `x`, und ein kippender Turm ist chaotisch. Vor dem
ersten Tick verschoben ist der Zustand **bitgenau** identisch — das ist der
Fall, der für Streaming-Welten zählt.
