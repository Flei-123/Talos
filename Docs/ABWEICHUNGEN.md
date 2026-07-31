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
| **Vorschlag** | EDD §2.4 auf `mContactHertz = 60` ändern und die Herleitung `|s| = V/(h·ω²)` aufnehmen. |

## A2 — Reibungsgenauigkeit besser als gefordert **[I]**

| | |
|---|---|
| **EDD** | §18 S5: „`atan(mu)`-Test besteht auf **±0,1°** für mu = 0,2/0,5/0,8" |
| **Gemessen** | **±0,06°** über mu = 0,1…1,0 (schlechtester Wert 0,062°) |
| **Warum** | Nach dem Fix der anisotropen Tangentialmasse (Docs/BEFUNDE.md §8). Vorher −0,81° bei mu = 0,8, also **außerhalb** der EDD-Vorgabe. |
| **Vorschlag** | Nichts ändern. Der Regressionstest nagelt ±0,2° fest (Sicherheitsabstand). |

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
| **Entscheidung nötig** | Soll TALOS serielle Ketten dieser Länge können? Dann braucht es **Featherstone/MultiBody** (§17.1, dort als optional, 60–90 MT). Sonst: Formulierung in §18 S8 präzisieren. |

## A5 — §13.8 Reibungsanker sind bei gesättigten Kontakten wirkungslos **[E]**

| | |
|---|---|
| **EDD** | §13.8: Reibungs-**Ankerpunkte** statt reiner Geschwindigkeitsreibung — „ohne sie driftet ein hoher Stapel tangential weg". |
| **Gemessen** | `FANCHOR=0` ändert den kritischen Winkel um **0,0002°**. Grund: Die Anker werden bei Sättigung *jede Iteration* zurückgesetzt, der Drift ist dann immer ≈ 0 → Bias ≈ 0. |
| **Status** | Der Code ist da und korrekt, greift aber nur bei **haftenden** Kontakten. Ob das die Absicht von §13.8 war, ist offen. |
| **Entscheidung nötig** | Anker auch bei Sättigung mitführen (echter Stick-Slip) oder §13.8 präzisieren? |

## A6 — `mApplyGyroscopicForce` ohne messbare Wirkung **[E]**

| | |
|---|---|
| **EDD** | §11.1: gyroskopische Kräfte optional pro Body, implizit gelöst (Dzhanibekov). |
| **Gemessen** | `GYRO=0` liefert im Turm-Test **bit-identische** Ergebnisse. Der Pfad existiert (`IntegrateVelocities`), wird aber vom Test nicht angeregt. |
| **Status** | Nicht widerlegt, nur **unbelegt**. Es fehlt ein Dzhanibekov-Test (frei rotierender Körper mit drei ungleichen Trägheitsmomenten). |
| **Offen** | Test nachziehen, dann entscheiden. |

## A7 — Langzeit-Instabilität ohne Sleeping **[E]**

| | |
|---|---|
| **Gemessen** | 30-Block-Turm mit `mAllowSleeping = false`: steht 540–780 Ticks **völlig still** (`max_r < 1e-5`, v ≈ 4e-4) und kippt dann durch einen **diskreten** Anstoß (v springt in einem Tick auf 6e-2). |
| **Status** | Mit Sleeping schläft der Turm vorher ein, deshalb schlägt kein Test an. Ursache noch nicht gefunden (Verdacht: Manifold-/Feature-ID-Wechsel oder Warm-Start-Verlust). |
| **EDD** | §13.7 „Jitter-Quellen" fordert genau das nicht. |
| **Offen** | Muss vor Phase G (Härtung §13) geklärt sein. |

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
| **Entscheidung nötig** | Messung auf 8+ Kernen nachholen (z. B. auf FLEI-ONE, Ryzen 7 3800X mit 8 Kernen) und dann bewerten. |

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

*Fortsetzung folgt mit S15 ff.*
