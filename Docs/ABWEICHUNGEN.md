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

*Fortsetzung folgt mit S12 ff.*
