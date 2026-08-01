# Große Welten: Double-Precision und Floating Origin (§13.2, §18 S25)

Stand: 01.08.2026. Code: `Tal/Math/Real.h`, `PhysicsSystem::ShiftWorld`,
Compile-Flag `TAL_DOUBLE_PRECISION`. Tests: `UnitTests/PrecisionTests.cpp`.

## Das Problem in Zahlen

float32 hat 24 Bit Mantisse, ULP = 2^(exp−23). §13.2 sagt das voraus, dieser
Stand **misst** es: eine Kiste wird mit 5 m/s losgeschickt und von Reibung
gestoppt; verglichen wird die Gleitstrecke gegen denselben Versuch am Ursprung.

| Abstand vom Ursprung | Auflösung (Theorie) | gemessene Abweichung der Gleitstrecke |
|---|---|---|
| 0 | — | 0 |
| 1 km | 6·10⁻⁵ m | **0,04 mm** |
| 10 km | 1·10⁻³ m | **0,6 mm** |
| 100 km | 8·10⁻³ m | **65 mm** |

Bei 100 km ist der Fehler größer als der Kontakt-Slop (5 mm) — genau die Grenze,
die §13.2 als „sichtbares Kontakt-Jitter" beschreibt.

**Eine ruhende Kiste ist als Messgröße untauglich**: bei 100 km bleibt sie in
float scheinbar *perfekt* still, weil jede Bewegung unter die Auflösung fällt.
Diese „Stille" IST der Fehler. Deshalb misst der Test eine Bewegung.

## Gegenmittel 1: Floating Origin (kostet nichts)

```cpp
system.ShiftWorld(RVec3(50000, 0, 50000));   // Welt zum Ursprung zurückholen
```

Verschoben werden Körper, ihre Schlaf-Referenzpunkte, die CCD-Historie und die
Broadphase. **Nicht** verschoben wird alles Relative: Geschwindigkeiten,
Impulse, Kontakt-Cache, Reibungsanker, Constraint-Anker — die sind body-lokal.
Genau deshalb ist das Verfahren so billig.

Gemessen:
- Szene 50 km entfernt + `ShiftWorld` → **bitgenau derselbe State-Hash** wie
  dieselbe Szene am Ursprung.
- `ShiftWorld` mitten im Lauf (nach 30 von 90 Ticks, 1 km): größte Abweichung
  **0,6 mm** in float, **< 10⁻⁹ m** im Double-Modus.

Über die C-API: `tal_world_shift()` — nimmt Charaktere und Soft Bodies mit, die
nicht am BodyManager hängen.

## Gegenmittel 2: `TAL_DOUBLE_PRECISION`

Nur **Positionen** werden double: Body-Transforms, Raycast-Ursprünge,
Debug-Renderer. Kollisionserkennung und Solver bleiben **float**, rechnen aber
relativ zu einem Basispunkt (§13.2 **Regel N1**).

```
RVec3 = DVec3   (double)      Positionen, Ray-Ursprünge, Manifold-Basis
Vec3            (float)       Richtungen, Geschwindigkeiten, Impulse, Hebelarme
RMat44                        Rotation float + Translation double
```

**Wie Regel N1 hier konkret aussieht:**

1. `CollisionDispatch::sCollideShapeVsShape` nimmt Weltkoordinaten entgegen,
   rechnet aber sofort auf `Mat44` **relativ zur Basis** um (Basis = Ursprung
   von Shape 1) und ruft damit die unveränderte float-Narrowphase auf.
2. Das Ergebnis trägt `ContactManifold::mBaseOffset`. Die Kontaktpunkte sind
   **relativ**, nie absolut.
3. `PrepareContactConstraint` zieht die Schwerpunkte in denselben Bezugsrahmen
   (`b->GetPosition() - m.mBaseOffset`).
4. `SolveContact` braucht nur **Differenzen** — dort ist Body 1 der Bezugspunkt
   und die Differenz wird in double gebildet.
5. Shape-Casts liefern ihre Treffer über einen zwischengeschalteten Collector
   zurück in Weltkoordinaten (Treffer werden *während* des Sweeps gemeldet;
   hinterher zu korrigieren würde die Early-Out-Logik zerstören).

**Der float-Pfad bleibt bit-identisch.** Im float-Modus ist die Basis immer
`Vec3::sZero()`, und `x - 0 == x` — deshalb konnte der gesamte Umbau ohne eine
einzige Änderung an den float-Ergebnissen passieren. Beleg: der System-Hash der
Referenzszene ist vor und nach dem Umbau `54d72293376392c5`.

Gemessen im Double-Modus: Abweichung der Gleitstrecke bei 1 km, 10 km und
100 km jeweils **< 1 mm**, also entfernungsunabhängig.

## Was bewusst float bleibt

| Teil | Grund |
|---|---|
| **Broadphase-AABBs** | Eine Hülle muss nur *konservativ* sein. Sie wird um den Rundungsfehler erweitert (`GetWorldSpaceBoundsSafe`, bei 100 km ≈ 8 mm) — ohne diesen Zuschlag wäre sie gelegentlich zu klein und ein Kontakt fiele schon in der Broadphase heraus. |
| **Query-Ergebnisse** | `CollideShapeResult` liefert absolute `Vec3`. Die Basis wird beim Verlassen des Dispatchers wieder aufaddiert (bei 100 km ≈ 8 mm Fehler). Eine Query ist eine Abfrage, kein Solver-Eingang. |
| **Recorder/Viewer** | Anzeige, keine Simulation. |
| **Geschwindigkeiten, Impulse, Trägheit** | Sind relativ und brauchen die Mantisse nicht. |

## Was das kostet

Die Testsuite läuft im Double-Modus vollständig durch (184 Fälle, 118 Samples).
Der Zeitunterschied liegt im Rahmen der Messstreuung des CI-Servers, weil nur
Positionen double sind — der Solver rechnet unverändert in float. Das deckt sich
mit der Schätzung „10–20 % statt 2×" aus §13.2.

## Empfehlung

- **Welt < 10 km**: float, nichts tun.
- **Welt bis ~1000 km, Einzelspieler**: float + `ShiftWorld` alle paar hundert
  Meter. Kostet nichts, ändert das Verhalten nicht.
- **Welt beliebig groß / Server mit mehreren weit entfernten Regionen**:
  `TAL_DOUBLE_PRECISION`.
- **Netcode-Lockstep**: alle Teilnehmer müssen denselben Modus benutzen. Die
  Modi sind untereinander **nicht** bit-kompatibel — der Hash unterscheidet sich.
