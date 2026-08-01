# Soft Bodies (§18 S23)

Stand: 01.08.2026. Code: `Tal/Physics/SoftBody/`, Tests: `UnitTests/SoftBodyTests.cpp`
(16 Fälle), Samples: `Samples/SamplesSoftBody.cpp` (11 Stück, Kategorie `SoftBody`).

## Warum ein eigener Solver

Ein Soft Body ist kein Rigid Body. Er hat keine Rotation, keinen Trägheitstensor
und kein Kontaktmanifold — er ist eine Punktwolke mit Constraints. Deshalb läuft
er **nicht** durch den TGS-Solver der Welt:

| TGS (Rigid, §2) | XPBD (Soft, S23) |
|---|---|
| löst Geschwindigkeiten | löst Positionen |
| Warm Starting über Ticks | Lambda pro Substep |
| Masse + Trägheit je Körper | nur `invMass` je Vertex |

**Warum XPBD und keine Federn:** Eine Federkonstante ist nicht dimensionslos.
Dieselbe Feder verhält sich bei 60 Hz anders als bei 600 Hz und explodiert bei
zu großem `dt`. XPBD parametrisiert mit **Compliance** (m/N, Kehrwert der
Steifigkeit); `alpha = compliance / h²` macht die Steifigkeit unabhängig von
Substep-Weite und Iterationszahl.

**Nachgemessen** (`soft_xpbd_compliance`, ein 1-kg-Gewicht an einer Kante mit
`compliance = 1e-4 m/N`):

| Substeps | Dehnung im Gleichgewicht | analytisch `c·F` |
|---|---|---|
| 2 | 0,000932 m | 0,000981 m |
| 20 | 0,000987 m | 0,000981 m |

Der Sollwert `C = -alpha·lambda = -compliance·F` wird von beiden angepeilt. Die
5 % bei 2 Substeps sind der Rest, den eine einzelne Iteration je Substep nicht
abbaut — keine dt-Abhängigkeit der Steifigkeit.

## Die vier Constraint-Typen

1. **Edge** — Abstand zweier Vertices. Hält das Netz zusammen.
2. **Dihedral** — Winkel zwischen zwei Dreiecken an gemeinsamer Kante. Ohne ihn
   ist Stoff ein Fischernetz: Fläche gehalten, Falten beliebig.
3. **Volume** — Volumen eines Tetraeders. Das macht einen Ball nach dem Aufprall
   wieder rund; Kanten allein lassen ihn flach liegen.
4. **Druck** — globales Volumen der geschlossenen Hülle (Gaskörper), ein einziger
   Constraint über alle Vertices.

Gemessen: Würfel aus 1,5 m auf den Boden fallen gelassen behält **100,0 %**
seines Volumens (`soft_volume_cube`); eine Kugelhülle **ohne** Tetraeder behält
mit Druck **99,9 %** (`soft_pressure_ball`).

## Drei Befunde, die die Tests gefunden haben

### 1. Der Bend-Gradient hatte das falsche Vorzeichen

Die `q_i` aus der PBD-Literatur (Müller et al. 2007) sind **nicht** `∂d/∂p_i`,
sondern deren Negatives. Nachgemessen mit zentralen Differenzen — Verhältnis
exakt −1,000 in allen zwölf Komponenten. Damit gilt

    grad_i C = -(1/s)·∂d/∂p_i = +q_i / s,    s = sqrt(1-d²)

Mit dem falschen Vorzeichen zieht der Constraint die Falte **auf**, statt sie zu
schließen: der Solver pumpt Energie hinein. Ein aufgehängtes Tuch flog im Test
auf **2,1·10⁷ m**. Ein Vorzeichen, das kein Compiler und kein Sanitizer findet —
nur eine Messung.

### 2. Eine Randkante hat kein Dihedral

Der erste Biegetest war falsch aufgebaut, nicht der Code: ein Tuch, das an
**einer** Reihe fixiert ist, klappt als vollkommen **flache** Platte herunter —
Durchhang 1,00 m bei einem maximalen Winkelfehler von **0,2 Grad**. Grund: eine
Randkante gehört nur einem Dreieck, hat also kein Dihedral. Die Fläche dreht als
Ganzes um die Aufhängung, ohne einen einzigen Constraint zu verletzen.

Mit **zwei** fixierten Reihen ist die Biegesteifigkeit dann eindeutig messbar:

| Bend-Compliance | Durchhang nach 10 s |
|---|---|
| 1e-7 (Blech) | **0,013 m** |
| 1,0 (Seide) | **0,302 m** |

### 3. Der Gegenimpuls darf nicht aus der Positionskorrektur kommen

Erster Ansatz: `impulse = m · Korrektur / h`. Das enthält auch das Auflösen
bereits bestehender Durchdringung. Bei `h = 1/300 s` wird aus 2 cm Überlappung
ein Impuls von `m·0,02/0,0033` — **pro Vertex und pro Substep**. Ergebnis: eine
2-kg-Kiste flog **8,7 m** weit.

Richtig ist der Impuls, der die **Annäherung** stoppt (mehr Impuls hat der Vertex
nicht), plus Reibung, begrenzt auf `mu·jn`. Gemessen (`soft_push_rigid`, ohne
Schwerkraft, 5 kg mit 2 m/s gegen eine freie 2-kg-Kiste): Kiste 1,459 m/s,
Impulserhalt **95,8 %**.

## Weitere Fallen, die als Test festgehalten sind

- **Fixierte Vertices und das Nachziehen der Wurzel schließen sich aus.** Die
  Wurzel dem Schwerpunkt nachzuziehen lässt `root + local` für freie Vertices
  gleich — ein Vertex mit `invMass = 0` bewegt sich lokal aber nie, sein
  Weltpunkt wandert also jeden Tick mit. Ein an der Wand aufgehängter Vorhang
  rutschte damit langsam die Wand hinunter. Jetzt wird das Nachziehen
  abgeschaltet, sobald ein Vertex fixiert ist; der Test prüft die Aufhängung auf
  1e-4 m genau.
- **Skinning-Ziele stehen im lokalen Raum** und müssen beim Nachziehen der
  Wurzel mitwandern.
- **Kanten deduplizieren.** Eine doppelt eingetragene Kante ist doppelt so steif.
  Ohne Deduplizierung bekäme ein Gitter am Rand eine andere Steifigkeit als in
  der Mitte, ohne dass das jemand angeordnet hat.
- **`std::map`, nicht `unordered_map`.** Die Reihenfolge der Constraints
  bestimmt das Ergebnis eines Gauss-Seidel-Solvers; eine Hashreihenfolge ist
  nicht über Plattformen stabil (§5.1).

## Kollision gegen Rigid Bodies

Asymmetrisch: der Soft Body weicht positionsbasiert aus, der Rigid Body bekommt
den geschwindigkeitsbasierten Gegenimpuls (siehe Befund 3).

- Kandidaten einmal je Tick aus der Broadphase (AABB + Rand aus Vertexradius und
  maximaler Vertexgeschwindigkeit), sortiert nach BodyID (Regel Q2).
- Je Vertex und Substep ein `CollideShapeVsShape` (Kugel gegen Körperform),
  vorgefiltert über die Welt-AABB des Körpers.
- Reibung im Positionsraum: der tangentiale Anteil wird um höchstens
  `mu · Eindringtiefe` zurückgenommen.

**Kosten:** O(Vertices × Kandidaten × Substeps). Für Tücher mit einigen hundert
Vertices in Ordnung, für 10.000-Vertex-Netze nicht — dafür fehlt eine eigene
Vertex-Broadphase (siehe Grenzen).

## Skinning

`SkinVertices(joints, count, hardSkinAll)` bildet die Ruhelage über bis zu vier
Gewichte je Vertex ab. `mMaxDistance = 0` bindet hart (Schulterreihe eines
Umhangs), `> 0` erlaubt Spiel bis zu dieser Distanz — damit der Stoff bei
schneller Bewegung nicht durch die Figur schlägt. Nicht normierte Gewichte (der
häufigste Exportfehler) werden normiert statt den Vertex in den Ursprung fallen
zu lassen.

## Determinismus

`Update()` ist eine reine Funktion `(Zustand, dt) -> Zustand`: keine Uhr, kein
Zufall, feste Reihenfolge. `SaveState`/`RestoreState`/`GetStateHash` decken den
kompletten Vertexzustand ab. Weil Soft Bodies **nicht** dem `PhysicsSystem`
gehören, nimmt die Sample-Suite sie ausdrücklich in Hash und Snapshot auf
(`SampleContext::StateHash/SaveAll/RestoreAll`) — sonst hätte sie bei einem
Tuch-Sample nur die Rigid Bodies geprüft und grün gemeldet, während das Tuch
beliebig driftet.

## Grenzen (bewusst)

- **Keine Selbstkollision.** Ein Tuch kann sich selbst durchdringen. Dafür
  bräuchte es eine Vertex-Broadphase, die es hier nicht gibt.
- **Kein Tearing, keine Aerodynamik, kein Pose-Matching.** §17 stuft die volle
  Soft-Body-Ausbaustufe (70–100 MT) als „Teilmenge (Cloth via XPBD) als Modul,
  Rest streichen" ein — genau das ist gebaut.
- **Kein Multithreading.** Der XPBD-Pfad läuft single-threaded im StepListener.
  Graph-Coloring wie bei den Rigid-Constraints (§6.2) wäre der nächste Schritt.
- **Soft gegen Soft** kollidiert nicht.
- Die Broadphase-Kandidaten stehen auf dem Stand des vorigen Ticks (der
  StepListener läuft davor); der Rand fängt das ab, ein extrem schneller Körper
  könnte aber durch ein Tuch fahren.
