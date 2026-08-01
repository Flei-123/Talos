# TALOS — Befunde aus dem Solver-Debugging

Alles hier ist **gemessen**, nicht geschätzt. Messwerkzeuge liegen in `Samples/`:

- `DiagTower.cpp` — Blockturm, alle Solver-Parameter per Umgebungsvariable.
- `DiagSlope.cpp` — Kiste auf schiefer Ebene, `BISECT=1` misst den kritischen Winkel.

---

## 1. Test-Framework: vier Tests liefen nie (ODR-Bruch)

`TEST_CASE` legte die Registrierungs-Struct im **globalen** Namensraum an und benannte
sie nur nach `__LINE__`. Zwei `TEST_CASE` in verschiedenen Dateien auf derselben Zeile
ergaben damit zwei Klassen gleichen Namens mit unterschiedlichem, implizit `inline`
definiertem Konstruktor. Der Linker behielt genau einen — ein Test wurde doppelt
registriert, der andere **nie ausgeführt**.

Betroffen: *eigene Trigonometrie*, *Freier Fall*, *ParallelFor*, *Swing/Twist*.
Fix: anonymer Namespace (interne Bindung).

## 2. Build-System: keine Header-Abhängigkeiten

`build.sh` verglich nur `.cpp` gegen `.o`. Eine geänderte `PhysicsSettings.h` löste
keinen Neubau aus → verschiedene Übersetzungseinheiten sahen **unterschiedliche
Struct-Layouts**. Stiller ODR-Bruch, verfälschte Messwerte.
Fix: `-MMD -MP` + Auswertung der `.d`-Dateien, plus voller Neubau bei Flag-Wechsel.

## 3. Rollback war nicht bit-identisch (Z2)

`SaveState` schrieb die **Reibungsanker** (§13.8) nicht mit, obwohl `StoreImpulses`
sie schreibt und das Warm-Starting sie im nächsten Schritt liest. Snapshot-Version
auf `0x544c5302` angehoben.

## 4. Turm-Kollaps: Positions-Pass löste Manifold-Punkte sequentiell

`SolveContactPosition` wandte die Korrektur der 4 Punkte **nacheinander** an; Punkt 2
sah bereits die von Punkt 1 erzeugte Drehung. Pro Iteration blieb ein systematisches
Restdrehmoment, das sich über die Stockwerke aufsummierte.

Messung: mit abgeschaltetem Positions-Pass war der Turm bei n=40 stabil, mit
Positions-Pass knickte er ab ~15 Blöcken reproduzierbar seitlich weg.
Fix: Jacobi innerhalb des Manifolds (wie im Geschwindigkeits-Solver).

## 5. Durchdringung eines Stapels — Modell und Konsequenz

Gemessene Ruhe-Durchdringung pro Kontakt: `|s| = V / (h·ω²)`, also **∝ Last** und
**∝ 1/hertz²**, **unabhängig von der Dämpfung**. Gesamtsenkung ≈ `n(n+1)/2 · g/ω²`.

Belege (n=10, 3600 Ticks): hertz 15/30/60/120 → 0.1300 / 0.0363 / 0.0092 / 0.0023
(jede Verdopplung ÷3.96 ≈ ÷4 = 1/ω²). Dämpfung 1…20 → 0.0371…0.0354 (kein Effekt).

Der NGS-Positions-Pass kann das **nicht** beheben: der weiche Geschwindigkeits-Bias
stellt dieselbe Gleichgewichts-Durchdringung im nächsten Frame wieder her
(POSIT 0→20 bei Baumgarte 1.0: 0.352 → 0.307, also 13 %).

### Steifigkeitskappe war falsch herum
`hertz = min(mContactHertz, 0.25/h)` **danach** `*= 2` für statische Kontakte —
damit lag die Federfrequenz über der Stabilitätsgrenze des impliziten Schemas.
Mit `mContactHertz = 60` flog der Turm bei n=10 und n=20 reproduzierbar auseinander.
Fix: erst verdoppeln, dann kappen. Danach ist `mContactHertz = 60` (= die Kappe bei
4 Substeps @ 60 Hz) der steifste **stabile** Wert.

Ergebnis 30-Block-Turm: Senkung **0.347 m → 0.095 m**, stabil bis n=30.

## 6. Test-Fehler: Kiste startete in der Rampe

`BoxSlidesOnSlope` setzte die Kiste auf `up * 0.5`. Die Rampe steht aber bei
`(0,-0.5,0)` mit Halbdicke 0.5 und ist um den **Ursprung** gedreht — ihre Oberfläche
liegt bei `(0,-0.5,0) + 0.5·up`. Die Kiste startete je nach Winkel bis **0.107 m tief
in der Rampe**; der gemessene „Rutschweg" war das Herausdrücken entlang der Normalen
(0.00880 / 0.05079 / 0.10680 — exakt `1 − cos θ` mal 0.5).

## 7. Reibungskegel war ein Quadrat

`mTangentImpulse1/2` wurden **je Achse einzeln** geklammert. In diagonaler Richtung
erlaubte das bis zu `√2·µ·Pn`; eine Kiste klebte deutlich oberhalb von `atan(µ)`.
Fix: Kreis-Klammerung auf `|(t1,t2)| ≤ µ·Pn`.

## 8. Anisotrope Tangentialmasse — der eigentliche Reibungsfehler

Nach 7 hielt eine Kiste erst **0.81° unterhalb** von `atan(0.8)` (µ_eff = 0.777).
Diagnose über `mDiagPoints`: **jeder** Punkt lag exakt am Kegelrand
(`|Pt_i| = µ·Pn_i`), die **vektorielle** Summe aber nur bei `0.944·µ·Pn` — die
Richtungen lagen bis zu **39° auseinander**.

Ursache: `EffectiveMass(t1) ≠ EffectiveMass(t2)`. Das Inkrement
`new_k = alt_k − m_k·v_k` zeigt dann nicht entgegen dem Schlupf, und die
Kreis-Klammerung behält die Schieflage bei. Coulomb-Reibung ist aber **isotrop**
in der Kontaktebene.

Fix: `mTangentMassMode = 1` → `m_t1 = m_t2 = min(m_t1, m_t2)`.

| µ | atan(µ) | vorher | nachher |
|---|---------|--------|---------|
| 0.1 | 5.711° | +0.061° | +0.062° |
| 0.2 | 11.310° | +0.044° | +0.060° |
| 0.3 | 16.699° | −0.028° | +0.056° |
| 0.5 | 26.565° | −0.364° | +0.046° |
| 0.8 | 38.660° | **−0.808°** | **+0.037°** |
| 1.0 | 45.000° | −0.480° | −0.037° |

Abgesichert durch `S5 Reibung / Gemessener kritischer Winkel == atan(mu) auf 0.2 Grad`.

> **Verhältnis zum EDD:** §18 S5 fordert ±0,1°. Erreicht sind **±0,06°**.
> Entscheidung Justin (31.07.): Das **EDD-Kriterium bleibt bei ±0,1°** —
> Übererfüllung wird nicht zur Vorgabe gemacht. Der Messwert steht hier.

### Widerlegte Hypothesen (gemessen, verworfen)
- **Gauss-Seidel statt Jacobi in Normalenrichtung**: seitliches Wegknicken sofort.
- **Jacobi-Reibung**: kritischer Winkel −1.62° statt −0.81°.
- **Gemeinsame Schlupfrichtung pro Manifold**: −3.94°.
- **Gesättigte Reibung exakt entgegen dem Schlupf**: bis −14°, weil „gesättigt"
  auch beim Haften transient auftritt.
- **Reibungsanker als Ursache**: `FANCHOR=0` ändert nichts (sie werden bei
  Sättigung jede Iteration zurückgesetzt und sind dort wirkungslos).

---

## 9. S8/S9 — Constraints (§10)

### Gelenke liefen ohne Positions-Bias
`mJointHertz` / `mJointDampingRatio` aus §2.4 waren **komplett unbenutzt**. Gelenke
liefen als harte Constraints und mussten sich allein auf den NGS-Pass am Ende des
Ticks verlassen.

Messung (`Samples/DiagChain`, 20-Glied-Kragarm, 10 s):

| `mJointHertz` | max. Fehler |
|---|---|
| 0 (hart) | 7.32 m |
| 15 | 13.44 m |
| 30 | 7.85 m |
| **60** (= Kappe `0.25/h`) | **3.67 m** |

Gelenke laufen jetzt wie Kontakte als weiche Constraints; Anker und Lagefehler
werden **pro Iteration** aus der aktuellen Lage neu berechnet.

### Gemessene Grenze des Kragarms (ehrlich)
Eine **serielle** Kette aus FixedConstraints ist der harte Fall für jeden
iterativen Solver (dafür gibt es Featherstone, §17.1 — dort explizit als optional
gelistet):

| Glieder | max. Fehler nach 10 s |
|---|---|
| 2 | 0.004 m |
| 5 | 0.115 m |
| 10 | 1.64 m |
| 20 | 3.67 m |
| 40 | 29.96 m |

Ein **Verbund** (kompakte Struktur, 41 Körper / 40 Gelenke, auf dem Boden) ist
dagegen unauffällig: **0.00067 m** größte Gelenkabweichung bei 4.08 ms/Tick —
das ist die Abnahme aus §18 S8.

### Weitere gefundene Fehler in S9
1. **SwingTwist: Limit-Achsen Y und Z vertauscht.** Der Swing-Y-Winkel wurde um
   die Z-Achse begrenzt und umgekehrt — dadurch begrenzte praktisch nichts
   (gemessen: Twist −158° bei Limit ±10°). Nach dem Fix: **9.874° bei Limit 10°**.
2. **SwingTwist-Limits ohne Bias.** Die Limit-Parts bekamen keine Soft-Params und
   keinen Lagefehler; sie konnten die Geschwindigkeit nur *im* verletzten Zustand
   stoppen, aber nicht zurückholen.
3. **Pulley: Vorzeichen der Impulsgrenzen vertauscht.** Ein positives Lambda
   *vergrößert* die Seillänge — bei Überlänge war der zulässige Bereich aber
   `[0, +inf]`, also genau die falsche Richtung. Das Seil wuchs von 8 m auf 13.4 m.
4. **PathConstraint ohne Endanschläge.** Bei einem offenen Pfad rutschte der Körper
   am Ende tangential weiter und fiel herunter (116 m daneben). Jetzt einseitige
   Anschläge bei `t = 0` und `t = maxFraction`.
5. **RackAndPinion brauchte eine freie Jacobi-Zeile.** Die Kopplung
   *Drehung ↔ Verschiebung* passt auf keinen Ankerpunkt; dafür gibt es jetzt
   `GenericJacobianPart` mit frei vorgegebenem `J = [l1, a1, l2, a2]`.

### Test-Fallen (nicht die Engine)
- Statische Anker müssen **Sensoren** sein, sonst kollidiert der Anker mit dem
  aufgehängten Körper und der Kontakt kämpft gegen das Gelenk.
- Motor-Drehmomentgrenzen müssen zum Haltemoment passen: die Testklappe wiegt
  160 kg, das Haltemoment bei 1 m Hebel sind ~1570 Nm — mit 500 Nm kann kein
  Motor die Sollgeschwindigkeit halten.
- Ein Ragdoll **am Becken** aufgehängt ist ein inverses Pendel und überschlägt
  sich zwangsläufig. Am Kopf aufgehängt: Zappeln 0.00002 m, |v|max 0.0026 m/s.
- Ungedämpfte Glieder (`mLinearDamping = 0`) schwingen per Definition ewig.

---

## Offen

1. **Langzeit-Instabilität ohne Sleeping.** Mit `mAllowSleeping = false` steht ein
   30-Block-Turm ~540–780 Ticks still (`max_r < 1e-5`) und kippt dann. Ein
   diskreter Anstoß (v springt in einem Tick von 4e-4 auf 6e-2) startet das.
   Mit Sleeping schläft der Turm vorher ein, deshalb schlägt kein Test an.
2. **n=40 kippt** (n≤30 stabil). Grenze der aktuellen Steifigkeit.
3. `mApplyGyroscopicForce = false` ändert nichts — Pfad prüfen.
4. Reibungsanker (§13.8) sind bei gesättigten Kontakten faktisch wirkungslos.

---

# 10. S15 — was das Fuzzing gefunden hat

Der Fuzzer (`Samples/Fuzz.cpp`) baut aus einem Seed eine Zufallsszene und prüft
sieben Invarianten (I1 endlich, I2 normalisiert, I3 Clamp, I4 Sandbox,
I5 Determinismus, I6 Rollback, I7 Masseneigenschaften). Wichtiger als der
Zufall ist die **Disziplin des Generators**: er darf nur *gültige* Szenen
erzeugen, sonst misst er den eigenen Fehler. Diese Runde brauchte vier
Korrekturen am Generator, jede einzeln gemessen:

| Generator-Fehler | Wirkung (24 Seeds) |
|---|---|
| Körper starten ineinander (zufällige Lage, Shapes bis 4 m) | 14 → 8 Fehler nach Gitterplatzierung |
| Fixed-Gelenk mit **Default-Achsen** = Zwangsverdrehung um bis zu 180° beim Start | eigene Fehlerklasse, jetzt Ist-Lage |
| Massenverhältnisse bis 1:5.000.000 | für einen iterativen Solver prinzipiell unlösbar (§17.1) |
| Gelenke zwischen 20 m entfernten Körpern | Positionsfehler / dt **ist** die Geschwindigkeit |

**Methodischer Punkt:** Alle Diagnose-Schalter (`FUZZ_JOINTS`, `FUZZ_GRID`,
`FUZZ_JTYPE`, …) schalten nur die **Wirkung** ab, nie die Ziehung aus dem RNG.
Der erste Anlauf tat das nicht — dadurch verschob sich der Zufallsstrom und ein
A/B-Lauf verglich verschiedene Szenen (sichtbar daran, dass „Solver-Fuzzing aus"
*mehr* Fehler zeigte als „alles an").

## 10.1 Der Weg zu A22

Ablation über 24 Seeds, jeweils nur ein Gelenktyp:

| nur Point | nur Hinge | nur Distance | nur Fixed |
|---|---|---|---|
| 11 Fehler | 10 | **1** | 8 |

Distance fiel heraus — der einzige Typ **ohne** `PointConstraintPart`. Danach
minimierte `--minimize` einen Fehler-Seed von 34 Körpern auf **zwei Körper, ein
Point-Gelenk, keinen Boden**. Der isolierte Nachbau (`Samples/DiagJoint.cpp`)
war zunächst stabil — bis die Anfangsgeschwindigkeit **quer** zur Verbindungs-
linie stand. Längs passiert nichts (zentraler Stoß, kein Drehmoment); das ist
der Grund, warum 94 Tests den Fehler nie berührt haben.

Der Sweep zeigte eine scharfe Schwelle beim Hebelarm:

```
Abstand   0.5     1.0     1.5        2.0       4.0       8.0
max|v|    106     122     8.3e+05    1.2e+06   4.0e+08   1.6e+11
```

Gegenprobe, die den Verdacht bestätigte: `SUBSTEPS=1` stabil, `SUBSTEPS=16`
katastrophal — also ein Fehler, der sich **pro Substep** aufschaukelt. Und der
`MAXW`-Sweep (Clamp von 47 bis 100.000 rad/s) änderte nichts: es war nicht der
Clamp, sondern die zwischen Anker und Massenmatrix inkonsistente Iteration
(A22).

## 10.2 Wirkung der beiden Korrekturen

| Stand | Fehler bei 24 Seeds |
|---|---|
| vorher | 20 |
| nach A22 (effektive Masse mitziehen) | 10 |
| nach A23 (Clamp vor der Positionsintegration) | 3 |
| nach A23 vollständig (+ nach Relax-Pass und nach Restitution) | **0** |

200 Seeds à 240 Ticks: 0 Fehler. 94 Unit-Tests: 0 Fehler. Kosten in der
Benchmark-Szene `joints`: 2,732 → 2,704 ms/Tick (im Rauschen).

## 10.3 Was der Fuzzer NICHT gefunden hat

Kein NaN aus Shape-Erzeugung (auch nicht aus entarteten ConvexHull-Punktwolken,
negativer Skalierung oder leeren Compounds), kein Verstoß gegen I5/I6 in 200
Seeds, keine negative Masse. Der Cache- und Serialisierungspfad aus S14 ist über
den Rollback-Test (I6) bei jedem vierten Seed mitgeprüft.

---

# 11. S17 — was die Samples gefunden haben

105 Samples in fünf Kategorien. Jedes ist gleichzeitig Dokumentation und Test:
zwei Läufe müssen denselben State-Hash liefern, `SaveState → RestoreState →
weiterlaufen` ebenfalls, und die Erwartung des Samples muss halten.

**Vier echte Befunde kamen aus dem bloßen Hinschreiben der Samples**, nicht aus
gezielter Fehlersuche:

| Sample | Befund |
|---|---|
| `shape_scaled_negative` | A27: gespiegelte Box fiel durch den Boden — Flächennormalen zeigten nach innen |
| `shape_mesh_static` | A28: Kugel rollte nach senkrechtem Aufprall auf ein ebenes Netz mit 1,4 m/s davon |
| `col_conveyor` | A29: `ContactSettings` des Listeners wurden verworfen |
| `col_compound_stack` | A30: Compound-Stapel fällt auseinander (offen) |
| `col_stress_500` | A31: Rollback reproduziert ab ~200 Körpern nicht (offen) |

## 11.1 Was KEIN Fehler war

Ebenso wichtig — drei Verdachtsfälle, die sich als eigene Test-Fehler
herausstellten:

- **Motoren „wirkungslos"**: Das Drehmomentlimit lag unter dem Haltemoment. Ohne
  Schwerkraft erreicht derselbe Motor exakt 2,0001 rad/s Sollwert. Die Falle war
  schon aus S9 bekannt und stand trotzdem wieder im Sample.
- **Freier Fall „ungenau"**: 4,9254 m statt der analytischen 4,905 m. Die
  Differenz ist exakt `g · h_substep · t / 2` mit `h_substep = 1/240` — der
  Integrationsfehler skaliert mit der **Substep**-Weite, nicht mit der
  Tick-Weite. Erwartung war falsch, nicht die Engine.
- **Drehimpuls „verletzt"**: 6,07 statt 10,0 — das ist `exp(-0,5)` mal 10, also
  genau die voreingestellte Winkeldämpfung von 0,05 über 10 s. Erhaltungsgrößen
  prüft man nur in einem System ohne Verlustterme.

## 11.2 Compound-Kollision, gemessen

Fünf gestapelte Körper, 300 Ticks, y-Positionen am Ende:

```
Box                :  0.149  0.448  0.748  1.047  1.347      <- sauber
Compound mit Lücke :  0.151  0.452  0.151  0.451  0.752      <- fällt auseinander
Compound bündig    :  0.150  0.450  0.742  0.150  0.450      <- fällt auseinander
```

Ein Paar aus zwei Compounds erzeugt vier Manifolds (jedes Sub-Shape gegen jedes),
bei bündigen Sub-Shapes zwei davon mit seitlicher Normale und Tiefe 0. Siehe A30.

## 11.3 Rollback-Grenze, gemessen

`SaveState` bei Tick 120, danach bis Tick 240 weiterlaufen — Hash-Vergleich:

| Körper | nur Boxen | gemischte Shapes |
|---|---|---|
| 50 | ✅ | ✅ |
| 100 | ✅ | ✅ |
| 200 | ❌ | ✅ |
| 300 | ❌ | ❌ |
| 500 | ❌ | ❌ |

Unabhängig von Sleeping; ein erzwungener Broadphase-Neuaufbau nach dem Restore
ändert nichts. Siehe A31.

## 11.4 Nachtrag: beide offenen Befunde geklärt

**A30 — Compound-Stapel.** Der A/B-Lauf über die Solver-Schalter war die ganze
Diagnose: mit `mJacobiManifold = false` stand derselbe Stapel sofort.

```
Standard                : 0.151  0.452  0.151  0.451  0.752   <- fällt auseinander
Jacobi-Manifold AUS     : 0.150  0.449  0.749  1.049  1.349   <- steht
8 Substeps              : 0.153  0.150  0.450  0.750  1.050   <- hilft nicht
PositionIterations 8    : 0.148  0.453  0.149  0.151  0.451   <- hilft nicht
```

Jacobi ist eine Näherung **innerhalb eines Manifolds**. Ein Compound-Paar hat
mehrere Manifolds; die Überschätzung summiert sich über sie. Seit dem Fix wird
ein Paar mit mehr als einem Manifold sequentiell gelöst — Box und Compound
stapeln jetzt identisch (0.149/0.448/0.748/1.047/1.347 gegen
0.150/0.449/0.749/1.049/1.349).

**A31 — Rollback.** Hier hat das Divergenz-Log (§5.4) die Arbeit gemacht. Erster
Tick nach dem Restore:

```
t=80 integrate_vel 1 ... identisch in beiden Läufen (alle 197 Zeilen)
t=80 contact 33083 40800000 00000000 3fef30c2 ...   <- durchgehender Lauf
t=80 contact 33083 40800000 00000000 00000000 ...   <- nach Restore: Impuls 0
t=80 integrate_pos 16 40748f73 ...                  <- erst hier weichen Positionen ab
```

Geschwindigkeiten vor dem Solve identisch, Positionen danach verschieden, gleiche
Kontaktzahl und gleiche Normalen, aber **fehlende Warm-Start-Impulse** — das
zeigte direkt auf den Kontakt-Cache. Fehlend war `mLocalPoint1`, die Grundlage
der geometrischen Rückfall-Zuordnung aus dem A7-Fix. Genau deshalb war der
Fehler größenabhängig: Erst mit vielen Kontakten braucht überhaupt einer davon
die Rückfall-Zuordnung.

> Zwei Befunde, zwei Werkzeuge: der Schalter-Sweep für den Solver, das
> Divergenz-Log für die Serialisierung. Beide Werkzeuge stammen aus S15 — sie
> haben sich in S17 zum zweiten Mal bezahlt gemacht.
