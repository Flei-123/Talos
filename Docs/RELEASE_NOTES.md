# TALOS — Stand und Release-Notes

Stand: 01.08.2026. Präfix `tal_`/`TAL_`, Namespace `Talos`.

## Was fertig ist

| Stufe | Inhalt | Abnahme |
|---|---|---|
| **S0–S7** | Kern: Math, Broadphase, Narrowphase, Solver, Shapes, Sleeping | ✅ |
| **S8** | Constraint-Bausteine + Fixed/Point/Hinge/Slider/Distance | ✅ |
| **S9** | Cone/SwingTwist/SixDOF/Path/RackAndPinion/Gear/Pulley | ✅ alle 12 Typen aus §10.2 |
| **S10** | Compound, Dekoratoren, SubShapeID, Steiner | ✅ |
| **S11** | CCD (Linear Cast), vollständige Query-Suite, Regel Q2 | ✅ Projektil 200 m/s trifft 1-cm-Platte |
| **S12** | Multithreading: Graph-Coloring, Batch-Claim | ✅ bit-identisch 1–16 Threads |
| **S13** | Debug-Visualisierung nach §12.1 | ✅ |
| **S14** | Profiler (Chrome-Trace) + Shape-Serialisierung mit Content-Hash | ✅ Asset v1 lädt in v2 |
| **S15** | Testsuite: Fuzzing mit Repro-Minimierung, Perf-Regression, Sanitizer, CI-Matrix | ✅ CI grün |
| **S16** | Eigenständiger Viewer: Recorder, Netzwerk-Streaming, Scrubbing, Rückwärts | ✅ Session rückwärts abspielbar |
| **S17** | 107 Samples + Dokumentation | ✅ jedes Sample headless mit Rollback-Hash |
| **S18** | Mesh-Aufbereitung (Welding, Degenerate, Winding, Non-Manifold), Konvex-Zerlegung, Asset-Pipeline mit Cache | ✅ kaputtes Künstler-Mesh → benutzbares Shape ohne Handarbeit |
| **S19** | Validierung mit Fix-Vorschlägen, Preview mit Farbcodierung, Auto-Rebuild | ✅ alle Warnungen aus §14.7 |
| **S20** | CharacterVirtual: Sweep, Slide, Slope/Step, Ground-Snap, bewegte Plattformen, Push, Character-vs-Character | ✅ Edge-Cases als Tests |
| **S21** | Fahrzeuge: Suspension per ShapeCast, Reifen-Constraints mit Reibkreis, Relaxation Length, Getriebe/Differential/Anti-Roll | ⚠️ Kern steht, Trägheitstensor und Motorrad offen (A33) |
| **S22** | Ragdoll: Skeleton, Pose, `Stabilize()`, `DriveToPose`, SkeletonMapper | ✅ |
| **S23** | Soft Bodies (XPBD): Edge/Dihedral/Volume/Druck, Kollision gegen Rigid Bodies, Skinning | ✅ `Docs/SOFTBODY.md` |

**Phase C (S8–S12) ist die EDD-Marke „eigenes Spiel möglich".** Sie ist erreicht.
**Phase E (S18–S19) ist die Marke „benutzbare Bibliothek mit Tooling".** Ebenfalls erreicht.

## Zahlen

- **167 Unit-Tests**, 0 Fehler — in release, debug, checked, skalar, TSan, ASan
- **118 Samples**, 0 Fehler — jedes mit Determinismus- und Rollback-Prüfung
- **200 Fuzz-Seeds** à 240 Ticks, 0 Invariantenverletzungen
- Simulation **bit-identisch** über 1–16 Threads und zwischen SSE- und Skalarpfad

## Was in diesem Stand gefunden und behoben wurde

Die Suchwerkzeuge haben mehr gefunden als die Testsuite — das ist der Grund,
warum sie existieren:

| Befund | Gefunden durch | Wirkung vorher |
|---|---|---|
| **A22** Gelenke: Anker nachgezogen, Massenmatrix nicht | Fuzzing | jedes Gelenk divergierte ab 1,5 m Hebelarm (max \|v\| 1,6·10¹¹) |
| **A23** Clamp lief nur vor dem Solver | Fuzzing | bis 18.660 rad/s in die Lageintegration |
| **A27** negative Skalierung | Sample `shape_scaled_negative` | gespiegelte Box fiel durch den Boden |
| **A28** Kontakt an inaktiver Mesh-Kante | Sample `shape_mesh_static` | Kugel rollte nach senkrechtem Aufprall mit 1,4 m/s davon |
| **A29** `ContactSettings` wurden verworfen | Sample `col_conveyor` | Förderbänder, Reibungs-Override, Massenskalierung wirkungslos |
| **A25** Debug-Draw ohne persistente Batches | Viewer-Aufzeichnung | 379 KiB pro Frame |
| **A30** Jacobi-Modus über mehrere Manifolds desselben Paares | Sample `col_compound_stack` | Compound-Stapel fiel auseinander |
| **A31** `mLocalPoint1` fehlte im Snapshot | Sample `col_stress_500` | Rollback nicht reproduzierbar ab ~200 Körpern |
| **A19** Gelenke schlafender Körper | Benchmark-Szene | Datenrennen + 4× langsamer |
| **A38** float32 verliert ab 100 km mehr als den Kontakt-Slop | Sample/Test `S25 Praezision` | Gleitstrecke 65 mm daneben |
| **A34** Dihedral-Gradient mit falschem Vorzeichen | numerische Ableitung gegen die Formel | aufgehängtes Tuch flog auf 2,1·10⁷ m |
| **A35** Gegenimpuls aus der Positionskorrektur | Sample `soft_push_rigid` | 2-kg-Kiste flog 8,7 m weit |
| **A36** Wurzel-Nachziehen bewegte fixierte Vertices | Sample `soft_cloth_hang` | aufgehängter Vorhang rutschte die Wand hinunter |
| **A20** Diagnosezähler ohne Atomic | ThreadSanitizer | Datenrennen |

## Was offen ist

| Nr. | Befund | Stand |
|---|---|---|
| **A24** | gcc und clang liefern verschiedene State-Hashes | Vektorisierung und Mathe-Kern ausgeschlossen; MSan/Valgrind fehlen auf dem Server |
| **A7** | Turm ohne Sleeping kippt ab 30 Blöcken nach 660–960 Ticks | verzögert, nicht gelöst |
| **A12** | „≥5× Speedup auf 8 Kernen" | auf dem 4-Kern-Server nicht prüfbar |
| **A4** | serielle Gelenkketten (40 Glieder: 29,96 m Fehler) | bewusste Grenze, kein Featherstone |
| **A32** | CoACD/V-HACD nicht eingebunden (kein Paketzugang) | Interface steht, Fallback misst am L-Profil ±0,0 % |

Vollständig mit Messwerten in `Docs/ABWEICHUNGEN.md`.

## Was noch fehlt (EDD-Fahrplan)

| Stufe | Inhalt |
|---|---|
| S21 Rest | Trägheitstensor manuell, Motorrad |
| S23 Rest | Selbstkollision, Tearing, Multithreading des XPBD-Pfads (bewusste Grenzen, `Docs/SOFTBODY.md`) |
| S24 | C-API (`TalC/` ist leer) |
| S25 | Double-Precision-Modus, Härtung nach §13 |

## Bekannte Einschränkungen für den Einsatz

- **Kein Netzwerk-Lockstep zwischen verschieden übersetzten Clients**, solange
  A24 offen ist. Innerhalb derselben Binärdatei ist die Simulation deterministisch.
- Soft Bodies ohne **Selbstkollision** und single-threaded; Soft gegen Soft
  kollidiert nicht.
