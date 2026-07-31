# TALOS — verbindliche Architekturregeln

Regeln, die **nachträglich teuer** sind. Der Code dazu ist billig, die Regel nicht.
Jede Regel hat eine Prüfung, die im Build oder in der Testsuite scheitert.

---

## R-POD — `*Settings`-Structs sind POD

> **Settings-Structs sind POD: keine Zeiger, keine virtuellen Methoden, keine
> STL-Container außer `std::vector<POD>`.**

**Warum jetzt und nicht später:** Sobald ein `Settings`-Struct einen Zeiger, eine
virtuelle Methode oder eine `std::map` enthält, braucht die Serialisierung ein
Reflection-System (§12.3 veranschlagt dafür 15 MT und empfiehlt eine
Fremdbibliothek). Bleiben die Structs POD, genügt derselbe **Feld-für-Feld-Serializer
mit Version-Gate**, der für den Cache-Pfad ohnehin existiert — ~4–5 MT statt 15,
null neue Abhängigkeiten, volle Kontrolle über die Versionierung.

Die Regel ist rückwirkend teuer: 30 Settings-Structs nachträglich POD-fähig zu
machen bedeutet, jedes Feld und jeden Aufrufer anzufassen. Vorher aufgeschrieben
kostet sie nichts.

### Was erlaubt ist

| erlaubt | nicht erlaubt |
|---|---|
| `float`, `int`, `uint32`, `bool`, Enums | rohe Zeiger, `Ref<T>` |
| `Vec3`, `Quat`, `Mat44`, `AABox`, `Color` | virtuelle Methoden, Vererbung mit vtable |
| geschachtelte POD-Structs | `std::map`, `std::string`, `std::function` |
| `std::vector<POD>` | `std::vector<Ref<T>>`, `std::vector<std::string>` |
| feste Arrays `T[N]` | alles mit eigenem Destruktor |

**Verweise auf andere Shapes** werden als **Index in eine flache Liste** ausgedrückt,
nicht als Zeiger. Genau das macht der Cache-Pfad heute schon mit seiner Dedup-Map.

**Namen** (Materialnamen o. ä.) gehören in eine separate `std::vector<std::string>`
im *Container*, nicht in das Settings-Struct selbst; das Struct hält den Index.

### Prüfung

`Tal/Core/PodCheck.h` stellt `TAL_ASSERT_POD_SETTINGS(T)` bereit. Das Makro
scheitert zur **Compile-Zeit**, wenn ein Settings-Struct die Regel bricht:

```cpp
struct BoxShapeSettings { Vec3 mHalfExtent; float mConvexRadius; float mDensity; };
TAL_ASSERT_POD_SETTINGS(BoxShapeSettings);
```

Geprüft werden: trivial kopierbar, Standard-Layout, kein polymorpher Typ,
trivialer Destruktor.

### Status

Der **Settings-Pfad selbst ist bewusst vertagt**, bis es echte Assets gibt
(siehe `ABWEICHUNGEN.md` A16). Die Regel gilt trotzdem ab sofort für jedes neu
angelegte `*Settings`-Struct — genau darum steht sie hier und nicht erst dann.

**Ausnahme, dokumentiert:** Die bestehenden `*ConstraintSettings` (§10.2) und
`BodyCreationSettings` sind **keine** Asset-Settings — sie werden zur Laufzeit
gefüllt und nie serialisiert. Sie halten `Ref<Shape>` bzw. erben von einer
gemeinsamen Basis und fallen deshalb nicht unter R-POD. Sollen sie je in ein
Asset-Format, gilt dieselbe Umstellung wie für Shapes.

---

## R-S1 — Kompilierte Shapes sind Cache, kein Archiv

Aus §12.3. Der Cache-Key ist der **Content-Hash**. Passt Magic, Version,
Endianness oder `sizeof(Real)` nicht, wird **verworfen und neu gebacken** — nie
teilweise gelesen.

**Priorität nach Kosten des Bake** (nicht nach Häufigkeit des Shapes):

| Shape | Bake-Kosten | Cache |
|---|---|---|
| Mesh | BVH-Bau + Active-Edges | **gemessen 20,8×** |
| ConvexHull | QuickHull + Kanten + Massenintegration | **gemessen 1282×** |
| HeightField | Samples + Bounds | ja |
| Box/Sphere/Capsule/Cylinder | drei Floats | vorhanden, aber wertlos |
| Plane/Triangle/Empty/Tapered* | trivial | bewusst nicht |

---

## R-D1 — Deterministischer Broadphase-Rebuild

Aus §5.1/§3.1. Single-threaded, feste Reihenfolge, nie timing-abhängig.
Queries bauen die Bäume bei Bedarf **lazy** neu (`EnsureBroadPhase`) — vorher
lieferte jede Query vor dem ersten `Update()` null Treffer.

## R-Q2 — Query-Ergebnisse deterministisch sortiert

Aus §11.4. Nach BodyID, dann SubShapeID — auch bei `AllHits`.
`SortedCollisionCollector` hält die Menge jederzeit sortiert.

## R-P1 — Null `malloc` im Tick

Aus §6.6. Geprüft über den Allokator-Hook (`GetAllocationCount()`), gemessen an
einer eingeschwungenen Szene: **0 Allokationen pro Tick**.

## R-F — Kein Float-Atomic

Aus §6.5. Reduktion über Graph-Coloring und Batch-Claim auf Integer-Atomics.
Belegt durch Bit-Identität über 1..16 Threads.
