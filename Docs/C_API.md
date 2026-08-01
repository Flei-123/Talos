# C-API (§15.1, §18 S24)

Stand: 01.08.2026. Header: `TalC/talos.h`, Implementierung: `TalC/TalC.cpp`,
Beispiel in C: `TalC/Sample.c`, Tests: `UnitTests/CApiTests.cpp` (17 Fälle).

## Wozu

Die C-API ist die **einzige ABI-Grenze**. Bindings für C#, Rust, Zig oder Python
setzen hier an und nicht auf der C++-API — C++ hat keine stabile ABI
(Name-Mangling, Layout von `std::vector`, Exception-Modell), C hat eine.

```
Anwendung
   |
[ C-API ]      <- stabil, versioniert, die EINZIGE Grenze für Bindings
   |
[ C++-API ]    <- ergonomisch, Templates, RAII
   |
[ Kern ]       <- Solver, Kollision, Broadphase
```

## Was gemessen ist

| Prüfung | Ergebnis |
|---|---|
| **C-API gegen C++-API**, dieselbe Szene (6 Körper, 120 Ticks) | **bit-identischer State-Hash** |
| Header mit `gcc -std=c11 -Wall -Wextra -pedantic -Werror` | sauber |
| Beispielprogramm in C (Bau, Simulation, Raycast, Rollback, Soft Body) | bestanden |
| Rollback über die C-API (`save_state`/`restore_state`) | bitgenau |
| 6 ungültige Aufrufe (tote ID, NULL, negativer Radius …) | 6 gemeldete Fehler, **kein Absturz** |

Der erste Punkt ist der wichtige. Eine Bindung, die dieselbe Szene *anders*
simuliert als der Kern, ist schlimmer als gar keine Bindung: der Fehler zeigt
sich erst als Netcode-Desync beim Anwender.

## Regeln, die der Header durchhält

1. **Nur C.** Keine Default-Argumente, kein `bool`, keine Überladung. Der
   CI-Schritt übersetzt `talos.h` mit einem C-Compiler und `-pedantic -Werror`;
   `TalC/Sample.c` wird als **C** übersetzt und gegen die Bibliothek gelinkt.
   Ein C++-Compiler beweist das nicht — er akzeptiert deutlich mehr.
2. **Alle Handles opak.** Die Anwendung sieht nie ein C++-Objekt und nie eine
   Struct-Größe aus dem Kern. Eine neue Variable im `Body` ändert die ABI nicht.
3. **Alle sichtbaren Structs sind POD mit festgenagelter Größe.** Die Größen
   stehen als `static_assert` in `TalC.cpp`. Wer ein Feld einfügt, bricht den
   **Build** und nicht die Anwendung des Nutzers. Die Settings-Structs tragen
   `reserved[4]`, damit ein MINOR-Release nachreichen kann, ohne die Größe zu
   ändern.
4. **Kein Absturz bei ungültiger Eingabe** (§13.9): tote `tal_body_id`,
   Null-Zeiger, zu kleiner Puffer, unbekannter Constraint-Typ — alles meldet
   über den Fehler-Callback und liefert einen definierten Rückgabewert.
5. **Keine Exception verlässt `TalC.cpp`.** Eine C++-Exception, die durch
   C-Stackrahmen läuft, ist undefiniertes Verhalten — auch wenn es auf der
   Entwicklungsmaschine „funktioniert".

## Versionierung (Ziel Z8)

```c
if (!tal_init(TAL_VERSION)) { /* Header und Bibliothek passen nicht zusammen */ }
```

Vor 1.0 gilt die 0.x-Regel: **MINOR darf brechen**, deshalb verlangt `tal_init`
bei MAJOR 0 exakte MINOR-Gleichheit. Ab 1.0 gilt Semantic Versioning: gleiche
MAJOR und Bibliotheks-MINOR ≥ Header-MINOR.

Die interne Kernversion heißt seit S24 `TAL_ENGINE_VERSION_*` (Asset-Format).
Vorher hießen beide `TAL_VERSION_*` — der Präprozessor nahm stillschweigend die
zuerst gesehene Definition. Zwei Wahrheiten unter einem Namen sind keine
Versionierung.

## Lebenszeiten

| Objekt | Regel |
|---|---|
| `tal_shape` | **referenzgezählt**. Jede `tal_shape_*`-Fabrik gibt eine Referenz zurück, die der Aufrufer mit `tal_shape_release()` abgibt. Körper halten ihre eigene. |
| `tal_body_id` | **Wert** (Index + Generation), kein Zeiger. Zugriff auf einen zerstörten Körper meldet einen Fehler — dafür steckt die Generation in der ID. |
| `tal_constraint` | gehört der Anwendung, vor der Welt zerstören. `tal_constraint_destroy` **weckt beide Körper** — sonst bleibt eine schlafende Last nach dem Durchtrennen des Seils in der Luft stehen. |
| `tal_character` | gehört der Anwendung. |
| `tal_softbody` | wird mit der Welt freigegeben (StepListener-Bindung). |
| Zeiger aus `tal_world_get_contact_events` | gültig **bis zum nächsten** `tal_world_step()` derselben Welt. |

## Threading-Contract (§15.2)

Während `tal_world_step()` läuft, ist **jede verändernde Funktion verboten**:
Körper erzeugen/zerstören, Shapes ändern, Constraints hinzufügen, Transforms
setzen. Der CHECKED-Build asserted das, im Release meldet die API den Verstoß
und macht **nichts** — nie einen halb ausgeführten Zustand.

Callbacks kommen im Kern aus mehreren Threads in nicht-deterministischer
Reihenfolge. Deshalb ruft die C-API **nicht** während des Steps zurück, sondern
sammelt Kontaktereignisse in eine Liste, die die Anwendung nach dem Step
abholt (§11.3, Deferred Event Queue). Wer sie nicht abholt, hat sie verpasst —
die Liste gilt nur für einen Tick.

## Minimalbeispiel

```c
#include "talos.h"

tal_world_settings ws;
tal_world_settings_init(&ws);
ws.max_bodies = 1024;
tal_world *world = tal_world_create(&ws);

tal_shape *box = tal_shape_box((tal_vec3){0.5f, 0.5f, 0.5f}, 0.05f);
tal_body_settings bs;
tal_body_settings_init(&bs, box, (tal_vec3){0, 5, 0}, TAL_MOTION_DYNAMIC, 1);
tal_body_id id = tal_body_create(world, &bs, 1);
tal_shape_release(box);            /* der Koerper haelt jetzt die Referenz */

for (int i = 0; i < 120; ++i) tal_world_step(world, 1.0f / 60.0f, 1);
tal_vec3 p = tal_body_get_position(world, id);

tal_world_destroy(world);
```

## Umfang

- **Welt**: Gravitation, 32×32-Layer-Kollisionsmatrix, Step, Statistik,
  State-Hash, Snapshot/Rollback, Kontaktereignisse
- **Shapes**: Sphere, Box, Capsule, Cylinder, Plane, ConvexHull, Mesh,
  HeightField, Scaled, RotatedTranslated, OffsetCenterOfMass, Compound;
  Volumen, Masse, Bounds, Content-Hash
- **Körper**: erzeugen/zerstören, Transform, Geschwindigkeiten, Kräfte und
  Impulse (auch am Punkt), Motion-Type, Reibung, Restitution, UserData,
  Aktivierung, Bounds
- **Constraints**: Fixed, Point, Distance, Hinge, Slider, Cone — mit Limits,
  Limit-Feder, Motor (Geschwindigkeit/Position/Servo), Break-Impulse
- **Queries** (§11.4): Raycast (nächster/alle), CollidePoint, CollideShape,
  CastShape, CollideAABox — alle in deterministischer Reihenfolge (Regel Q2)
- **Character** (§8.1) und **Soft Body** (§18 S23)
- **Debug-Draw** über zwei C-Callbacks (Linie/Dreieck)

## Was bewusst fehlt

- **Kein Weltanker ohne zweiten Körper.** `tal_constraint_create` mit
  `TAL_INVALID_BODY_ID` als `body2` ist ein Fehler statt einer stillen
  Hilfskonstruktion: der Anwender legt selbst einen statischen **Sensor**-Körper
  an. Ein nicht-Sensor-Anker kollidiert mit dem, was an ihm hängt — das ist die
  Falle aus S8/S9 und sie soll sichtbar bleiben.
- **Kein Vehicle, kein Ragdoll** in der C-Schicht (S21/S22 sind C++).
- **Kein Allokator-Hook** (§15.3) — der Kern allokiert noch selbst.
- **Kein Zugriff auf StepListener/ContactListener als Callback**; bewusst, siehe
  Threading-Contract.
