# TALOS — Getting Started

Physik-Engine für starre Körper. C++17, keine Abhängigkeiten, kein CMake.

## Bauen

```bash
./build.sh release        # oder: debug | checked | scalar | tsan | asan
./build/test_talos        # 104 Unit-Tests
./build/talsamples --all  # 105 Samples, jedes mit Determinismus- und Rollback-Prüfung
```

Ergebnisse liegen in `build/`. Ein Moduswechsel erzwingt einen Vollbau
(die Flags stehen im Stempel `build/obj/.buildflags`).

## Die kürzeste vollständige Simulation

```cpp
#include "Tal/Physics/PhysicsSystem.h"
#include "Tal/Collision/Shape/ConvexShapes.h"
using namespace Talos;

enum Layers : ObjectLayer { LAYER_STATIC = 0, LAYER_MOVING = 1 };

class LayerFilter final : public ObjectLayerPairFilter {
public: bool ShouldCollide(ObjectLayer a, ObjectLayer b) const override
        { return a == LAYER_MOVING || b == LAYER_MOVING; } };
class BPFilter final : public ObjectVsBroadPhaseLayerFilter {
public: bool ShouldCollide(ObjectLayer a, BroadPhaseLayer b) const override
        { return a == LAYER_MOVING || b == BroadPhaseLayers::DYNAMIC; } };

int main()
{
    LayerFilter layer_filter;
    BPFilter bp_filter;

    PhysicsSystem system;
    system.Init(1024, &bp_filter, &layer_filter);      // max. Körperzahl

    TempAllocatorImpl temp(16 * 1024 * 1024);          // Scratch für einen Tick
    JobSystemSingleThreaded jobs;                      // oder JobSystemThreadPool

    // Boden
    BodyCreationSettings ground(new BoxShape(Vec3(50, 0.5f, 50)), RVec3(0, -0.5f, 0),
                                Quat::sIdentity(), EMotionType::Static, LAYER_STATIC);
    system.CreateAndAddBody(ground, false);            // false = nicht aktivieren

    // Kiste
    BodyCreationSettings box(new BoxShape(Vec3(0.5f, 0.5f, 0.5f)), RVec3(0, 5, 0),
                             Quat::sIdentity(), EMotionType::Dynamic, LAYER_MOVING);
    box.mFriction = 0.6f;
    BodyID id = system.CreateAndAddBody(box);

    for (int i = 0; i < 300; ++i)
    {
        system.Update(1.0f / 60.0f, 1, &temp, &jobs);
        RVec3 p = system.TryGetBody(id)->GetPosition();
        printf("y = %.3f\n", (double)p.y);
    }
}
```

## Die fünf Fallen, die jeder einmal tritt

1. **Statischer Anker für ein Gelenk muss ein Sensor sein.** Sonst kollidiert er
   mit dem Körper, den er halten soll: `settings.mIsSensor = true;`
2. **Motorgrenzen müssen über dem Haltemoment liegen.** Ein 46-kg-Arm an 0,8 m
   Hebel braucht ~360 Nm allein gegen die Schwerkraft — mit 500 Nm Limit
   erreicht der Motor seine Solldrehzahl nie.
3. **Dämpfung ist standardmäßig an** (`mLinearDamping = mAngularDamping = 0.05`).
   Wer Energieerhaltung misst, muss sie ausschalten, sonst misst er die Dämpfung.
4. **Queries vor dem ersten `Update()`** brauchen `OptimizeBroadPhase()` — sonst
   sind die Bäume noch leer. (Die Query ruft es inzwischen selbst auf, aber
   explizit ist billiger.)
5. **Nicht-uniforme Skalierung ist bei Kugeln und Kapseln ungültig.** Immer über
   `Shape::MakeScaleValid()` gehen, sonst ist das Ergebnis undefiniert.

## Weiter

| Dokument | Inhalt |
|---|---|
| `Docs/ARCHITEKTUR.md` | Aufbau, Verzeichnisse, Datenfluss eines Ticks |
| `Docs/THREADING.md` | Was parallel läuft und welche Garantien gelten |
| `Docs/PERFORMANCE.md` | Messwerte, Stellschrauben, was wirklich hilft |
| `Docs/VIEWER.md` | Aufzeichnen und Abspielen (`talviewer`) |
| `Docs/REGELN.md` | Verbindliche Projektregeln (POD-Settings, Determinismus, …) |
| `Docs/BEFUNDE.md` | Gemessene Solver-Befunde, inklusive der Grenzen |
| `Docs/ABWEICHUNGEN.md` | Jede Abweichung vom Entwurfsdokument, mit Messung |
| `Docs/RELEASE_NOTES.md` | Stand, was fertig ist und was fehlt |

## Samples als ausführbare Dokumentation

```bash
./build/talsamples --list                    # Katalog nach Kategorien
./build/talsamples --run joint_hinge_motor   # ein Sample mit voller Prüfkette
./build/talsamples --category Queries
./build/talsamples --record col_pyramid p.talrec && ./build/talviewer --info p.talrec
```

Jedes Sample ist gleichzeitig ein Test: zwei Läufe müssen denselben State-Hash
liefern (Determinismus), `SaveState → RestoreState → weiterlaufen` ebenfalls
(Rollback), und die Erwartung des Samples muss halten.
