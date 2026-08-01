# TALOS — Character-Controller (S20)

Kinematischer „collide & slide"-Controller. Der Charakter ist **kein Rigid Body**:
er wird nicht vom Solver bewegt, sondern schiebt sich selbst per Shape-Cast durch
die Welt. Das ist der Grund, warum praktisch jede Engine es so macht — ein
simulierter Körper kippt, rutscht, bleibt an Kanten hängen und reagiert verzögert
auf Eingaben.

## Benutzung

```cpp
#include "Tal/Physics/Character/CharacterVirtual.h"

CharacterSettings settings;
settings.mShape = new CapsuleShape(0.6f, 0.3f);   // 1,8 m hoch
settings.mMaxSlopeAngle = 0.7854f;                // 45 Grad
settings.mMaxStepHeight = 0.4f;
CharacterVirtual character(settings, RVec3(0, 1, 0), &physics_system);

// pro Tick:
character.SetDesiredVelocity(wunsch_geschwindigkeit, springen, 5.0f);
character.Update(1.0f / 60.0f, Vec3(0, -9.81f, 0));
physics_system.Update(1.0f / 60.0f, 1, &temp, &jobs);
```

## Was er kann (§8.1)

| Punkt | Umsetzung |
|---|---|
| Kapsel-Sweep + Depenetration | `SweepShape` / `ResolvePenetration` |
| Slide entlang Kontaktebenen | `MoveAndSlide`, bis zu 5 Iterationen |
| Multi-Plane-Solve (Kanten, Ecken) | bis zu 4 Ebenen, Bewegung entlang der Schnittkante |
| Slope-Limit | `mMaxSlopeAngle`; 30° begehbar, 60° nicht (gemessen) |
| Step-Up / Step-Down | Dreisprung hoch–vor–runter, `mMaxStepHeight` |
| Ground-Snap („stick to floor") | verhindert Hüpfen beim Bergablaufen |
| Bewegte Plattformen | Mitnahme über die Oberflächengeschwindigkeit am Kontakt |
| Push-Objects | begrenzte Kraft (`mMaxPushForce`), Masse zählt |
| Character vs. Character | `SetOtherCharacters()` |
| Ducken | `SetShape()` prüft Überlappung und verweigert das Aufstehen |

## Netcode

Der EDD verlangt: **`(Zustand, Eingabe) → Zustand`**, ohne Zugriff auf Uhrzeit,
Zufall oder Renderzustand. Genau so ist `Update()` gebaut; der vollständige
Zustand geht über `SaveState`/`RestoreState`, `GetStateHash()` liefert einen
Vergleichswert. Test: „Netcode: (Zustand, Eingabe) -> Zustand ist reproduzierbar".

## Die Falle, die alles blockiert hat

Ein Charakter **berührt ständig etwas** — den Boden, auf dem er steht. Ein
Shape-Cast meldet diese Berührung als Treffer mit Fraktion 0. Wer einfach den
nächsten Treffer nimmt, bekommt einen Charakter, der sich **keinen Zentimeter**
bewegt (genau so gemessen). Ein Treffer zählt deshalb nur, wenn seine Normale der
Bewegung entgegensteht:

```cpp
if (normal.Dot(direction) > -0.02f) continue;   // blockiert nicht
```

## Interne Kanten

Auf Dreiecksnetzen ist die Behandlung innerer Kanten Pflicht (§8.1), sonst bleibt
der Charakter an jeder Dreieckskante hängen. In TALOS erledigt das die
Narrowphase seit **A28** für alle Körper — der Controller muss nichts extra tun.

## Grenzen

- **Keine Rotation der Plattform**: Ein Fahrstuhl, der sich *dreht*, nimmt den
  Charakter linear mit, dreht ihn aber nicht. (§8.1 nennt das als Edge-Case.)
- **Kein „rigid-body-basierter" Zweit-Controller**. Der EDD nennt ihn optional;
  wer einen simulierten Charakter will, nimmt eine Kapsel mit gesperrter Rotation.
- **Kein Schwimmen/Klettern** — das ist Spiellogik, nicht Physik.
