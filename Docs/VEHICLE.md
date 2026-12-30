# TALOS — Fahrzeuge (S21)

Aufbau in drei Schichten, wie §8.5 es vorgibt: **Aufhängung → Reifen → Antrieb**.

```cpp
#include "Tal/Physics/Vehicle/VehicleConstraint.h"

VehicleSettings settings;
for (int i = 0; i < 4; ++i) { WheelSettings w; /* Position, Radius, Federweg … */ settings.mWheels.push_back(w); }
DifferentialSettings diff; diff.mLeftWheel = 2; diff.mRightWheel = 3;
settings.mDifferentials.push_back(diff);

Ref<VehicleConstraint> vehicle = new VehicleConstraint(*chassis_body, settings);
system.AddConstraint(vehicle.GetPtr());

// pro Tick:
vehicle->SetInput(input);                    // Gas, Lenken, Bremse, Handbremse
vehicle->PreSimulate(1.0f / 60.0f, system);  // Aufhängung abtasten, Antrieb verteilen
system.Update(1.0f / 60.0f, 1, &temp, &jobs);
```

## Was drinsteckt

| Schicht | Umsetzung |
|---|---|
| **Aufhängung** | **ShapeCast** statt Raycast (§8.5) — ein Raycast fällt in jede Bordsteinkante. Feder-Dämpfer mit `k = m·ω²`, `c = 2ζ√(km)`; das letzte Viertel des Federwegs ist ein zehnmal härterer Gummianschlag |
| **Reifen** | Längs- und Querkraft als **Constraints im selben Solver** mit akkumuliertem, begrenztem Impuls |
| **Reibkreis** | längs und quer teilen sich eine Haftgrenze — wer voll bremst, kann nicht mehr lenken |
| **Helfer** | `SetAssists` / `tal_vehicle_set_assists`: ABS und Antischlupf je Rad im Reifen-Solver; Bremsweg mit der Haft- statt der Gleitreibung, und das Auto lenkt dabei weiter |
| **Relaxation Length** | §8.5 nennt sie Pflicht. Umgesetzt als Low-Speed-Blending in ein **Sticking-Modell** — genau die Alternative, die der EDD vorschlägt |
| **Antrieb** | Drehmomentkurve → Kupplung → Getriebe (Automatik mit Schaltzeit) → Differential mit Sperrwirkung |
| **Anti-Roll-Bar** | koppelt die Federwege einer Achse |

## Gemessen

| | Wert | Sollwert |
|---|---|---|
| Statische Einfederung (1,5 t, 1,6 Hz) | **9,3 cm** | `g/ω²` = 9,7 cm |
| Federkraft je Rad im Stand | **3.700 N** | Gewicht/4 = 3.679 N |
| Restbewegung im Stand | **< 0,35 m/s** | — |

Die Federung ist damit **nachrechenbar**, nicht getuned.

## Drei Fehler auf dem Weg — alle drei lehrreich

1. **Soft-Constraint-Formel von Hand nachgebaut**, Impulsanteil vergessen → das
   Fahrzeug wurde mit **500 m/s** in die Luft geschossen. *Nimm die Formel, die
   schon da ist (`SoftParams`).*
2. **Federung im Relax-Pass gelöst** → sie baute ihre eigene Wirkung jeden
   Substep wieder ab. *Der Relax-Pass ist für Zwänge da, nicht für Federn.*
3. **Kontaktnormale zeigte nach unten** → die „Federkraft" drückte das Fahrzeug
   in die Straße: alle vier Federn auf Anschlag, Chassis auf der Fahrbahn,
   **56 kN ohne Wirkung**. *Normalenrichtung erzwingen, nicht auf ein Vorzeichen
   vertrauen.*

## Auslegung: der gemessene Zielkonflikt

Radpositionen werden im **Shape-Raum** angegeben. Ein `OffsetCenterOfMassShape`
senkt damit nur den Schwerpunkt und lässt die Aufhängung, wo sie ist:

```cpp
Ref<Shape> body = new OffsetCenterOfMassShape(Vec3(0, -0.2f, 0), new BoxShape(...));
```

Vollgas 5 s, dann Vollbremsung:

| COM-Versatz | Endgeschwindigkeit | Bremsweg | Reststand |
|---|---|---|---|
| 0,00 m | 44,8 km/h | 52,6 m | 37,4 km/h |
| **−0,20 m** | 22,1 km/h | **2,0 m** | 0 km/h |
| −0,35 m | 16,1 km/h | **1,1 m** | 0 km/h |

Tiefer Schwerpunkt = mehr Last vorn (hier nicht angetrieben) = weniger Vortrieb,
dafür kurzer Bremsweg. Dieser Kompromiss gehört ins Fahrzeug, nicht in die Engine.

## Offen (A33)

- **Trägheitstensor** kommt weiter aus der Kollisionsform. §8.5 verlangt, ihn
  manuell zu setzen — ohne das überschlägt sich das Fahrzeug an der Rampenkante.
- **Handbremse** verzögert messbar, blockiert die Hinterräder aber nicht
  vollständig: das Bremsmoment konkurriert im Substep mit der Rückwirkung des
  Längs-Constraints.
- **Motorrad** nicht gebaut. **Kettenfahrzeuge** sind in §8.7 ausdrücklich
  gestrichen, stehen aber in der S21-Zeile — Widerspruch im EDD, hier zugunsten
  von §8.7 entschieden.
