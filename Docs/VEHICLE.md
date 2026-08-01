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
| **Aufhängung** | **ShapeCast** statt Raycast (§8.5) — ein Raycast fällt in jede Bordsteinkante. Feder-Dämpfer mit `k = m·ω²`, `c = 2ζ√(km)` |
| **Reifen** | Längs- und Querkraft als **Constraints im selben Solver** mit akkumuliertem, begrenztem Impuls |
| **Reibkreis** | längs und quer teilen sich eine Haftgrenze — wer voll bremst, kann nicht mehr lenken |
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

## Offen (A33)

- **Bremsweg**: aus 54 km/h wird das Fahrzeug erst schneller (88 km/h), bevor es
  steht. Die Bremse wirkt einmal pro Tick auf die Raddrehzahl; der
  Längs-Constraint zieht sie im Substep wieder hoch. Richtig wäre ein
  Bremsmoment **im Substep**.
- **Überschlag**: 12-Grad-Rampe und volle Lenkung aus 50 km/h werfen das
  Fahrzeug um. §8.5 verlangt **tiefen Schwerpunkt** und **manuell gesetzten
  Trägheitstensor** — beides fehlt dem Testfahrzeug. Achtung: Ein
  `OffsetCenterOfMassShape` allein genügt nicht, weil die Radpositionen relativ
  zum COM angegeben sind und sich mitverschieben.
- **Motorrad** nicht gebaut. **Kettenfahrzeuge** sind in §8.7 ausdrücklich
  gestrichen, stehen aber in der S21-Zeile — Widerspruch im EDD, hier zugunsten
  von §8.7 entschieden.
