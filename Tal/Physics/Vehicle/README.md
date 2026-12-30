# Vehicle

Wheeled vehicles on a single chassis body. Entry point: `VehicleConstraint`
(C API: `TalC/TalCVehicle.cpp`).

| file | job |
|---|---|
| `VehicleSettings.h` | wheels, engine, gearbox, differential, driver input |
| `VehicleConstraint.cpp` | per step entry, save/restore, debug drawing |
| `VehicleSuspension.cpp` | wheel casts, springs, anti roll bars |
| `VehicleDrivetrain.cpp` | gearbox, engine torque, pedals |
| `VehicleTyres.cpp` | brake, wheel spin and chassis solved per wheel; antilock and traction control |

Springs and drive torque are applied once per substep (`BeginSubstep`), so the
result does not depend on the number of solver iterations.

Tests: `UnitTests/VehicleTests.cpp`, `UnitTests/VehiclePhysicsTests.cpp`.
