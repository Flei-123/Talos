# TalC

The C API, the only stable ABI of Talos.

| file | job |
|---|---|
| `talos.h` | the public header |
| `TalC.cpp` | world, shapes, bodies, constraints, characters, soft bodies |
| `TalCVehicle.cpp` | wheeled vehicles |
| `TalCInternal.h` | what those two share |
| `Sample.c` | compiled with a C compiler to prove the header is C |

Tests: `UnitTests/CApiTests.cpp`, `UnitTests/VehiclePhysicsTests.cpp`.
