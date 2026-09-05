# Talos

A deterministic rigid-body physics engine in C++17. No dependencies, no CMake,
no Jolt/PhysX/Bullet code inside -- written from an engineering design document
(`Docs/`), tested against it.

* **Deterministic.** Bit-identical results across 1-16 threads and between the
  SSE and the scalar path (`-ffp-contract=off`, fixed x86-64-v2 baseline, no
  fast-math). Every sample carries a rollback hash.
* **Complete for a game.** Broad/narrow phase, TGS-soft solver, 12 constraint
  types, compound shapes, CCD, queries, characters, vehicles, ragdolls, XPBD
  soft bodies, mesh cooking with convex decomposition.
* **Two APIs.** C++ (`Tal/`, namespace `Talos`) and a flat C API (`TalC/talos.h`,
  prefix `tal_`) for engines and bindings.
* **Tooling.** Fuzzer with repro minimisation, Chrome-trace profiler,
  standalone viewer with recording, streaming and scrubbing (`TalViewer/`).

Talos is the default physics backend of [Daidalos](https://github.com/Flei-123/Daidalos).

## Build

```bash
./build.sh release        # or: debug | checked | scalar | tsan | asan
./build/test_talos        # unit tests
./build/talsamples --all  # samples, each with determinism + rollback check
```

Output goes to `build/`. `TAL_LIB_ONLY=1 ./build.sh` builds just the static
library (that is what the mingw cross build for Windows uses). The CI matrix
(`ci.sh`, `.github/workflows/ci.yml`) runs the same script in every mode with
g++ and clang++.

## Status

Stages S0-S23 of the design document are implemented; see
`Docs/RELEASE_NOTES.md` for the table, the numbers (unit tests, samples, fuzz
seeds) and the list of bugs found by fuzzing and samples. Open items are listed
there too -- vehicles still miss the inertia tensor and motorcycle model.

## Documentation

| File | Content |
|---|---|
| `Docs/GETTING_STARTED.md` | shortest complete simulation, build modes |
| `Docs/ARCHITEKTUR.md` | module layout, data flow per tick |
| `Docs/C_API.md` | the `tal_*` C interface |
| `Docs/THREADING.md` | job graph, graph colouring, determinism contract |
| `Docs/PRECISION.md` | float32 limits, measured |
| `Docs/PERFORMANCE.md` | benchmarks and regression thresholds |
| `Docs/SOFTBODY.md`, `Docs/VEHICLE.md`, `Docs/CHARACTER.md`, `Docs/VIEWER.md` | subsystems |
| `Docs/ABWEICHUNGEN.md`, `Docs/BEFUNDE.md`, `Docs/REGELN.md` | deviations from the design, findings, rules |

The documentation is currently written in German.

## Licence

MPL-2.0 -- see `LICENSE` and `NOTICE`. Use it in a closed product freely;
changes to Talos files themselves must be published. A commercial licence
without that obligation is available from the author on request.
