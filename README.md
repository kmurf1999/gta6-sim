# gta6-sim

**Status:** Milestones 0–2 **Complete** (Linux verified: 38/38 Catch2 tests, 35,074 assertions, 0 warnings) | **Next:** Milestone 3 — Windows Live Bring-Up (`1.0.2.1`)

Standalone all-in-one driving simulation and Logitech G920 force-feedback mod for **GTA VI (`1.0.2.1` Scarlett build)** running on `vodka-continued` / `LarpCity` / `VIctory` via **VISE** (`letilav0/VISE` C11/C++20 ABI).

## Project Goals

- **480 Hz `sim_core`**: Modified Brush default tire model + Pacejka seam, tire relaxation ODE, load sensitivity, LSD/ABS/aero, and sequential/automatic gearbox FSM.
- **160 Hz G920 FFB (3:1 exact decimation)**: DirectInput8 `DISCL_EXCLUSIVE | DISCL_BACKGROUND` force-feedback pipeline with Butterworth LPF (45–65 Hz), slew-rate limiter, soft-knee saturation, WheelCheck LUT linearization, rubber brake stopper curve, and 900° soft-lock.
- **1:1 Cabin Wheel Sync & FPV POV Look**: Synchronizes the interior steering wheel animation (`0x03D0_0CA0`) to physical wheel angle while decoupling first-person D-pad POV look left/right.
- **FrameGen-Safe 2D HUD**: Lightweight POD draw-list submitted through VISE's frame-tick surface.
- **Zero-Dependency TOML Configs & Hot-Reload**: Hierarchical inheritance (`global_defaults.toml` → `classes/<class>.toml` → `cars/<car>.toml`) with validation and lock-free atomic double-buffering.

## Architecture Summary

- `src/math/`: `Vec3`, `Quat`, `Mat3`, wait-free/lock-free `Seqlock<T>`, and 2nd-order `ButterworthLPF`.
- `src/config/`: Zero-dependency TOML subset parser, trivially copyable `CarConfigPod` / `G920HardwareConfig`, physical invariant validation, and `HotReloadCarConfig` double-buffered store.
- `src/sim_core/`: 480 Hz 6-DOF vehicle solver (`VehicleSolver`), Modified Brush & Pacejka tire models with relaxation ODE & load sensitivity, Open/LSD/Locked differentials & ABS (`Drivetrain`), and sequential/automatic `GearboxFsm`.
- `src/ffb_core/`: 160 Hz 3:1 decimated `FfbProcessor` (aligning torque + kerb jolt, Butterworth LPF, slew-rate limiter, soft-knee saturation, 900° soft-lock) and 2-column `WheelCheck` LUT loader.
- `src/camera_core/`: `CameraController` for critically damped FPV D-pad POV glances, speed-gated rear-slip look-ahead, and 1:1 cabin steering wheel angle calculation.
- `src/hud_model/`: `HudBuilder` emitting bounded, trivially copyable `HudDrawList` primitives for FrameGen-safe 2D overlay rendering.
- `src/runtime/`: `SimController` orchestrating fixed 480 Hz physics stepping, 3:1 FFB decimation, camera/cabin wheel updates, HUD submission, and hot-reload config polling.
- `src/adapter/`: Platform-agnostic `IGameAdapter` boundary (`VehicleSnapshot`, `PhysicsCommand`, `DrivetrainCommand`, `ControlOverride`, `HandlingOverride`, `HudDrawList`), 6-DOF `MockGameAdapter`, and Windows `ViseGameAdapter` + `1.0.2.1` RVA skeleton.
- `src/input/`: Platform-agnostic `IWheelInputBackend`, `G920Conditioner` (deadzones, 3-point rubber brake curve, 40 ms paddle debounce), `MockWheelBackend`, and Windows `DInput8G920Backend` skeleton.
- `configs/`: `global_defaults.toml`, `hardware/g920_default.toml`, all 6 vehicle class configs (`gt3`, `sports_modern`, `muscle_classic`, `sedan`, `suv`, `rally`), and `cars/example_gt3_coupe.toml`.
- `tools/sim_runner.cpp` & `tests/`: Offline 6-DOF maneuver CLI (`skidpad`, `step_steer`, `trail_brake`, `slope_hold`, `accel_shift`, `kerb_strike`) and Catch2 unit/maneuver test suites.

## Documentation & Handoff

- [plans/MILESTONES.md](plans/MILESTONES.md) — Authoritative Milestones 0–4 tracker, verification baseline, and acceptance gates.
- [plans/WINDOWS_HANDOFF.md](plans/WINDOWS_HANDOFF.md) — "Start Here on Windows" build, deployment, G920 Day-1 checklist, and agent starter prompt.
- [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) — Core boundaries, 480/160 Hz decimation, FFB pipeline, and lock-free hot-reload design.
- [docs/WINDOWS_RE_PLAYBOOK.md](docs/WINDOWS_RE_PLAYBOOK.md) — GTA VI `1.0.2.1` RVA table, RAGE 9 ECS notes, and free Windows MCP RE stack.

## Linux Build & Tests

Requires `gcc-12`/`g++-12`, `cmake` 3.24+, `ninja`, and system `Catch2` v3 (offline, no `FetchContent`).

```bash
cmake --preset linux-debug && cmake --build --preset linux-debug && ctest --preset linux-debug --output-on-failure
```

With AddressSanitizer + UndefinedBehaviorSanitizer:

```bash
cmake --preset linux-asan && cmake --build --preset linux-asan && ctest --preset linux-asan --output-on-failure
```

## Windows Transition Overview

On Windows (Visual Studio 2022 Build Tools + Ninja):
1. Drop the official `letilav0/VISE` headers into `third_party/vise/include/` (see `third_party/vise/README.md`).
2. Complete the `TBD (Windows RE)` verifications in `docs/WINDOWS_RE_PLAYBOOK.md`.
3. Configure and build with `windows-msvc-debug` or `windows-msvc-release` (`GTA6SIM_BUILD_PLUGIN=ON`) to produce the `.asi` plugin alongside the Windows DirectInput8 G920 backend and VISE `IGameAdapter` implementation.
