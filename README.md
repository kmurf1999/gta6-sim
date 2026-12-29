# gta6-sim

Standalone all-in-one driving simulation and Logitech G920 force-feedback mod for **GTA VI (`1.0.2.1` Scarlett build)** running on `vodka-continued` / `LarpCity` / `VIctory` via **VISE** (`letilav0/VISE` C11/C++20 ABI).

## Project Goals

- **480 Hz `sim_core`**: Modified Brush default tire model + Pacejka seam, tire relaxation ODE, load sensitivity, LSD/ABS/aero, and sequential/automatic gearbox FSM.
- **160 Hz G920 FFB (3:1 exact decimation)**: DirectInput8 `DISCL_EXCLUSIVE | DISCL_BACKGROUND` force-feedback pipeline with Butterworth LPF (45–65 Hz), slew-rate limiter, soft-knee saturation, WheelCheck LUT linearization, rubber brake stopper curve, and 900° soft-lock.
- **1:1 Cabin Wheel Sync & FPV POV Look**: Synchronizes the interior steering wheel animation (`0x03D0_0CA0`) to physical wheel angle while decoupling first-person D-pad POV look left/right.
- **FrameGen-Safe 2D HUD**: Lightweight POD draw-list submitted through VISE's frame-tick surface.
- **Zero-Dependency TOML Configs & Hot-Reload**: Hierarchical inheritance (`global_defaults.toml` → `classes/<class>.toml` → `cars/<car>.toml`) with validation and lock-free atomic double-buffering.

## Architecture Summary

- `src/math/`: `Vec3`, `Quat`, `Mat3`, wait-free/lock-free `Seqlock<T>`, and 2nd-order `ButterworthLPF`.
- `src/adapter/`: Platform-agnostic `IGameAdapter` boundary (`VehicleSnapshot`, `PhysicsCommand`, `DrivetrainCommand`, `ControlOverride`, `HandlingOverride`, `HudDrawList`). Zero Windows/VISE headers leak into core simulation code.
- `src/input/`: Platform-agnostic `IWheelInputBackend` (`WheelInputSnapshot`, `FfbCommand`, `PovDir`) cleanly separating DirectInput8 from `sim_core`.
- `src/config/`: Zero-dependency TOML subset parser, trivially copyable `CarConfigPod` / `G920HardwareConfig`, physical invariant validation, and `HotReloadCarConfig` double-buffered store.
- `configs/`: Starter global defaults, G920 hardware calibration, vehicle classes (`sports_modern`, `gt3`, `muscle_classic`), and per-car overrides.

See [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) and [docs/WINDOWS_RE_PLAYBOOK.md](docs/WINDOWS_RE_PLAYBOOK.md) for full details.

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
