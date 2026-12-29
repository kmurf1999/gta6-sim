# gta6-sim Architecture

## 1. Platform Isolation & `IGameAdapter` Boundary

All core simulation, math, config, and FFB signal-processing code lives in `gta6sim_core` with **zero Windows, DirectInput8, or VISE headers**.

- **`IGameAdapter` (`src/adapter/game_adapter.hpp`)**:
  - Uses explicit capability bitmasks (`AdapterCaps`) so callers can query which subsystems are active (telemetry, drivetrain write, control override, handling write, tire-force replacement, cabin wheel sync, camera look, HUD overlay, external force/impulse).
  - On Windows, `ViseGameAdapter` binds primarily to the **VISE C11 ABI** (`vise.h`) to avoid C++ ABI coupling across toolchains.
  - **16-byte Native Marshaling Note**: RAGE `scrGuid` and `scrVector3` native parameters/returns follow 16-byte alignment/padding rules on the `scrThread` (`0x03DE2550`) stack; the adapter wrapper explicitly packs/unpacks 16-byte slots rather than passing `math::Vec3` by raw pointer.
  - **Binary Safety Guards**: All direct RVA hooks/patches validate the target module's PE `TimeDateStamp == 1794606036` (`game_scarlett_master.exe`, base `0x140000000`) and verify expected prologue/instruction bytes at each RVA before writing any patch or reading memory. Mismatches fail closed into `ShadowTelemetry` or disable the affected capability.

## 2. Staged Hybrid Physics & Decimation

`sim_core` runs at a fixed **480 Hz** (`dt = 1/480 s`) and produces FFB commands at **160 Hz** via exact **3:1 decimation** (every 3rd solver step averages/samples aligning torque and suspension load into the FFB pipeline).

Physics integration operates across three progressive modes (`PhysicsMode`):

1. **Mode 1 — `ShadowTelemetry`**:
   - Read-only telemetry (`VehicleSnapshot`) + G920 input capture + shadow tire/suspension state estimation + FFB generation + 2D HUD. Safe fallback if any write-RVA guard fails.
2. **Mode 2 — `HandlingPlusAugment`**:
   - Applies tuned handling overrides (`ChassisHandlingData`, `WheelsHandlingData`, `BikeHandlingData` / `phArchetypePhys`), disables intrusive arcade steering-assist/ESC/TCS where verified, drives ECS `0x32` drivetrain/RPM/gear state, and injects controlled yaw/pitch/roll or aero augmentation impulses.
3. **Mode 3 — `TireForceReplace` (Stage 3a → Stage 3b)**:
   - **Stage 3a**: Suppresses native `CWheel` lateral/longitudinal tire force accumulation (`Fx`/`Fy`), evaluates `sim_core` Modified Brush (default) or Pacejka tire model with relaxation-length ODE and load sensitivity, and injects wheel/body forces back into the physics sub-step.
   - **Stage 3b (optional)**: Full suspension/anti-roll/damper replacement inside the verified physics sub-step hook once `CWheel` contact & `phArchetypePhys` offsets are validated.

## 3. Logitech G920 Input & FFB Pipeline

Isolated behind `IWheelInputBackend` (`src/input/input_backend.hpp`):

- **Device Acquisition**: Dynamically loads `System32\dinput8.dll` (`DirectInput8Create`) to prevent ASI/loader DLL search hijacking, acquiring the G920 with `DISCL_EXCLUSIVE | DISCL_BACKGROUND`.
- **Cross-Thread Transport**: Lock-free `Seqlock<WheelInputSnapshot>` (input → 480 Hz sim) and `Seqlock<FfbCommand>` (160 Hz FFB → DirectInput8 worker).
- **Signal Conditioning (160 Hz)**:
  1. Aligning torque (`pneumatic_trail + mechanical_trail` × lateral force) + road/kerb vertical load impulse + speed-scaled damping.
  2. **45–65 Hz 2nd-order `ButterworthLPF`** to suppress G920 helical-gear chatter.
  3. **Slew-rate limiter** to cap sudden step impulses.
  4. **Soft-knee compressor** (`soft_knee_start` → `1.0`) preventing hard clipping near peak motor torque.
  5. **900° Soft-lock** spring-damper wall at `±max_wheel_angle_deg`.
  6. **WheelCheck LUT** deadzone/non-linearity compensation for the G920 dual-motor deadband.
- **Pedal Conditioning**: Deadzones + 3-point **rubber brake stopper curve** (`G920HardwareConfig::brake_rubber_curve`) mapping physical G920 brake pedal load to linear hydraulic brake demand.

## 4. FPV + D-Pad POV Look & Cabin Wheel Sync

- G920 steering input drives the physics/game steer target and synchronizes the 1:1 interior steering wheel animation (`0x03D0_0CA0`) via `ControlOverride::cabin_wheel_angle_rad` when `is_first_person` is true.
- The G920 D-pad (`PovDir::Left`, `Right`, `Up`, `Down`, `Center`) feeds `ControlOverride::look_yaw_offset_rad` / `look_pitch_offset_rad` independently of steering wheel IK so looking into apexes or mirrors never disturbs wheel angle or steering inputs.

## 5. Lock-Free `CarConfigPod` Hot-Reload

- `CarConfigPod` (`src/config/car_config.hpp`) is strictly `std::is_trivially_copyable_v`, fixed-size, and heap-free.
- Configs layer deterministically: `configs/global_defaults.toml` → `configs/classes/<class>.toml` → `configs/cars/<car>.toml`.
- `HotReloadCarConfig` (`src/config/config_store.hpp`) maintains two `CarConfigPod` buffers (`buffers_[2]`) and an `std::atomic<uint32_t> active_idx_`.
- A slow background/tick poll checks file `mtime`s across all 3 layers, parses and runs `validate_car_config()` into the inactive slot, and atomically flips `active_idx_` (`memory_order_release`) **only if valid**. On parse or invariant failure, the prior valid buffer stays active.
- The 480 Hz loop reads `active()` (`memory_order_acquire`) with zero locks or allocations.

## 6. Roadmap (Milestones 0–4)

See [plans/MILESTONES.md](../plans/MILESTONES.md) for detailed sub-milestones, verification baselines, and acceptance gates, and [plans/WINDOWS_HANDOFF.md](../plans/WINDOWS_HANDOFF.md) for the Windows bring-up runbook.

- **Milestone 0 (Done)**: Repo scaffold, CMake/GCC-12/MSVC presets, `math` primitives (`Vec3`, `Quat`, `Mat3`, `Seqlock`, `ButterworthLPF`), `IGameAdapter` & `IWheelInputBackend` contracts, zero-dependency TOML parser, layered config store + atomic hot-reload, starter configs, Catch2 unit tests.
- **Milestone 1 (Done)**: `sim_core` 480 Hz solver (Modified Brush + Pacejka seam, relaxation ODE, load sensitivity, LSD/ABS/aero) + `gearbox_fsm` (sequential/auto gearbox FSM) + 6-DOF mock rig + offline Catch2 validation suite (skidpad, braking, shift transients).
- **Milestone 2 (Done)**: `ffb_core` (160 Hz 3:1 decimation, `ButterworthLPF`, slew limiter, soft-knee compressor, 900° soft-lock, WheelCheck LUT, pedal rubber curve) + `camera_core` (FPV D-pad POV look & cabin wheel sync) + `hud_model` (FrameGen-safe 2D HUD) + `SimController` + expanded class configs + Windows adapter/input skeletons (`ViseGameAdapter` / `DInput8G920Backend`).
- **Milestone 3 (Next — Windows Live Bring-Up)**: VISE `vise.h` ABI reconciliation + `DirectInput8` G920 bring-up + ImGui calibration wizard + Mode 1 (`ShadowTelemetry`) via VISE C11 `IGameAdapter` + FrameGen-safe 2D HUD + 160 Hz FFB, progressing to Mode 2 (`HandlingPlusAugment`) + cabin wheel sync (`0x03D0_0CA0`) + FPV POV look.
- **Milestone 4 (Planned — Windows RE Sprint + Mode 3)**: Windows RE sprint (Ghidra 12.x + `bethington/ghidra-mcp`, x64dbg MCP, `ReClass.NET-MCP` for RAGE 9 ECS/wheel/physics sub-step offsets) + Mode 3 `TireForceReplace` (Stage 3a → Stage 3b) + per-car TOML library + live tuning.
