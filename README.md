# APEX VI (`gta6-sim`) — Sim-Racing Physics & 250 Hz FFB Mod for GTA VI (`1.0.2.1`)

![APEX VI Hero Banner](docs/marketing/hero_banner.jpg)

An iRacing-inspired closed-loop driving simulation, 250 Hz DirectInput8 Force Feedback, and cockpit immersion mod for **GTA VI `1.0.2.1`** (Story Mode only) built for **VISE** / **Vodka Continued**.

![APEX VI Feature Showcase](docs/marketing/feature_showcase.jpg)

> **Story Mode / Offline Only.** Contains zero Rockstar Games assets or game binaries. Requires your own copy of GTA VI `1.0.2.1` + VISE (`v1.2+`).

---

## Key Features

- **Mode 3 Closed-Loop Tire & Drivetrain Physics (`TireForceReplace`):**
  - Pacejka Magic Formula 6.1 combined-slip `Fx`/`Fy` + Brush tire model option, running live inside GTA VI's physics substep (~90–150 Hz) while preserving native collisions, suspension vertical `Fz`, and vehicle damage.
  - 4-substep wheel-spin ODE (~400 Hz) with reflected flywheel inertia, Salisbury LSD (preload + power/coast lock), stateful per-wheel ABS, progressive Traction Control (`TC 1–5`), 7-surface grip/drag classification (`Asphalt`, `Concrete`, `Kerb`, `Wet`, `Gravel`, `Grass`, `Sand/Mud`), and directional kerb/crash physics.
  - Non-hunting **Sequential (`SEQ`)** and **Automatic (`AUTO`)** DCT transmission with rev-matched downshifts, smooth 18 ms shift torque ramping, and high-gear launch lugging protection.
- **250 Hz Force Feedback & Multi-Wheel Support:**
  - Single-clock 250 Hz DirectInput8 FFB driven directly from front-tire self-aligning torque (pneumatic + mechanical trail), 2nd-order Butterworth LPF, slew-rate limiter, soft-knee compressor, active damping, speed-scaled dry-scrub damper, and 900°/per-car soft-lock walls.
  - Declarative wheel profile table ([src/input/wheel_profiles.hpp](src/input/wheel_profiles.hpp)) supporting **Logitech** (G923 Xbox/PS, G920, G29, G27, G25, DFGT, G PRO), **Thrustmaster** (T300RS, TX, T-GT, T150, TMX, T248, T500RS, T818), **Fanatec** (CSL DD, CSW v2.5, CSL Elite, Podium DD1/DD2), **MOZA**, **Simagic**, **Simucube**, **CAMMUS**, plus a **generic DirectInput8 FFB wheel fallback**.
  - **Conflict-Free Logitech RPM Shift LEDs** via the official Logitech DirectInput `Escape` driver path (serialized cleanly with FFB on G HUB — zero raw HID handle contention).
- **In-Cockpit Tire & Surface Audio (Paired with Synced Native Engine Audio):**
  - Warm low-mid in-cockpit front understeer & progressive scrub DSP, rear oversteer/skid howl, gravel pebble crunch, standing-water spray, kerb thumps, and chassis crash booms—while GTA VI's native per-car engine sound stays synced to Mode 3 RPM & gear shifts.
- **Clean HUD & Unified `F4` 4-Tab Mod Menu:**
  - Compact bottom-right gear/RPM/speed/bias/TC/surface cluster + live iRacing-style scrolling pedal/steering trace chart.
  - **`F4` 4-Tab Mod Menu:** Live in-car Black Box (`Car Setup`, including `Car FFB Scale` and `SEQ / AUTO` transmission), `Wheel & FFB` tuning, `Pedals & Audio` calibration, contextual hover descriptions for every setting, automatic **per-car setup saving** (`configs/setups/<profile>.toml` + global `configs/hardware/g920_default.toml` on **`S`**), and a built-in **`Car Spawner`** tab with 26 tuned stock GTA VI cars across 5 categories (`Super`, `Sports`, `Muscle`, `Classics`, `Rally & SUV`) + automatic conditional detection for supported add-on cars (including **2024 Mercedes-AMG GT 63 `gt63`** and **2023 Audi R8 V10 Performance `r8`** when installed via Valet).
- **Car-Only Smart Bypass (Zero Camera Overrides):**
  - Automatically sleeps (0-native bypass, zero FFB/HUD/audio interference) when entering planes, helicopters, boats, jetskis, motorcycles, bicycles, or trains—and never overrides or locks your game camera view mode.

---

## Requirements

1. **GTA VI `1.0.2.1`** (`game_scarlett_master.exe`, PE `TimeDateStamp = 1794606036`)
2. **VISE `v1.2+`** (bundled with **Vodka Continued**)
3. **Steering Wheel Driver:**
   - Logitech wheels: Install **Logitech G HUB**, set Operating Range to **900°**, and keep **Centering Spring OFF**.
   - Other brands (Thrustmaster / Fanatec / MOZA / Simagic): Set driver rotation to **900°** (or match your `Max Wheel Angle` in `F4`).

---

## Installation

1. Extract the release `.zip` into your **Vodka Continued / VISE** root folder so the files land at:
   ```text
   <your-vodka-folder>/
   └── plugins/
       ├── gta6_sim.asi
       └── configs/
           ├── global_defaults.toml
           ├── classes/*.toml
           ├── cars/0x*.toml
           └── hardware/g920_default.toml
   ```
2. Launch GTA VI `1.0.2.1` with your steering wheel plugged in.
3. Hop into any car — press **`F4`** to tune FFB/pedals, switch `SEQ / AUTO`, or open the **`Car Spawner`** tab (press **`S`** inside `F4` to save your hardware & per-car setup).

---

## Controls

### Keyboard Shortcuts
| Key | Action |
|---|---|
| **`F4`** | Unified 4-Tab Mod Menu (`Q/E` or `Tab` switch tab, `↑/↓` select, `←/→` adjust or change spawner category, `Enter`/`1–9` spawn car, `A` Auto-FFB, `S` save) |
| **`Home`** | Toggle compact dev telemetry strip |

### Logitech G923 Xbox / G920 Wheel Controls
| Control | Action |
|---|---|
| **Right / Left Paddle** | Shift Up / Down (`SEQ`), or `R ↔ N ↔ 1` at stop & temporary override (`AUTO`) |
| **`A` (hold)** | Handbrake |
| **`B` (tap / hold + D-Pad)** | Tap = next radio station; Hold + D-Pad = Radio Wheel (release `B` to select) |
| **`X` / `Y` (tap)** | Toggle driver door / Exit vehicle |
| **`LSB` / `RSB` (tap)** | Left / Right turn signal (blinkers) |
| **D-Pad Up (tap)** | Headlights (`Off / Low / High`) |
| **D-Pad Left / Right / Down** | Look Left / Right / Behind in first-person |
| **Red Dial Center (hold)** | Horn |
| **`+` / `-` Rocker** | Live Brake Bias (`+0.5%` / `-0.5%` Front) |
| **Red Dial CW / CCW** | Live Traction Control (`OFF` / `TC 1–5`) |
| **Hamburger / Two Squares** | Native Pause Menu & Map / Camera View |

---

## Adding Support for More Wheels or Add-On Cars

- **New Wheel Model:** Add a single line to `kWheelProfiles[]` in [`src/input/wheel_profiles.hpp`](src/input/wheel_profiles.hpp) with its USB `(VID, PID)`, FFB polarity default, and paddle/handbrake button masks. Unlisted DirectInput8 FFB wheels also connect automatically via the generic fallback.
- **New Add-On Car:** Drop a tuned `configs/cars/0x<16-hex-mm3-64>.toml` file in `plugins/configs/cars/` and add one `is_addon = true` entry in [`src/config/car_spawn_catalog.hpp`](src/config/car_spawn_catalog.hpp) — it will automatically appear in **`F4` → `Car Spawner`** only when installed via Valet/CarLoader.

---

## Building from Source (Windows MSVC)

Place the official `letilav0/VISE` headers in `third_party/vise/include/`, then from a Visual Studio 2022 x64 Developer Prompt:

```powershell
cmake --preset windows-msvc-release
cmake --build build/windows-msvc-release --parallel
```

To build a release archive ready for GitHub Releases or `gta6-mods.fr`:

```powershell
powershell -ExecutionPolicy Bypass -File scripts/package_release.ps1 -Version "1.0.0"
```
