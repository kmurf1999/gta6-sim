# APEX VI (`gta6-sim`) — Sim-Racing Physics & 250 Hz Wheel FFB for GTA VI

![APEX VI Hero Banner](docs/marketing/hero_banner.jpg)

**Turn Vice City into a real sim rig.** **APEX VI** replaces GTA VI's arcade vehicle grip with a live closed-loop **Pacejka 6.1** tire & drivetrain simulation, single-clock **250 Hz DirectInput8 Force Feedback**, tactile **14 Hz ABS** wheel feedback, synced **Logitech RPM shift LEDs**, in-cockpit tire/surface audio, and an **iRacing-style telemetry HUD**—all while keeping GTA VI's native collisions, suspension, and damage intact.

![APEX VI Feature Showcase](docs/marketing/feature_showcase.jpg)

> **Story Mode / Offline Only.** Contains zero Rockstar Games assets or game binaries. Built for **GTA VI `1.0.2.1`** (`game_scarlett_master.exe`, PE `TimeDateStamp = 1794606036`) on **VISE `v1.2+` / Vodka Continued**.
>
> **Latest Release:** Download [`gta6-sim-v1.0.0.zip`](https://github.com/kmurf1999/gta6-sim/releases/tag/v1.0.0) from GitHub Releases.

---

## Key Features

- **Mode 3 Closed-Loop Pacejka Tire & Drivetrain Physics (`TireForceReplace`):**
  - Pacejka Magic Formula 6.1 combined-slip `Fx`/`Fy` (plus switchable Analytic Brush model) running live inside GTA VI's physics substep (~90–150 Hz) while preserving native vehicle collisions, suspension vertical `Fz`, and chassis damage.
  - ~400 Hz 4-substep wheel-spin ODE with reflected flywheel inertia, Salisbury limited-slip differential (preload + power/coast lock), zero-sum per-car static weight-bias alignment (e.g., authentic **40/60 rear-engine** launch bite on the Comet S2 GT3 RS), longitudinal squat/dive weight transfer, and 7-surface grip/drag classification (`Asphalt`, `Concrete`, `Kerb`, `Wet`, `Gravel`, `Grass`, `Sand/Mud`).
- **Peak-Holding Racing ABS, Launch-Ready TC & Live Brake Bias:**
  - Full hydraulic caliper headroom across all 28 cars so you hit crisp threshold braking around 60–75% pedal, trigger peak-holding racing ABS with a tactile **14 Hz pulse through the steering wheel** + distinct front-tire ABS scrub audio, or toggle **`ABS: OFF`** for pure front-wheel lockup & threshold braking.
  - Live **Brake Bias (`±0.5%` front)**, **Diff Power Lock**, **Handling Balance**, and launch-friendly progressive **Traction Control (`OFF` / `TC 1–5`)** that grips cleanly right off the line from `0.5 m/s`.
- **1:1 Synced DCT Sequential / Auto Gearbox & Dash Telemetry:**
  - Non-hunting **Sequential (`SEQ`)** and **Automatic (`AUTO`)** DCT transmission with rev-matched downshift blips, smooth 18 ms upshift torque ramping, physical clutch pedal support, and high-gear launch lugging protection.
  - Live wheel-radius & physics-thread gearbox sync keeps **3D cockpit tachometers**, **native engine audio**, **bottom-right HUD**, and **Logitech shift LEDs** locked 1:1 across all stock and add-on cars.
- **250 Hz DirectInput8 Force Feedback & Plug-and-Play Multi-Wheel Support:**
  - Single-clock 250 Hz FFB driven directly from front-tire self-aligning torque (pneumatic + mechanical trail), 2nd-order Butterworth LPF, slew-rate limiter, soft-knee compressor, active + dry-scrub damping, 900°/per-car soft-lock walls, directional kerb/crash jolts, 14 Hz ABS chatter, one-key **`[A]` Auto-FFB**, and **WheelCheck LUT** CSV support.
  - Declarative USB `(VID, PID)` profile table ([`src/input/wheel_profiles.hpp`](src/input/wheel_profiles.hpp)) supporting **Logitech** (G923 Xbox/PS, G920, G29, G27, G25, DFGT, G PRO), **Thrustmaster** (T300RS, TX, T-GT, T150, TMX, T248, T500RS, T818), **Fanatec** (CSL DD, CSW v2.5, CSL Elite, Podium DD1/DD2), **MOZA**, **Simagic**, **Simucube**, **CAMMUS**, plus an automatic **generic DirectInput8 FFB wheel fallback**.
  - **Conflict-Free Logitech RPM Shift LEDs** via the official Logitech DirectInput `Escape` driver path—zero raw HID handle contention with G HUB.
- **In-Cockpit Tire & Surface Audio (Paired with Native Engine Audio):**
  - 44.1 kHz stereo procedural DSP: warm low-mid front understeer & ABS threshold scrub, rear oversteer/wheelspin howl, loose gravel pebble crunch, wet wheel-arch spray, serrated kerb thumps, and deep chassis crash booms—layered cleanly beneath GTA VI's synced native engine audio.
- **iRacing-Style HUD & Unified `F4` 4-Tab Mod Menu:**
  - Compact bottom-right telemetry cluster (Gear, RPM/Redline + 5-segment shift bar, `MPH`/`KM/H`, Brake Bias, TC, ABS, FFB Clipping, live Surface badge) + scrolling **Throttle / Brake / Clutch / Steering trace chart**.
  - **`F4` 4-Tab Mod Menu** (zero conflict with Vodka Continued's `F5`–`F11` shortcuts): `Car Setup` (including per-car `Car FFB Scale` & `SEQ / AUTO`), `Wheel & FFB`, `Pedals & Audio`, plain-English hover explanations for every setting, automatic **per-car setup saving** (`configs/setups/<profile>.toml` + global `configs/hardware/g920_default.toml` on **`S`**), and a built-in **`Car Spawner`** tab with **27 tuned stock GTA VI cars** (including the ND2 MX-5 Cup-tuned **Benefactor Spritz** roadster!) across 5 classes + auto-detected Valet add-on cars (**2024 Mercedes-AMG GT 63 `gt63`**, **2023 Audi R8 V10 Performance `r8`**). Spawned cars automatically clear stolen/alarm flags.
- **Car-Only Smart Bypass (Zero Camera Overrides):**
  - Automatically sleeps (zero FFB/HUD/audio interference) on planes, helicopters, boats, jetskis, motorcycles, bicycles, and trains—and never overrides or locks your game camera view mode.

---

## Requirements

1. **GTA VI `1.0.2.1`** (`game_scarlett_master.exe`, PE `TimeDateStamp = 1794606036`)
2. **VISE `v1.2+`** (bundled with **Vodka Continued**)
3. **Steering Wheel Driver:**
   - **Logitech wheels:** Install **Logitech G HUB**, set Operating Range to **900°**, and keep **Centering Spring OFF**.
   - **Other wheels (Thrustmaster / Fanatec / MOZA / Simagic / DD):** Set driver rotation to **900°** (or match `Max Wheel Angle` in `F4`).

---

## Installation

1. Extract `gta6-sim-v1.0.0.zip` into your **Vodka Continued / VISE** root folder so files land at:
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
2. Plug in your steering wheel and launch **GTA VI `1.0.2.1`**.
3. Hop into any car (or press **`F4`** → **`Car Spawner`** to spawn one of the 27+ tuned cars), drive a few corners, tap **`A`** inside **`F4`** for one-key **Auto-FFB**, dial in your brake/throttle cutoffs in **`Pedals & Audio`**, and press **`S`** to save your hardware & per-car setup.

---

## Controls

![Logitech G923 / G920 Wheel Button Map](docs/marketing/wheel_button_map.jpg)

### Keyboard Shortcuts
| Key | Action |
|---|---|
| **`F4`** | Unified 4-Tab Mod Menu (`Q/E` or `Tab` switch tab, `↑/↓` select, `←/→` adjust or switch spawner class, `Enter`/`1–9` spawn car, `A` Auto-FFB, `T` FFB test pulse, `S` save, `Esc` close) |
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
| **D-Pad Left / Right / Down** | Look Left / Right / Behind in cockpit view |
| **Red Dial Center (hold)** | Horn |
| **`+` / `-` Rocker** | Live Brake Bias (`+0.5%` / `-0.5%` Front) |
| **Red Dial CW / CCW** | Live Traction Control (`OFF` / `TC 1–5`) |
| **Hamburger / Two Squares** | Native Pause Menu & Map / Camera View |

---

## Adding Support for More Wheels or Add-On Cars

- **New Wheel Model:** Add one row to `kWheelProfiles[]` in [`src/input/wheel_profiles.hpp`](src/input/wheel_profiles.hpp) with its USB `(VID, PID)`, FFB polarity default, and paddle/handbrake button masks. Unlisted DirectInput8 FFB wheels also connect automatically via the generic fallback.
- **New Add-On Car:** Drop a tuned `configs/cars/0x<16-hex-mm3-64>.toml` file into `plugins/configs/cars/` and add one `is_addon = true` entry in [`src/config/car_spawn_catalog.hpp`](src/config/car_spawn_catalog.hpp) — it appears automatically in **`F4` → `Car Spawner`** only when installed via Valet/CarLoader.

---

## Building from Source (Windows MSVC)

Place the official `letilav0/VISE` headers in `third_party/vise/include/`, then from a Visual Studio 2022 x64 Developer Prompt:

```powershell
cmake --preset windows-msvc-release
cmake --build build/windows-msvc-release --parallel
```

To build a clean release archive for GitHub Releases or `gta6-mods.fr`:

```powershell
powershell -ExecutionPolicy Bypass -File scripts/package_release.ps1 -Version "1.0.0"
```

---

## License

Released under the [MIT License](LICENSE).
