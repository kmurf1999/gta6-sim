# SIM VI (`gta6-sim`) — Real Sim-Racing Physics & 250 Hz Wheel FFB for GTA VI

![SIM VI Hero Banner](docs/marketing/hero_banner.jpg)

**Turn Vice City into a real sim rig.** **SIM VI** replaces GTA VI's arcade vehicle handling with true **iRacing-grade Pacejka 6.1 tire & drivetrain physics**, single-clock **250 Hz Force Feedback**, **full Logitech G923 wheel cockpit support** (paddles, radio wheel, live brake bias, TC dial, blinkers, RPM shift LEDs), and **26+ individually tuned real-world cars** — while preserving native collisions, suspension, and damage.

![SIM VI Feature Showcase](docs/marketing/feature_showcase.jpg)

> **Story Mode / Offline Only.** Contains zero Rockstar Games assets or game binaries. Built for **GTA VI `1.0.2.1`** (`game_scarlett_master.exe`, PE `TimeDateStamp = 1794606036`) on **VISE `v1.2+` / Vodka Continued**.
>
> **Latest Release:** Download [`gta6-sim-v1.0.0.zip`](https://github.com/kmurf1999/gta6-sim/releases/tag/v1.0.0) from GitHub Releases.

---

## Why Sim Racers Love SIM VI

### 1. Full Logitech G923 Cockpit Support *(+ Thrustmaster, Fanatec, MOZA & Direct Drive)*
- **Drive Without Touching Your Keyboard:** Paddle-shift (`SEQ` or `AUTO`), operate the **Radio Wheel** (`B` hold + D-Pad), adjust **Brake Bias (`+/-`)** and **Traction Control (`Red Dial`)** live mid-lap, trigger **blinkers (`LSB/RSB`)**, **headlights**, **horn**, **handbrake (`A`)**, **open door / exit (`X/Y`)**, and **look left/right/behind** in cockpit view.
- **Native Synced RPM Shift LEDs:** Official Logitech DirectInput `Escape` RPM shift lights locked 1:1 to every car's redline with zero G HUB contention.
- **Plug-and-Play Wheel Registry:** Auto-detects **Logitech** (G923, G920, G29, G27, G25, DFGT, G PRO), **Thrustmaster**, **Fanatec**, **MOZA**, **Simagic**, **Simucube**, **CAMMUS**, plus a generic DirectInput8 FFB fallback ([`src/input/wheel_profiles.hpp`](src/input/wheel_profiles.hpp)).

### 2. Real Sim-Racing Physics — It Drives Like iRacing
- **Closed-Loop Pacejka 6.1 Grip & Genuine Front Washout:** Running live inside GTA VI's physics substep (~90–150 Hz). Tires peak around **7–9° slip angle** and authentically **wash out & scrub speed** if you yank the wheel off-brake. Trail brake gently (15–25%) to load the nose and rotate smoothly around the apex with your pedals.
- **250 Hz DirectInput8 Force Feedback:** Driven straight from front-tire self-aligning torque (pneumatic + mechanical trail), Butterworth LPF, slew-rate limiter, soft-knee compressor, active + dry-scrub damping, speed-progressive steering rack (~11:1 at highway speed, full ±45° lock for parking), **`[A]` Auto-FFB**, and **WheelCheck LUT** CSV support.
- **Racing ABS, Tactile 14 Hz Wheel Pulse & Bosch Select-Low Rear EBD:** Crisp threshold braking around 60–75% pedal, **14 Hz ABS chatter** right through the steering rim, rock-solid straight-line stops via Select-Low Rear EBD, or flip **`ABS: OFF`** for raw front-wheel lockup.
- **~400 Hz Wheel-Spin Drivetrain, Salisbury LSD & 7-Surface Audio:** 4-substep wheel-spin ODE, preload/power/coast LSD, rev-matched DCT downshifts, launch-ready `TC 1–5`, 7 surface types (`Asphalt`, `Concrete`, `Kerb`, `Wet`, `Gravel`, `Grass`, `Sand/Mud`), and procedural 44.1 kHz in-cockpit tire/surface audio layered cleanly beneath synced native engine audio.

### 3. 26+ Cars Individually Tuned for Realism
- Hand-calibrated per-car TOML profiles (real weight, weight bias, aero, Pacejka curves, dyno torque, gear ratios, brakes, FFB) with **1:1 synced 3D gauges, HUD, and shift LEDs**, automatic **per-car saved setups (`S`)**, and clean non-stolen spawning inside **`F4` → `Car Spawner`**:
  - **SUPER:** Pfister Comet S2 GT3 RS, Grotti Itali RSX (SF90), Progen Emerus (Senna), Pegassi Tempesta (Huracán), Truffade Thrax (Divo) + conditional Valet **Audi R8 V10 (`r8`)**
  - **SPORTS:** Ubermacht Cypher (BMW M2 CS), Pfister Growler (718 Cayman), Grotti Carbonizzare, Invetero Coquette, Coquette D10, Bravado Banshee + conditional Valet **Mercedes-AMG GT 63 (`gt63`)**
  - **MUSCLE:** Dominator GT, Gauntlet Hellfire, Dominator ASP, '19 Buffalo, '69 Gauntlet Custom
  - **CLASSICS:** '85 Karin Futo (AE86, no ABS), '85 Ubermacht Sentinel (E30 M3), '88 Pfister Comet (930 Turbo), '64 Mamba GT (Cobra 427), '90 Annis Elegy (R32 GT-R)
  - **RALLY & SUV:** Emperor Sultan (AWD Rally), Albany V-STR, Benefactor Schafter V12, Pegassi Toros, Canis Kamacho
- **Clean iRacing HUD & Smart Bypass:** Compact bottom-right telemetry + scrolling pedal/steering trace chart, unified **`F4`** 4-tab menu with hover descriptions (zero conflict with Vodka Continued's `F5`–`F11`), zero forced camera overrides, and automatic bypass on planes, helicopters, boats, bikes, and trains.

---

## Requirements & Installation

1. **GTA VI `1.0.2.1`** (`game_scarlett_master.exe`, PE `TimeDateStamp = 1794606036`) + **VISE `v1.2+` / Vodka Continued**
2. **Wheel Driver:** Set rotation to **900°** (in Logitech G HUB, keep **Centering Spring OFF**).
3. Extract `gta6-sim-v1.0.0.zip` into your **Vodka Continued / VISE** root folder so files land at:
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
4. Launch GTA VI `1.0.2.1` with your wheel plugged in. Press **`F4`** → **`Car Spawner`** to jump into any car, tap **`A`** inside **`F4`** for **Auto-FFB**, dial in your pedal cutoffs in **`Pedals & Audio`**, and press **`S`** to save.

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
| **`+` / `-` Rocker** | Live Brake Bias (`+0.5%` / `-0.5%` Front) |
| **Red Dial CW / CCW** | Live Traction Control (`OFF` / `TC 1–5`) |
| **Red Dial Center (hold)** | Horn |
| **`A` (hold)** | Handbrake |
| **`B` (tap / hold + D-Pad)** | Tap = next radio station; Hold + D-Pad = Radio Wheel (release `B` to select) |
| **`X` / `Y` (tap)** | Toggle driver door / Exit vehicle |
| **`LSB` / `RSB` (tap)** | Left / Right turn signal (blinkers) |
| **D-Pad Up (tap)** | Headlights (`Off / Low / High`) |
| **D-Pad Left / Right / Down** | Look Left / Right / Behind in cockpit view |
| **Hamburger / Two Squares** | Native Pause Menu & Map / Camera View |

---

## Building from Source (Windows MSVC)

Place the official `letilav0/VISE` headers in `third_party/vise/include/`, then from a Visual Studio 2022 x64 Developer Prompt:

```powershell
cmake --preset windows-msvc-release
cmake --build build/windows-msvc-release --parallel
powershell -ExecutionPolicy Bypass -File scripts/package_release.ps1 -Version "1.0.0"
```

---

## License

Released under the [MIT License](LICENSE).
