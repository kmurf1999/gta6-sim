# APEX VI (`gta6-sim`) — Publication Kit (`gta6-mods.fr/en/` & GitHub Releases)

![APEX VI Hero Banner](hero_banner.jpg)

![APEX VI Feature Showcase](feature_showcase.jpg)

![Logitech G923 / G920 Wheel Button Map](wheel_button_map.jpg)

---

## 1. Mod Title

- **Primary Title (Recommended):** `APEX VI — Sim Physics & 250Hz Wheel FFB (iRacing-Style Handling, HUD & Cockpit Mod)`
- **Runner-Up (Brand-First):** `APEX VI — Sim-Racing Physics & 250Hz FFB for GTA VI`
- **Runner-Up (Hardware-First):** `APEX VI — Realistic Wheel FFB (250Hz) & Pacejka Sim Physics [G923/G29/DD]`

---

## 2. Category & Tags (`gta6-mods.fr/en/`)

- **Primary Category:** `Scripts` *(Sub-category / filter if available: `Handling & Physics` or `Gameplay`)*
- **Tags (10):** `steering wheel`, `force feedback`, `sim racing`, `realistic handling`, `pacejka physics`, `logitech g923`, `direct drive`, `manual transmission`, `iracing hud`, `cockpit`

---

## 3. Ready-to-Paste Mod Page Description

```markdown
# APEX VI — Sim Physics & 250Hz Wheel FFB for GTA VI

**Turn Vice City into a real sim rig.** **APEX VI** (`gta6-sim`) replaces GTA VI's arcade vehicle grip with a live closed-loop **Pacejka 6.1** tire & drivetrain simulation, single-clock **250 Hz DirectInput8 Force Feedback**, tactile **14 Hz ABS** wheel chatter, synced **Logitech RPM shift LEDs**, procedural in-cockpit tire/surface audio, and an **iRacing-style telemetry HUD**—all while keeping native collisions, suspension, and damage intact.

> **Story Mode / Offline Only.** Contains zero Rockstar Games assets or game binaries. Built for **GTA VI `1.0.2.1`** on **VISE `v1.2+` / Vodka Continued**.

---

## Headline Features

- **Closed-Loop Pacejka 6.1 Tire & Drivetrain Physics (`TireForceReplace`):**
  - Pacejka Magic Formula 6.1 combined-slip `Fx`/`Fy` (plus switchable Analytic Brush model) running live inside GTA VI's physics substep (~90–150 Hz) while preserving native vehicle collisions, suspension vertical load (`Fz`), and damage.
  - ~400 Hz 4-substep wheel-spin ODE with reflected flywheel inertia, Salisbury limited-slip differential (preload + power/coast lock), zero-sum per-car weight-bias alignment (e.g., authentic **40/60 rear-engine** traction on the Pfister Comet S2 GT3 RS), longitudinal squat/dive weight transfer, directional kerb/crash physics, and 7-surface grip/drag classification (`Asphalt`, `Concrete`, `Kerb`, `Wet`, `Gravel`, `Grass`, `Sand/Mud`).
- **Peak-Holding Racing ABS, Tactile 14 Hz Wheel Pulse & Launch-Ready TC:**
  - Authentic hydraulic caliper headroom across all 28 cars: hit crisp threshold braking around 60–75% pedal, feel a realistic **14 Hz ABS pulse** through the steering rim with distinct front-tire ABS scrub audio, or switch **`ABS: OFF`** for raw front-wheel lockup & threshold braking.
  - Live **Brake Bias (`±0.5%` front)**, **Diff Power Lock**, **Handling Balance**, and launch-friendly progressive **Traction Control (`OFF` / `TC 1–5`)** active smoothly right off the line from `0.5 m/s`.
- **250 Hz DirectInput8 Force Feedback & Logitech RPM Shift LEDs:**
  - Single-clock 250 Hz FFB driven directly from front-tire self-aligning torque (pneumatic + mechanical trail), processed through a 2nd-order Butterworth LPF, slew-rate limiter, soft-knee compressor, active + speed-scaled dry-scrub damping, and 900° / per-car soft-lock walls.
  - One-key **`[A]` Auto-FFB** calibration in `F4` (just like iRacing) plus **WheelCheck LUT** CSV support for linearizing gear/belt wheels.
  - **Conflict-Free Logitech RPM Shift LEDs** using the official Logitech DirectInput `Escape` driver path—serialized cleanly with FFB under G HUB with zero raw HID contention.
- **1:1 Synced DCT Sequential / Auto Gearbox & Cockpit Dash:**
  - Non-hunting **Sequential (`SEQ`)** and **Automatic (`AUTO`)** DCT transmission with rev-matched downshift blips, smooth 18 ms upshift torque ramping, physical clutch pedal support, and high-gear launch lugging protection.
  - Live per-wheel radius & physics-thread gearbox sync keeps **3D cockpit tachometers**, **native engine audio**, **HUD readouts**, and **Logitech shift LEDs** locked 1:1 across all stock and add-on cars.
- **Procedural In-Cockpit Tire & Surface Audio (with Synced Native Engine Audio):**
  - Real-time 44.1 kHz stereo DSP: warm in-cockpit front understeer & ABS threshold scrub, rear oversteer/wheelspin howl, loose gravel pebble crunch, standing-water wheel-arch spray, 85–130 Hz serrated kerb thumps, and deep 55–95 Hz chassis crash booms—layered cleanly under GTA VI's synced native engine audio.
- **Clean iRacing-Style HUD & Unified `F4` 4-Tab Mod Menu:**
  - Frosted-glass bottom-right telemetry cluster (Gear, RPM/Redline + 5-LED shift bar, `MPH`/`KM/H`, Brake Bias, TC, ABS, FFB Clipping, live Surface badge) paired with a live scrolling **Throttle / Brake / Clutch / Steering trace chart** + vertical pedal bars.
  - **`F4` 4-Tab Mod Menu** (zero conflict with Vodka Continued's `F5`–`F11` shortcuts): `Car Setup` (including per-car `Car FFB Scale` & `SEQ / AUTO`), `Wheel & FFB` (with live Steer/FFB clipping meter), `Pedals & Audio` (with live C/B/T bars & G920/G923 brake rubber-cone force curve), plain-English hover descriptions for every setting, automatic **per-car setup saving** (`plugins/configs/setups/<car>.toml` + global `g920_default.toml` on **`S`**), and a built-in **`Car Spawner`** tab with **27 tuned stock cars** + auto-detected Valet add-on cars (spawned cars automatically clear stolen/alarm flags).
- **Plug-and-Play Multi-Wheel Support & Non-Car Smart Bypass:**
  - Built-in USB `(VID, PID)` table auto-configures FFB polarity, paddles, handbrake, and LEDs across Logitech, Thrustmaster, Fanatec, MOZA, Simagic, Simucube, CAMMUS, and any generic DirectInput8 FFB wheel.
  - Automatically goes to sleep (zero FFB/HUD/audio interference) in planes, helicopters, boats, jetskis, motorcycles, bicycles, and trains—and never overrides or locks your game camera view mode.

---

## Supported Steering Wheels

- **Logitech:** G923 Xbox*, G923 PlayStation*, G920, G29*, G27*, G25, Driving Force GT (DFGT), G PRO Xbox*, G PRO PlayStation* (*\*Native RPM Shift LEDs via Logitech DirectInput Escape; Xbox wheels include full cabin button mapping*)
- **Thrustmaster:** T300RS, TX, T-GT, T150, TMX, T248, T500RS, T818 *(+ vendor profile fallback)*
- **Fanatec:** CSL DD, CSW v2.5, CSL Elite, Podium DD1, Podium DD2 *(+ vendor profile fallback)*
- **Direct-Drive Brands:** MOZA Direct Drive, Simagic (incl. Alpha), Simucube, CAMMUS
- **Other Wheels:** Any unlisted DirectInput8 FFB wheel connects automatically via the Generic FFB Wheel fallback.

---

## Tuned Car Roster (27 Stock Cars + 2 Conditional Valet Add-Ons)

- **SUPER (5 stock + 1 add-on):** Pfister Comet S2 GT3 RS, Progen Emerus, Grotti Itali RSX, Pegassi Tempesta, Truffade Thrax — *+ **Audi R8 V10 Performance (`r8`)** auto-detected if installed via Valet*
- **SPORTS (7 stock + 1 add-on):** Benefactor Spritz (MX-5 Cup Roadster), Invetero Coquette, Ubermacht Cypher, Bravado Banshee, Invetero Coquette D10, Pfister Growler, Grotti Carbonizzare — *+ **Mercedes-AMG GT 63 (`gt63`)** auto-detected if installed via Valet*
- **MUSCLE (5 stock):** Vapid Dominator GT, Bravado Gauntlet Hellfire, Vapid Dominator ASP, '19 Bravado Buffalo, '69 Bravado Gauntlet Custom
- **CLASSICS (5 stock):** '85 Karin Futo, '88 Pfister Comet, '64 Declasse Mamba GT, '85 Ubermacht Sentinel, '90 Annis Elegy
- **RALLY & SUV (5 stock):** Albany V-STR, Emperor Sultan, Benefactor Schafter V12, Pegassi Toros, Canis Kamacho

---

## Controls

### Keyboard
| Key | Action |
|---|---|
| **`F4`** | Unified 4-Tab Mod Menu (`Q/E` or `Tab` tab, `↑/↓` select, `←/→` adjust or change spawner category, `Enter`/`1–9` spawn car, `A` Auto-FFB, `T` FFB test pulse, `S` save, `Esc` close) |
| **`Home`** | Toggle compact dev telemetry strip |

### Logitech G923 Xbox / G920 Wheel (DirectInput8)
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

## Installation

1. **Confirm prerequisites:** Ensure **GTA VI `1.0.2.1`** runs cleanly with **Vodka Continued / VISE `v1.2+`**.
2. **Extract:** Unzip `gta6-sim-v1.0.0.zip` into your **Vodka Continued / VISE root folder** (merge `plugins/`):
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
3. **Configure your wheel driver:** Plug in your wheel before launching GTA VI. Set rotation to **900°** (in Logitech G HUB, also keep **Centering Spring OFF**).
4. **Launch & tune:** Press **`F4`** to spawn a car from **`Car Spawner`** or hop into any car, drive a few corners, tap **`A`** inside **`F4`** for **Auto-FFB**, dial in your pedal cutoffs in `Pedals & Audio`, and press **`S`** to save.

### Troubleshooting FAQ
- **Wheel pulls into turns instead of self-centering:** Open **`F4` → `Wheel & FFB`**, toggle **FFB Polarity** (`Normal` / `Inverted`), press **`S`** to save, and verify "Centering Spring in Non-FFB Games" is **OFF** in G HUB / your wheel driver.
- **Brake pedal caps around 70–85% (G920/G923 rubber stop):** Open **`F4` → `Pedals & Audio`**, press the brake to comfortable max force, and lower **Brake Max Cutoff** until the live red **BRAKE** bar hits `100%`, then press **`S`**.
- **Wheel not detected / no FFB:** Plug the wheel directly into a motherboard USB port before launching GTA VI and close other DirectInput grabbers (vJoy, DS4Windows, Steam Input desktop wheel bindings).
```

---

## 4. GitHub Release Notes (`v1.0.0`)

```markdown
## APEX VI (`gta6-sim`) v1.0.0 — Initial Public Release

Closed-loop Pacejka 6.1 driving physics, single-clock 250 Hz DirectInput8 Force Feedback, tactile 14 Hz ABS wheel pulse, Logitech RPM shift LEDs, procedural in-cockpit tire/surface audio, iRacing-style telemetry HUD, and unified `F4` 4-tab Mod Menu for **GTA VI `1.0.2.1`** (Story Mode / VISE `v1.2+` / Vodka Continued).

### Highlights
- **Mode 3 Closed-Loop Physics:** Pacejka MF 6.1 + Brush tire models, ~400 Hz 4-substep wheel-spin ODE, Salisbury LSD, per-car static weight-bias alignment & squat/dive transfer, 7-surface grip/drag model, peak-holding racing ABS with 14 Hz steering-rim chatter & audible front scrub, and launch-ready progressive `TC 1–5`.
- **250 Hz FFB & Multi-Wheel Auto-Detection:** Logitech (incl. G923/G29/G27/G PRO native RPM LEDs via DirectInput Escape), Thrustmaster, Fanatec, MOZA, Simagic, Simucube, CAMMUS, + generic DirectInput8 FFB fallback, `[A]` Auto-FFB, and WheelCheck LUT support.
- **Unified `F4` 4-Tab Mod Menu & Per-Car Setups:** `Car Setup` (`Car FFB Scale`, `SEQ / AUTO`, Brake Bias, ABS, TC, Diff Lock, Balance), `Wheel & FFB`, `Pedals & Audio`, hover descriptions for every option, automatic per-car setup persistence (`S`), and built-in `Car Spawner` (26 tuned stock cars + auto-detected Valet add-ons `gt63` & `r8`, with stolen/alarm flags cleared).
- **1:1 Telemetry Sync & Non-Car Bypass:** Locked RPM/gear/MPH sync across 3D cockpit gauges, native engine audio, HUD, and wheel LEDs; automatic zero-interference bypass on planes, helicopters, boats, bikes, and trains; zero forced camera overrides.

### Install
Extract `gta6-sim-v1.0.0.zip` into your Vodka Continued / VISE root folder so `gta6_sim.asi` and `configs/` land under `plugins/`. See `README.txt` inside the archive for wheel driver setup and controls.
```

---

## 5. Gallery Upload Order (`gta6-mods.fr/en/`)

1. **Image 1 (Cover):** `docs/marketing/hero_banner.jpg` *(Designed Hero Banner)*
2. **Image 2 (Action):** *Pfister Comet S2 GT3 RS* mid-corner trail braking in **Cockpit View** with the live scrolling **Input Trace HUD** bottom-right.
3. **Image 3 (Features):** `docs/marketing/feature_showcase.jpg` *(Designed Feature Showcase)*
4. **Image 4 (Controls):** `docs/marketing/wheel_button_map.jpg` *(Logitech G923 / G920 Wheel Button Map)*
5. **Image 5 (Mod Menu):** **`F4` open on `Wheel & FFB`** tab showing connected wheel badge, sliders, and live `STEER` + `FFB OUT` clipping meters.
6. **Image 6 (Spawner):** **`F4` open on `CAR SPAWNER`** tab (`SUPER` or `SPORTS`) in daylight with a spawned car on the right side of the frame.
7. **Image 7 (Wet / Off-Road):** Wet night drift or Leonida gravel run showing `WET` / `GRAVEL` surface readout & live input trace.
