# APEX VI (`gta6-sim`) — Publication Kit for `gta6-mods.fr/en/`

![APEX VI Hero Banner](hero_banner.jpg)

![APEX VI Feature Showcase](feature_showcase.jpg)

---

## 1. Mod Title

### Primary Winning Title (Aligned with Key Art Banner)
> **APEX VI — Sim Physics & 250Hz Wheel FFB (iRacing-Style Handling, HUD & Cockpit Mod)**

### Runner-Up Alternatives
1. **Brand-First:** `APEX VI — Sim-Racing Physics & 250Hz FFB for GTA VI`
2. **Hardware/Search-First:** `APEX VI — Realistic Wheel FFB (250Hz) & Pacejka Sim Physics [G923/G29/DD]`

---

## 2. Category & Tags (`gta6-mods.fr/en/`)

- **Primary Category:** `Scripts` *(Sub-category / filter if available: `Handling & Physics` or `Gameplay`)*
- **Tags (10):** `steering wheel`, `force feedback`, `sim racing`, `realistic handling`, `pacejka physics`, `logitech g923`, `direct drive`, `manual transmission`, `iracing hud`, `cockpit`

---

## 3. Ready-to-Paste Mod Description

```markdown
# APEX VI — Sim Physics & 250Hz Wheel FFB for GTA VI

**Turn Vice City into a real sim rig.** APEX VI (`gta6-sim`) replaces GTA VI's arcade vehicle grip with a live closed-loop Pacejka tire & drivetrain simulation, single-clock 250 Hz DirectInput8 Force Feedback, and an iRacing-style cockpit telemetry HUD—all while keeping native collisions, suspension, and damage intact.

> **Story Mode / Offline Only.** Contains zero Rockstar Games assets or game binaries. Built for **GTA VI `1.0.2.1`** on **VISE `v1.2+` / Vodka Continued**.

---

## Headline Features

- **Closed-Loop Pacejka Tire & Drivetrain Physics (`TireForceReplace`):**
  - Pacejka Magic Formula 6.1 combined-slip `Fx`/`Fy` (plus switchable Analytic Brush tire model) running inside GTA VI's physics substep (~90–150 Hz) while preserving native vehicle collisions, suspension vertical load (`Fz`), and damage.
  - ~400 Hz 4-substep wheel-spin ODE with reflected flywheel inertia, Salisbury limited-slip differential (preload + power/coast lock), directional kerb & crash physics, and 7-surface grip/drag classification (`Asphalt`, `Concrete`, `Kerb`, `Wet`, `Gravel`, `Grass`, `Sand/Mud`).
- **250 Hz DirectInput8 Force Feedback & Logitech RPM LEDs:**
  - Single-clock 250 Hz FFB driven directly from front-tire self-aligning torque (pneumatic + mechanical trail), processed through a 2nd-order Butterworth LPF, slew-rate limiter, soft-knee compressor, active + speed-scaled dry-scrub damping, and 900° / per-car soft-lock walls.
  - One-key **`[A]` Auto-FFB** calibration in `F11` (just like iRacing) plus **WheelCheck LUT** CSV support for linearizing belt/gear wheels.
  - **Conflict-Free Logitech RPM Shift LEDs** using the official Logitech DirectInput `Escape` driver path—serialized cleanly with FFB under G HUB with zero raw HID contention.
- **Realistic DCT Sequential / Auto Gearbox + Live Driver Aids:**
  - Non-hunting **Sequential (`SEQ`)** and **Automatic (`AUTO`)** DCT transmission with rev-matched downshifts, smooth 18 ms shift torque ramping, and high-gear launch lugging protection.
  - Live stateful per-wheel **ABS** (`Car Default / ON / OFF`), progressive **Traction Control (`OFF` / `TC 1–5`)**, **Brake Bias (±0.5% front)**, **Diff Power Lock**, and **Handling Balance** adjustments on the fly.
- **Procedural In-Cockpit Tire, Surface & Engine Audio:**
  - Real-time 44.1 kHz stereo DSP: warm in-cockpit front understeer scrub & progressive plow, rear oversteer/wheelspin howl, gravel pebble crunch, standing-water spray, 85–130 Hz serrated kerb thumps, and deep 55–95 Hz chassis crash booms.
  - Optional procedural engine/exhaust layer with deceleration overrun pops and rev-limiter ignition cut (zero-CPU bypassed when engine volume is `0`, plus optional 6-band multi-RPM WAV bank support).
- **Clean iRacing-Style HUD, `F11` 3-Tab Black-Box Menu & `F5` Car Spawner:**
  - Frosted-glass bottom-right telemetry cluster (Gear, RPM/Redline, `MPH`/`KM/H`, Brake Bias, TC, ABS, FFB Clipping, live Surface tag) paired with a live scrolling **Throttle / Brake / Clutch / Steering trace chart** + vertical pedal bars.
  - **`F11` 3-Tab Mod Menu:** Live `Car Setup` Black Box, `Wheel & FFB` tuning (with live Steer/FFB clipping meter), and `Pedals & Audio` calibration (with live C/B/T bars & G920/G923 brake rubber-cone force curve)—saves directly to `plugins/configs/hardware/g920_default.toml`.
  - **`F5` Categorized Car Spawner:** Instantly spawn any of **26 tuned stock cars** across 5 classes + auto-detected supported add-on cars.
- **Plug-and-Play Multi-Wheel Auto-Detection:**
  - Built-in USB `(VID, PID)` profile table auto-configures FFB polarity, paddles, handbrake, and LEDs across Logitech, Thrustmaster, Fanatec, MOZA, Simagic, Simucube, CAMMUS, and any generic DirectInput8 FFB wheel.
- **Smart Non-Car Bypass & Instant `F9` Camera Toggle:**
  - Automatically goes to sleep (zero FFB/HUD/audio/camera interference) the moment you hop into a plane, helicopter, boat, jetski, motorcycle, bicycle, or train.
  - Press **`F9`** anytime to flip instantly between **First-Person Cockpit** and **Third-Person** (or toggle Auto-FPV in `F11`).

---

## Supported Steering Wheels

- **Logitech:** G923 Xbox*, G923 PlayStation*, G920, G29*, G27*, G25, Driving Force GT (DFGT), G PRO Xbox*, G PRO PlayStation* (*\*Native RPM Shift LEDs via Logitech DirectInput Escape; Xbox wheels include full auxiliary cabin button mapping*)
- **Thrustmaster:** T300RS, TX, T-GT, T150, TMX, T248, T500RS, T818 *(+ vendor profile fallback)*
- **Fanatec:** CSL DD, CSW v2.5, CSL Elite, Podium DD1, Podium DD2 *(+ vendor profile fallback)*
- **Direct-Drive Brands:** MOZA Direct Drive, Simagic (incl. Alpha), Simucube, CAMMUS
- **Other Wheels:** Any unlisted DirectInput8 FFB wheel connects automatically via the Generic FFB Wheel fallback.

---

## Tuned Car Roster (26 Stock Cars + 2 Conditional Add-On Profiles)

- **SUPER (5 stock + 1 add-on):** Pfister Comet S2 GT3 RS, Progen Emerus, Grotti Itali RSX, Pegassi Tempesta, Truffade Thrax — *+ **Audi R8 V10 Performance (`r8`)** auto-detected if installed via Valet*
- **SPORTS (6 stock + 1 add-on):** Invetero Coquette, Ubermacht Cypher, Bravado Banshee, Invetero Coquette D10, Pfister Growler, Grotti Carbonizzare — *+ **Mercedes-AMG GT 63 (`gt63`)** auto-detected if installed via Valet*
- **MUSCLE (5 stock):** Vapid Dominator GT, Bravado Gauntlet Hellfire, Vapid Dominator ASP, '19 Bravado Buffalo, '69 Bravado Gauntlet Custom
- **CLASSICS (5 stock):** '85 Karin Futo, '88 Pfister Comet, '64 Declasse Mamba GT, '85 Ubermacht Sentinel, '90 Annis Elegy
- **RALLY & SUV (5 stock):** Albany V-STR, Emperor Sultan, Benefactor Schafter V12, Pegassi Toros, Canis Kamacho

---

## Controls

### Keyboard
| Key | Action |
|---|---|
| **`F5`** | Categorized Car Spawner (`←/→` or `Q/E` category, `↑/↓` car, `Enter`/`Space` or `1–9` spawn, `Esc` close) |
| **`F9`** | Instant **First-Person ↔ Third-Person** camera toggle |
| **`F11`** | 3-Tab Mod Menu (`Q/E` or `Tab` tab, `↑/↓` row, `←/→` adjust, `A` Auto-FFB, `T` FFB test pulse, `S` save) |
| **`F12`** | Toggle **Sequential (`SEQ`)** / **Automatic (`AUTO`)** transmission |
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
4. **Launch & tune:** Hop in any car (or press **`F5`** to spawn one), press **`F11`**, drive a few corners, tap **`A`** for **Auto-FFB**, dial in your pedal cutoffs in `Pedals & Audio`, and press **`S`** to save.

### Troubleshooting FAQ
- **Wheel pulls into turns instead of self-centering:** Open **`F11` → `Wheel & FFB`**, toggle **FFB Polarity** (`Normal` / `Inverted`), press **`S`** to save, and verify "Centering Spring in Non-FFB Games" is **OFF** in G HUB / your driver.
- **Brake pedal caps around 70–85% (G920/G923 rubber stop):** Open **`F11` → `Pedals & Audio`**, press the brake to comfortable max force, and lower **Brake Max Cutoff** until the live red **BRAKE** bar hits `100%`, then press **`S`**.
- **Wheel not detected / no FFB:** Plug the wheel directly into a motherboard USB port before launching GTA VI and close other DirectInput grabbers (vJoy, DS4Windows, Steam Input desktop wheel bindings).
```

---

## 4. In-Game Screenshot Shot List & Upload Order

Recommended gallery order on `gta6-mods.fr/en/`:
1. **Image 1 (Cover):** `docs/marketing/hero_banner.jpg` *(designed key art)*
2. **Image 2 (Action):** *Pfister Comet S2 GT3 RS* mid-corner trail braking in **Cockpit View (`F9`)** with the live scrolling **Input Trace HUD** bottom-right.
   - Caption: `Closed-loop Pacejka physics in action — live iRacing-style pedal & steering telemetry chart paired with clean cockpit driving.`
3. **Image 3 (Features):** `docs/marketing/feature_showcase.jpg` *(designed feature graphic)*
4. **Image 4 (Mod Menu):** **`F11` open on `Wheel & FFB`** tab showing connected wheel badge, sliders, and live `STEER` + `FFB OUT` clipping meters.
   - Caption: `F11 3-Tab Mod Menu — dial in 250 Hz DirectInput8 FFB, Auto-FFB ([A]), soft-lock, live Car Setup, and pedal calibration on the fly.`
5. **Image 5 (Spawner):** **`F5` Car Spawner** open on `SUPER` or `SPORTS` in daylight with a spawned car on the right side of the frame.
   - Caption: `F5 Car Spawner — 26 hand-tuned GTA VI cars across 5 classes (plus automatic detection for supported Valet add-ons like the AMG GT 63 & Audi R8 V10).`
6. **Image 6 (Wet Drift):** *Bravado Gauntlet Hellfire* or *Ubermacht Cypher* counter-steering in rain at night showing `WET` surface readout & counter-steer trace.
   - Caption: `7-surface physics & procedural tire audio — feel wet grip loss, progressive counter-steer SAT through 250 Hz FFB, and real-time water spray.`
7. **Image 7 (Off-Road):** *Emperor Sultan* or *Canis Kamacho* on Leonida dirt/gravel showing `GRAVEL` surface readout & dust kick-up.
   - Caption: `From Vice City asphalt to Leonida dirt — dynamic gravel, grass, and sand/mud drag, grip curves, and procedural pebble crunch audio.`
