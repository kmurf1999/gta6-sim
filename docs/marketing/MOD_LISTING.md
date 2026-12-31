# SIM VI (`gta6-sim`) — Publication Kit (`gta6-mods.fr/en/` & GitHub Releases)

![SIM VI Hero Banner](hero_banner.jpg)

![SIM VI Feature Showcase](feature_showcase.jpg)

![Logitech G923 / G920 Wheel Button Map](wheel_button_map.jpg)

---

## 1. Mod Title

- **Primary Title (Recommended):** `SIM VI — Real Sim-Racing Physics & 250Hz Wheel FFB [G923 / Direct Drive]`
- **Runner-Up (iRacing Hook):** `SIM VI — Real Sim-Racing Physics for GTA VI (iRacing-Style Handling, 250Hz FFB & G923 Support)`
- **Runner-Up (Short):** `SIM VI — Sim-Racing Physics, 250Hz FFB & 26+ Tuned Cars`

---

## 2. Category & Tags (`gta6-mods.fr/en/`)

- **Primary Category:** `Scripts` *(Sub-category / filter if available: `Handling & Physics` or `Gameplay`)*
- **Tags (10):** `steering wheel`, `logitech g923`, `force feedback`, `iracing physics`, `sim racing`, `realistic handling`, `pacejka`, `manual transmission`, `direct drive`, `cockpit`

---

## 3. Ready-to-Paste Mod Page Description

```markdown
# SIM VI — Real Sim-Racing Physics for GTA VI

**Stop fighting arcade steering.** **SIM VI** (`gta6-sim`) completely overhauls GTA VI's driving into a true **sim-racing experience** — it drives like iRacing, built from the ground up for steering wheel drivers who want **real Pacejka tire physics, crisp 250 Hz Force Feedback, full Logitech G923 cockpit control, and 26+ individually tuned real-world cars** — all while preserving GTA VI's native collisions, suspension, damage, and Story Mode flow.

> **Story Mode / Offline Only.** Zero Rockstar assets or game binaries. Built for **GTA VI `1.0.2.1`** on **VISE `v1.2+` / Vodka Continued**.

---

## 1. Full Logitech G923 Wheel Support (Hands Never Leave the Wheel)

Plug in your **Logitech G923** (or G920 / G29 / Thrustmaster / Fanatec / MOZA / Simagic / Direct Drive) and run the entire car directly from the rim:

- **Paddle-Shift Gearbox (`SEQ` & `AUTO`):** Crisp dual-clutch sequential shifting with rev-matched downshift blips, physical clutch pedal support, high-gear launch lugging protection, or switch to smooth non-hunting Automatic (`AUTO`) right inside `F4`.
- **Live In-Car Tuning on the Wheel:** Adjust **Brake Bias (`+ / -` rocker, ±0.5% front)** and **Traction Control (`Red Dial`, OFF / TC 1–5)** mid-lap without opening a menu.
- **Full Cockpit Controls:** Operate the **Radio Wheel** (`B` hold + D-Pad, tap `B` to skip station), **Turn Signals / Blinkers** (`LSB` / `RSB`), **Headlights** (D-Pad Up), **Horn** (Red Dial Center), **Handbrake** (`A`), **Open Door / Exit Vehicle** (`X` / `Y`), and **Look Left / Right / Behind** (D-Pad) in cockpit view.
- **Synced RPM Shift LEDs:** Official Logitech DirectInput `Escape` RPM shift lights synced 1:1 to your car's actual redline — zero G HUB conflicts.
- **Multi-Wheel Auto-Detection:** Built-in profiles for **Logitech** (G923, G920, G29, G27, G25, DFGT, G PRO), **Thrustmaster** (T300RS, TX, T-GT, T150, TMX, T248, T500RS, T818), **Fanatec** (CSL DD, CSW v2.5, CSL Elite, DD1/DD2), **MOZA**, **Simagic**, **Simucube**, **CAMMUS**, plus automatic fallback for any DirectInput8 FFB wheel.

---

## 2. Real Sim-Racing Physics — It Drives Like iRacing

SIM VI doesn't just tweak handling multipliers — it runs a live **closed-loop Pacejka Magic Formula 6.1 tire & drivetrain simulation** directly inside GTA VI's physics substep (~90–150 Hz):

- **Real Grip, Front Washout & Trail-Brake Rotation:** Tires build grip progressively up to a real **7–9° slip-angle peak** and genuinely **wash out & scrub speed** if you yank the wheel without loading the nose first. Roll in with 15–25% trail brake to load the fronts and pivot smoothly around the apex — literally steering the car with your pedals just like iRacing.
- **250 Hz Self-Aligning Torque Force Feedback:** Driven straight from front-tire pneumatic + mechanical trail torque (NOT canned rumble), filtered through a 2nd-order Butterworth LPF, slew-rate limiter, soft-knee compressor, active damping, speed-progressive steering rack (~11:1 at speed, full lock for parking), one-key **`[A]` Auto-FFB**, and **WheelCheck LUT** CSV support.
- **Racing ABS, Tactile 14 Hz Wheel Chatter & Bosch Select-Low Rear EBD:** Authentic caliper headroom hits threshold braking around 60–75% pedal, delivers a crisp **14 Hz ABS pulse** right through your steering wheel, keeps straight-line stops rock-solid via Select-Low Rear EBD, or lets you flip **`ABS: OFF`** for pure front-wheel lockup.
- **~400 Hz Wheel-Spin Drivetrain, Salisbury LSD & Launch-Ready TC:** 4-substep wheel-spin ODE with reflected flywheel inertia, preload/power/coast LSD lock, rear-engine launch squat, and smooth launch-control-style `TC 1–5`.
- **7-Surface Grip & In-Cockpit Tire Audio:** Real-time transitions across **Asphalt, Concrete, Kerb, Wet, Gravel, Grass, and Sand/Mud**, paired with procedural 44.1 kHz stereo DSP (front understeer & ABS scrub, rear oversteer howl, gravel pebble crunch, wet spray, kerb thumps, crash booms) layered cleanly beneath GTA VI's synced native engine audio.

---

## 3. 26+ Cars Individually Tuned for Realism

Every car in the built-in **`F4` → `Car Spawner`** has its own hand-calibrated physics file — authentic curb weight, weight distribution, aero downforce, Pacejka tire curves, gear ratios, dyno torque curve, redline, brake bias, and FFB gain — with **1:1 synced 3D dashboard tachometers, HUD, and wheel LEDs**, plus **per-car saved setups** (`S`):

- **SUPER (5 stock + 1 Valet add-on):**
  - *Pfister Comet S2 GT3 RS* (40/60 rear-engine 9,000 RPM flat-6, Cup 2 R sharp-peak tires, ~1.1g launch & 1.6g PCCB braking)
  - *Grotti Itali RSX* (Ferrari SF90 — 900 Nm twin-turbo V8 hybrid AWD, 8-spd DCT)
  - *Progen Emerus* (McLaren Senna — 1,310 kg featherweight TT-V8 RWD aero weapon)
  - *Pegassi Tempesta* (Lamborghini Huracán — NA V10 AWD)
  - *Truffade Thrax* (Bugatti Divo — W16 AWD top-end monster)
  - *+ Audi R8 V10 Performance (`r8`)* auto-detected if installed via Valet
- **SPORTS (6 stock + 1 Valet add-on):**
  - *Ubermacht Cypher* (BMW M2 CS — 550 Nm TT-I6 RWD drift & track machine)
  - *Pfister Growler* (Porsche 718 Cayman — mid-engine flat-6 precision)
  - *Grotti Carbonizzare* (FE NA V8 GT), *Invetero Coquette* (6.2L V8), *Coquette D10* (MR V8), *Bravado Banshee* (8.4L V10 RWD)
  - *+ Mercedes-AMG GT 63 (`gt63`)* auto-detected if installed via Valet
- **MUSCLE (5 stock):** *Vapid Dominator GT* (5.0 V8), *Bravado Gauntlet Hellfire* (SC V8), *Dominator ASP*, *'19 Buffalo*, *'69 Gauntlet Custom*
- **CLASSICS (5 stock):** *'85 Karin Futo* (1,040 kg AE86, no ABS), *'85 Ubermacht Sentinel* (E30 M3), *'88 Pfister Comet* (930 Turbo), *'64 Declasse Mamba GT* (Shelby Cobra 427), *'90 Annis Elegy* (R32 GT-R AWD)
- **RALLY & SUV (5 stock):** *Emperor Sultan* (AWD Rally), *Albany V-STR*, *Benefactor Schafter V12*, *Pegassi Toros*, *Canis Kamacho* (4x4 Off-Road)

---

## Clean iRacing-Style HUD, `F4` Menu & Zero Annoyances

- **Compact Telemetry HUD:** Gear, RPM/Redline + 5-LED shift bar, `MPH`/`KM/H`, Brake Bias, TC, ABS, FFB Clipping, live Surface badge, and a scrolling **iRacing-style Throttle / Brake / Clutch / Steering trace chart**.
- **Unified `F4` 4-Tab Mod Menu:** `Car Setup`, `Wheel & FFB`, `Pedals & Audio`, and `Car Spawner` with plain-English hover descriptions for every slider, zero overlap with Vodka Continued's `F5`–`F11` keys, and clean non-stolen spawned cars.
- **Smart Non-Car Bypass & Zero Camera Locks:** Automatically sleeps on planes, helicopters, boats, jetskis, bikes, and trains — and never forces or locks your camera view mode.

---

## Controls

### Keyboard
| Key | Action |
|---|---|
| **`F4`** | Unified 4-Tab Mod Menu (`Q/E` or `Tab` tab, `↑/↓` select, `←/→` adjust or switch spawner class, `Enter`/`1–9` spawn car, `A` Auto-FFB, `T` FFB test pulse, `S` save, `Esc` close) |
| **`Home`** | Toggle compact dev telemetry strip |

### Logitech G923 Xbox / G920 Wheel (DirectInput8)
| Control | Action |
|---|---|
| **Right / Left Paddle** | Shift Up / Down (`SEQ`), or `R ↔ N ↔ 1` at stop & override (`AUTO`) |
| **`+` / `-` Rocker** | Live Brake Bias (`+0.5%` / `-0.5%` Front) |
| **Red Dial CW / CCW** | Live Traction Control (`OFF` / `TC 1–5`) |
| **Red Dial Center (hold)** | Horn |
| **`A` (hold)** | Handbrake |
| **`B` (tap / hold + D-Pad)** | Tap = next station; Hold + D-Pad = Radio Wheel (release `B` to select) |
| **`X` / `Y` (tap)** | Toggle driver door / Exit vehicle |
| **`LSB` / `RSB` (tap)** | Left / Right turn signals (blinkers) |
| **D-Pad Up (tap)** | Headlights (`Off / Low / High`) |
| **D-Pad Left / Right / Down** | Look Left / Right / Behind in cockpit view |
| **Hamburger / Two Squares** | Native Pause Menu & Map / Camera View |

---

## Installation

1. Make sure **GTA VI `1.0.2.1`** runs cleanly with **Vodka Continued / VISE `v1.2+`**.
2. Extract `gta6-sim-v1.0.0.zip` into your **Vodka Continued / VISE root folder** (merge `plugins/`):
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
3. **Wheel Driver Setup:** Plug in your wheel before launching GTA VI. Set rotation to **900°** (in Logitech G HUB, also keep **Centering Spring OFF**).
4. **Drive & Dial In:** Press **`F4`** → **`Car Spawner`** to jump into any of the 26+ tuned cars, drive a few corners, tap **`A`** inside **`F4`** for **Auto-FFB**, check your brake pedal reaches `100%` in `Pedals & Audio`, and press **`S`** to save.

### Quick FAQ
- **Wheel pulls into turns instead of self-centering:** Open **`F4` → `Wheel & FFB`**, flip **FFB Polarity** (`Normal` / `Inverted`), press **`S`**, and confirm "Centering Spring in Non-FFB Games" is **OFF** in G HUB.
- **G923 / G920 brake caps around 70–85%:** Open **`F4` → `Pedals & Audio`**, press the brake comfortably hard, lower **Brake Max Cutoff** until the red bar hits `100%`, then press **`S`**.
- **Wheel not detected:** Plug directly into a motherboard USB port before launching GTA VI and close other DirectInput grabbers (vJoy, DS4Windows, Steam Input desktop wheel bindings).
```

---

## 4. Gallery Upload Order (`gta6-mods.fr/en/`)

1. **Image 1 (Cover):** `docs/marketing/hero_banner.jpg` *(SIM VI Hero Cover — "Real Sim-Racing Physics for GTA VI.")*
2. **Image 2 (Features):** `docs/marketing/feature_showcase.jpg` *(SIM VI 3-Pillar Sim-Racer Feature Graphic)*
3. **Image 3 (Wheel Map):** `docs/marketing/wheel_button_map.jpg` *(Updated Logitech G923 / G920 Complete Button Map — `F4` Menu & Accurate LSB/RSB Pointers)*
4. **Image 4 (In-Game Action):** *Pfister Comet S2 GT3 RS* trail braking into a Vice City corner in **Cockpit View** with the live scrolling **iRacing Input Trace HUD**.
5. **Image 5 (`F4` Menu):** **`F4` open on `Wheel & FFB`** or **`CAR SPAWNER`** tab showing live clipping meters and the 26+ tuned car catalog.
6. **Image 6 (Drift / Off-Road):** *Ubermacht Cypher (M2)* drifting or *Emperor Sultan* on Leonida gravel showing live `GRAVEL` / `WET` surface tag & pedal trace.
