#pragma once

#include <cstdint>
#include <type_traits>

struct vise_draw_api_v1;

namespace gta6sim::adapter::vise {

// -----------------------------------------------------------------------------
// Tabbed Clean iRacing-Style Mod Menu State (F11) — Zero Debug Telemetry!
// -----------------------------------------------------------------------------
struct ModMenuState {
    static constexpr std::uint8_t kTabCarSetup = 0U;
    static constexpr std::uint8_t kTabWheelFfb = 1U;
    static constexpr std::uint8_t kTabPedalsAudio = 2U;
    static constexpr std::uint8_t kTabCount = 3U;

    static constexpr std::int32_t kCarSetupRowCount = 7;
    static constexpr std::int32_t kWheelFfbRowCount = 9;
    static constexpr std::int32_t kPedalsAudioRowCount = 9;

    [[nodiscard]] static constexpr std::int32_t row_count_for_tab(std::uint8_t tab) noexcept {
        switch (tab) {
        case kTabCarSetup:
            return kCarSetupRowCount;
        case kTabWheelFfb:
            return kWheelFfbRowCount;
        case kTabPedalsAudio:
            return kPedalsAudioRowCount;
        default:
            return kCarSetupRowCount;
        }
    }

    // Menu navigation & clean header metadata
    bool open = false;
    std::uint8_t active_tab = kTabCarSetup; // 0=Car Setup, 1=Wheel & FFB, 2=Pedals & Audio
    std::int32_t selected_row = 0;

    char car_name[48]{};
    bool wheel_connected = false;
    bool rpm_leds_connected = false;
    bool sequential_mode = true;
    std::uint8_t physics_mode = 2U; // 0=M1 Shadow, 1=M2 Handling, 2=M3 TireReplace
    bool use_pacejka = true;
    bool in_vehicle = false;

    // Live bars rendered ONLY on Tab 1 (Wheel & FFB) and Tab 2 (Pedals & Audio)
    float steer_deg = 0.0f;
    float wheel_lock_deg = 540.0f; // <180 => AUTO (per-car), 360..900 => explicit lock-to-lock deg
    float throttle_norm = 0.0f;
    float brake_norm = 0.0f;
    float clutch_norm = 0.0f;
    float ffb_torque_sent = 0.0f; // [-1, +1]
    bool ffb_clipping = false;

    // Tab 0 — Car Setup (In-Car Black Box, 7 rows)
    float brake_bias_pct = 60.0f;          // Row 0: Front % (e.g. 59.0%)
    std::uint8_t abs_mode = 0U;            // Row 1: 0=Car Default, 1=ON, 2=OFF
    std::int8_t tc_level = 0;              // Row 2: 0=OFF, 1..5=TC 1..TC 5
    float lsd_power_lock_pct = 55.0f;      // Row 3: Diff Power Lock % (e.g. 58%)
    float rear_grip_balance_delta = 0.0f;  // Row 4: [-0.15, +0.15] <0 Oversteer, 0 Neutral, >0 Understeer
    // Row 5: Transmission (uses sequential_mode)
    // Row 6: Physics & Tire Model (uses physics_mode + use_pacejka)

    // Tab 1 — Wheel & FFB (9 rows)
    float ffb_master_gain = 0.45f;         // Row 0: FFB Strength (%)
    float ffb_damping = 0.30f;             // Row 1: FFB Damping (%)
    float ffb_lpf_cutoff_hz = 25.0f;       // Row 2: FFB Smoothing LPF (Hz)
    float ffb_min_force = 0.04f;           // Row 3: FFB Min Force (%)
    float center_gamma = 0.85f;            // Row 4: G923 Center Feel (Linearity)
    // Row 5: Max Wheel Angle (uses wheel_lock_deg)
    float ffb_soft_lock = 0.65f;           // Row 6: Soft-Lock Stiffness (%)
    bool rpm_leds_enabled = true;          // Row 7: Wheel RPM Shift LEDs (ON/OFF)
    bool invert_ffb = false;               // Row 8: FFB Polarity (NORMAL/INVERTED)

    // Tab 2 — Pedals & Audio (9 rows)
    float brake_max_cutoff = 0.72f;        // Row 0: Brake Max Cutoff (%)
    float brake_force_factor = 1.80f;      // Row 1: Brake Force Curve (gamma)
    float brake_deadzone = 0.012f;         // Row 2: Brake Deadzone (%)
    float throttle_max_cutoff = 0.98f;     // Row 3: Throttle Max Cutoff (%)
    float clutch_max_cutoff = 0.95f;       // Row 4: Clutch Max Cutoff (%)
    float tire_audio_volume = 0.55f;       // Row 5: Tire Scrub Audio (%)
    float engine_audio_volume = 0.45f;     // Row 6: Engine Audio Layer (%)
    bool use_mph = true;                   // Row 7: Speed Units (MPH / KM/H)
    bool auto_car_fpv = true;              // Row 8: Auto Cockpit FPV (Cars Only)

    char status_banner[80]{};
};

static_assert(std::is_trivially_copyable_v<ModMenuState>,
              "ModMenuState must be trivially copyable for lock-free Seqlock handoff");

// -----------------------------------------------------------------------------
// Categorized Car Spawner Menu State (F5)
// -----------------------------------------------------------------------------
struct CarSpawnerMenuState {
    static constexpr std::uint8_t kMaxCategories = 5U;
    static constexpr std::uint8_t kMaxVisibleEntries = 10U;

    struct Entry {
        char name[40]{};
        char spec[44]{};
    };

    bool open = false;
    std::uint8_t active_category = 0U; // 0=Super, 1=Sports, 2=Muscle, 3=Classics, 4=Rally/SUV
    std::uint8_t category_count = kMaxCategories;
    char category_names[kMaxCategories][20]{};
    std::uint8_t entry_count = 0U;
    std::int32_t selected_entry = 0;
    Entry entries[kMaxVisibleEntries]{};
    char status_banner[80]{};
};

static_assert(std::is_trivially_copyable_v<CarSpawnerMenuState>,
              "CarSpawnerMenuState must be trivially copyable for lock-free Seqlock handoff");

// -----------------------------------------------------------------------------
// iRacing-Style Scrolling Input Trace Chart State
// -----------------------------------------------------------------------------
struct InputChartSample {
    float throttle = 0.0f;
    float brake = 0.0f;
    float clutch = 0.0f;
    float steer_norm = 0.0f; // [-1, +1]
};

struct InputChartState {
    static constexpr std::uint16_t kCapacity = 128U;

    InputChartSample samples[kCapacity]{};
    std::uint16_t head = 0U;
    std::uint16_t count = 0U;

    void clear() noexcept {
        head = 0U;
        count = 0U;
    }

    void push(float throttle, float brake, float clutch, float steer_norm) noexcept {
        samples[head] = InputChartSample{throttle, brake, clutch, steer_norm};
        head = static_cast<std::uint16_t>((head + 1U) % kCapacity);
        if (count < kCapacity) {
            ++count;
        }
    }
};

static_assert(std::is_trivially_copyable_v<InputChartState>,
              "InputChartState must be trivially copyable for lock-free Seqlock handoff");

// -----------------------------------------------------------------------------
// Compact, High-Polish Bottom-Right Driving HUD State (ABI 1.10 Pixel-Snapped)
// -----------------------------------------------------------------------------
struct DrivingHudState {
    std::int8_t gear = 1; // -1=R, 0=N, 1..8=forward
    bool sequential_mode = true;
    bool use_mph = true;
    bool abs_active = false;
    bool overrev_rejected = false;
    bool ffb_clipping = false;
    bool show_dev_strip = false;
    std::int8_t tc_level = 0; // 0=OFF, 1..5
    float speed_mps = 0.0f;
    float engine_rpm = 0.0f;
    float redline_rpm = 8000.0f;
    float max_rpm = 8500.0f;
    float brake_bias_front = 0.60f;
    float steer_norm = 0.0f;    // [-1, +1]
    float ffb_load_norm = 0.0f; // [0, 1]
    char surface_label[16]{};   // empty on dry asphalt/concrete
};

static_assert(std::is_trivially_copyable_v<DrivingHudState>,
              "DrivingHudState must be trivially copyable for lock-free Seqlock handoff");

// -----------------------------------------------------------------------------
// Overlay Render Functions (Invoked on VISE DX12 Overlay Render Thread)
// -----------------------------------------------------------------------------
void draw_driving_hud(const ::vise_draw_api_v1* draw, const DrivingHudState& state) noexcept;

void draw_mod_menu(const ::vise_draw_api_v1* draw, const ModMenuState& state) noexcept;

void draw_car_spawner_menu(const ::vise_draw_api_v1* draw,
                           const CarSpawnerMenuState& state) noexcept;

void draw_input_trace_chart(const ::vise_draw_api_v1* draw,
                            const InputChartState& chart,
                            float hud_anchor_x = 0.78f,
                            float hud_anchor_y = 0.78f,
                            float hud_scale = 1.0f) noexcept;

void draw_toast_banner(const ::vise_draw_api_v1* draw, const char* text) noexcept;

} // namespace gta6sim::adapter::vise
