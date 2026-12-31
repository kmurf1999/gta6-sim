#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

namespace gta6sim::config {

enum class TireModelKind : std::uint8_t {
    Brush = 0,
    Pacejka = 1,
};

enum class DriveLayout : std::uint8_t {
    RWD = 0,
    FWD = 1,
    AWD = 2,
};

enum class DiffType : std::uint8_t {
    Open = 0,
    LSD = 1,
    Locked = 2,
};

struct CurvePoint {
    float x = 0.0f;
    float y = 0.0f;
};

template <std::size_t N>
struct Curve2D {
    static_assert(N >= 2 && N <= 255, "Curve2D capacity must fit in uint8_t");

    std::array<CurvePoint, N> points{};
    std::uint8_t count = 0;

    [[nodiscard]] constexpr float eval(float x) const noexcept {
        if (count == 0) {
            return 0.0f;
        }
        if (count == 1 || x <= points[0].x) {
            return points[0].y;
        }
        const std::size_t last = static_cast<std::size_t>(count) - 1U;
        if (x >= points[last].x) {
            return points[last].y;
        }
        for (std::size_t i = 0; i < last; ++i) {
            const float x0 = points[i].x;
            const float x1 = points[i + 1U].x;
            if (x <= x1) {
                const float span = x1 - x0;
                if (span <= 1e-12f) {
                    return points[i + 1U].y;
                }
                const float t = (x - x0) / span;
                return points[i].y + (points[i + 1U].y - points[i].y) * t;
            }
        }
        return points[last].y;
    }
};

struct CarMetaConfig {
    std::uint32_t model_hash = 0;
    char name[48]{"default"};
    char car_class[32]{"sports_modern"};
    std::uint32_t schema_version = 1;
};

struct ChassisConfig {
    float mass_kg = 1450.0f;
    float inertia_pitch_kgm2 = 2200.0f;
    float inertia_roll_kgm2 = 520.0f;
    float inertia_yaw_kgm2 = 2450.0f;
    float wheelbase_m = 2.68f;
    float track_front_m = 1.56f;
    float track_rear_m = 1.58f;
    float cg_height_m = 0.45f;
    float front_weight_bias = 0.52f;
    float aero_cd_a = 0.65f;
    float aero_cl_a_front = 0.12f;
    float aero_cl_a_rear = 0.22f;
};

struct SuspensionConfig {
    float spring_front_n_m = 55000.0f;
    float spring_rear_n_m = 50000.0f;
    float damper_bump_front_ns_m = 3500.0f;
    float damper_rebound_front_ns_m = 5200.0f;
    float damper_bump_rear_ns_m = 3300.0f;
    float damper_rebound_rear_ns_m = 4800.0f;
    float arb_front_nm_rad = 18000.0f;
    float arb_rear_nm_rad = 14000.0f;
    float travel_front_m = 0.12f;
    float travel_rear_m = 0.13f;
};

struct TiresConfig {
    TireModelKind model = TireModelKind::Brush;
    float radius_front_m = 0.33f;
    float radius_rear_m = 0.34f;
    float mu_peak = 1.15f;
    float mu_slide = 0.92f;
    float cornering_stiffness_front_n_rad = 95000.0f;
    float cornering_stiffness_rear_n_rad = 100000.0f;
    float long_stiffness_n = 120000.0f;
    float relaxation_length_m = 0.35f;
    float load_sensitivity = 0.08f;
    float pacejka_b = 10.0f;
    float pacejka_c = 1.9f;
    float pacejka_e = 0.97f;
};

struct DrivetrainConfig {
    DriveLayout layout = DriveLayout::RWD;
    DiffType diff_type = DiffType::LSD;
    float idle_rpm = 900.0f;
    float redline_rpm = 7500.0f;
    float max_rpm = 7800.0f;
    float engine_inertia_kgm2 = 0.22f;
    float final_drive = 3.73f;
    float awd_front_split = 0.35f;
    float lsd_preload_nm = 60.0f;
    float lsd_power_lock = 0.45f;
    float lsd_coast_lock = 0.25f;
    std::uint8_t gear_count = 6;
    std::array<float, 8> gear_ratios{3.36f, 2.09f, 1.47f, 1.10f, 0.87f, 0.72f, 0.0f, 0.0f};
    float reverse_ratio = 3.18f;
    float shift_time_s = 0.09f;
    Curve2D<16> torque_curve_nm{
        std::array<CurvePoint, 16>{{
            {1000.0f, 220.0f},
            {4500.0f, 380.0f},
            {7500.0f, 320.0f},
        }},
        3,
    };
};

struct BrakesConfig {
    float max_torque_nm = 4200.0f;
    float bias_front = 0.62f;
    bool abs_enabled = true;
    float abs_slip_target = 0.14f;
};

struct SteeringConfig {
    float max_wheel_angle_deg = 450.0f;
    float max_road_wheel_deg = 34.0f;
    float steer_ratio = 13.2f;
    float ackermann = 0.35f;
    float pneumatic_trail_m = 0.028f;
    float mechanical_trail_m = 0.022f;
};

struct FfbConfig {
    float gain = 0.85f;
    float lpf_cutoff_hz = 55.0f;
    float slew_rate_per_s = 14.0f;
    float soft_knee_start = 0.80f;
    float damper_gain = 0.15f;
    float soft_lock_stiffness = 0.85f;
    float min_force_boost = 0.03f;
};

struct CarConfigPod {
    CarMetaConfig meta{};
    ChassisConfig chassis{};
    SuspensionConfig suspension{};
    TiresConfig tires{};
    DrivetrainConfig drivetrain{};
    BrakesConfig brakes{};
    SteeringConfig steering{};
    FfbConfig ffb{};
};

static_assert(std::is_trivially_copyable_v<CarConfigPod>,
              "CarConfigPod must be trivially copyable for lock-free hot reload");

struct G920HardwareConfig {
    float wheel_range_deg = 900.0f;
    float wheel_lock_deg = 540.0f; // Lock-to-lock steering range (0 = use car profile, else 360..900)
    float steer_deadzone = 0.005f;
    float throttle_deadzone = 0.01f;
    float throttle_max_cutoff = 0.98f;
    float brake_deadzone = 0.01f;
    float brake_max_cutoff = 0.85f;   // Hits 100% brake before stiff G923 rubber block
    float brake_force_factor = 1.80f; // iRacing gamma (1.0=linear, 1.8=progressive rubber pedal)
    float clutch_deadzone = 0.02f;
    float clutch_max_cutoff = 0.95f;
    Curve2D<8> brake_rubber_curve{
        std::array<CurvePoint, 8>{{
            {0.00f, 0.00f},
            {0.65f, 0.42f},
            {1.00f, 1.00f},
        }},
        3,
    };
    float ffb_master_gain = 0.40f;
    float ffb_damping = 0.25f;        // Active 160 Hz velocity damping + hardware damper
    float ffb_min_force = 0.0f;       // iRacing Min Force boost (0.0 = calm center)
    float ffb_lpf_cutoff_hz = 22.0f;
    float ffb_slew_rate_per_s = 6.0f;
    float ffb_soft_lock_stiffness = 0.60f;
    float ffb_center_gamma = 1.00f;  // [0.60, 1.25] nonlinear center feel
    float tire_audio_volume = 0.55f; // [0, 1] procedural understeer/oversteer tire-scrub audio
    bool invert_ffb = true;
    bool rpm_leds_enabled = true;
    bool use_mph = true;
    bool sequential_mode = true;
    bool enable_wheelcheck_lut = false;
    char wheelcheck_lut_path[128]{};
    Curve2D<32> wheelcheck_lut{};
};

static_assert(std::is_trivially_copyable_v<G920HardwareConfig>,
              "G920HardwareConfig must be trivially copyable");

template <std::size_t N>
inline void copy_fixed_str(char (&dst)[N], const char* src) noexcept {
    std::memset(dst, 0, N);
    if (src == nullptr) {
        return;
    }
    std::size_t i = 0;
    while (i + 1U < N && src[i] != '\0') {
        dst[i] = src[i];
        ++i;
    }
}

} // namespace gta6sim::config
