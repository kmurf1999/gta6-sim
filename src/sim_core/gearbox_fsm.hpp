#pragma once

#include <cstdint>

#include "config/car_config.hpp"

namespace gta6sim::sim {

enum class TransmissionMode : std::uint8_t {
    Sequential = 0,
    Automatic = 1,
};

struct GearboxInput {
    TransmissionMode mode = TransmissionMode::Sequential;
    bool shift_up_req = false;
    bool shift_down_req = false;
    float throttle = 0.0f;
    float brake = 0.0f;
    float clutch = 0.0f;
    float vehicle_speed_mps = 0.0f;
    float lat_accel_mps2 = 0.0f;
    float engine_rpm = 900.0f;
    float driveline_wheel_omega_rad_s = 0.0f;
    float driven_wheel_radius_m = 0.34f;
};

struct GearboxState {
    std::int8_t current_gear = 1; // -1 = R, 0 = N, 1..gear_count = forward
    std::int8_t pending_gear = 1;
    bool shifting = false;
    bool shift_is_upshift = false;
    float shift_timer_s = 0.0f;
    float shift_duration_s = 0.0f;
    float auto_shift_cooldown_s = 0.0f;
    float overrev_latch_s = 0.0f;
    float blip_throttle_target = 0.0f;
    bool prev_shift_up = false;
    bool prev_shift_down = false;
};

struct GearboxOutput {
    std::int8_t gear = 1;
    bool shifting = false;
    bool ignition_cut = false;
    bool auto_blip = false;
    float throttle_override = -1.0f; // < 0 means no override; >= 0 overrides driver throttle
    float clutch_engagement = 1.0f;  // [0, 1]
    float effective_ratio = 0.0f;    // > 0 forward, < 0 reverse, 0 neutral
    bool overrev_rejected = false;
};

class GearboxFsm {
public:
    static constexpr float kOverrevLatchDurationS = 0.35f;
    static constexpr float kOverrevMargin = 1.03f;
    static constexpr float kLatGInhibitMps2 = 5.5f;

    void reset(std::int8_t initial_gear = 1) noexcept;

    [[nodiscard]] GearboxOutput step(const config::DrivetrainConfig& cfg,
                                     const GearboxInput& in,
                                     float dt_s) noexcept;

    [[nodiscard]] const GearboxState& state() const noexcept { return state_; }

    [[nodiscard]] static float ratio_for_gear(const config::DrivetrainConfig& cfg,
                                              std::int8_t gear) noexcept;

    [[nodiscard]] static float project_rpm(const config::DrivetrainConfig& cfg,
                                           std::int8_t target_gear,
                                           std::int8_t current_gear,
                                           float wheel_omega_rad_s,
                                           float current_engine_rpm,
                                           float vehicle_speed_mps,
                                           float driven_wheel_radius_m = 0.34f) noexcept;

private:
    void begin_shift(const config::DrivetrainConfig& cfg,
                     std::int8_t target_gear,
                     float blip_throttle) noexcept;

    GearboxState state_{};
};

} // namespace gta6sim::sim
