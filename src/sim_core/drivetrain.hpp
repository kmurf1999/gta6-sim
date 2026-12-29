#pragma once

#include <array>
#include <utility>

#include "config/car_config.hpp"

namespace gta6sim::sim {

struct DrivetrainState {
    float engine_rpm = 900.0f;
    std::array<float, 4> wheel_omega{0.0f, 0.0f, 0.0f, 0.0f};
    std::array<bool, 4> abs_active{false, false, false, false};
    std::array<float, 4> abs_modulator{1.0f, 1.0f, 1.0f, 1.0f};
};

struct DrivetrainInput {
    float throttle = 0.0f;
    float brake = 0.0f;
    float handbrake = 0.0f;
    float clutch = 0.0f;
    float effective_gear_ratio = 0.0f; // > 0 forward, < 0 reverse, 0 neutral
    bool ignition_cut = false;
    float clutch_engagement = 1.0f;
    std::array<float, 4> wheel_slip_ratio{};
    float vehicle_speed_mps = 0.0f;
    float wheel_inertia_kgm2 = 1.25f;
};

struct DrivetrainOutput {
    float engine_torque_nm = 0.0f;
    std::array<float, 4> wheel_drive_torque_nm{};
    std::array<float, 4> wheel_brake_torque_nm{}; // Non-negative brake torque magnitude per wheel
    std::array<bool, 4> abs_active{};
    float engine_rpm = 900.0f;
    bool limiter_active = false;
};

class Drivetrain {
public:
    void reset(float idle_rpm, float initial_wheel_omega = 0.0f) noexcept;

    [[nodiscard]] DrivetrainOutput step(const config::DrivetrainConfig& drive_cfg,
                                          const config::BrakesConfig& brake_cfg,
                                          const DrivetrainInput& in,
                                          float dt_s) noexcept;

    [[nodiscard]] static std::pair<float, float> split_differential(
        const config::DrivetrainConfig& cfg,
        float input_torque_nm,
        float omega_left,
        float omega_right,
        float wheel_inertia_kgm2 = 1.25f,
        float dt_s = 1.0f / 480.0f) noexcept;

    [[nodiscard]] const DrivetrainState& state() const noexcept { return state_; }
    [[nodiscard]] DrivetrainState& mutable_state() noexcept { return state_; }

private:
    DrivetrainState state_{};
};

} // namespace gta6sim::sim
