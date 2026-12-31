#include "sim_core/drivetrain.hpp"

#include <algorithm>
#include <cmath>

#include "math/vec3.hpp"

namespace gta6sim::sim {

void Drivetrain::reset(float idle_rpm, float initial_wheel_omega) noexcept {
    state_ = DrivetrainState{};
    state_.engine_rpm = std::max(idle_rpm, 500.0f);
    state_.wheel_omega.fill(initial_wheel_omega);
    state_.abs_active.fill(false);
    state_.abs_modulator.fill(1.0f);
}

std::pair<float, float> Drivetrain::split_differential(const config::DrivetrainConfig& cfg,
                                                       float input_torque_nm,
                                                       float omega_left,
                                                       float omega_right,
                                                       float wheel_inertia_kgm2,
                                                       float dt_s) noexcept {
    const float half_torque = 0.5f * input_torque_nm;
    const float d_omega = omega_left - omega_right;
    const float iw = std::max(wheel_inertia_kgm2, 0.05f);
    const float dt = std::clamp(dt_s, 1e-5f, 0.05f);
    // Cap locking torque slope so 2 * (d_lock / d_omega) * dt / I_wheel <= 0.64 << 2.0.
    const float max_stable_lock = 0.32f * (iw / dt) * std::abs(d_omega);

    switch (cfg.diff_type) {
    case config::DiffType::Open:
        return {half_torque, half_torque};

    case config::DiffType::LSD: {
        const float omega_sum = omega_left + omega_right;
        const bool is_power = (std::abs(omega_sum) > 0.2f)
                                  ? ((input_torque_nm * omega_sum) >= 0.0f)
                                  : (input_torque_nm >= 0.0f);
        const float lock_coeff = is_power ? cfg.lsd_power_lock : cfg.lsd_coast_lock;
        const float bias_max = cfg.lsd_preload_nm + lock_coeff * std::abs(input_torque_nm);
        const float raw_lock = 0.5f * bias_max * std::tanh(d_omega / 2.0f);
        const float lock_torque = math::clamp(raw_lock, -max_stable_lock, max_stable_lock);
        return {half_torque - lock_torque, half_torque + lock_torque};
    }

    case config::DiffType::Locked: {
        // Spool coupling proportional to speed difference, bounded for 480 Hz stability.
        constexpr float kSpoolStiffness = 150.0f;
        constexpr float kSpoolMaxLock = 2000.0f;
        const float cap = std::min(kSpoolMaxLock, max_stable_lock);
        const float lock_torque = math::clamp(kSpoolStiffness * d_omega, -cap, cap);
        return {half_torque - lock_torque, half_torque + lock_torque};
    }
    }
    return {half_torque, half_torque};
}

DrivetrainOutput Drivetrain::step(const config::DrivetrainConfig& drive_cfg,
                                  const config::BrakesConfig& brake_cfg,
                                  const DrivetrainInput& in,
                                  float dt_s) noexcept {
    const float dt = std::clamp(dt_s, 1e-5f, 0.05f);
    constexpr float kRpmToRadS = (2.0f * math::kPi) / 60.0f;
    constexpr float kRadSToRpm = 60.0f / (2.0f * math::kPi);

    DrivetrainOutput out{};

    // 1. Engine torque curve, engine braking, and soft/hard rev limiter.
    float throttle_eff = in.ignition_cut ? 0.0f : math::clamp(in.throttle, 0.0f, 1.0f);
    float limiter_scale = 1.0f;
    if (state_.engine_rpm >= drive_cfg.max_rpm) {
        limiter_scale = 0.0f;
        out.limiter_active = true;
    } else if (state_.engine_rpm > drive_cfg.redline_rpm) {
        const float span = std::max(drive_cfg.max_rpm - drive_cfg.redline_rpm, 50.0f);
        limiter_scale = math::clamp((drive_cfg.max_rpm - state_.engine_rpm) / span, 0.0f, 1.0f);
        out.limiter_active = true;
    }

    const float wot_torque = std::max(drive_cfg.torque_curve_nm.eval(state_.engine_rpm), 0.0f);
    const float pos_torque = wot_torque * throttle_eff * limiter_scale;

    const float rpm_above_idle = std::max(state_.engine_rpm - drive_cfg.idle_rpm, 0.0f);
    // ~18-22% of peak torque closed-throttle engine braking at redline.
    const float engine_brake = -(10.0f + 0.014f * rpm_above_idle) * (1.0f - throttle_eff);

    float idle_assist = 0.0f;
    if (state_.engine_rpm < drive_cfg.idle_rpm) {
        idle_assist = 0.35f * (drive_cfg.idle_rpm - state_.engine_rpm);
    }

    const float engine_torque = pos_torque + engine_brake + idle_assist;
    out.engine_torque_nm = engine_torque;

    // 2. Clutch coupling between engine flywheel and driven axle.
    const float omega_front = 0.5f * (state_.wheel_omega[0] + state_.wheel_omega[1]);
    const float omega_rear = 0.5f * (state_.wheel_omega[2] + state_.wheel_omega[3]);
    float driven_omega = omega_rear;
    switch (drive_cfg.layout) {
    case config::DriveLayout::RWD:
        driven_omega = omega_rear;
        break;
    case config::DriveLayout::FWD:
        driven_omega = omega_front;
        break;
    case config::DriveLayout::AWD:
        driven_omega = math::lerp(omega_rear, omega_front, math::clamp(drive_cfg.awd_front_split, 0.0f, 1.0f));
        break;
    }

    const float total_ratio = in.effective_gear_ratio * drive_cfg.final_drive;
    float clutch_engage = math::clamp((1.0f - in.clutch) * in.clutch_engagement, 0.0f, 1.0f);
    if (std::abs(total_ratio) <= 1e-4f) {
        clutch_engage = 0.0f;
    } else if (std::abs(in.vehicle_speed_mps) < 4.0f && state_.engine_rpm < drive_cfg.idle_rpm + 600.0f) {
        // Gentle automatic launch modulation at near-idle speed to prevent stall.
        const float launch_t = math::clamp(
            (state_.engine_rpm - drive_cfg.idle_rpm * 0.85f) / 700.0f, 0.05f, 1.0f);
        clutch_engage *= launch_t;
    }

    constexpr float kDrivelineEfficiency = 0.94f;
    const float omega_eng = state_.engine_rpm * kRpmToRadS;
    const float omega_sync = driven_omega * total_ratio;
    const float i_eng = std::max(drive_cfg.engine_inertia_kgm2, 0.05f);
    const float i_wheel = std::max(in.wheel_inertia_kgm2, 0.05f);
    const float axle_wheels = (drive_cfg.layout == config::DriveLayout::AWD) ? 4.0f : 2.0f;
    const float i_axle = axle_wheels * i_wheel;
    const float i_red =
        1.0f / (1.0f / i_eng + (kDrivelineEfficiency * total_ratio * total_ratio) / i_axle);
    // Reduced two-body inertia caps explicit-Euler clutch eigenvalue <= 0.45 << 2.0 in all gears.
    const float k_clutch = 0.45f * i_red / dt;
    const float max_clutch_torque = std::max(wot_torque * 1.8f, 650.0f);
    const float clutch_torque = math::clamp(
        k_clutch * clutch_engage * (omega_eng - omega_sync),
        -max_clutch_torque,
        max_clutch_torque);

    // 3. Integrate engine flywheel RPM.
    const float inv_i_eng = 1.0f / i_eng;
    const float omega_eng_next =
        std::max(300.0f * kRpmToRadS, omega_eng + (engine_torque - clutch_torque) * inv_i_eng * dt);
    state_.engine_rpm =
        math::clamp(omega_eng_next * kRadSToRpm, 300.0f, drive_cfg.max_rpm + 350.0f);
    out.engine_rpm = state_.engine_rpm;

    // 4. Layout & differential torque split.
    const float axle_torque_total = clutch_torque * total_ratio * kDrivelineEfficiency;

    float front_axle_torque = 0.0f;
    float rear_axle_torque = 0.0f;
    switch (drive_cfg.layout) {
    case config::DriveLayout::RWD:
        rear_axle_torque = axle_torque_total;
        break;
    case config::DriveLayout::FWD:
        front_axle_torque = axle_torque_total;
        break;
    case config::DriveLayout::AWD: {
        const float split = math::clamp(drive_cfg.awd_front_split, 0.0f, 1.0f);
        front_axle_torque = axle_torque_total * split;
        rear_axle_torque = axle_torque_total * (1.0f - split);
        break;
    }
    }

    if (drive_cfg.layout == config::DriveLayout::FWD ||
        drive_cfg.layout == config::DriveLayout::AWD) {
        const auto [t_fl, t_fr] = split_differential(drive_cfg,
                                                     front_axle_torque,
                                                     state_.wheel_omega[0],
                                                     state_.wheel_omega[1],
                                                     i_wheel,
                                                     dt);
        out.wheel_drive_torque_nm[0] = t_fl;
        out.wheel_drive_torque_nm[1] = t_fr;
    }
    if (drive_cfg.layout == config::DriveLayout::RWD ||
        drive_cfg.layout == config::DriveLayout::AWD) {
        const auto [t_rl, t_rr] = split_differential(drive_cfg,
                                                     rear_axle_torque,
                                                     state_.wheel_omega[2],
                                                     state_.wheel_omega[3],
                                                     i_wheel,
                                                     dt);
        out.wheel_drive_torque_nm[2] = t_rl;
        out.wheel_drive_torque_nm[3] = t_rr;
    }

    // 5. Brake bias & per-wheel peak-holding racing-ABS modulator (matches Mode 3 physics).
    const float brake_dem = math::clamp(in.brake, 0.0f, 1.0f);
    const float hb_dem = math::clamp(in.handbrake, 0.0f, 1.0f);
    const float bias_f = math::clamp(brake_cfg.bias_front, 0.1f, 0.9f);
    const float target_slip = std::max(brake_cfg.abs_slip_target, 0.125f);

    for (std::size_t i = 0; i < 4; ++i) {
        const float axle_bias = (i < 2) ? bias_f : (1.0f - bias_f);
        const float base_brake = brake_dem * (brake_cfg.max_torque_nm * 1.38f) * axle_bias;

        if (brake_cfg.abs_enabled && brake_dem > 0.05f && std::abs(in.vehicle_speed_mps) > 2.5f) {
            // Check braking slip magnitude (negative slip ratio when moving forward).
            const bool braking_slip =
                (in.vehicle_speed_mps >= 0.0f) ? (in.wheel_slip_ratio[i] < 0.0f)
                                               : (in.wheel_slip_ratio[i] > 0.0f);
            const float slip_mag = braking_slip ? std::abs(in.wheel_slip_ratio[i]) : 0.0f;
            if (slip_mag > target_slip) {
                const float err = slip_mag - target_slip;
                const float p_cap = math::clamp(1.0f - 3.5f * err, 0.18f, 1.0f);
                state_.abs_modulator[i] = std::max(
                    0.18f,
                    std::min(p_cap,
                             state_.abs_modulator[i] *
                                 std::exp(-34.0f * std::min(err * 6.0f + 0.25f, 3.0f) * dt)));
                state_.abs_active[i] = true;
            } else if (slip_mag < target_slip * 0.92f) {
                state_.abs_modulator[i] = std::min(1.0f, state_.abs_modulator[i] + 15.0f * dt);
                if (state_.abs_modulator[i] > 0.96f) {
                    state_.abs_active[i] = false;
                }
            }
        } else {
            state_.abs_modulator[i] = 1.0f;
            state_.abs_active[i] = false;
        }

        const float hb_torque = (i >= 2) ? (hb_dem * brake_cfg.max_torque_nm * 0.65f) : 0.0f;
        out.wheel_brake_torque_nm[i] = base_brake * state_.abs_modulator[i] + hb_torque;
        out.abs_active[i] = state_.abs_active[i];
    }

    return out;
}

} // namespace gta6sim::sim
