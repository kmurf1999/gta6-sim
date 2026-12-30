#include "sim_core/gearbox_fsm.hpp"

#include <algorithm>
#include <cmath>

#include "math/vec3.hpp"

namespace gta6sim::sim {

void GearboxFsm::reset(std::int8_t initial_gear) noexcept {
    state_ = GearboxState{};
    state_.current_gear = initial_gear;
    state_.pending_gear = initial_gear;
}

float GearboxFsm::ratio_for_gear(const config::DrivetrainConfig& cfg, std::int8_t gear) noexcept {
    if (gear == -1) {
        return -std::abs(cfg.reverse_ratio);
    }
    const int max_gear =
        static_cast<int>(std::min<std::size_t>(cfg.gear_count, cfg.gear_ratios.size()));
    if (gear <= 0 || gear > max_gear) {
        return 0.0f;
    }
    return cfg.gear_ratios[static_cast<std::size_t>(gear - 1)];
}

float GearboxFsm::project_rpm(const config::DrivetrainConfig& cfg,
                              std::int8_t target_gear,
                              std::int8_t current_gear,
                              float wheel_omega_rad_s,
                              float current_engine_rpm,
                              float vehicle_speed_mps,
                              float driven_wheel_radius_m) noexcept {
    const float target_ratio = std::abs(ratio_for_gear(cfg, target_gear));
    if (target_ratio <= 1e-5f) {
        return cfg.idle_rpm;
    }

    constexpr float kRadSToRpm = 60.0f / (2.0f * math::kPi);
    const float safe_r = std::max(driven_wheel_radius_m, 0.1f);
    const float rpm_from_wheel =
        std::abs(wheel_omega_rad_s) * target_ratio * cfg.final_drive * kRadSToRpm;
    const float rpm_from_speed =
        (std::abs(vehicle_speed_mps) / safe_r) * target_ratio * cfg.final_drive * kRadSToRpm;
    float proj = std::max(rpm_from_wheel, rpm_from_speed);

    if (std::abs(wheel_omega_rad_s) <= 0.5f) {
        const float cur_ratio = std::abs(ratio_for_gear(cfg, current_gear));
        if (current_gear >= 1 && cur_ratio > 1e-5f && current_engine_rpm > 100.0f) {
            proj = std::max(proj, current_engine_rpm * (target_ratio / cur_ratio));
        }
    }
    return proj;
}

void GearboxFsm::begin_shift(const config::DrivetrainConfig& cfg,
                             std::int8_t target_gear,
                             float blip_throttle) noexcept {
    state_.pending_gear = target_gear;
    state_.shifting = true;
    state_.shift_is_upshift = (target_gear > state_.current_gear);
    state_.shift_duration_s = std::max(cfg.shift_time_s, 0.01f);
    state_.shift_timer_s = state_.shift_duration_s;
    state_.blip_throttle_target = blip_throttle;
}

GearboxOutput GearboxFsm::step(const config::DrivetrainConfig& cfg,
                               const GearboxInput& in,
                               float dt_s) noexcept {
    const float dt = std::max(dt_s, 0.0f);
    if (state_.overrev_latch_s > 0.0f) {
        state_.overrev_latch_s = std::max(0.0f, state_.overrev_latch_s - dt);
    }
    if (state_.auto_shift_cooldown_s > 0.0f) {
        state_.auto_shift_cooldown_s = std::max(0.0f, state_.auto_shift_cooldown_s - dt);
    }

    const bool up_edge = in.shift_up_req && !state_.prev_shift_up;
    const bool down_edge = in.shift_down_req && !state_.prev_shift_down;
    state_.prev_shift_up = in.shift_up_req;
    state_.prev_shift_down = in.shift_down_req;

    const std::int8_t max_gear = static_cast<std::int8_t>(std::clamp<int>(cfg.gear_count, 1, 8));
    const bool safe_for_reverse = (std::abs(in.vehicle_speed_mps) < 1.5f);

    if (!state_.shifting) {
        if (in.mode == TransmissionMode::Sequential) {
            if (up_edge) {
                if (state_.current_gear == -1) {
                    begin_shift(cfg, 0, 0.0f);
                } else if (state_.current_gear == 0) {
                    begin_shift(cfg, 1, 0.0f);
                } else if (state_.current_gear < max_gear) {
                    begin_shift(cfg, static_cast<std::int8_t>(state_.current_gear + 1), 0.0f);
                }
            } else if (down_edge) {
                if (state_.current_gear > 1) {
                    const std::int8_t next_gear =
                        static_cast<std::int8_t>(state_.current_gear - 1);
                    const float proj_rpm = project_rpm(cfg,
                                                       next_gear,
                                                       state_.current_gear,
                                                       in.driveline_wheel_omega_rad_s,
                                                       in.engine_rpm,
                                                       in.vehicle_speed_mps,
                                                       in.driven_wheel_radius_m);
                    const float overrev_limit = std::min(cfg.redline_rpm * kOverrevMargin, cfg.max_rpm);
                    if (proj_rpm > overrev_limit) {
                        state_.overrev_latch_s = kOverrevLatchDurationS;
                    } else {
                        const float rpm_frac =
                            math::clamp(proj_rpm / std::max(cfg.redline_rpm, 1000.0f), 0.0f, 1.0f);
                        const float blip = math::clamp(0.35f + 0.45f * rpm_frac, 0.30f, 0.85f);
                        begin_shift(cfg, next_gear, blip);
                    }
                } else if (state_.current_gear == 1) {
                    if (std::abs(in.vehicle_speed_mps) < 5.0f || in.brake > 0.10f) {
                        begin_shift(cfg, 0, 0.0f);
                    }
                } else if (state_.current_gear == 0 && safe_for_reverse) {
                    begin_shift(cfg, -1, 0.0f);
                }
            }
        } else {
            // Automatic mode: auto-engage D (1st) from Neutral on throttle, R/N/D paddles at low
            // speed, optional temporary paddle override while driving, and non-hunting automatic
            // shifting across 1..max_gear with rapid downshifts under braking.
            if (state_.current_gear == 0 && in.throttle > 0.15f && in.brake < 0.20f) {
                begin_shift(cfg, 1, 0.0f);
                state_.auto_shift_cooldown_s = 0.25f;
            } else if (up_edge && state_.current_gear <= 0) {
                if (state_.current_gear == -1 || in.vehicle_speed_mps >= -1.0f) {
                    begin_shift(cfg, static_cast<std::int8_t>(state_.current_gear + 1), 0.0f);
                    state_.auto_shift_cooldown_s = 0.30f;
                }
            } else if (down_edge && state_.current_gear == 1 && safe_for_reverse) {
                begin_shift(cfg, 0, 0.0f);
                state_.auto_shift_cooldown_s = 0.30f;
            } else if (down_edge && state_.current_gear == 0 && safe_for_reverse) {
                begin_shift(cfg, -1, 0.0f);
                state_.auto_shift_cooldown_s = 0.30f;
            } else if (up_edge && state_.current_gear >= 1 && state_.current_gear < max_gear) {
                begin_shift(cfg, static_cast<std::int8_t>(state_.current_gear + 1), 0.0f);
                state_.auto_shift_cooldown_s = 1.50f;
            } else if (down_edge && state_.current_gear > 1) {
                const std::int8_t next_gear = static_cast<std::int8_t>(state_.current_gear - 1);
                const float proj_rpm = project_rpm(cfg,
                                                   next_gear,
                                                   state_.current_gear,
                                                   in.driveline_wheel_omega_rad_s,
                                                   in.engine_rpm,
                                                   in.vehicle_speed_mps,
                                                   in.driven_wheel_radius_m);
                const float overrev_limit = std::min(cfg.redline_rpm * kOverrevMargin, cfg.max_rpm);
                if (proj_rpm > overrev_limit) {
                    state_.overrev_latch_s = kOverrevLatchDurationS;
                } else {
                    const float rpm_frac =
                        math::clamp(proj_rpm / std::max(cfg.redline_rpm, 1000.0f), 0.0f, 1.0f);
                    begin_shift(cfg, next_gear, math::clamp(0.30f + 0.40f * rpm_frac, 0.25f, 0.75f));
                    state_.auto_shift_cooldown_s = 1.50f;
                }
            } else if (state_.current_gear >= 1 && state_.auto_shift_cooldown_s <= 0.0f) {
                const float thr = math::clamp(in.throttle, 0.0f, 1.0f);
                const float brk = math::clamp(in.brake, 0.0f, 1.0f);

                // Upshift schedule: smooth light-throttle shifts (~50-65% redline), holding up to
                // 94% redline at full throttle. Never upshift while coasting/braking unless near redline.
                float upshift_rpm = math::lerp(0.50f * cfg.redline_rpm, 0.94f * cfg.redline_rpm, thr);
                upshift_rpm = std::max(upshift_rpm, cfg.idle_rpm + 1200.0f);

                const bool allow_upshift =
                    (thr > 0.12f && brk < 0.05f) || (in.engine_rpm >= 0.97f * cfg.redline_rpm);
                const bool lat_g_inhibit =
                    (std::abs(in.lat_accel_mps2) > kLatGInhibitMps2) &&
                    (in.engine_rpm <= 0.96f * cfg.redline_rpm);

                if (state_.current_gear < max_gear && allow_upshift &&
                    in.engine_rpm >= upshift_rpm && !lat_g_inhibit) {
                    begin_shift(cfg, static_cast<std::int8_t>(state_.current_gear + 1), 0.0f);
                    state_.auto_shift_cooldown_s = 0.50f;
                } else if (state_.current_gear > 1) {
                    const std::int8_t next_gear =
                        static_cast<std::int8_t>(state_.current_gear - 1);
                    const float proj_rpm = project_rpm(cfg,
                                                       next_gear,
                                                       state_.current_gear,
                                                       in.driveline_wheel_omega_rad_s,
                                                       in.engine_rpm,
                                                       in.vehicle_speed_mps,
                                                       in.driven_wheel_radius_m);
                    const float lug_rpm = std::max(
                        math::lerp(0.24f * cfg.redline_rpm, 0.36f * cfg.redline_rpm, thr),
                        cfg.idle_rpm + 550.0f);
                    const bool want_lug_down = (in.engine_rpm <= lug_rpm);
                    const bool want_brake_down =
                        (brk > 0.10f) && (in.engine_rpm <= 0.48f * cfg.redline_rpm);
                    const bool want_kickdown =
                        (thr > 0.82f) && (brk < 0.05f) &&
                        (in.engine_rpm <= 0.56f * cfg.redline_rpm);

                    // Strict post-shift headroom ceiling guarantees zero up/down gear hunting!
                    const float max_proj_rpm =
                        want_lug_down ? std::min(cfg.redline_rpm * 0.88f, cfg.max_rpm)
                                      : std::min(cfg.redline_rpm * 0.78f, cfg.max_rpm);
                    if ((want_lug_down || want_brake_down || want_kickdown) &&
                        proj_rpm <= max_proj_rpm) {
                        const float rpm_frac =
                            math::clamp(proj_rpm / std::max(cfg.redline_rpm, 1000.0f), 0.0f, 1.0f);
                        begin_shift(
                            cfg, next_gear, math::clamp(0.30f + 0.40f * rpm_frac, 0.25f, 0.75f));
                        // Rapid downshift cadence under braking or low speed so the car is always
                        // back in 1st gear before coming to a stop.
                        const bool rapid_down =
                            (brk > 0.10f) || (std::abs(in.vehicle_speed_mps) < 8.0f);
                        state_.auto_shift_cooldown_s = rapid_down ? 0.14f : 0.45f;
                    }
                }
            }
        }
    }

    GearboxOutput out{};
    out.overrev_rejected = (state_.overrev_latch_s > 0.0f);

    if (state_.shifting) {
        state_.shift_timer_s -= dt;
        if (state_.shift_timer_s <= 0.0f) {
            state_.current_gear = state_.pending_gear;
            state_.shifting = false;
            state_.shift_timer_s = 0.0f;
        } else {
            out.shifting = true;
            if (state_.shift_is_upshift && state_.current_gear >= 1) {
                out.ignition_cut = true;
                out.throttle_override = 0.0f;
                out.clutch_engagement = 0.25f;
            } else if (!state_.shift_is_upshift && state_.pending_gear >= 1) {
                out.auto_blip = true;
                out.throttle_override = state_.blip_throttle_target;
                out.clutch_engagement = 0.35f;
            } else {
                out.clutch_engagement = 0.15f;
            }
        }
    }

    out.gear = state_.current_gear;
    out.effective_ratio = ratio_for_gear(cfg, state_.current_gear);
    if (out.gear == 0) {
        out.clutch_engagement = 0.0f;
    }
    return out;
}

} // namespace gta6sim::sim
