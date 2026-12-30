#include "camera_core/camera_controller.hpp"

#include <algorithm>
#include <cmath>

#include "math/vec3.hpp"

namespace gta6sim::camera {

namespace {

[[nodiscard]] inline float sanitize(float v) noexcept {
    return std::isfinite(v) ? v : 0.0f;
}

} // namespace

void CameraController::reset() noexcept {
    yaw_offset_rad_ = 0.0f;
    yaw_vel_rad_s_ = 0.0f;
    prev_pov_ = input::PovDir::Center;
    toggle_state_ = GlanceState::None;
    tap_hold_state_ = GlanceState::None;
    tap_hold_remaining_s_ = 0.0f;
}

void CameraController::recenter() noexcept {
    toggle_state_ = GlanceState::None;
    tap_hold_state_ = GlanceState::None;
    tap_hold_remaining_s_ = 0.0f;
}

bool CameraController::is_yaw_active(float eps_rad) const noexcept {
    const float eps = std::max(0.0f, sanitize(eps_rad));
    return std::abs(yaw_offset_rad_) > eps;
}

float CameraController::compute_cabin_wheel_rad(
    const CameraConfig& cfg,
    const input::WheelInputSnapshot& wheel) noexcept {
    if (!wheel.connected) {
        return 0.0f;
    }
    // Cabin wheel angle: + = LEFT (CCW), - = RIGHT (CW).
    // WheelInputSnapshot uses + = RIGHT (CW), so negate.
    const float max_cabin_deg = std::max(1.0f, sanitize(cfg.cabin_wheel_max_deg));
    const float cabin_deg =
        cfg.scale_cabin_wheel
            ? (-math::clamp(sanitize(wheel.steer_norm), -1.0f, 1.0f) * max_cabin_deg)
            : math::clamp(-sanitize(wheel.steer_angle_deg), -max_cabin_deg, max_cabin_deg);
    return math::deg_to_rad(cabin_deg);
}

CameraOutput CameraController::step(const CameraConfig& cfg,
                                    const input::WheelInputSnapshot& wheel,
                                    float speed_mps,
                                    float rear_slip_angle_rad,
                                    float dt_s) noexcept {
    const float dt = (std::isfinite(dt_s) && dt_s > 0.0f) ? std::min(dt_s, 0.1f) : 0.0f;
    const input::PovDir eff_pov = wheel.connected ? wheel.pov : input::PovDir::Center;
    if (!wheel.connected) {
        toggle_state_ = GlanceState::None;
        tap_hold_state_ = GlanceState::None;
        tap_hold_remaining_s_ = 0.0f;
    }

    GlanceState active_glance = GlanceState::None;

    if (cfg.glance_toggle_mode) {
        tap_hold_state_ = GlanceState::None;
        tap_hold_remaining_s_ = 0.0f;
        if (eff_pov != prev_pov_) {
            switch (eff_pov) {
            case input::PovDir::Left:
                toggle_state_ = (toggle_state_ == GlanceState::Left) ? GlanceState::None
                                                                     : GlanceState::Left;
                break;
            case input::PovDir::Right:
                toggle_state_ = (toggle_state_ == GlanceState::Right) ? GlanceState::None
                                                                      : GlanceState::Right;
                break;
            case input::PovDir::Down:
                toggle_state_ = (toggle_state_ == GlanceState::Rear) ? GlanceState::None
                                                                     : GlanceState::Rear;
                break;
            case input::PovDir::Up:
                toggle_state_ = GlanceState::None;
                break;
            case input::PovDir::Center:
                break;
            }
        }
        active_glance = toggle_state_;
    } else {
        toggle_state_ = GlanceState::None;
        GlanceState held_glance = GlanceState::None;
        switch (eff_pov) {
        case input::PovDir::Left:
            held_glance = GlanceState::Left;
            break;
        case input::PovDir::Right:
            held_glance = GlanceState::Right;
            break;
        case input::PovDir::Down:
            held_glance = GlanceState::Rear;
            break;
        case input::PovDir::Up:
            held_glance = GlanceState::None;
            tap_hold_state_ = GlanceState::None;
            tap_hold_remaining_s_ = 0.0f;
            break;
        case input::PovDir::Center:
            held_glance = GlanceState::None;
            break;
        }

        const float min_tap_hold_s = math::clamp(sanitize(cfg.tap_return_hold_s), 0.0f, 1.0f);
        if (held_glance != GlanceState::None) {
            if (eff_pov != prev_pov_ && min_tap_hold_s > 0.0f) {
                tap_hold_state_ = held_glance;
                tap_hold_remaining_s_ = min_tap_hold_s;
            } else if (tap_hold_remaining_s_ > 0.0f) {
                tap_hold_remaining_s_ = std::max(0.0f, tap_hold_remaining_s_ - dt);
                if (tap_hold_remaining_s_ <= 0.0f) {
                    tap_hold_state_ = GlanceState::None;
                }
            }
            active_glance = held_glance;
        } else if (min_tap_hold_s > 0.0f && tap_hold_remaining_s_ > 0.0f &&
                   tap_hold_state_ != GlanceState::None) {
            active_glance = tap_hold_state_;
            tap_hold_remaining_s_ = std::max(0.0f, tap_hold_remaining_s_ - dt);
            if (tap_hold_remaining_s_ <= 0.0f) {
                tap_hold_state_ = GlanceState::None;
            }
        } else {
            tap_hold_state_ = GlanceState::None;
            tap_hold_remaining_s_ = 0.0f;
            active_glance = GlanceState::None;
        }
    }
    prev_pov_ = eff_pov;

    const bool is_glancing = (active_glance != GlanceState::None);
    const float glance_rad = math::deg_to_rad(math::clamp(sanitize(cfg.glance_angle_deg), 0.0f, 179.0f));
    const float rear_rad = math::deg_to_rad(math::clamp(sanitize(cfg.rear_glance_deg), 0.0f, 180.0f));

    float target_yaw_rad = 0.0f;
    switch (active_glance) {
    case GlanceState::Left:
        target_yaw_rad = glance_rad;
        break;
    case GlanceState::Right:
        target_yaw_rad = -glance_rad;
        break;
    case GlanceState::Rear:
        target_yaw_rad = rear_rad;
        break;
    case GlanceState::None: {
        // Speed-gated rear-slip-angle look-ahead: 0 below 5 m/s, blended 5..12 m/s,
        // muted when actively glancing.
        const float spd = std::max(0.0f, sanitize(speed_mps));
        const float t = math::clamp((spd - 5.0f) / (12.0f - 5.0f), 0.0f, 1.0f);
        const float speed_weight = t * t * (3.0f - 2.0f * t);
        const float max_ahead_rad =
            math::deg_to_rad(std::max(0.0f, sanitize(cfg.max_slip_look_ahead_deg)));
        const float raw_ahead =
            -std::max(0.0f, sanitize(cfg.slip_look_ahead_gain)) * sanitize(rear_slip_angle_rad) *
            speed_weight;
        target_yaw_rad = math::clamp(raw_ahead, -max_ahead_rad, max_ahead_rad);
        break;
    }
    }

    // Exact closed-form critically damped 2nd-order step (zeta = 1.0, zero overshoot).
    const float wn = 2.0f * math::kPi * math::clamp(sanitize(cfg.glance_response_hz), 0.5f, 60.0f);
    if (dt > 0.0f) {
        const float e0 = yaw_offset_rad_ - target_yaw_rad;
        const float v0 = yaw_vel_rad_s_;
        const float exp_term = std::exp(-wn * dt);
        const float c1 = e0;
        const float c2 = v0 + wn * e0;
        yaw_offset_rad_ = target_yaw_rad + (c1 + c2 * dt) * exp_term;
        yaw_vel_rad_s_ = (v0 - wn * c2 * dt) * exp_term;
        if (std::abs(yaw_offset_rad_ - target_yaw_rad) < 1e-4f &&
            std::abs(yaw_vel_rad_s_) < 1e-3f) {
            yaw_offset_rad_ = target_yaw_rad;
            yaw_vel_rad_s_ = 0.0f;
        }
    }

    CameraOutput out{};
    out.look_yaw_offset_rad = yaw_offset_rad_;
    out.look_pitch_offset_rad = 0.0f;
    out.cabin_wheel_angle_rad = compute_cabin_wheel_rad(cfg, wheel);
    out.is_glancing = is_glancing;
    return out;
}

} // namespace gta6sim::camera
