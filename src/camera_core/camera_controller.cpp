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
}

CameraOutput CameraController::step(const CameraConfig& cfg,
                                    const input::WheelInputSnapshot& wheel,
                                    float speed_mps,
                                    float rear_slip_angle_rad,
                                    float dt_s) noexcept {
    GlanceState active_glance = GlanceState::None;

    if (cfg.glance_toggle_mode) {
        if (wheel.pov != prev_pov_) {
            switch (wheel.pov) {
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
        switch (wheel.pov) {
        case input::PovDir::Left:
            active_glance = GlanceState::Left;
            break;
        case input::PovDir::Right:
            active_glance = GlanceState::Right;
            break;
        case input::PovDir::Down:
            active_glance = GlanceState::Rear;
            break;
        case input::PovDir::Up:
        case input::PovDir::Center:
            active_glance = GlanceState::None;
            break;
        }
    }
    prev_pov_ = wheel.pov;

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
    if (std::isfinite(dt_s) && dt_s > 0.0f) {
        const float dt = std::min(dt_s, 0.1f);
        const float e0 = yaw_offset_rad_ - target_yaw_rad;
        const float v0 = yaw_vel_rad_s_;
        const float exp_term = std::exp(-wn * dt);
        const float c1 = e0;
        const float c2 = v0 + wn * e0;
        yaw_offset_rad_ = target_yaw_rad + (c1 + c2 * dt) * exp_term;
        yaw_vel_rad_s_ = (v0 - wn * c2 * dt) * exp_term;
    }

    // Cabin wheel angle: + = LEFT (CCW), - = RIGHT (CW).
    // WheelInputSnapshot uses + = RIGHT (CW), so negate.
    const float max_cabin_deg = std::max(1.0f, sanitize(cfg.cabin_wheel_max_deg));
    const float cabin_deg =
        cfg.scale_cabin_wheel
            ? (-math::clamp(sanitize(wheel.steer_norm), -1.0f, 1.0f) * max_cabin_deg)
            : math::clamp(-sanitize(wheel.steer_angle_deg), -max_cabin_deg, max_cabin_deg);

    CameraOutput out{};
    out.look_yaw_offset_rad = yaw_offset_rad_;
    out.look_pitch_offset_rad = 0.0f;
    out.cabin_wheel_angle_rad = math::deg_to_rad(cabin_deg);
    out.is_glancing = is_glancing;
    return out;
}

} // namespace gta6sim::camera
