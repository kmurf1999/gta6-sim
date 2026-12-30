#include "input/g920_calibration.hpp"

#include <algorithm>
#include <cmath>

#include "math/vec3.hpp"

namespace gta6sim::input {

namespace {

[[nodiscard]] inline float sanitize(float v) noexcept {
    return std::isfinite(v) ? v : 0.0f;
}

[[nodiscard]] inline float apply_symmetric_deadzone(float raw, float deadzone) noexcept {
    const float dz = math::clamp(sanitize(deadzone), 0.0f, 0.9f);
    const float x = math::clamp(sanitize(raw), -1.0f, 1.0f);
    const float abs_x = std::abs(x);
    if (abs_x <= dz) {
        return 0.0f;
    }
    const float scaled = (abs_x - dz) / std::max(1.0f - dz, 1e-4f);
    return std::copysign(math::clamp(scaled, 0.0f, 1.0f), x);
}

[[nodiscard]] inline float apply_unipolar_range(float raw,
                                                float deadzone,
                                                float max_cutoff) noexcept {
    const float dz = math::clamp(sanitize(deadzone), 0.0f, 0.9f);
    const float hi = math::clamp(sanitize(max_cutoff), dz + 0.05f, 1.0f);
    const float x = math::clamp(sanitize(raw), 0.0f, 1.0f);
    if (x <= dz) {
        return 0.0f;
    }
    if (x >= hi) {
        return 1.0f;
    }
    return math::clamp((x - dz) / std::max(hi - dz, 1e-4f), 0.0f, 1.0f);
}

bool debounce_edge(bool pressed,
                   std::uint64_t timestamp_us,
                   std::uint64_t debounce_us,
                   bool& prev_pressed,
                   bool& has_triggered,
                   std::uint64_t& last_trigger_us) noexcept {
    if (has_triggered && timestamp_us < last_trigger_us) {
        has_triggered = false;
        last_trigger_us = 0;
    }
    bool fired = false;
    if (pressed && !prev_pressed) {
        if (!has_triggered || (timestamp_us - last_trigger_us) >= debounce_us) {
            fired = true;
            has_triggered = true;
            last_trigger_us = timestamp_us;
        }
    }
    prev_pressed = pressed;
    return fired;
}

} // namespace

void G920Conditioner::reset() noexcept {
    prev_down_pressed_ = false;
    prev_up_pressed_ = false;
    has_down_trigger_ = false;
    has_up_trigger_ = false;
    last_down_trigger_us_ = 0;
    last_up_trigger_us_ = 0;
    has_prev_angle_ = false;
    prev_steer_angle_deg_ = 0.0f;
    filtered_steer_vel_deg_s_ = 0.0f;
    prev_timestamp_us_ = 0;
    sequence_ = 0;
}

void G920Conditioner::set_paddle_config(std::uint32_t shift_down_mask,
                                        std::uint32_t shift_up_mask,
                                        std::uint64_t debounce_us) noexcept {
    shift_down_mask_ = shift_down_mask;
    shift_up_mask_ = shift_up_mask;
    debounce_us_ = debounce_us;
}

ShiftEvents G920Conditioner::process_paddles(std::uint32_t buttons_mask,
                                             std::uint64_t timestamp_us) noexcept {
    ShiftEvents ev{};
    const bool down_pressed = (shift_down_mask_ != 0U) && ((buttons_mask & shift_down_mask_) != 0U);
    const bool up_pressed = (shift_up_mask_ != 0U) && ((buttons_mask & shift_up_mask_) != 0U);

    ev.shift_down = debounce_edge(down_pressed,
                                  timestamp_us,
                                  debounce_us_,
                                  prev_down_pressed_,
                                  has_down_trigger_,
                                  last_down_trigger_us_);
    ev.shift_up = debounce_edge(up_pressed,
                                timestamp_us,
                                debounce_us_,
                                prev_up_pressed_,
                                has_up_trigger_,
                                last_up_trigger_us_);
    return ev;
}

WheelInputSnapshot G920Conditioner::condition(const RawWheelAxes& raw,
                                              const config::G920HardwareConfig& hw,
                                              ShiftEvents* out_shifts) noexcept {
    WheelInputSnapshot snap{};
    snap.timestamp_us = raw.timestamp_us;
    snap.sequence = ++sequence_;
    snap.connected = raw.connected;

    if (!raw.connected) {
        prev_down_pressed_ = false;
        prev_up_pressed_ = false;
        has_down_trigger_ = false;
        has_up_trigger_ = false;
        last_down_trigger_us_ = 0;
        last_up_trigger_us_ = 0;
        has_prev_angle_ = false;
        prev_steer_angle_deg_ = 0.0f;
        filtered_steer_vel_deg_s_ = 0.0f;
        prev_timestamp_us_ = raw.timestamp_us;
        if (out_shifts != nullptr) {
            *out_shifts = ShiftEvents{};
        }
        return snap;
    }

    const float steer_norm = apply_symmetric_deadzone(raw.steer_raw, hw.steer_deadzone);
    const float half_range_deg = 0.5f * std::max(sanitize(hw.wheel_range_deg), 90.0f);
    const float steer_angle_deg = steer_norm * half_range_deg;

    if (has_prev_angle_ && raw.timestamp_us < prev_timestamp_us_) {
        // Non-monotonic timestamp jump: clear velocity and debounce history cleanly.
        has_prev_angle_ = false;
        filtered_steer_vel_deg_s_ = 0.0f;
        prev_down_pressed_ = false;
        prev_up_pressed_ = false;
        has_down_trigger_ = false;
        has_up_trigger_ = false;
        last_down_trigger_us_ = 0;
        last_up_trigger_us_ = 0;
    } else if (has_prev_angle_ && raw.timestamp_us > prev_timestamp_us_) {
        const float dt_s = static_cast<float>(raw.timestamp_us - prev_timestamp_us_) * 1e-6f;
        if (dt_s > 1e-6f && dt_s <= 0.25f) {
            const float raw_vel = (steer_angle_deg - prev_steer_angle_deg_) / dt_s;
            constexpr float kVelCutoffHz = 35.0f;
            constexpr float kTau = 1.0f / (2.0f * math::kPi * kVelCutoffHz);
            const float alpha = dt_s / (kTau + dt_s);
            filtered_steer_vel_deg_s_ += alpha * (raw_vel - filtered_steer_vel_deg_s_);
        } else {
            filtered_steer_vel_deg_s_ = 0.0f;
        }
    } else if (!has_prev_angle_) {
        filtered_steer_vel_deg_s_ = 0.0f;
    }

    has_prev_angle_ = true;
    prev_steer_angle_deg_ = steer_angle_deg;
    prev_timestamp_us_ = raw.timestamp_us;

    const float throttle_norm =
        apply_unipolar_range(raw.throttle_raw, hw.throttle_deadzone, hw.throttle_max_cutoff);
    const float brake_ranged =
        apply_unipolar_range(raw.brake_raw, hw.brake_deadzone, hw.brake_max_cutoff);
    float brake_norm = brake_ranged;
    const float bff = sanitize(hw.brake_force_factor);
    if (bff >= 0.5f) {
        // iRacing Brake Force Factor (gamma): 1.0 = linear, ~1.8 = progressive G923 rubber pedal.
        brake_norm = (brake_ranged <= 0.0f)
                         ? 0.0f
                         : math::clamp(std::pow(brake_ranged, math::clamp(bff, 0.5f, 4.0f)), 0.0f, 1.0f);
    } else if (hw.brake_rubber_curve.count >= 2U) {
        brake_norm = math::clamp(sanitize(hw.brake_rubber_curve.eval(brake_ranged)), 0.0f, 1.0f);
    }
    const float clutch_norm =
        apply_unipolar_range(raw.clutch_raw, hw.clutch_deadzone, hw.clutch_max_cutoff);

    const ShiftEvents shifts = process_paddles(raw.buttons_mask, raw.timestamp_us);
    if (out_shifts != nullptr) {
        *out_shifts = shifts;
    }

    snap.steer_angle_deg = steer_angle_deg;
    snap.steer_norm = steer_norm;
    snap.steer_vel_deg_s = filtered_steer_vel_deg_s_;
    snap.throttle_norm = throttle_norm;
    snap.brake_norm = brake_norm;
    snap.clutch_norm = clutch_norm;
    snap.pov = raw.pov;
    snap.buttons_mask = raw.buttons_mask;
    snap.h_shifter_gear = raw.h_shifter_gear;
    return snap;
}

} // namespace gta6sim::input
