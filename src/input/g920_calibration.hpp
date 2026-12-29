#pragma once

#include <cstdint>

#include "config/car_config.hpp"
#include "input/input_backend.hpp"

namespace gta6sim::input {

struct RawWheelAxes {
    float steer_raw = 0.0f;    // [-1, 1] (+ right/CW, - left/CCW)
    float throttle_raw = 0.0f; // [0, 1]
    float brake_raw = 0.0f;    // [0, 1]
    float clutch_raw = 0.0f;   // [0, 1]
    PovDir pov = PovDir::Center;
    std::uint32_t buttons_mask = 0;
    std::int8_t h_shifter_gear = 0;
    std::uint64_t timestamp_us = 0;
    bool connected = false;
};

struct ShiftEvents {
    bool shift_up = false;
    bool shift_down = false;
};

class G920Conditioner {
public:
    static constexpr std::uint32_t kDefaultShiftDownMask = (1U << 3);
    static constexpr std::uint32_t kDefaultShiftUpMask = (1U << 4);
    static constexpr std::uint64_t kDefaultDebounceUs = 40000ULL;

    void reset() noexcept;

    void set_paddle_config(std::uint32_t shift_down_mask,
                           std::uint32_t shift_up_mask,
                           std::uint64_t debounce_us = kDefaultDebounceUs) noexcept;

    [[nodiscard]] ShiftEvents process_paddles(std::uint32_t buttons_mask,
                                              std::uint64_t timestamp_us) noexcept;

    [[nodiscard]] WheelInputSnapshot condition(const RawWheelAxes& raw,
                                               const config::G920HardwareConfig& hw,
                                               ShiftEvents* out_shifts = nullptr) noexcept;

private:
    std::uint32_t shift_down_mask_ = kDefaultShiftDownMask;
    std::uint32_t shift_up_mask_ = kDefaultShiftUpMask;
    std::uint64_t debounce_us_ = kDefaultDebounceUs;

    bool prev_down_pressed_ = false;
    bool prev_up_pressed_ = false;
    bool has_down_trigger_ = false;
    bool has_up_trigger_ = false;
    std::uint64_t last_down_trigger_us_ = 0;
    std::uint64_t last_up_trigger_us_ = 0;

    bool has_prev_angle_ = false;
    float prev_steer_angle_deg_ = 0.0f;
    float filtered_steer_vel_deg_s_ = 0.0f;
    std::uint64_t prev_timestamp_us_ = 0;
    std::uint64_t sequence_ = 0;
};

} // namespace gta6sim::input
