#pragma once

#include <cstdint>

#include "input/input_backend.hpp"

namespace gta6sim::camera {

struct CameraConfig {
    float glance_angle_deg = 75.0f;
    float rear_glance_deg = 170.0f;
    float glance_response_hz = 14.0f;
    bool glance_toggle_mode = false;
    // Velocity-tracking / drift look-ahead: biases FPV yaw toward the vehicle's
    // slide/velocity vector based on rear slip angle (muted while actively glancing).
    float slip_look_ahead_gain = 0.25f;
    float max_slip_look_ahead_deg = 15.0f;
    float cabin_wheel_max_deg = 450.0f;
    bool scale_cabin_wheel = false;
};

struct CameraOutput {
    float look_yaw_offset_rad = 0.0f;   // + = LEFT (CCW), - = RIGHT (CW)
    float look_pitch_offset_rad = 0.0f; // + = pitch up
    float cabin_wheel_angle_rad = 0.0f; // + = LEFT (CCW), - = RIGHT (CW)
    bool is_glancing = false;
};

class CameraController {
public:
    void reset() noexcept;

    [[nodiscard]] CameraOutput step(const CameraConfig& cfg,
                                    const input::WheelInputSnapshot& wheel,
                                    float speed_mps,
                                    float rear_slip_angle_rad,
                                    float dt_s) noexcept;

private:
    enum class GlanceState : std::uint8_t {
        None = 0,
        Left = 1,
        Right = 2,
        Rear = 3,
    };

    float yaw_offset_rad_ = 0.0f;
    float yaw_vel_rad_s_ = 0.0f;
    input::PovDir prev_pov_ = input::PovDir::Center;
    GlanceState toggle_state_ = GlanceState::None;
};

} // namespace gta6sim::camera
