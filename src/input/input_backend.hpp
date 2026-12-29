#pragma once

#include <cstdint>
#include <type_traits>

namespace gta6sim::input {

enum class PovDir : std::uint8_t {
    Center = 0,
    Up = 1,
    Right = 2,
    Down = 3,
    Left = 4,
};

struct WheelInputSnapshot {
    std::uint64_t timestamp_us = 0;
    std::uint64_t sequence = 0;
    bool connected = false;
    float steer_angle_deg = 0.0f;
    float steer_norm = 0.0f;       // [-1, 1]
    float steer_vel_deg_s = 0.0f;
    float throttle_norm = 0.0f;    // [0, 1]
    float brake_norm = 0.0f;       // [0, 1]
    float clutch_norm = 0.0f;      // [0, 1]
    PovDir pov = PovDir::Center;
    std::uint32_t buttons_mask = 0;
    std::int8_t h_shifter_gear = 0; // 0=neutral, 1..6, -1=reverse
};

static_assert(std::is_trivially_copyable_v<WheelInputSnapshot>,
              "WheelInputSnapshot must be trivially copyable for Seqlock transport");

struct FfbCommand {
    std::uint64_t sequence = 0;
    bool enabled = false;
    float constant_torque_norm = 0.0f; // [-1, 1]
    float damper_gain = 0.0f;          // [0, 1]
    float spring_gain = 0.0f;          // [0, 1]
    float spring_center_norm = 0.0f;   // [-1, 1]
    float road_rumble_norm = 0.0f;     // [0, 1]
    float soft_lock_stiffness = 0.0f;  // [0, 1]
    float soft_lock_range_deg = 450.0f;
};

static_assert(std::is_trivially_copyable_v<FfbCommand>,
              "FfbCommand must be trivially copyable for Seqlock transport");

class IWheelInputBackend {
public:
    virtual ~IWheelInputBackend() = default;

    virtual bool initialize() = 0;
    virtual void shutdown() = 0;
    [[nodiscard]] virtual bool is_connected() const noexcept = 0;
    /// Returns true if a new snapshot was read into `out`.
    /// Returning false indicates no new sample was available (e.g. transient Seqlock
    /// contention); callers should preserve their prior snapshot while checking is_connected().
    virtual bool poll_input(WheelInputSnapshot& out) noexcept = 0;
    virtual bool submit_ffb(const FfbCommand& cmd) noexcept = 0;
};

} // namespace gta6sim::input
