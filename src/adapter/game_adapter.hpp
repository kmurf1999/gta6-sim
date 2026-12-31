#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

#include "math/vec3.hpp"

namespace gta6sim::adapter {

inline constexpr std::size_t kMaxWheels = 8;

enum class AdapterCaps : std::uint32_t {
    None = 0U,
    TelemetryRead = 1U << 0,
    DrivetrainWrite = 1U << 1,
    ControlOverride = 1U << 2,
    HandlingWrite = 1U << 3,
    TireForceReplace = 1U << 4,
    CabinWheelSync = 1U << 5,
    CameraLook = 1U << 6,
    HudOverlay = 1U << 7,
    ExternalForceImpulse = 1U << 8,
};

[[nodiscard]] constexpr AdapterCaps operator|(AdapterCaps a, AdapterCaps b) noexcept {
    return static_cast<AdapterCaps>(
        static_cast<std::uint32_t>(a) | static_cast<std::uint32_t>(b));
}

[[nodiscard]] constexpr AdapterCaps operator&(AdapterCaps a, AdapterCaps b) noexcept {
    return static_cast<AdapterCaps>(
        static_cast<std::uint32_t>(a) & static_cast<std::uint32_t>(b));
}

[[nodiscard]] constexpr AdapterCaps operator^(AdapterCaps a, AdapterCaps b) noexcept {
    return static_cast<AdapterCaps>(
        static_cast<std::uint32_t>(a) ^ static_cast<std::uint32_t>(b));
}

[[nodiscard]] constexpr AdapterCaps operator~(AdapterCaps a) noexcept {
    return static_cast<AdapterCaps>(~static_cast<std::uint32_t>(a));
}

constexpr AdapterCaps& operator|=(AdapterCaps& a, AdapterCaps b) noexcept {
    a = a | b;
    return a;
}

constexpr AdapterCaps& operator&=(AdapterCaps& a, AdapterCaps b) noexcept {
    a = a & b;
    return a;
}

[[nodiscard]] constexpr bool has_cap(AdapterCaps caps, AdapterCaps flag) noexcept {
    return (static_cast<std::uint32_t>(caps) & static_cast<std::uint32_t>(flag)) != 0U;
}

struct WheelContactSnapshot {
    bool grounded = false;
    // Absolute suspension compression from uncompressed droop (m), so at static ride height compression == static_comp.
    float compression = 0.0f;
    float compression_vel = 0.0f;
    float load_n = 0.0f;
    float slip_ratio = 0.0f;
    float slip_angle_rad = 0.0f;
    float angular_vel_rad_s = 0.0f;
    float radius_m = 0.0f; // Live CWheel radius (m) when available; 0 = fall back to car config
    float steer_angle_rad = 0.0f;
    math::Vec3 contact_point{};
    math::Vec3 contact_normal{0.0f, 0.0f, 1.0f};
    std::uint32_t surface_material_id = 0;
    float surface_grip_scale = 1.0f;
};

struct VehicleSnapshot {
    std::uint64_t tick_id = 0;
    double sim_time_s = 0.0;
    std::uint32_t vehicle_entity_id = 0;
    std::uint32_t model_hash = 0;
    bool in_vehicle = false;
    bool is_player_driving = false;
    bool is_first_person = false;

    math::Vec3 world_pos{};
    math::Quat world_rot = math::Quat::identity();
    math::Vec3 linear_vel_world{};
    math::Vec3 angular_vel_local{};
    math::Vec3 linear_accel_local{};

    float speed_mps = 0.0f;
    float engine_rpm = 0.0f;
    float engine_redline_rpm = 0.0f;
    std::int32_t current_gear = 0;

    float throttle_in = 0.0f;
    float brake_in = 0.0f;
    float clutch_in = 0.0f;
    float handbrake_in = 0.0f;
    float steer_in = 0.0f;

    float abs_active = 0.0f;
    float tcs_active = 0.0f;
    float impact_jolt = 0.0f; // [-1, +1] frame-rate-independent kerb + crash directional shock

    // Optional live physics-substep tire telemetry populated in Mode 3 (TireForceReplace).
    bool has_live_tire_sat = false;
    float live_mz_left_nm = 0.0f;
    float live_mz_right_nm = 0.0f;
    float live_front_util = 0.0f;
    float live_rear_util = 0.0f;
    float live_front_slip_rad = 0.0f;
    float live_rear_slip_rad = 0.0f;

    std::uint8_t wheel_count = 0;
    std::array<WheelContactSnapshot, kMaxWheels> wheels{};
};

static_assert(std::is_trivially_copyable_v<VehicleSnapshot>,
              "VehicleSnapshot must be trivially copyable");

enum class PhysicsMode : std::uint8_t {
    ShadowTelemetry = 0,
    HandlingPlusAugment = 1,
    TireForceReplace = 2,
};

struct PhysicsCommand {
    PhysicsMode mode = PhysicsMode::ShadowTelemetry;
    // World-space net external force (N); when emitted by VehicleSolver in TireForceReplace mode,
    // already aggregates sum(wheel_force_local) + aero.
    math::Vec3 external_force_world{};
    math::Vec3 external_torque_local{};
    std::array<math::Vec3, kMaxWheels> wheel_force_local{};
    std::array<float, kMaxWheels> wheel_drive_torque_nm{};
    std::array<float, kMaxWheels> wheel_brake_torque_nm{};
    bool suppress_native_tire_forces = false;
};

struct DrivetrainCommand {
    bool override_rpm = false;
    float target_rpm = 0.0f;
    bool override_gear = false;
    std::int32_t target_gear = 0;
    float engine_torque_nm = 0.0f;
    float clutch_engagement = 1.0f;
    float effective_gear_ratio = 0.0f; // |gear_ratio| * final_drive for lockstep native dash sync
    float max_rpm = 0.0f;              // car max_rpm for lockstep native dash sync
    bool ignition_cut = false;
    bool auto_blip = false;
};

struct ControlOverride {
    bool enabled = false;
    float steer_norm = 0.0f;
    float throttle_norm = 0.0f;
    float brake_norm = 0.0f;
    float handbrake_norm = 0.0f;
    bool sync_cabin_wheel = false;
    float cabin_wheel_angle_rad = 0.0f;
    bool override_camera_look = false;
    float look_yaw_offset_rad = 0.0f;
    float look_pitch_offset_rad = 0.0f;
};

struct HandlingOverride {
    bool enabled = false;
    std::uint32_t model_hash = 0;
    float mass_kg = 0.0f;
    float drag_coeff = 0.0f;
    float grip_scale = 1.0f;
    float brake_force_scale = 1.0f;
    float suspension_stiffness_scale = 1.0f;
    float steer_lock_deg = 0.0f;
};

enum class LogLevel : std::uint8_t {
    Trace = 0,
    Debug = 1,
    Info = 2,
    Warn = 3,
    Error = 4,
};

enum class HudCmdKind : std::uint8_t {
    Rect = 0,
    Line = 1,
    Text = 2,
    Arc = 3,
};

struct HudCmd {
    HudCmdKind kind = HudCmdKind::Rect;
    float x = 0.0f;
    float y = 0.0f;
    float w_or_x2 = 0.0f;
    float h_or_y2 = 0.0f;
    float param1 = 0.0f;
    float param2 = 0.0f;
    std::uint32_t color_rgba = 0xFFFFFFFFU;
    char text[64]{};

    static HudCmd make_text(float px, float py, std::uint32_t rgba, const char* msg,
                              float scale = 1.0f) noexcept {
        HudCmd cmd{};
        cmd.kind = HudCmdKind::Text;
        cmd.x = px;
        cmd.y = py;
        cmd.param1 = scale;
        cmd.color_rgba = rgba;
        if (msg != nullptr) {
            std::size_t i = 0;
            while (i + 1 < sizeof(cmd.text) && msg[i] != '\0') {
                cmd.text[i] = msg[i];
                ++i;
            }
            cmd.text[i] = '\0';
        }
        return cmd;
    }
};

struct HudDrawList {
    static constexpr std::size_t kMaxCommands = 128;
    std::array<HudCmd, kMaxCommands> cmds{};
    std::uint16_t count = 0;

    void clear() noexcept { count = 0; }

    bool push(const HudCmd& cmd) noexcept {
        if (count >= kMaxCommands) {
            return false;
        }
        cmds[count++] = cmd;
        return true;
    }
};

static_assert(std::is_trivially_copyable_v<HudDrawList>,
              "HudDrawList must be trivially copyable for FrameGen-safe handoff");

class IGameAdapter {
public:
    virtual ~IGameAdapter() = default;

    [[nodiscard]] virtual AdapterCaps capabilities() const noexcept = 0;
    virtual bool poll_snapshot(VehicleSnapshot& out) noexcept = 0;
    virtual bool submit_physics(const PhysicsCommand& cmd) noexcept = 0;
    virtual bool submit_drivetrain(const DrivetrainCommand& cmd) noexcept = 0;
    virtual bool submit_controls(const ControlOverride& cmd) noexcept = 0;
    virtual bool apply_handling_override(const HandlingOverride& cmd) noexcept = 0;
    virtual void submit_hud(const HudDrawList& list) noexcept = 0;
    virtual void log(LogLevel level, const char* msg) noexcept = 0;
};

} // namespace gta6sim::adapter
