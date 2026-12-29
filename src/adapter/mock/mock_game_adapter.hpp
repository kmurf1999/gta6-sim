#pragma once

#include <array>
#include <cstdint>

#include "adapter/game_adapter.hpp"
#include "config/car_config.hpp"

namespace gta6sim::adapter {

enum class GroundKind : std::uint8_t {
    Flat = 0,
    Slope = 1,
    Kerb = 2,
};

struct GroundProfile {
    GroundKind kind = GroundKind::Flat;
    float pitch_rad = 0.0f;      // +pitch_rad = uphill along +Y (z = y * tan(pitch_rad))
    float kerb_y_start = 10.0f;  // World Y start of kerb
    float kerb_y_end = 13.0f;    // World Y end of kerb
    float kerb_height_m = 0.08f; // Kerb step height (m)
    float kerb_ramp_m = 0.60f;   // Tire-enveloping ramp length (m)
    float surface_grip_scale = 1.0f;

    [[nodiscard]] static GroundProfile flat(float grip = 1.0f) noexcept;
    [[nodiscard]] static GroundProfile slope_rad(float pitch_rad, float grip = 1.0f) noexcept;
    [[nodiscard]] static GroundProfile slope_grade(float grade_ratio, float grip = 1.0f) noexcept;
    [[nodiscard]] static GroundProfile kerb(float y_start,
                                            float y_end,
                                            float height_m,
                                            float ramp_m = 0.60f,
                                            float grip = 1.0f) noexcept;

    void sample(float x, float y, float& out_z, math::Vec3& out_normal) const noexcept;
};

class MockGameAdapter final : public IGameAdapter {
public:
    explicit MockGameAdapter(const config::CarConfigPod& cfg) noexcept;

    void set_config(const config::CarConfigPod& cfg) noexcept { cfg_ = cfg; }
    void set_ground(const GroundProfile& ground) noexcept { ground_ = ground; }

    void reset(const math::Vec3& initial_pos,
               const math::Quat& initial_rot,
               const math::Vec3& initial_vel_world,
               const GroundProfile& ground = {}) noexcept;

    void reset_on_ground(float initial_forward_speed_mps,
                         const GroundProfile& ground = {}) noexcept;

    void advance(float dt_s) noexcept;

    [[nodiscard]] const VehicleSnapshot& current_snapshot() const noexcept { return snapshot_; }
    [[nodiscard]] VehicleSnapshot& mutable_snapshot() noexcept { return snapshot_; }
    void set_first_person(bool first_person) noexcept { snapshot_.is_first_person = first_person; }
    [[nodiscard]] const PhysicsCommand& last_physics_command() const noexcept { return physics_cmd_; }
    [[nodiscard]] const DrivetrainCommand& last_drivetrain_command() const noexcept {
        return drivetrain_cmd_;
    }
    [[nodiscard]] const ControlOverride& last_control_override() const noexcept {
        return control_override_;
    }
    [[nodiscard]] const HandlingOverride& last_handling_override() const noexcept {
        return handling_override_;
    }
    [[nodiscard]] const HudDrawList& last_hud() const noexcept { return last_hud_; }

    // IGameAdapter
    [[nodiscard]] AdapterCaps capabilities() const noexcept override;
    bool poll_snapshot(VehicleSnapshot& out) noexcept override;
    bool submit_physics(const PhysicsCommand& cmd) noexcept override;
    bool submit_drivetrain(const DrivetrainCommand& cmd) noexcept override;
    bool submit_controls(const ControlOverride& cmd) noexcept override;
    bool apply_handling_override(const HandlingOverride& cmd) noexcept override;
    void submit_hud(const HudDrawList& list) noexcept override;
    void log(LogLevel level, const char* msg) noexcept override;

private:
    void refresh_contacts(float dt_s, bool update_comp_vel) noexcept;

    config::CarConfigPod cfg_{};
    GroundProfile ground_{};
    VehicleSnapshot snapshot_{};
    PhysicsCommand physics_cmd_{};
    DrivetrainCommand drivetrain_cmd_{};
    ControlOverride control_override_{};
    HandlingOverride handling_override_{};
    HudDrawList last_hud_{};

    std::array<float, 4> prev_comp_{};
    std::array<bool, 4> prev_grounded_{};
};

} // namespace gta6sim::adapter
