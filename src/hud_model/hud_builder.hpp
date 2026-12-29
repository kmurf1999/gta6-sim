#pragma once

#include "adapter/game_adapter.hpp"
#include "ffb_core/ffb_processor.hpp"
#include "input/input_backend.hpp"
#include "sim_core/gearbox_fsm.hpp"
#include "sim_core/vehicle_solver.hpp"

namespace gta6sim::hud {

struct HudConfig {
    float anchor_x = 0.78f;
    float anchor_y = 0.72f;
    float scale = 1.0f;
    bool use_mph = false;
    bool show_dev_strip = false;
    float sdr_alpha = 0.88f;
};

struct HudInput {
    sim::SolverTelemetry telemetry{};
    ffb::FfbDiagnostics ffb{};
    sim::TransmissionMode transmission_mode = sim::TransmissionMode::Automatic;
    input::WheelInputSnapshot wheel{};
    adapter::PhysicsMode physics_mode = adapter::PhysicsMode::ShadowTelemetry;
    bool ffb_enabled = false;
    float redline_rpm = 7500.0f;
    float max_rpm = 7800.0f;
    float max_wheel_angle_deg = 450.0f;
};

class HudBuilder {
public:
    static void build(const HudConfig& cfg,
                      const HudInput& in,
                      adapter::HudDrawList& out) noexcept;
};

} // namespace gta6sim::hud
