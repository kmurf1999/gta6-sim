#pragma once

#include <cstdint>

#include "adapter/game_adapter.hpp"
#include "camera_core/camera_controller.hpp"
#include "config/car_config.hpp"
#include "config/config_store.hpp"
#include "ffb_core/ffb_processor.hpp"
#include "hud_model/hud_builder.hpp"
#include "input/g920_calibration.hpp"
#include "input/input_backend.hpp"
#include "sim_core/vehicle_solver.hpp"

namespace gta6sim::runtime {

struct SimControllerConfig {
    adapter::PhysicsMode physics_mode = adapter::PhysicsMode::TireForceReplace;
    sim::TransmissionMode transmission_mode = sim::TransmissionMode::Sequential;
    camera::CameraConfig camera{};
    hud::HudConfig hud{};
    bool ffb_enabled = true;
    std::uint32_t handbrake_button_mask = 0;
    std::uint32_t shift_down_button_mask = input::G920Conditioner::kDefaultShiftDownMask;
    std::uint32_t shift_up_button_mask = input::G920Conditioner::kDefaultShiftUpMask;
    std::uint64_t paddle_debounce_us = input::G920Conditioner::kDefaultDebounceUs;
};

class SimController {
public:
    SimController(adapter::IGameAdapter& adapter,
                  input::IWheelInputBackend& wheel,
                  const config::CarConfigPod& car_cfg,
                  const config::G920HardwareConfig& hw_cfg,
                  const SimControllerConfig& ctrl_cfg = {}) noexcept;

    void attach_hot_reload(const config::HotReloadCarConfig* hot_reload) noexcept {
        hot_reload_ = hot_reload;
    }

    void set_car_config(const config::CarConfigPod& car_cfg) noexcept { car_cfg_ = &car_cfg; }
    void set_hardware_config(const config::G920HardwareConfig& hw_cfg) noexcept {
        hw_cfg_ = &hw_cfg;
    }
    void set_external_ffb_diagnostics(const ffb::FfbDiagnostics& diag, bool active) noexcept {
        ext_ffb_diag_ = diag;
        ext_ffb_active_ = active;
        use_ext_ffb_diag_ = true;
    }
    void set_hud_live_meta(float brake_bias_front,
                           std::int8_t tc_level,
                           const char* surface_label,
                           bool m3_abs_active = false) noexcept;
    void set_config(const SimControllerConfig& ctrl_cfg) noexcept;

    void reset(float initial_speed_mps = 0.0f, std::int8_t initial_gear = 1) noexcept;

    /**
     * Advances fixed 480 Hz physics substeps via accumulator, decimates SAT at 3:1 (160 Hz)
     * into FfbProcessor -> IWheelInputBackend, and submits Physics/Drivetrain commands to IGameAdapter.
     * Returns the number of 480 Hz substeps executed.
     */
    std::uint32_t step_physics(float dt_s) noexcept;

    /**
     * Advances per-frame camera/cabin wheel sync and FrameGen-safe 2D HUD submission.
     */
    void step_frame(float dt_s) noexcept;

    [[nodiscard]] const config::CarConfigPod& active_car_config() const noexcept {
        return (hot_reload_ != nullptr) ? hot_reload_->active() : *car_cfg_;
    }
    [[nodiscard]] const sim::SolverStepResult& last_step() const noexcept { return last_step_; }
    [[nodiscard]] const input::FfbCommand& last_ffb_command() const noexcept {
        return last_ffb_cmd_;
    }
    [[nodiscard]] const ffb::FfbDiagnostics& last_ffb_diagnostics() const noexcept {
        return last_ffb_diag_;
    }
    [[nodiscard]] const camera::CameraOutput& last_camera_output() const noexcept {
        return last_camera_;
    }
    [[nodiscard]] const adapter::HudDrawList& last_hud() const noexcept { return last_hud_; }
    [[nodiscard]] const input::WheelInputSnapshot& last_wheel_snapshot() const noexcept {
        return last_wheel_;
    }
    [[nodiscard]] const sim::VehicleSolver& solver() const noexcept { return solver_; }
    [[nodiscard]] const ffb::FfbProcessor& ffb() const noexcept { return ffb_; }
    [[nodiscard]] const camera::CameraController& camera() const noexcept { return camera_; }

private:
    adapter::IGameAdapter& adapter_;
    input::IWheelInputBackend& wheel_;
    const config::CarConfigPod* car_cfg_ = nullptr;
    const config::G920HardwareConfig* hw_cfg_ = nullptr;
    const config::HotReloadCarConfig* hot_reload_ = nullptr;
    SimControllerConfig ctrl_cfg_{};

    sim::VehicleSolver solver_{};
    ffb::FfbProcessor ffb_{};
    camera::CameraController camera_{};
    input::G920Conditioner conditioner_{};
    hud::HudBuilder hud_{};

    float accumulator_s_ = 0.0f;
    sim::SolverStepResult last_step_{};
    input::WheelInputSnapshot last_wheel_{};
    input::FfbCommand last_ffb_cmd_{};
    ffb::FfbDiagnostics last_ffb_diag_{};
    ffb::FfbDiagnostics ext_ffb_diag_{};
    bool ext_ffb_active_ = false;
    bool use_ext_ffb_diag_ = false;
    float hud_brake_bias_front_ = 0.60f;
    std::int8_t hud_tc_level_ = 0;
    const char* hud_surface_label_ = nullptr;
    bool hud_m3_abs_active_ = false;
    camera::CameraOutput last_camera_{};
    adapter::HudDrawList last_hud_{};
};

} // namespace gta6sim::runtime
