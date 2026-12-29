#include "runtime/sim_controller.hpp"

#include <algorithm>
#include <cmath>

namespace gta6sim::runtime {

SimController::SimController(adapter::IGameAdapter& adapter,
                             input::IWheelInputBackend& wheel,
                             const config::CarConfigPod& car_cfg,
                             const config::G920HardwareConfig& hw_cfg,
                             const SimControllerConfig& ctrl_cfg) noexcept
    : adapter_(adapter),
      wheel_(wheel),
      car_cfg_(&car_cfg),
      hw_cfg_(&hw_cfg),
      ctrl_cfg_(ctrl_cfg) {
    conditioner_.set_paddle_config(ctrl_cfg_.shift_down_button_mask,
                                   ctrl_cfg_.shift_up_button_mask,
                                   ctrl_cfg_.paddle_debounce_us);
    reset(0.0f, 1);
}

void SimController::set_config(const SimControllerConfig& ctrl_cfg) noexcept {
    ctrl_cfg_ = ctrl_cfg;
    conditioner_.set_paddle_config(ctrl_cfg_.shift_down_button_mask,
                                   ctrl_cfg_.shift_up_button_mask,
                                   ctrl_cfg_.paddle_debounce_us);
}

void SimController::reset(float initial_speed_mps, std::int8_t initial_gear) noexcept {
    solver_.reset(active_car_config(), initial_speed_mps, initial_gear);
    ffb_.reset();
    camera_.reset();
    conditioner_.reset();
    conditioner_.set_paddle_config(ctrl_cfg_.shift_down_button_mask,
                                   ctrl_cfg_.shift_up_button_mask,
                                   ctrl_cfg_.paddle_debounce_us);
    accumulator_s_ = 0.0f;
    last_step_ = sim::SolverStepResult{};
    last_wheel_ = input::WheelInputSnapshot{};
    last_ffb_cmd_ = input::FfbCommand{};
    last_ffb_diag_ = ffb::FfbDiagnostics{};
    last_camera_ = camera::CameraOutput{};
    last_hud_.clear();
}

std::uint32_t SimController::step_physics(float dt_s) noexcept {
    if (!std::isfinite(dt_s) || dt_s <= 0.0f) {
        return 0;
    }

    const config::CarConfigPod& car_cfg = active_car_config();
    const config::G920HardwareConfig& hw_cfg = *hw_cfg_;

    adapter::VehicleSnapshot snap{};
    const bool has_snap = adapter_.poll_snapshot(snap);

    input::WheelInputSnapshot wheel_snap = last_wheel_;
    input::WheelInputSnapshot fresh_wheel{};
    if (wheel_.poll_input(fresh_wheel)) {
        wheel_snap = fresh_wheel;
        last_wheel_ = wheel_snap;
    }
    if (!wheel_.is_connected()) {
        wheel_snap.connected = false;
        last_wheel_.connected = false;
        conditioner_.reset();
    }

    const bool driving_active =
        has_snap && snap.in_vehicle && snap.is_player_driving && wheel_snap.connected;
    const bool ffb_active = ctrl_cfg_.ffb_enabled && driving_active;

    constexpr float kMaxAccumDt = sim::kFixedDt * static_cast<float>(sim::kMaxSubsteps);
    accumulator_s_ = std::min(accumulator_s_ + dt_s, kMaxAccumDt);

    std::uint32_t substeps = 0;
    while (accumulator_s_ + 1e-6f >= sim::kFixedDt && substeps < sim::kMaxSubsteps) {
        accumulator_s_ = std::max(0.0f, accumulator_s_ - sim::kFixedDt);
        ++substeps;

        if (driving_active) {
            const input::ShiftEvents shifts =
                conditioner_.process_paddles(wheel_snap.buttons_mask, wheel_snap.timestamp_us);

            sim::DriverControlAux aux{};
            aux.transmission_mode = ctrl_cfg_.transmission_mode;
            aux.shift_up = shifts.shift_up;
            aux.shift_down = shifts.shift_down;
            const bool btn_hb = (ctrl_cfg_.handbrake_button_mask != 0U) &&
                                ((wheel_snap.buttons_mask & ctrl_cfg_.handbrake_button_mask) != 0U);
            aux.handbrake_norm = btn_hb ? 1.0f : snap.handbrake_in;

            last_step_ = solver_.step_fixed(car_cfg, snap, wheel_snap, ctrl_cfg_.physics_mode, aux);
        } else {
            last_step_.sat = sim::SatTelemetry{};
        }

        input::FfbCommand ffb_cmd{};
        if (ffb_.ingest_physics_sample(
                last_step_.sat, wheel_snap, car_cfg, hw_cfg, ffb_active, ffb_cmd, &last_ffb_diag_)) {
            last_ffb_cmd_ = ffb_cmd;
            (void)wheel_.submit_ffb(ffb_cmd);
        }
    }

    if (substeps > 0U && driving_active) {
        (void)adapter_.submit_physics(last_step_.physics_cmd);
        (void)adapter_.submit_drivetrain(last_step_.drivetrain_cmd);
    } else if (substeps == 0U && !ffb_active && last_ffb_cmd_.enabled) {
        input::FfbCommand ffb_cmd{};
        (void)ffb_.ingest_physics_sample(
            sim::SatTelemetry{}, wheel_snap, car_cfg, hw_cfg, false, ffb_cmd, &last_ffb_diag_);
        last_ffb_cmd_ = ffb_cmd;
        (void)wheel_.submit_ffb(ffb_cmd);
    }

    return substeps;
}

void SimController::step_frame(float dt_s) noexcept {
    const config::CarConfigPod& car_cfg = active_car_config();
    const config::G920HardwareConfig& hw_cfg = *hw_cfg_;

    adapter::VehicleSnapshot snap{};
    const bool has_snap = adapter_.poll_snapshot(snap);

    input::WheelInputSnapshot wheel_snap = last_wheel_;
    input::WheelInputSnapshot fresh_wheel{};
    if (wheel_.poll_input(fresh_wheel)) {
        wheel_snap = fresh_wheel;
        last_wheel_ = wheel_snap;
    }
    if (!wheel_.is_connected()) {
        wheel_snap.connected = false;
        last_wheel_.connected = false;
    }

    const bool driving_active =
        has_snap && snap.in_vehicle && snap.is_player_driving && wheel_snap.connected;
    const float rear_slip_rad =
        0.5f * (last_step_.telemetry.slip_angle_rad[2] + last_step_.telemetry.slip_angle_rad[3]);

    last_camera_ = camera_.step(ctrl_cfg_.camera, wheel_snap, snap.speed_mps, rear_slip_rad, dt_s);

    adapter::ControlOverride ctrl_ov{};
    ctrl_ov.enabled = driving_active;
    if (driving_active) {
        ctrl_ov.steer_norm = wheel_snap.steer_norm;
        ctrl_ov.throttle_norm = wheel_snap.throttle_norm;
        ctrl_ov.brake_norm = wheel_snap.brake_norm;
        const bool btn_hb = (ctrl_cfg_.handbrake_button_mask != 0U) &&
                            ((wheel_snap.buttons_mask & ctrl_cfg_.handbrake_button_mask) != 0U);
        ctrl_ov.handbrake_norm = btn_hb ? 1.0f : snap.handbrake_in;
        ctrl_ov.sync_cabin_wheel = snap.is_first_person;
        ctrl_ov.cabin_wheel_angle_rad = last_camera_.cabin_wheel_angle_rad;
        ctrl_ov.override_camera_look = snap.is_first_person;
        ctrl_ov.look_yaw_offset_rad = last_camera_.look_yaw_offset_rad;
        ctrl_ov.look_pitch_offset_rad = last_camera_.look_pitch_offset_rad;
    }
    (void)adapter_.submit_controls(ctrl_ov);

    hud::HudInput hud_in{};
    hud_in.telemetry = last_step_.telemetry;
    hud_in.ffb = last_ffb_diag_;
    hud_in.transmission_mode = ctrl_cfg_.transmission_mode;
    hud_in.wheel = wheel_snap;
    hud_in.physics_mode = ctrl_cfg_.physics_mode;
    hud_in.ffb_enabled = ctrl_cfg_.ffb_enabled && driving_active && wheel_snap.connected;
    hud_in.redline_rpm = car_cfg.drivetrain.redline_rpm;
    hud_in.max_rpm = car_cfg.drivetrain.max_rpm;
    hud_in.max_wheel_angle_deg =
        std::min(car_cfg.steering.max_wheel_angle_deg, hw_cfg.wheel_range_deg * 0.5f);

    hud_.build(ctrl_cfg_.hud, hud_in, last_hud_);
    adapter_.submit_hud(last_hud_);
}

} // namespace gta6sim::runtime
