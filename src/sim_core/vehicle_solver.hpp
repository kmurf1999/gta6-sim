#pragma once

#include <array>
#include <cstdint>
#include <type_traits>

#include "adapter/game_adapter.hpp"
#include "config/car_config.hpp"
#include "input/input_backend.hpp"
#include "sim_core/drivetrain.hpp"
#include "sim_core/gearbox_fsm.hpp"
#include "sim_core/tire_model.hpp"

namespace gta6sim::sim {

inline constexpr float kPhysicsHz = 480.0f;
inline constexpr float kFixedDt = 1.0f / kPhysicsHz;
inline constexpr std::uint32_t kMaxSubsteps = 12;
inline constexpr float kGravity = 9.80665f;
inline constexpr float kAirDensity = 1.225f;

struct SatTelemetry {
    // Kingpin aligning torques around +Z (up): +Nm = CCW/LEFT aligning torque opposing +steer_norm RIGHT turn.
    float mz_left_nm = 0.0f;
    float mz_right_nm = 0.0f;
    // Sum of front kingpin aligning torques (mz_left_nm + mz_right_nm), same polarity as mz_*_nm.
    float rack_torque_nm = 0.0f;
    float front_friction_util = 0.0f;
    float front_slip_angle_peak_rad = 0.0f;
    float rear_friction_util = 0.0f;
    float rear_slip_angle_peak_rad = 0.0f;
    float speed_mps = 0.0f;
    float curb_jolt = 0.0f;
    float steered_omega_rad_s = 0.0f;
};

static_assert(std::is_trivially_copyable_v<SatTelemetry>,
              "SatTelemetry must be trivially copyable for Seqlock transport");

struct SolverTelemetry {
    std::array<float, 4> fz_n{};
    std::array<float, 4> fx_n{};
    std::array<float, 4> fy_n{};
    std::array<float, 4> mz_nm{};
    std::array<float, 4> slip_angle_rad{};
    std::array<float, 4> slip_ratio{};
    std::array<float, 4> wheel_omega_rad_s{};
    std::array<bool, 4> abs_active{};
    float lat_accel_mps2 = 0.0f;
    float long_accel_mps2 = 0.0f;
    float yaw_rate_rad_s = 0.0f;
    float speed_mps = 0.0f;
    std::int8_t gear = 1;
    float engine_rpm = 900.0f;
    bool overrev_rejected = false;
    bool ignition_cut = false;
    bool auto_blip = false;
};

struct DriverControlAux {
    TransmissionMode transmission_mode = TransmissionMode::Automatic;
    bool shift_up = false;
    bool shift_down = false;
    float handbrake_norm = 0.0f;
};

struct SolverStepResult {
    adapter::PhysicsCommand physics_cmd{};
    adapter::DrivetrainCommand drivetrain_cmd{};
    SatTelemetry sat{};
    SolverTelemetry telemetry{};
    std::uint32_t substeps_executed = 0;
};

class VehicleSolver {
public:
    void reset(const config::CarConfigPod& cfg,
               float initial_speed_mps = 0.0f,
               std::int8_t initial_gear = 1) noexcept;

    [[nodiscard]] SolverStepResult step(const config::CarConfigPod& cfg,
                                        const adapter::VehicleSnapshot& snap,
                                        const input::WheelInputSnapshot& input,
                                        float dt_s,
                                        adapter::PhysicsMode mode,
                                        const DriverControlAux& aux = {}) noexcept;

    [[nodiscard]] SolverStepResult step_fixed(const config::CarConfigPod& cfg,
                                              const adapter::VehicleSnapshot& snap,
                                              const input::WheelInputSnapshot& input,
                                              adapter::PhysicsMode mode,
                                              const DriverControlAux& aux = {}) noexcept;

    [[nodiscard]] const GearboxFsm& gearbox() const noexcept { return gearbox_; }
    [[nodiscard]] const Drivetrain& drivetrain() const noexcept { return drivetrain_; }
    [[nodiscard]] const SolverStepResult& last_result() const noexcept { return last_result_; }

private:
    BrushTireModel brush_model_{};
    PacejkaTireModel pacejka_model_{};
    std::array<TireState, 4> tire_states_{};
    GearboxFsm gearbox_{};
    Drivetrain drivetrain_{};
    std::array<float, 4> last_slip_ratio_{};
    float prev_lat_accel_mps2_ = 0.0f;
    std::array<float, 2> prev_front_comp_vel_{};
    float accumulator_s_ = 0.0f;
    SolverStepResult last_result_{};
};

} // namespace gta6sim::sim
