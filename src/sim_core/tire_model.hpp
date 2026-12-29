#pragma once

#include "config/car_config.hpp"

namespace gta6sim::sim {

struct TireInput {
    float vx_mps = 0.0f;                   // Hub forward velocity in wheel frame (+Y_wheel)
    float vy_mps = 0.0f;                   // Hub lateral velocity in wheel frame (+X_wheel = right)
    float omega_rad_s = 0.0f;              // Wheel spin angular velocity (+ = forward roll)
    float fz_n = 0.0f;                     // Normal load (N), >= 0
    float radius_m = 0.33f;                // Loaded tire radius (m)
    float fz_nominal_n = 3500.0f;          // Nominal static load for load sensitivity (N)
    float cornering_stiffness_n_rad = 95000.0f;
    float long_stiffness_n = 120000.0f;
    float surface_grip_scale = 1.0f;
    float wheel_inertia_kgm2 = 1.2f;       // Wheel spin inertia (kg*m^2)
    float brake_hold_torque_nm = 0.0f;     // Net static caliper torque available to pin wheel at ~0 rad/s
    float dt_s = 1.0f / 480.0f;
};

struct TireState {
    float alpha_lag_rad = 0.0f;
    float kappa_lag = 0.0f;
};

struct TireOutput {
    float fx_long_n = 0.0f;
    float fy_lat_n = 0.0f;
    // Self-aligning torque around +Z (up): +Nm = CCW/LEFT aligning torque opposing +steer_norm RIGHT turn.
    float mz_sat_nm = 0.0f;
    float slip_ratio = 0.0f;
    float slip_angle_rad = 0.0f;
    float friction_util = 0.0f;
    float mu_effective = 0.0f;
};

class ITireModel {
public:
    virtual ~ITireModel() = default;

    [[nodiscard]] virtual TireOutput evaluate(const config::TiresConfig& tire_cfg,
                                              const config::SteeringConfig& steer_cfg,
                                              const TireInput& in,
                                              TireState& state) const noexcept = 0;
};

class BrushTireModel final : public ITireModel {
public:
    [[nodiscard]] TireOutput evaluate(const config::TiresConfig& tire_cfg,
                                      const config::SteeringConfig& steer_cfg,
                                      const TireInput& in,
                                      TireState& state) const noexcept override;
};

class PacejkaTireModel final : public ITireModel {
public:
    [[nodiscard]] TireOutput evaluate(const config::TiresConfig& tire_cfg,
                                      const config::SteeringConfig& steer_cfg,
                                      const TireInput& in,
                                      TireState& state) const noexcept override;
};

} // namespace gta6sim::sim
