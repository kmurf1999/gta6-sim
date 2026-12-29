#pragma once

#include <algorithm>
#include <cmath>

#include "math/vec3.hpp"
#include "sim_core/tire_model.hpp"

namespace gta6sim::sim::detail {

inline void compute_mu_effective(const config::TiresConfig& cfg,
                                 float fz_n,
                                 float fz_nominal_n,
                                 float surface_grip_scale,
                                 float& mu_peak_eff,
                                 float& mu_slide_eff) noexcept {
    const float fz_nom = std::max(fz_nominal_n, 100.0f);
    const float mu_scale = math::clamp(
        1.0f - cfg.load_sensitivity * (fz_n - fz_nom) / fz_nom, 0.55f, 1.35f);
    const float grip = std::max(surface_grip_scale, 0.05f);
    mu_peak_eff = std::max(cfg.mu_peak * mu_scale * grip, 0.05f);
    mu_slide_eff = std::max(cfg.mu_slide * mu_scale * grip, 0.04f);
}

inline void update_relaxation_ode(const config::TiresConfig& cfg,
                                  const TireInput& in,
                                  TireState& state) noexcept {
    const float vx_abs = std::abs(in.vx_mps);
    const float v_den = std::max(vx_abs, 2.0f);
    const float kappa_raw =
        math::clamp((in.omega_rad_s * in.radius_m - in.vx_mps) / v_den, -2.5f, 2.5f);
    const float alpha_raw = std::atan2(in.vy_mps, v_den);

    const float tau = std::clamp(cfg.relaxation_length_m / v_den, 1e-4f, 0.25f);
    const float dt = std::clamp(in.dt_s, 1e-5f, 0.05f);
    const float decay = std::exp(-dt / tau);

    state.alpha_lag_rad = alpha_raw + (state.alpha_lag_rad - alpha_raw) * decay;
    state.kappa_lag = kappa_raw + (state.kappa_lag - kappa_raw) * decay;
}

inline void decay_unloaded_state(const config::TiresConfig& cfg,
                                 float dt_s,
                                 TireState& state) noexcept {
    const float tau = std::clamp(cfg.relaxation_length_m / 2.0f, 1e-4f, 0.25f);
    const float dt = std::clamp(dt_s, 1e-5f, 0.05f);
    const float decay = std::exp(-dt / tau);
    state.alpha_lag_rad *= decay;
    state.kappa_lag *= decay;
}

inline void compute_effective_stiffnesses(const TireInput& in,
                                          float& cx_eff,
                                          float& cy_eff) noexcept {
    const float fz_nom = std::max(in.fz_nominal_n, 100.0f);
    const float load_ratio = std::clamp(in.fz_n / fz_nom, 0.05f, 3.0f);
    const float stiff_scale = std::pow(load_ratio, 0.7f);
    cx_eff = std::max(in.long_stiffness_n * stiff_scale, 100.0f);
    cy_eff = std::max(in.cornering_stiffness_n_rad * stiff_scale, 100.0f);
}

inline void apply_low_speed_blend(const TireInput& in,
                                  float mu_peak_eff,
                                  float fx_dyn,
                                  float fy_dyn,
                                  float mz_dyn,
                                  TireOutput& out) noexcept {
    const float v_hub = std::hypot(in.vx_mps, in.vy_mps);
    const float t = math::clamp((v_hub - 0.3f) / (2.5f - 0.3f), 0.0f, 1.0f);
    const float w_dyn = t * t * (3.0f - 2.0f * t);

    if (w_dyn >= 1.0f) {
        out.fx_long_n = fx_dyn;
        out.fy_lat_n = fy_dyn;
        out.mz_sat_nm = mz_dyn;
        return;
    }

    const float v_rel_x = in.omega_rad_s * in.radius_m - in.vx_mps;
    const float v_rel_y = -in.vy_mps;

    const float k_low_x = in.long_stiffness_n / 0.35f;
    const float k_low_y = in.cornering_stiffness_n_rad / 0.35f;

    const float m_corner = std::max(in.fz_n / 9.80665f, 5.0f);
    const float r = std::max(in.radius_m, 0.05f);
    const float iw = std::max(in.wheel_inertia_kgm2, 0.05f);
    const float m_eff_x = 1.0f / (1.0f / m_corner + (r * r) / iw);
    const float dt = std::clamp(in.dt_s, 1e-5f, 0.05f);

    float fx_low = 0.0f;
    if (in.brake_hold_torque_nm > 0.0f) {
        // Wheel is pinned by static caliper torque: chassis corner mass sets impulse bound,
        // further capped at static caliper holding capacity so wheel_omega remains pinned at 0.
        const float max_imp_pinned = 0.40f * (m_corner / dt) * std::abs(v_rel_x);
        const float f_brake_cap = in.brake_hold_torque_nm / std::max(r, 0.1f);
        const float cap_x = std::min(max_imp_pinned, f_brake_cap);
        fx_low = math::clamp(k_low_x * v_rel_x, -cap_x, cap_x);
    } else {
        // Free/spinning wheel: reduced wheel+corner mass caps explicit-Euler spin eigenvalue <= 0.40.
        const float max_imp_x = 0.40f * (m_eff_x / dt) * std::abs(v_rel_x);
        fx_low = math::clamp(k_low_x * v_rel_x, -max_imp_x, max_imp_x);
    }

    const float max_imp_y = 0.40f * (m_corner / dt) * std::abs(v_rel_y);
    float fy_low = math::clamp(k_low_y * v_rel_y, -max_imp_y, max_imp_y);

    const float f_cap = mu_peak_eff * in.fz_n;
    const float f_low_mag = std::hypot(fx_low, fy_low);
    if (f_low_mag > f_cap && f_low_mag > 1e-6f) {
        const float scale = f_cap / f_low_mag;
        fx_low *= scale;
        fy_low *= scale;
    }

    out.fx_long_n = math::lerp(fx_low, fx_dyn, w_dyn);
    out.fy_lat_n = math::lerp(fy_low, fy_dyn, w_dyn);
    out.mz_sat_nm = mz_dyn * w_dyn;
}

} // namespace gta6sim::sim::detail
