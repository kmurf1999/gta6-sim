#include "sim_core/tire_model.hpp"

#include <algorithm>
#include <cmath>

#include "sim_core/tire_common.hpp"

namespace gta6sim::sim {

TireOutput BrushTireModel::evaluate(const config::TiresConfig& tire_cfg,
                                    const config::SteeringConfig& steer_cfg,
                                    const TireInput& in,
                                    TireState& state) const noexcept {
    TireOutput out{};
    if (!std::isfinite(in.fz_n) || !std::isfinite(in.vx_mps) || !std::isfinite(in.vy_mps) ||
        !std::isfinite(in.omega_rad_s) || !std::isfinite(in.dt_s) || !std::isfinite(in.radius_m)) {
        state = TireState{};
        return out;
    }
    if (in.fz_n <= 1.0f) {
        detail::decay_unloaded_state(tire_cfg, in.dt_s, state);
        return out;
    }

    detail::update_relaxation_ode(tire_cfg, in, state);

    float mu_peak_eff = 0.0f;
    float mu_slide_eff = 0.0f;
    detail::compute_mu_effective(
        tire_cfg, in.fz_n, in.fz_nominal_n, in.surface_grip_scale, mu_peak_eff, mu_slide_eff);

    float cx_eff = 0.0f;
    float cy_eff = 0.0f;
    detail::compute_effective_stiffnesses(in, cx_eff, cy_eff);

    const float alpha = math::clamp(state.alpha_lag_rad, -1.35f, 1.35f);
    const float kappa = state.kappa_lag;
    const float tan_alpha = std::tan(alpha);

    const float fx_lin = cx_eff * kappa;
    const float fy_lin = -cy_eff * tan_alpha;
    const float f_lin_mag = std::hypot(fx_lin, fy_lin);

    const float f_peak = mu_peak_eff * in.fz_n;
    const float f_slide = mu_slide_eff * in.fz_n;
    const float theta = f_lin_mag / std::max(3.0f * f_peak, 1e-3f);

    float f_mag = 0.0f;
    if (theta < 1.0f) {
        f_mag = f_lin_mag * (1.0f - theta + (1.0f / 3.0f) * theta * theta);
    } else {
        const float excess = theta - 1.0f;
        const float slide_blend = 1.0f - std::exp(-1.5f * excess);
        f_mag = math::lerp(f_peak, f_slide, slide_blend);
    }

    float fx_dyn = 0.0f;
    float fy_dyn = 0.0f;
    if (f_lin_mag > 1e-6f) {
        const float inv = f_mag / f_lin_mag;
        fx_dyn = fx_lin * inv;
        fy_dyn = fy_lin * inv;
    }

    // Analytic pneumatic trail shrinks monotonically to zero as theta -> 1,
    // causing SAT to peak and roll off before peak Fy.
    float t_p = 0.0f;
    if (theta < 1.0f) {
        const float one_minus = 1.0f - theta;
        const float num = one_minus * one_minus * one_minus;
        const float den = std::max(1.0f - theta + (1.0f / 3.0f) * theta * theta, 1e-4f);
        t_p = steer_cfg.pneumatic_trail_m * (num / den);
    }
    const float sign_vx = (in.vx_mps >= -0.05f) ? 1.0f : -1.0f;
    const float mz_dyn = (sign_vx * t_p + steer_cfg.mechanical_trail_m) * fy_dyn;

    detail::apply_low_speed_blend(in, mu_peak_eff, fx_dyn, fy_dyn, mz_dyn, out);

    out.slip_ratio = kappa;
    out.slip_angle_rad = state.alpha_lag_rad;
    out.mu_effective = mu_peak_eff;
    out.friction_util =
        (f_peak > 1e-3f) ? std::hypot(out.fx_long_n, out.fy_lat_n) / f_peak : 0.0f;
    return out;
}

} // namespace gta6sim::sim
