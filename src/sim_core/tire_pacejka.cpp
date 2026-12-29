#include "sim_core/tire_model.hpp"

#include <algorithm>
#include <cmath>

#include "sim_core/tire_common.hpp"

namespace gta6sim::sim {

TireOutput PacejkaTireModel::evaluate(const config::TiresConfig& tire_cfg,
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

    const float f_peak = mu_peak_eff * in.fz_n;
    const float f_slide = mu_slide_eff * in.fz_n;

    const float c_shape = std::clamp(tire_cfg.pacejka_c, 1.0f, 2.2f);
    const float e_shape = std::clamp(tire_cfg.pacejka_e, -2.0f, 1.0f);
    // Match small-slip slope (B * C * D == C_eff) to BrushTireModel, using pacejka_b as fallback.
    const float denom = c_shape * f_peak;
    const float b_y = (denom > 1.0f && cy_eff > 100.0f)
                          ? std::max(cy_eff / denom, 0.5f)
                          : std::max(tire_cfg.pacejka_b, 1.0f);
    const float b_x = (denom > 1.0f && cx_eff > 100.0f)
                          ? std::max(cx_eff / denom, 0.5f)
                          : std::max(tire_cfg.pacejka_b, 1.0f);

    const float sx = b_x * kappa;
    const float sy = b_y * tan_alpha;
    const float s_mag = std::hypot(sx, sy);

    float fx_dyn = 0.0f;
    float fy_dyn = 0.0f;
    float arg_norm = 0.0f;

    if (s_mag > 1e-6f) {
        const float phi = s_mag - e_shape * (s_mag - std::atan(s_mag));
        const float arg = c_shape * std::atan(phi);
        constexpr float kHalfPi = 0.5f * math::kPi;
        arg_norm = std::clamp(arg / kHalfPi, 0.0f, 1.0f);

        float f_mag = 0.0f;
        if (arg <= kHalfPi) {
            f_mag = f_peak * std::sin(arg);
        } else {
            // Smooth C1 rolloff from f_peak down to f_slide (zero slope at arg == pi/2).
            const float span = std::max(0.6f * (c_shape - 1.0f) * kHalfPi, 0.15f);
            const float u = std::clamp((arg - kHalfPi) / span, 0.0f, 1.0f);
            const float smooth = u * u * (3.0f - 2.0f * u);
            f_mag = math::lerp(f_peak, std::min(f_peak, f_slide), smooth);
        }

        const float inv = f_mag / s_mag;
        fx_dyn = sx * inv;
        fy_dyn = -sy * inv;
    }

    // Pneumatic trail decays toward zero before peak Fy (arg_norm == 0.92).
    const float trail_phase = std::clamp(arg_norm / 0.92f, 0.0f, 1.0f);
    const float t_p = steer_cfg.pneumatic_trail_m * std::max(0.0f, std::cos(0.5f * math::kPi * trail_phase));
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
