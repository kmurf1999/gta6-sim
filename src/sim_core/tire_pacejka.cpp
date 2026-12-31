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

    auto eval_1d_mag = [&](float s) noexcept -> float {
        if (s <= 1e-6f) {
            return 0.0f;
        }
        const float phi = s - e_shape * (s - std::atan(s));
        const float arg = c_shape * std::atan(phi);
        constexpr float kHalfPi = 0.5f * math::kPi;
        if (arg <= kHalfPi) {
            return f_peak * std::sin(arg);
        }
        // Realistic post-peak washout rolloff: reaches f_slide cleanly by ~15-18 deg slip angle
        // (punishing abrupt wheel-yanking with genuine front washout) and gently decays to 0.88*f_slide
        // under extreme >22 deg plowing scrub.
        const float span = std::max(0.32f * (c_shape - 1.0f) * kHalfPi, 0.12f);
        const float excess = arg - kHalfPi;
        const float u = std::clamp(excess / span, 0.0f, 1.0f);
        const float smooth = u * u * (3.0f - 2.0f * u);
        const float base_drop = math::lerp(f_peak, std::min(f_peak, f_slide), smooth);
        if (excess <= span) {
            return base_drop;
        }
        const float deep_u = std::clamp((excess - span) / std::max(span, 0.12f), 0.0f, 1.0f);
        return math::lerp(base_drop, std::min(f_peak, f_slide) * 0.88f, deep_u);
    };

    const float abs_kappa = std::abs(kappa);
    const float abs_tan_a = std::abs(tan_alpha);
    const float sx = b_x * abs_kappa;
    const float sy = b_y * abs_tan_a;

    // Pure longitudinal and lateral Pacejka magnitudes.
    const float fx0 = eval_1d_mag(sx);
    const float fy0 = eval_1d_mag(sy);

    // Pacejka MF 6.1 cosine hill weighting for progressive, catchable combined-slip oversteer:
    // preserves realistic ~34% residual lateral grip during heavy wheelspin instead of collapsing
    // to ~2% black ice like an unweighted isotropic (b_x*kappa, b_y*tan_alpha) ratio.
    const float g_yk = std::max(0.34f, std::cos(1.05f * std::atan(5.0f * abs_kappa)));
    const float g_xa = std::max(0.34f, std::cos(1.05f * std::atan(5.5f * abs_tan_a)));

    float fx_dyn = ((kappa >= 0.0f) ? 1.0f : -1.0f) * fx0 * g_xa;
    float fy_dyn = ((tan_alpha >= 0.0f) ? -1.0f : 1.0f) * fy0 * g_yk;

    // Enforce exact combined-slip friction circle cap smoothly between f_peak and f_slide.
    const float s_mag = std::hypot(sx, sy);
    float arg_norm = 0.0f;
    if (s_mag > 1e-6f) {
        const float phi_c = s_mag - e_shape * (s_mag - std::atan(s_mag));
        const float arg_c = c_shape * std::atan(phi_c);
        constexpr float kHalfPi = 0.5f * math::kPi;
        arg_norm = std::clamp(arg_c / kHalfPi, 0.0f, 1.0f);
        const float f_cap = (arg_c <= kHalfPi) ? f_peak : eval_1d_mag(s_mag);
        const float f_comb = std::hypot(fx_dyn, fy_dyn);
        if (f_comb > f_cap && f_comb > 1e-6f) {
            const float sc = f_cap / f_comb;
            fx_dyn *= sc;
            fy_dyn *= sc;
        }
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
