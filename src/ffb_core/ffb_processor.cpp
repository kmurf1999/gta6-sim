#include "ffb_core/ffb_processor.hpp"

#include <algorithm>
#include <cmath>

#include "math/vec3.hpp"

namespace gta6sim::ffb {

namespace {

[[nodiscard]] inline float sanitize(float v) noexcept {
    return std::isfinite(v) ? v : 0.0f;
}

[[nodiscard]] inline float apply_soft_knee(float x, float knee) noexcept {
    const float abs_x = std::abs(x);
    if (abs_x <= knee) {
        return x;
    }
    const float headroom = std::max(1.0f - knee, 1e-4f);
    const float excess = (abs_x - knee) / headroom;
    const float mag = knee + headroom * std::tanh(excess);
    return std::copysign(mag, x);
}

[[nodiscard]] inline float apply_smooth_min_force_boost(float u, float min_boost) noexcept {
    const float abs_u = std::abs(u);
    if (abs_u <= 1e-7f) {
        return 0.0f;
    }
    const float boost = math::clamp(min_boost, 0.0f, 0.35f);
    if (boost <= 0.0f) {
        return u;
    }
    // Smooth C1 ramp over [0, kRampWidth]: 0 -> 0 with slope 1 at center and C1 join
    // into boost + (1 - boost) * abs_u at kRampWidth, avoiding center buzz.
    constexpr float kRampWidth = 0.08f;
    const float t = math::clamp(abs_u / kRampWidth, 0.0f, 1.0f);
    const float smooth = t * t * (3.0f - 2.0f * t);
    const float mag = abs_u + boost * (1.0f - abs_u) * smooth;
    return std::copysign(math::clamp(mag, 0.0f, 1.0f), u);
}

} // namespace

void FfbProcessor::reset_filter_and_decimator() noexcept {
    lpf_.reset(0.0f);
    decim_sum_ = sim::SatTelemetry{};
    decim_count_ = 0;
    last_filtered_norm_ = 0.0f;
    slew_state_ = 0.0f;
    clip_ratio_ema_ = 0.0f;
}

void FfbProcessor::set_center_gamma(float gamma) noexcept {
    center_gamma_ = std::isfinite(gamma) ? math::clamp(gamma, 0.55f, 1.40f) : 1.0f;
}

void FfbProcessor::reset() noexcept {
    lpf_ = math::ButterworthLPF{};
    decim_sum_ = sim::SatTelemetry{};
    decim_count_ = 0;
    last_filtered_norm_ = 0.0f;
    slew_state_ = 0.0f;
    clip_ratio_ema_ = 0.0f;
    sequence_ = 0;
    ffb_tick_count_ = 0;
}

bool FfbProcessor::ingest_physics_sample(const sim::SatTelemetry& sat,
                                         const input::WheelInputSnapshot& wheel,
                                         const config::CarConfigPod& cfg,
                                         const config::G920HardwareConfig& hw,
                                         bool active,
                                         input::FfbCommand& out_cmd,
                                         FfbDiagnostics* out_diag) noexcept {
    if (!active || !wheel.connected) {
        reset_filter_and_decimator();
        out_cmd = evaluate_160hz(sat, wheel, cfg, hw, false, out_diag);
        return true;
    }

    decim_sum_.mz_left_nm += sanitize(sat.mz_left_nm);
    decim_sum_.mz_right_nm += sanitize(sat.mz_right_nm);
    decim_sum_.rack_torque_nm += sanitize(sat.rack_torque_nm);
    decim_sum_.front_friction_util += sanitize(sat.front_friction_util);
    decim_sum_.front_slip_angle_peak_rad += sanitize(sat.front_slip_angle_peak_rad);
    decim_sum_.speed_mps += sanitize(sat.speed_mps);
    decim_sum_.curb_jolt += sanitize(sat.curb_jolt);
    decim_sum_.steered_omega_rad_s += sanitize(sat.steered_omega_rad_s);

    ++decim_count_;
    if (decim_count_ < kDecimationRatio) {
        return false;
    }

    constexpr float kInvRatio = 1.0f / static_cast<float>(kDecimationRatio);
    sim::SatTelemetry avg{};
    avg.mz_left_nm = decim_sum_.mz_left_nm * kInvRatio;
    avg.mz_right_nm = decim_sum_.mz_right_nm * kInvRatio;
    avg.rack_torque_nm = decim_sum_.rack_torque_nm * kInvRatio;
    avg.front_friction_util = decim_sum_.front_friction_util * kInvRatio;
    avg.front_slip_angle_peak_rad = decim_sum_.front_slip_angle_peak_rad * kInvRatio;
    avg.speed_mps = decim_sum_.speed_mps * kInvRatio;
    avg.curb_jolt = decim_sum_.curb_jolt * kInvRatio;
    avg.steered_omega_rad_s = decim_sum_.steered_omega_rad_s * kInvRatio;

    decim_sum_ = sim::SatTelemetry{};
    decim_count_ = 0;

    out_cmd = evaluate_160hz(avg, wheel, cfg, hw, active, out_diag);
    return true;
}

input::FfbCommand FfbProcessor::evaluate_160hz(const sim::SatTelemetry& sat,
                                               const input::WheelInputSnapshot& wheel,
                                               const config::CarConfigPod& cfg,
                                               const config::G920HardwareConfig& hw,
                                               bool active,
                                               FfbDiagnostics* out_diag) noexcept {
    return evaluate_at_rate(sat, wheel, cfg, hw, active, kFfbHz, out_diag);
}

input::FfbCommand FfbProcessor::evaluate_at_rate(const sim::SatTelemetry& sat,
                                                 const input::WheelInputSnapshot& wheel,
                                                 const config::CarConfigPod& cfg,
                                                 const config::G920HardwareConfig& hw,
                                                 bool active,
                                                 float sample_rate_hz,
                                                 FfbDiagnostics* out_diag) noexcept {
    const float fs_hz =
        (std::isfinite(sample_rate_hz) && sample_rate_hz >= 20.0f && sample_rate_hz <= 2000.0f)
            ? sample_rate_hz
            : kFfbHz;

    // 1. Safety shutdown when disabled or wheel disconnected.
    if (!active || !wheel.connected) {
        reset_filter_and_decimator();
        input::FfbCommand zero_cmd{};
        zero_cmd.sequence = ++sequence_;
        zero_cmd.enabled = false;
        zero_cmd.constant_torque_norm = 0.0f;
        zero_cmd.damper_gain = 0.0f;
        zero_cmd.spring_gain = 0.0f;
        zero_cmd.spring_center_norm = 0.0f;
        zero_cmd.road_rumble_norm = 0.0f;
        zero_cmd.soft_lock_stiffness = 0.0f;
        zero_cmd.soft_lock_range_deg = 0.0f;

        if (out_diag != nullptr) {
            *out_diag = FfbDiagnostics{};
            out_diag->ffb_tick_count = ffb_tick_count_;
        }
        return zero_cmd;
    }

    // 2. Sanitize incoming values.
    const float rack_torque_nm = sanitize(sat.rack_torque_nm);
    const float curb_jolt = sanitize(sat.curb_jolt);
    const float speed_mps = std::max(0.0f, sanitize(sat.speed_mps));
    const float steer_angle_deg = sanitize(wheel.steer_angle_deg);
    const float steer_vel_deg_s = sanitize(wheel.steer_vel_deg_s);

    // 3. Column torque polarity inversion:
    //    +rack_torque_nm = CCW/LEFT aligning torque opposing +steer_norm RIGHT turn.
    //    +constant_torque_norm pushes RIGHT/CW, so column torque must be negated.
    const float steer_ratio = std::max(sanitize(cfg.steering.steer_ratio), 1.0f);
    const float column_torque_nm = -rack_torque_nm / steer_ratio;
    const float gain = std::max(0.0f, sanitize(cfg.ffb.gain));
    const float master_gain = std::max(0.0f, sanitize(hw.ffb_master_gain));
    const float raw_norm = (column_torque_nm / kRefColumnTorqueNm) * gain * master_gain;

    // 4. Lazy 2nd-order Butterworth LPF reconfiguration at fs_hz (state-preserving on hot-reload).
    const float cfg_cutoff = sanitize(cfg.ffb.lpf_cutoff_hz);
    const float hw_cutoff = sanitize(hw.ffb_lpf_cutoff_hz);
    const float min_cutoff = (cfg_cutoff > 0.0f && hw_cutoff > 0.0f)
                                 ? std::min(cfg_cutoff, hw_cutoff)
                                 : std::max(cfg_cutoff, hw_cutoff);
    const float max_cutoff = std::min(95.0f, 0.425f * fs_hz);
    const float effective_cutoff = math::clamp(min_cutoff, 8.0f, std::max(8.0f, max_cutoff));
    if (!lpf_.is_configured()) {
        (void)lpf_.configure(effective_cutoff, fs_hz);
    } else if (std::abs(effective_cutoff - lpf_.cutoff_hz()) > 0.1f ||
               std::abs(fs_hz - lpf_.sample_rate_hz()) > 0.1f) {
        (void)lpf_.reconfigure_preserve_state(effective_cutoff, fs_hz, last_filtered_norm_);
    }
    const float filtered_norm = lpf_.process(raw_norm);
    last_filtered_norm_ = filtered_norm;

    // 5. Slew-rate limiter (prevents sudden gear-chatter spikes).
    const float cfg_slew = sanitize(cfg.ffb.slew_rate_per_s);
    const float hw_slew = sanitize(hw.ffb_slew_rate_per_s);
    const float min_slew = (cfg_slew > 0.0f && hw_slew > 0.0f)
                               ? std::min(cfg_slew, hw_slew)
                               : std::max(cfg_slew, hw_slew);
    const float max_step = std::max(min_slew, 1.0f) / fs_hz;
    const float delta = math::clamp(filtered_norm - slew_state_, -max_step, max_step);
    const float slew_out = slew_state_ + delta;
    slew_state_ = slew_out;

    // 6. Soft-knee saturation & clip detection.
    const float knee = math::clamp(sanitize(cfg.ffb.soft_knee_start), 0.3f, 0.98f);
    const float post_knee = apply_soft_knee(slew_out, knee);
    const bool is_clipping = (std::abs(slew_out) >= 0.95f);
    const float clip_ema_alpha =
        (fs_hz == kFfbHz) ? 0.05f : math::clamp(0.05f * (kFfbHz / fs_hz), 0.005f, 0.2f);
    clip_ratio_ema_ += clip_ema_alpha * ((is_clipping ? 1.0f : 0.0f) - clip_ratio_ema_);

    // 7. Center linearization gamma (G923 gear-drive deadzone feel) + LUT / min-force compensation.
    float shaped_norm = post_knee;
    if (std::abs(center_gamma_ - 1.0f) > 1e-3f) {
        const float abs_v = math::clamp(std::abs(shaped_norm), 0.0f, 1.0f);
        shaped_norm = (abs_v <= 1e-7f)
                          ? 0.0f
                          : std::copysign(std::pow(abs_v, center_gamma_), shaped_norm);
    }

    float comp_norm = 0.0f;
    if (hw.enable_wheelcheck_lut && hw.wheelcheck_lut.count >= 2U) {
        const float abs_u = math::clamp(std::abs(shaped_norm), 0.0f, 1.0f);
        const float lut_out = math::clamp(sanitize(hw.wheelcheck_lut.eval(abs_u)), 0.0f, 1.0f);
        comp_norm = (abs_u <= 1e-7f) ? 0.0f : std::copysign(lut_out, shaped_norm);
    } else {
        const float min_force = math::clamp(sanitize(hw.ffb_min_force), 0.0f, 0.35f);
        comp_norm = apply_smooth_min_force_boost(shaped_norm, min_force);
    }

    // 8. Per-car / hardware lock-to-lock soft-lock wall (quadratic spring + inward velocity damping).
    const float hw_half_range = std::max(45.0f, sanitize(hw.wheel_range_deg) * 0.5f);
    const float hw_lock_half = (sanitize(hw.wheel_lock_deg) >= 180.0f)
                                   ? (0.5f * sanitize(hw.wheel_lock_deg))
                                   : sanitize(cfg.steering.max_wheel_angle_deg);
    const float car_lock = std::max(15.0f, hw_lock_half);
    const float lock_deg = std::min(car_lock, hw_half_range);
    const float margin_deg = std::min(kSoftLockMarginDeg, 0.5f * lock_deg);
    const float wall_start_deg = lock_deg - margin_deg;

    const float cfg_lock_stiff = math::clamp(sanitize(cfg.ffb.soft_lock_stiffness), 0.0f, 1.0f);
    const float hw_lock_stiff = math::clamp(sanitize(hw.ffb_soft_lock_stiffness), 0.0f, 1.0f);
    const float lock_stiffness = std::min(cfg_lock_stiff, hw_lock_stiff);

    float soft_lock_torque = 0.0f;
    bool soft_lock_active = false;
    const float abs_angle = std::abs(steer_angle_deg);
    if (abs_angle > wall_start_deg && lock_stiffness > 0.0f) {
        soft_lock_active = true;
        const float penetration = (abs_angle - wall_start_deg) / std::max(margin_deg, 1.0f);
        const float sign_angle = (steer_angle_deg >= 0.0f) ? 1.0f : -1.0f;
        const float spring = lock_stiffness * penetration * penetration;
        const float into_wall_vel = std::max(0.0f, sign_angle * steer_vel_deg_s);
        const float damp = lock_stiffness * 0.25f * std::min(into_wall_vel / 300.0f, 1.0f);
        soft_lock_torque = -sign_angle * math::clamp(spring + damp, 0.0f, 1.0f);
    }

    // 8b. Active 160 Hz steering-column velocity damping + iRacing-style runaway protection
    // (zero game-loop lag; prevents high-speed/coasting oscillation).
    const float hw_damp = math::clamp(sanitize(hw.ffb_damping), 0.0f, 1.0f);
    const float active_damp_torque =
        -hw_damp * 0.45f * math::clamp(steer_vel_deg_s / 240.0f, -1.0f, 1.0f);

    // Runaway protection: if wheel whips > 360 deg/s, fade out aligning torque so it can never self-excite.
    const float abs_vel = std::abs(steer_vel_deg_s);
    const float runaway_scale = 1.0f - math::clamp((abs_vel - 360.0f) / 360.0f, 0.0f, 1.0f);

    // 8c. Post-LPF tactile curb & crash kick (gentle gain + soft clamp so kerbs/crashes feel
    // punchy without high-speed road-seam chatter).
    const float tactile_scale = math::clamp(master_gain, 0.25f, 1.00f) * 0.30f;
    const float tactile_kick = math::clamp(curb_jolt, -1.0f, 1.0f) * tactile_scale;

    const float final_torque = math::clamp(
        comp_norm * runaway_scale + tactile_kick + active_damp_torque + soft_lock_torque,
        -1.0f,
        1.0f);

    // 9. Speed-scaled hardware damper gain (higher dry-scrub resistance < 2 m/s, settles > 5 m/s).
    const float base_damper = std::max(math::clamp(sanitize(cfg.ffb.damper_gain), 0.0f, 1.0f), hw_damp);
    const float dry_scrub_damper =
        math::clamp(std::max(base_damper * 2.5f, base_damper + 0.20f), 0.0f, 1.0f);
    const float speed_t = math::clamp((speed_mps - 2.0f) / 3.0f, 0.0f, 1.0f);
    const float damper_gain = math::lerp(dry_scrub_damper, base_damper, speed_t);

    ++ffb_tick_count_;

    input::FfbCommand cmd{};
    cmd.sequence = ++sequence_;
    cmd.enabled = true;
    cmd.constant_torque_norm = final_torque;
    cmd.damper_gain = damper_gain;
    cmd.spring_gain = 0.0f;
    cmd.spring_center_norm = 0.0f;
    cmd.road_rumble_norm = math::clamp(std::abs(curb_jolt), 0.0f, 1.0f);
    cmd.soft_lock_stiffness = lock_stiffness;
    cmd.soft_lock_range_deg = lock_deg;

    if (out_diag != nullptr) {
        out_diag->raw_norm = raw_norm;
        out_diag->filtered_norm = filtered_norm;
        out_diag->post_knee_norm = post_knee;
        out_diag->final_torque_norm = final_torque;
        out_diag->soft_lock_torque_norm = soft_lock_torque;
        out_diag->clip_ratio_ema = clip_ratio_ema_;
        out_diag->is_clipping = is_clipping;
        out_diag->soft_lock_active = soft_lock_active;
        out_diag->ffb_tick_count = ffb_tick_count_;
    }

    return cmd;
}

} // namespace gta6sim::ffb
