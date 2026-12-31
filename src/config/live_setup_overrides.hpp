#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <type_traits>

#include "config/car_config.hpp"

namespace gta6sim::config {

namespace detail {

[[nodiscard]] inline float sanitize_clamp(float v, float lo, float hi, float fallback) noexcept {
    if (!std::isfinite(v)) {
        return fallback;
    }
    return std::clamp(v, lo, hi);
}

} // namespace detail

/// Trivially-copyable POD for iRacing-style live in-car tuning (black box).
/// Cross-platform, Seqlock-safe, zero heap allocations.
struct LiveSetupOverrides {
    float brake_bias_delta = 0.0f;        // [-0.15, +0.15], added to car.brakes.bias_front, clamped [0.42, 0.80]
    std::int8_t abs_mode = -1;            // -1 = Car Default, 0 = OFF, 1 = ON
    std::int8_t tc_level = 0;             // 0 = OFF, 1..5 = progressive TC rear wheelspin slip caps
    float lsd_power_lock_delta = 0.0f;    // [-0.40, +0.40], added to car.drivetrain.lsd_power_lock, clamped [0.0, 1.0]
    float rear_grip_balance_delta = 0.0f; // [-0.12, +0.12], shifts rear/front balance for live ARB/oversteer feel
    float ffb_gain_scale = 1.00f;         // [0.40, 1.60], per-car FFB gain trim multiplier
    float ffb_center_gamma = 1.00f;       // [0.60, 1.25], 1.00 = linear; <1.0 boosts low center torque
    bool rpm_leds_enabled = true;         // Official Logitech DirectInput Escape RPM LEDs (G HUB safe)
    bool use_mph = true;
};

static_assert(std::is_trivially_copyable_v<LiveSetupOverrides>,
              "LiveSetupOverrides must be trivially copyable for Seqlock transport");

inline constexpr float kBrakeBiasDeltaMin = -0.15f;
inline constexpr float kBrakeBiasDeltaMax = 0.15f;
inline constexpr float kBrakeBiasFrontMin = 0.42f;
inline constexpr float kBrakeBiasFrontMax = 0.80f;

inline constexpr float kLsdPowerLockDeltaMin = -0.40f;
inline constexpr float kLsdPowerLockDeltaMax = 0.40f;

inline constexpr float kRearGripBalanceDeltaMin = -0.12f;
inline constexpr float kRearGripBalanceDeltaMax = 0.12f;

inline constexpr float kFfbCenterGammaMin = 0.60f;
inline constexpr float kFfbCenterGammaMax = 1.25f;

inline constexpr float kFfbGainScaleMin = 0.40f;
inline constexpr float kFfbGainScaleMax = 1.60f;

inline constexpr std::int8_t kTcLevelMin = 0;
inline constexpr std::int8_t kTcLevelMax = 5;

/// Resets per-car setup fields to neutral defaults while preserving global preferences.
inline void reset_per_car_setup(LiveSetupOverrides& ov) noexcept {
    ov.brake_bias_delta = 0.0f;
    ov.abs_mode = -1;
    ov.tc_level = 0;
    ov.lsd_power_lock_delta = 0.0f;
    ov.rear_grip_balance_delta = 0.0f;
    ov.ffb_gain_scale = 1.00f;
}

/// Sanitizes and clamps all fields of a LiveSetupOverrides struct in-place.
inline void clamp_live_setup(LiveSetupOverrides& ov) noexcept {
    ov.brake_bias_delta = detail::sanitize_clamp(
        ov.brake_bias_delta, kBrakeBiasDeltaMin, kBrakeBiasDeltaMax, 0.0f);
    if (ov.abs_mode < -1) {
        ov.abs_mode = -1;
    } else if (ov.abs_mode > 1) {
        ov.abs_mode = 1;
    }
    ov.tc_level = std::clamp(ov.tc_level, kTcLevelMin, kTcLevelMax);
    ov.lsd_power_lock_delta = detail::sanitize_clamp(
        ov.lsd_power_lock_delta, kLsdPowerLockDeltaMin, kLsdPowerLockDeltaMax, 0.0f);
    ov.rear_grip_balance_delta = detail::sanitize_clamp(
        ov.rear_grip_balance_delta, kRearGripBalanceDeltaMin, kRearGripBalanceDeltaMax, 0.0f);
    ov.ffb_gain_scale = detail::sanitize_clamp(
        ov.ffb_gain_scale, kFfbGainScaleMin, kFfbGainScaleMax, 1.00f);
    ov.ffb_center_gamma = detail::sanitize_clamp(
        ov.ffb_center_gamma, kFfbCenterGammaMin, kFfbCenterGammaMax, 0.85f);
}

/// Returns the rear longitudinal slip-ratio cap for traction control level 1..5,
/// or 0.0f when TC is OFF (tc_level <= 0).
[[nodiscard]] inline float tc_slip_threshold(std::int8_t tc_level) noexcept {
    switch (tc_level) {
    case 1:
        return 0.22f;
    case 2:
        return 0.17f;
    case 3:
        return 0.13f;
    case 4:
        return 0.10f;
    default:
        return (tc_level >= 5) ? 0.07f : 0.0f;
    }
}

/// Pure helper that applies live black-box setup overrides onto a base CarConfigPod.
[[nodiscard]] inline CarConfigPod apply_live_setup(const CarConfigPod& base,
                                                   const LiveSetupOverrides& ov) noexcept {
    CarConfigPod out = base;

    // 1. Brake bias front/rear shift.
    const float bias_delta = detail::sanitize_clamp(
        ov.brake_bias_delta, kBrakeBiasDeltaMin, kBrakeBiasDeltaMax, 0.0f);
    const float base_bias =
        std::isfinite(out.brakes.bias_front) ? out.brakes.bias_front : 0.62f;
    out.brakes.bias_front =
        std::clamp(base_bias + bias_delta, kBrakeBiasFrontMin, kBrakeBiasFrontMax);

    // 2. ABS mode override (-1 = keep car default, 0 = OFF, 1 = ON).
    if (ov.abs_mode == 0) {
        out.brakes.abs_enabled = false;
    } else if (ov.abs_mode == 1) {
        out.brakes.abs_enabled = true;
    }

    // 3. LSD power lock override.
    const float lsd_delta = detail::sanitize_clamp(
        ov.lsd_power_lock_delta, kLsdPowerLockDeltaMin, kLsdPowerLockDeltaMax, 0.0f);
    const float base_lsd =
        std::isfinite(out.drivetrain.lsd_power_lock) ? out.drivetrain.lsd_power_lock : 0.45f;
    out.drivetrain.lsd_power_lock = std::clamp(base_lsd + lsd_delta, 0.0f, 1.0f);

    // 4. Live rear/front grip balance (ARB + cornering stiffness balance shift).
    //    +delta => more rear stability / understeer bias; -delta => sharper rotation / oversteer.
    const float bal = detail::sanitize_clamp(
        ov.rear_grip_balance_delta, kRearGripBalanceDeltaMin, kRearGripBalanceDeltaMax, 0.0f);
    if (std::abs(bal) > 1e-6f) {
        if (std::isfinite(out.tires.cornering_stiffness_rear_n_rad)) {
            out.tires.cornering_stiffness_rear_n_rad = std::max(
                5000.0f, out.tires.cornering_stiffness_rear_n_rad * (1.0f + bal));
        }
        if (std::isfinite(out.tires.cornering_stiffness_front_n_rad)) {
            out.tires.cornering_stiffness_front_n_rad = std::max(
                5000.0f, out.tires.cornering_stiffness_front_n_rad * (1.0f - bal));
        }
        if (std::isfinite(out.suspension.arb_front_nm_rad)) {
            out.suspension.arb_front_nm_rad = std::max(
                500.0f, out.suspension.arb_front_nm_rad * (1.0f + 1.5f * bal));
        }
        if (std::isfinite(out.suspension.arb_rear_nm_rad)) {
            out.suspension.arb_rear_nm_rad = std::max(
                500.0f, out.suspension.arb_rear_nm_rad * (1.0f - 1.5f * bal));
        }
    }

    // 5. Per-car FFB gain trim multiplier.
    const float ffb_scale = detail::sanitize_clamp(
        ov.ffb_gain_scale, kFfbGainScaleMin, kFfbGainScaleMax, 1.00f);
    if (std::isfinite(out.ffb.gain)) {
        out.ffb.gain = std::clamp(out.ffb.gain * ffb_scale, 0.15f, 2.50f);
    }

    return out;
}

} // namespace gta6sim::config
