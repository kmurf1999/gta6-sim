#pragma once

#include <cstdint>
#include <type_traits>

#include "config/car_config.hpp"
#include "input/input_backend.hpp"
#include "math/butterworth_lpf.hpp"
#include "sim_core/vehicle_solver.hpp"

namespace gta6sim::ffb {

inline constexpr float kFfbHz = 160.0f;
inline constexpr std::uint32_t kDecimationRatio = 3U;
inline constexpr float kRefColumnTorqueNm = 18.0f;
inline constexpr float kSoftLockMarginDeg = 12.0f;

struct FfbDiagnostics {
    float raw_norm = 0.0f;
    float filtered_norm = 0.0f;
    float post_knee_norm = 0.0f;
    float final_torque_norm = 0.0f;
    float soft_lock_torque_norm = 0.0f;
    float clip_ratio_ema = 0.0f;
    bool is_clipping = false;
    bool soft_lock_active = false;
    std::uint64_t ffb_tick_count = 0;
};

static_assert(std::is_trivially_copyable_v<FfbDiagnostics>,
              "FfbDiagnostics must be trivially copyable");

class FfbProcessor {
public:
    void reset() noexcept;

    /**
     * Sets gear-drive center linearization gamma (clamped to [0.55, 1.40], default 1.0).
     * Values < 1.0 gently boost subtle off-center torques while keeping 0.0 -> 0.0 and 1.0 -> 1.0.
     */
    void set_center_gamma(float gamma) noexcept;
    [[nodiscard]] float center_gamma() const noexcept { return center_gamma_; }

    /**
     * Accumulates 480 Hz SatTelemetry samples (3:1 decimation -> 160 Hz).
     * Returns false on samples 1 & 2, returns true and populates out_cmd on sample 3.
     */
    bool ingest_physics_sample(const sim::SatTelemetry& sat,
                               const input::WheelInputSnapshot& wheel,
                               const config::CarConfigPod& cfg,
                               const config::G920HardwareConfig& hw,
                               bool active,
                               input::FfbCommand& out_cmd,
                               FfbDiagnostics* out_diag = nullptr) noexcept;

    /**
     * Evaluates one FFB conditioning tick at an arbitrary fixed sample rate (e.g., 160 Hz or 250 Hz).
     */
    [[nodiscard]] input::FfbCommand evaluate_at_rate(const sim::SatTelemetry& sat,
                                                     const input::WheelInputSnapshot& wheel,
                                                     const config::CarConfigPod& cfg,
                                                     const config::G920HardwareConfig& hw,
                                                     bool active,
                                                     float sample_rate_hz,
                                                     FfbDiagnostics* out_diag = nullptr) noexcept;

    /**
     * Evaluates one 160 Hz FFB conditioning tick directly from a decimated/averaged SatTelemetry.
     */
    [[nodiscard]] input::FfbCommand evaluate_160hz(const sim::SatTelemetry& sat,
                                                   const input::WheelInputSnapshot& wheel,
                                                   const config::CarConfigPod& cfg,
                                                   const config::G920HardwareConfig& hw,
                                                   bool active,
                                                   FfbDiagnostics* out_diag = nullptr) noexcept;

private:
    void reset_filter_and_decimator() noexcept;

    math::ButterworthLPF lpf_{};
    sim::SatTelemetry decim_sum_{};
    std::uint32_t decim_count_ = 0;
    float last_filtered_norm_ = 0.0f;
    float slew_state_ = 0.0f;
    float clip_ratio_ema_ = 0.0f;
    float center_gamma_ = 1.0f;
    std::uint64_t sequence_ = 0;
    std::uint64_t ffb_tick_count_ = 0;
};

} // namespace gta6sim::ffb
