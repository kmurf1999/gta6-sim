#pragma once

#include <cmath>

namespace gta6sim::math {

/**
 * 2nd-order Butterworth biquad low-pass filter (Direct Form II Transposed).
 * Uses double-precision internal accumulators for stability at low fc/fs ratios.
 */
class ButterworthLPF {
public:
    ButterworthLPF() noexcept = default;

    /**
     * Configures filter coefficients.
     * Rejects non-finite frequencies, non-positive values, or cutoff >= 0.45 * fs,
     * leaving existing state/coefficients untouched and returning false.
     */
    bool configure(float cutoff_hz, float sample_rate_hz) noexcept {
        if (!compute_coefficients(cutoff_hz, sample_rate_hz)) {
            return false;
        }
        reset(0.0f);
        return true;
    }

    /**
     * Reconfigures filter cutoff without zeroing the filter output: seeds Direct Form II
     * Transposed delay state to steady-state `current_output` so dynamic cutoff updates
     * stay glitch-free.
     */
    bool reconfigure_preserve_state(float cutoff_hz,
                                    float sample_rate_hz,
                                    float current_output) noexcept {
        if (!compute_coefficients(cutoff_hz, sample_rate_hz)) {
            return false;
        }
        reset(current_output);
        return true;
    }

    void reset(float value = 0.0f) noexcept {
        if (!std::isfinite(value)) {
            value = 0.0f;
        }
        const double v = static_cast<double>(value);
        z2_ = (b2_ - a2_) * v;
        z1_ = (b1_ - a1_) * v + z2_;
    }

    [[nodiscard]] float process(float x) noexcept {
        if (!configured_) {
            return std::isfinite(x) ? x : 0.0f;
        }
        const double xd = std::isfinite(x) ? static_cast<double>(x) : 0.0;
        const double y = b0_ * xd + z1_;
        z1_ = b1_ * xd - a1_ * y + z2_;
        z2_ = b2_ * xd - a2_ * y;
        return static_cast<float>(y);
    }

    [[nodiscard]] float cutoff_hz() const noexcept { return cutoff_hz_; }
    [[nodiscard]] float sample_rate_hz() const noexcept { return sample_rate_hz_; }
    [[nodiscard]] bool is_configured() const noexcept { return configured_; }

private:
    bool compute_coefficients(float cutoff_hz, float sample_rate_hz) noexcept {
        if (!std::isfinite(cutoff_hz) || !std::isfinite(sample_rate_hz)) {
            return false;
        }
        if (cutoff_hz <= 0.0f || sample_rate_hz <= 0.0f) {
            return false;
        }
        if (cutoff_hz >= 0.45f * sample_rate_hz) {
            return false;
        }

        constexpr double kPiD = 3.14159265358979323846;
        constexpr double kSqrt2 = 1.41421356237309504880;

        const double k = std::tan(kPiD * static_cast<double>(cutoff_hz) /
                                  static_cast<double>(sample_rate_hz));
        const double k2 = k * k;
        const double norm = 1.0 / (1.0 + kSqrt2 * k + k2);

        b0_ = k2 * norm;
        b1_ = 2.0 * b0_;
        b2_ = b0_;
        a1_ = 2.0 * (k2 - 1.0) * norm;
        a2_ = (1.0 - kSqrt2 * k + k2) * norm;

        cutoff_hz_ = cutoff_hz;
        sample_rate_hz_ = sample_rate_hz;
        configured_ = true;
        return true;
    }

    double b0_ = 1.0;
    double b1_ = 0.0;
    double b2_ = 0.0;
    double a1_ = 0.0;
    double a2_ = 0.0;
    double z1_ = 0.0;
    double z2_ = 0.0;
    float cutoff_hz_ = 0.0f;
    float sample_rate_hz_ = 0.0f;
    bool configured_ = false;
};

} // namespace gta6sim::math
