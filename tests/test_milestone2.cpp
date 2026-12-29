#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include "adapter/mock/mock_game_adapter.hpp"
#include "camera_core/camera_controller.hpp"
#include "config/config_store.hpp"
#include "ffb_core/ffb_processor.hpp"
#include "ffb_core/wheelcheck_lut.hpp"
#include "hud_model/hud_builder.hpp"
#include "input/g920_calibration.hpp"
#include "input/mock_wheel/mock_wheel_backend.hpp"
#include "math/vec3.hpp"
#include "runtime/sim_controller.hpp"

using Catch::Approx;
using namespace gta6sim;

namespace {

config::CarConfigPod load_sports_config() {
    config::CarConfigPod cfg{};
    std::string err;
    const auto root = std::filesystem::path(GTA6SIM_SOURCE_DIR) / "configs";
    REQUIRE(config::load_car_config_layered(root, "sports_modern", cfg, err));
    return cfg;
}

config::G920HardwareConfig load_g920_hw() {
    config::G920HardwareConfig hw{};
    std::string err;
    const auto p = std::filesystem::path(GTA6SIM_SOURCE_DIR) / "configs" / "hardware" / "g920_default.toml";
    REQUIRE(config::load_g920_hardware_config(p, hw, err));
    return hw;
}

double dft_tone_amplitude(const std::vector<float>& y, std::size_t start, std::size_t count, double freq_hz, double fs_hz) {
    double re = 0.0;
    double im = 0.0;
    constexpr double kTwoPi = 2.0 * 3.14159265358979323846;
    for (std::size_t k = 0; k < count; ++k) {
        const double phase = kTwoPi * freq_hz * static_cast<double>(k) / fs_hz;
        const double val = static_cast<double>(y[start + k]);
        re += val * std::cos(phase);
        im += val * std::sin(phase);
    }
    return (2.0 / static_cast<double>(count)) * std::hypot(re, im);
}

void fnv1a_u32(std::uint64_t& h, std::uint32_t v) noexcept {
    for (int i = 0; i < 4; ++i) {
        h ^= static_cast<std::uint64_t>((v >> (8 * i)) & 0xFFU);
        h *= 1099511628211ULL;
    }
}

void fnv1a_f32(std::uint64_t& h, float f) noexcept {
    const float canonical = (f == 0.0f) ? 0.0f : f;
    fnv1a_u32(h, std::bit_cast<std::uint32_t>(canonical));
}

void fnv1a_bool(std::uint64_t& h, bool b) noexcept {
    fnv1a_u32(h, b ? 1U : 0U);
}

} // namespace

TEST_CASE("FfbProcessor executes exact 3:1 decimation and restoring steering polarity", "[milestone2][ffb]") {
    const auto cfg = load_sports_config();
    auto hw = load_g920_hw();
    hw.enable_wheelcheck_lut = false;

    ffb::FfbProcessor ffb;
    ffb.reset();

    input::WheelInputSnapshot wheel{};
    wheel.connected = true;
    wheel.steer_norm = 0.4f; // RIGHT / CW
    wheel.steer_angle_deg = 180.0f;

    // 3 samples with rack_torque_nm = 60, 90, 120 -> exact mean = 90 Nm.
    // +rack_torque_nm = CCW/LEFT aligning torque opposing +steer_norm RIGHT turn.
    // Output constant_torque_norm MUST be NEGATIVE (pushes LEFT/CCW).
    input::FfbCommand cmd{};
    ffb::FfbDiagnostics diag{};

    sim::SatTelemetry s1{};
    s1.rack_torque_nm = 60.0f;
    s1.speed_mps = 20.0f;
    REQUIRE_FALSE(ffb.ingest_physics_sample(s1, wheel, cfg, hw, true, cmd, &diag));

    sim::SatTelemetry s2{};
    s2.rack_torque_nm = 90.0f;
    s2.speed_mps = 20.0f;
    REQUIRE_FALSE(ffb.ingest_physics_sample(s2, wheel, cfg, hw, true, cmd, &diag));

    sim::SatTelemetry s3{};
    s3.rack_torque_nm = 120.0f;
    s3.speed_mps = 20.0f;
    REQUIRE(ffb.ingest_physics_sample(s3, wheel, cfg, hw, true, cmd, &diag));

    const float expected_col = -90.0f / std::max(cfg.steering.steer_ratio, 1.0f);
    const float expected_raw = (expected_col / ffb::kRefColumnTorqueNm) * cfg.ffb.gain * hw.ffb_master_gain;
    REQUIRE(diag.raw_norm == Approx(expected_raw).margin(1e-5f));
    REQUIRE(cmd.enabled);
    REQUIRE(cmd.sequence == 1U);
    REQUIRE(cmd.constant_torque_norm < 0.0f);

    // Opposite LEFT turn (-steer_norm, -rack_torque_nm) -> POSITIVE restoring torque (pushes RIGHT).
    ffb.reset();
    wheel.steer_norm = -0.4f;
    wheel.steer_angle_deg = -180.0f;
    sim::SatTelemetry s_left{};
    s_left.rack_torque_nm = -90.0f;
    s_left.speed_mps = 20.0f;
    const input::FfbCommand cmd_left = ffb.evaluate_160hz(s_left, wheel, cfg, hw, true, &diag);
    REQUIRE(cmd_left.constant_torque_norm > 0.0f);
}

TEST_CASE("FfbProcessor Butterworth LPF attenuates 75 Hz chatter and slew limiter prevents step ringing",
          "[milestone2][ffb][dsp]") {
    auto cfg = load_sports_config();
    auto hw = load_g920_hw();
    cfg.ffb.gain = 1.0f;
    cfg.ffb.lpf_cutoff_hz = 55.0f;
    cfg.ffb.slew_rate_per_s = 120.0f; // Unconstrained for pure LPF DFT check
    cfg.ffb.min_force_boost = 0.0f;
    cfg.ffb.soft_knee_start = 0.98f;
    hw.ffb_master_gain = 1.0f;
    hw.ffb_lpf_cutoff_hz = 55.0f;
    hw.ffb_slew_rate_per_s = 120.0f;
    hw.enable_wheelcheck_lut = false;

    input::WheelInputSnapshot wheel{};
    wheel.connected = true;

    const auto measure_tone = [&](double tone_hz) -> double {
        ffb::FfbProcessor ffb;
        ffb.reset();
        std::vector<float> out;
        out.reserve(320);
        constexpr double kTwoPi = 2.0 * 3.14159265358979323846;
        const float amp_nm = 0.4f * ffb::kRefColumnTorqueNm * cfg.steering.steer_ratio;
        for (std::size_t n = 0; n < 320; ++n) {
            sim::SatTelemetry sat{};
            sat.speed_mps = 25.0f;
            sat.rack_torque_nm = -amp_nm * static_cast<float>(std::sin(kTwoPi * tone_hz * static_cast<double>(n) / 160.0));
            const auto cmd = ffb.evaluate_160hz(sat, wheel, cfg, hw, true);
            out.push_back(cmd.constant_torque_norm);
        }
        return dft_tone_amplitude(out, 160, 160, tone_hz, 160.0);
    };

    const double amp_10hz = measure_tone(10.0);
    const double amp_75hz = measure_tone(75.0);
    REQUIRE(amp_10hz / 0.4 > 0.90);
    const double atten_db = -20.0 * std::log10(std::max(amp_75hz / 0.4, 1e-6));
    INFO("75 Hz attenuation dB = " << atten_db);
    REQUIRE(atten_db > 10.0);

    // Step slew-rate cap and zero ringing test
    cfg.ffb.slew_rate_per_s = 8.0f;
    hw.ffb_slew_rate_per_s = 8.0f;
    const float max_step = 8.0f / ffb::kFfbHz;

    ffb::FfbProcessor ffb_step;
    ffb_step.reset();

    float prev_torque = 0.0f;
    float max_seen = 0.0f;
    const float step_rack_nm = -0.8f * ffb::kRefColumnTorqueNm * cfg.steering.steer_ratio;
    for (int n = 0; n < 80; ++n) {
        sim::SatTelemetry sat{};
        sat.speed_mps = 20.0f;
        sat.rack_torque_nm = step_rack_nm;
        const auto cmd = ffb_step.evaluate_160hz(sat, wheel, cfg, hw, true);
        REQUIRE(std::abs(cmd.constant_torque_norm - prev_torque) <= max_step + 1e-5f);
        REQUIRE(cmd.constant_torque_norm >= prev_torque - 0.005f); // no ringing oscillation
        max_seen = std::max(max_seen, cmd.constant_torque_norm);
        prev_torque = cmd.constant_torque_norm;
    }
    REQUIRE(max_seen <= 0.80f + 0.01f); // anti-ringing bounded overshoot
    REQUIRE(prev_torque == Approx(0.80f).margin(0.01f));
}

TEST_CASE("FfbProcessor handles soft-knee clipping, clip EMA, and disabled/disconnected zero-torque safety",
          "[milestone2][ffb]") {
    auto cfg = load_sports_config();
    auto hw = load_g920_hw();
    cfg.ffb.gain = 1.0f;
    cfg.ffb.soft_knee_start = 0.80f;
    cfg.ffb.slew_rate_per_s = 200.0f;
    cfg.ffb.min_force_boost = 0.0f;
    hw.ffb_master_gain = 1.0f;
    hw.ffb_slew_rate_per_s = 200.0f;

    ffb::FfbProcessor ffb;
    ffb.reset();

    input::WheelInputSnapshot wheel{};
    wheel.connected = true;

    sim::SatTelemetry sat{};
    sat.speed_mps = 20.0f;
    sat.rack_torque_nm = -1.2f * ffb::kRefColumnTorqueNm * cfg.steering.steer_ratio; // 120% overdrive

    ffb::FfbDiagnostics diag{};
    input::FfbCommand cmd{};
    for (int i = 0; i < 40; ++i) {
        cmd = ffb.evaluate_160hz(sat, wheel, cfg, hw, true, &diag);
    }
    REQUIRE(diag.is_clipping);
    REQUIRE(diag.clip_ratio_ema > 0.5f);
    REQUIRE(diag.post_knee_norm < 1.0f);
    REQUIRE(diag.post_knee_norm > cfg.ffb.soft_knee_start);
    REQUIRE(cmd.constant_torque_norm <= 1.0f);

    // Disabled / disconnected resets internal state and emits strictly zero disabled command
    wheel.connected = false;
    cmd = ffb.evaluate_160hz(sat, wheel, cfg, hw, true, &diag);
    REQUIRE_FALSE(cmd.enabled);
    REQUIRE(cmd.constant_torque_norm == 0.0f);
    REQUIRE(cmd.damper_gain == 0.0f);
    REQUIRE(cmd.soft_lock_stiffness == 0.0f);
    REQUIRE(diag.clip_ratio_ema == 0.0f);
    REQUIRE_FALSE(diag.is_clipping);

    wheel.connected = true;
    cmd = ffb.evaluate_160hz(sat, wheel, cfg, hw, false, &diag);
    REQUIRE_FALSE(cmd.enabled);
    REQUIRE(cmd.constant_torque_norm == 0.0f);
}

TEST_CASE("WheelCheck LUT parser supports pipe/csv, comments, header, downsampling, and smooth min-force",
          "[milestone2][ffb][lut]") {
    // 1. Pipe-delimited .lut with header and comments
    std::istringstream pipe_in(
        "# Assetto Corsa WheelCheck LUT\n"
        "// Comment line\n"
        "force|response\n"
        "0.00|0.00\n"
        "0.10|0.22\n"
        "0.50|0.58\n"
        "1.00|1.00\n");
    config::Curve2D<32> lut{};
    std::string err;
    REQUIRE(ffb::parse_wheelcheck_lut(pipe_in, lut, err));
    REQUIRE(err.empty());
    REQUIRE(lut.count == 4U);
    REQUIRE(lut.eval(0.0f) == Approx(0.0f));
    REQUIRE(lut.eval(0.10f) == Approx(0.22f));
    REQUIRE(lut.eval(1.0f) == Approx(1.0f));

    // 2. CSV with > 32 rows downsampled uniformly preserving endpoints
    std::ostringstream big_csv;
    big_csv << "in,out\n";
    for (int i = 0; i <= 64; ++i) {
        const float x = static_cast<float>(i) / 64.0f;
        const float y = std::min(1.0f, 0.12f * (x > 0.0f ? 1.0f : 0.0f) + 0.88f * x);
        big_csv << x << "," << y << "\n";
    }
    std::istringstream big_in(big_csv.str());
    REQUIRE(ffb::parse_wheelcheck_lut(big_in, lut, err));
    REQUIRE(lut.count == 32U);
    REQUIRE(lut.points[0].x == Approx(0.0f));
    REQUIRE(lut.points[0].y == Approx(0.0f));
    REQUIRE(lut.points[31].x == Approx(1.0f));
    REQUIRE(lut.points[31].y == Approx(1.0f));

    // 3. Reject non-monotonic and out-of-range inputs
    std::istringstream non_mono("0.0,0.0\n0.5,0.5\n0.4,0.6\n");
    REQUIRE_FALSE(ffb::parse_wheelcheck_lut(non_mono, lut, err));
    REQUIRE_FALSE(err.empty());

    std::istringstream out_of_range("0.0|0.0\n1.2|1.0\n");
    REQUIRE_FALSE(ffb::parse_wheelcheck_lut(out_of_range, lut, err));

    // 4. Smooth min-force boost has zero snap at center
    auto cfg = load_sports_config();
    auto hw = load_g920_hw();
    hw.enable_wheelcheck_lut = false;
    cfg.ffb.min_force_boost = 0.08f;
    cfg.ffb.gain = 1.0f;
    hw.ffb_master_gain = 1.0f;

    ffb::FfbProcessor ffb;
    ffb.reset();
    input::WheelInputSnapshot wheel{};
    wheel.connected = true;
    sim::SatTelemetry zero_sat{};
    zero_sat.speed_mps = 10.0f;
    const auto cmd_zero = ffb.evaluate_160hz(zero_sat, wheel, cfg, hw, true);
    REQUIRE(cmd_zero.constant_torque_norm == Approx(0.0f));

    // Tiny input ramps smoothly (no step jump to 0.08!)
    ffb.reset();
    sim::SatTelemetry tiny_sat{};
    tiny_sat.speed_mps = 10.0f;
    tiny_sat.rack_torque_nm = -0.005f * ffb::kRefColumnTorqueNm * cfg.steering.steer_ratio;
    // Let LPF settle near 0.005
    input::FfbCommand cmd_tiny{};
    for (int i = 0; i < 40; ++i) {
        cmd_tiny = ffb.evaluate_160hz(tiny_sat, wheel, cfg, hw, true);
    }
    REQUIRE(cmd_tiny.constant_torque_norm > 0.005f);
    REQUIRE(cmd_tiny.constant_torque_norm < 0.04f); // smoothly ramped below full min_force_boost
}

TEST_CASE("FfbProcessor soft-lock wall pushes inward on both locks even at 0 m/s", "[milestone2][ffb][softlock]") {
    auto cfg = load_sports_config();
    cfg.steering.max_wheel_angle_deg = 270.0f; // +/- 270 deg
    cfg.ffb.soft_lock_stiffness = 0.90f;
    auto hw = load_g920_hw();
    hw.wheel_range_deg = 900.0f;
    hw.ffb_soft_lock_stiffness = 0.90f;

    ffb::FfbProcessor ffb;
    ffb.reset();

    sim::SatTelemetry standstill{};
    standstill.speed_mps = 0.0f;
    standstill.rack_torque_nm = 0.0f;

    input::WheelInputSnapshot wheel{};
    wheel.connected = true;

    // Steered RIGHT past lock (270 deg) -> NEGATIVE torque pushing LEFT
    wheel.steer_angle_deg = 272.0f;
    wheel.steer_vel_deg_s = 120.0f;
    ffb::FfbDiagnostics diag_r{};
    const auto cmd_r = ffb.evaluate_160hz(standstill, wheel, cfg, hw, true, &diag_r);
    REQUIRE(diag_r.soft_lock_active);
    REQUIRE(diag_r.soft_lock_torque_norm < -0.5f);
    REQUIRE(cmd_r.constant_torque_norm < -0.5f);
    REQUIRE(cmd_r.soft_lock_range_deg == Approx(270.0f));
    REQUIRE(cmd_r.damper_gain > cfg.ffb.damper_gain); // higher dry-scrub damping at 0 m/s

    // Steered LEFT past lock (-270 deg) -> POSITIVE torque pushing RIGHT
    ffb.reset();
    wheel.steer_angle_deg = -272.0f;
    wheel.steer_vel_deg_s = -120.0f;
    ffb::FfbDiagnostics diag_l{};
    const auto cmd_l = ffb.evaluate_160hz(standstill, wheel, cfg, hw, true, &diag_l);
    REQUIRE(diag_l.soft_lock_active);
    REQUIRE(diag_l.soft_lock_torque_norm > 0.5f);
    REQUIRE(cmd_l.constant_torque_norm > 0.5f);
}

TEST_CASE("G920Conditioner applies deadzones, 3-point rubber brake curve, and 40 ms paddle debounce",
          "[milestone2][input]") {
    const auto hw = load_g920_hw();
    input::G920Conditioner cond;
    cond.reset();

    // 1. Deadzone clamping + smooth renormalization + 3-point brake stopper curve
    input::RawWheelAxes raw{};
    raw.connected = true;
    raw.timestamp_us = 0;
    raw.steer_raw = 0.003f; // inside 0.004 deadzone
    raw.throttle_raw = 0.008f; // inside 0.010 deadzone
    raw.brake_raw = 0.010f; // inside 0.012 deadzone
    raw.clutch_raw = 0.015f; // inside 0.020 deadzone
    auto snap = cond.condition(raw, hw);
    REQUIRE(snap.steer_norm == 0.0f);
    REQUIRE(snap.throttle_norm == 0.0f);
    REQUIRE(snap.brake_norm == 0.0f);
    REQUIRE(snap.clutch_norm == 0.0f);

    // Mid-brake mapped through 3-point rubber curve: at post-deadzone 0.65 -> 0.42
    raw.timestamp_us = 10000;
    raw.steer_raw = 0.502f; // (0.502 - 0.004) / (1 - 0.004) = 0.500
    raw.brake_raw = 0.012f + 0.65f * (1.0f - 0.012f);
    snap = cond.condition(raw, hw);
    REQUIRE(snap.steer_norm == Approx(0.5f).margin(1e-4f));
    REQUIRE(snap.steer_angle_deg == Approx(225.0f).margin(0.1f));
    REQUIRE(snap.brake_norm == Approx(0.42f).margin(1e-3f));

    // 2. 40 ms paddle debounce
    cond.reset();
    input::ShiftEvents ev = cond.process_paddles(input::G920Conditioner::kDefaultShiftUpMask, 0);
    REQUIRE(ev.shift_up); // initial press at t=0 fires

    // Bounce release & re-press at 20 ms (< 40 ms) -> suppressed
    (void)cond.process_paddles(0, 10000);
    ev = cond.process_paddles(input::G920Conditioner::kDefaultShiftUpMask, 20000);
    REQUIRE_FALSE(ev.shift_up);

    // Release & press at 45 ms (>= 40 ms since t=0) -> fires
    (void)cond.process_paddles(0, 30000);
    ev = cond.process_paddles(input::G920Conditioner::kDefaultShiftUpMask, 45000);
    REQUIRE(ev.shift_up);
}

TEST_CASE("CameraController critically damped D-pad glances, toggle mode, and speed-gated slip look-ahead",
          "[milestone2][camera]") {
    camera::CameraConfig cfg{};
    cfg.glance_angle_deg = 75.0f;
    cfg.rear_glance_deg = 170.0f;
    cfg.glance_response_hz = 14.0f;
    cfg.glance_toggle_mode = false;
    cfg.slip_look_ahead_gain = 0.25f;
    cfg.max_slip_look_ahead_deg = 15.0f;
    cfg.cabin_wheel_max_deg = 450.0f;

    camera::CameraController cam;
    cam.reset();

    input::WheelInputSnapshot wheel{};
    wheel.connected = true;
    wheel.steer_angle_deg = 180.0f; // RIGHT -> cabin wheel must be negative (CW)

    // 1. Hold mode Left glance (+75 deg = +1.309 rad): strictly monotonic, ZERO overshoot
    wheel.pov = input::PovDir::Left;
    const float target_left_rad = math::deg_to_rad(75.0f);
    float prev_yaw = -1.0f;
    camera::CameraOutput out{};
    for (int i = 0; i < 30; ++i) {
        out = cam.step(cfg, wheel, 20.0f, 0.2f, 1.0f / 60.0f);
        REQUIRE(out.is_glancing);
        REQUIRE(out.look_yaw_offset_rad >= prev_yaw - 1e-6f);
        REQUIRE(out.look_yaw_offset_rad <= target_left_rad + 1e-5f);
        prev_yaw = out.look_yaw_offset_rad;
    }
    REQUIRE(out.look_yaw_offset_rad == Approx(target_left_rad).margin(1e-3f));
    REQUIRE(out.cabin_wheel_angle_rad == Approx(-math::deg_to_rad(180.0f)));

    // Right glance (-75 deg)
    wheel.pov = input::PovDir::Right;
    for (int i = 0; i < 30; ++i) {
        out = cam.step(cfg, wheel, 20.0f, 0.0f, 1.0f / 60.0f);
    }
    REQUIRE(out.look_yaw_offset_rad == Approx(-target_left_rad).margin(1e-3f));

    // Rear glance (Down -> 170 deg)
    wheel.pov = input::PovDir::Down;
    for (int i = 0; i < 30; ++i) {
        out = cam.step(cfg, wheel, 20.0f, 0.0f, 1.0f / 60.0f);
    }
    REQUIRE(out.look_yaw_offset_rad == Approx(math::deg_to_rad(170.0f)).margin(1e-3f));

    // 2. Toggle mode: press Left -> latches even when Center; press Up -> recenters
    cam.reset();
    cfg.glance_toggle_mode = true;
    wheel.pov = input::PovDir::Left;
    out = cam.step(cfg, wheel, 15.0f, 0.0f, 1.0f / 60.0f);
    REQUIRE(out.is_glancing);
    wheel.pov = input::PovDir::Center;
    for (int i = 0; i < 25; ++i) {
        out = cam.step(cfg, wheel, 15.0f, 0.0f, 1.0f / 60.0f);
        REQUIRE(out.is_glancing);
    }
    REQUIRE(out.look_yaw_offset_rad == Approx(target_left_rad).margin(1e-3f));

    wheel.pov = input::PovDir::Up;
    out = cam.step(cfg, wheel, 15.0f, 0.0f, 1.0f / 60.0f);
    REQUIRE_FALSE(out.is_glancing);
    wheel.pov = input::PovDir::Center;
    for (int i = 0; i < 30; ++i) {
        out = cam.step(cfg, wheel, 15.0f, 0.0f, 1.0f / 60.0f);
    }
    REQUIRE(out.look_yaw_offset_rad == Approx(0.0f).margin(1e-3f));

    // 3. Speed-gated rear-slip look-ahead: 0 below 5 m/s, blended above 5..12 m/s, clamped to +-15 deg
    cam.reset();
    cfg.glance_toggle_mode = false;
    wheel.pov = input::PovDir::Center;
    for (int i = 0; i < 20; ++i) {
        out = cam.step(cfg, wheel, 3.0f, 0.4f, 1.0f / 60.0f);
    }
    REQUIRE(out.look_yaw_offset_rad == Approx(0.0f).margin(1e-5f));

    for (int i = 0; i < 30; ++i) {
        out = cam.step(cfg, wheel, 20.0f, 2.0f, 1.0f / 60.0f); // clamps at max_slip_look_ahead_deg
    }
    REQUIRE(out.look_yaw_offset_rad == Approx(-math::deg_to_rad(15.0f)).margin(1e-3f));
}

TEST_CASE("HudBuilder emits bounded deterministic HudDrawList for gear, mode, overrev, ABS, FFB clip, and dev strip",
          "[milestone2][hud]") {
    hud::HudConfig cfg{};
    cfg.show_dev_strip = true;

    hud::HudInput in{};
    in.transmission_mode = sim::TransmissionMode::Sequential;
    in.physics_mode = adapter::PhysicsMode::TireForceReplace;
    in.ffb_enabled = true;
    in.redline_rpm = 7500.0f;
    in.max_rpm = 8000.0f;
    in.telemetry.gear = 3;
    in.telemetry.speed_mps = 35.0f;
    in.telemetry.engine_rpm = 7600.0f;
    in.telemetry.overrev_rejected = true;
    in.telemetry.abs_active[0] = true;
    in.telemetry.fz_n = {3800.0f, 3900.0f, 3400.0f, 3500.0f};
    in.telemetry.slip_angle_rad = {0.06f, 0.06f, 0.04f, 0.04f};
    in.wheel.throttle_norm = 0.2f;
    in.wheel.brake_norm = 0.85f;
    in.wheel.clutch_norm = 0.0f;
    in.wheel.steer_angle_deg = 90.0f;
    in.ffb.is_clipping = true;
    in.ffb.final_torque_norm = 0.97f;

    adapter::HudDrawList list1{};
    hud::HudBuilder::build(cfg, in, list1);

    REQUIRE(list1.count > 10U);
    REQUIRE(list1.count <= adapter::HudDrawList::kMaxCommands);

    auto has_text = [&](const char* needle) {
        for (std::uint16_t i = 0; i < list1.count; ++i) {
            if (list1.cmds[i].kind == adapter::HudCmdKind::Text &&
                std::string(list1.cmds[i].text).find(needle) != std::string::npos) {
                return true;
            }
        }
        return false;
    };

    REQUIRE(has_text("3"));
    REQUIRE(has_text("SEQ"));
    REQUIRE(has_text("OVERREV"));
    REQUIRE(has_text("ABS"));
    REQUIRE(has_text("CLIP"));
    REQUIRE(has_text("REPLACE"));
    REQUIRE(has_text("Fz 3800/3900/3400/3500"));

    // Determinism check
    adapter::HudDrawList list2{};
    hud::HudBuilder::build(cfg, in, list2);
    REQUIRE(list1.count == list2.count);
    for (std::uint16_t i = 0; i < list1.count; ++i) {
        REQUIRE(list1.cmds[i].kind == list2.cmds[i].kind);
        REQUIRE(list1.cmds[i].color_rgba == list2.cmds[i].color_rgba);
        REQUIRE(std::string(list1.cmds[i].text) == std::string(list2.cmds[i].text));
    }
}

TEST_CASE("End-to-end SimController multi-second virtual G920 replay is bit-exact deterministic",
          "[milestone2][runtime][determinism]") {
    const auto car_cfg = load_sports_config();
    const auto hw_cfg = load_g920_hw();

    struct ReplayResult {
        std::uint64_t hash = 14695981039346656037ULL;
        float peak_speed_mps = 0.0f;
        float final_speed_mps = 0.0f;
        std::int8_t final_gear = 1;
        std::size_t ffb_count = 0;
        float peak_glance_rad = 0.0f;
    };

    const auto run_scenario = [&]() -> ReplayResult {
        adapter::MockGameAdapter mock_adapter(car_cfg);
        mock_adapter.reset_on_ground(0.0f, adapter::GroundProfile::flat());
        mock_adapter.set_first_person(true);

        input::MockWheelBackend mock_wheel;
        REQUIRE(mock_wheel.initialize());

        runtime::SimControllerConfig ctrl_cfg{};
        ctrl_cfg.physics_mode = adapter::PhysicsMode::TireForceReplace;
        ctrl_cfg.transmission_mode = sim::TransmissionMode::Sequential;
        ctrl_cfg.hud.show_dev_strip = true;

        runtime::SimController sim_ctrl(mock_adapter, mock_wheel, car_cfg, hw_cfg, ctrl_cfg);
        sim_ctrl.reset(0.0f, 1);

        ReplayResult res{};
        constexpr int kFrames = 360; // 6.0 s at 60 Hz frame / 480 Hz physics / 160 Hz FFB
        constexpr float kFrameDt = 1.0f / 60.0f;

        for (int frame = 0; frame < kFrames; ++frame) {
            const float t_s = static_cast<float>(frame) * kFrameDt;
            input::RawWheelAxes raw{};
            raw.connected = true;
            raw.timestamp_us = static_cast<std::uint64_t>(frame) * 16667ULL;

            // Virtual G920 sequence: launch -> sequential upshifts 1->3 -> turn-in + Left glance -> trail-brake -> release
            if (t_s < 4.2f) {
                raw.throttle_raw = 1.0f;
            } else if (t_s < 5.4f) {
                raw.throttle_raw = 0.0f;
                raw.brake_raw = 0.72f;
            }

            if (frame == 120 || frame == 210) {
                raw.buttons_mask = input::G920Conditioner::kDefaultShiftUpMask;
            }

            if (t_s >= 3.2f && t_s < 5.0f) {
                raw.steer_raw = 0.22f;
                raw.pov = input::PovDir::Left;
            }

            mock_wheel.set_raw_axes(raw, hw_cfg);

            // Step 8 physics ticks (480 Hz) in lockstep with MockGameAdapter + 1 frame step (60 Hz)
            for (int sub = 0; sub < 8; ++sub) {
                const std::uint32_t executed = sim_ctrl.step_physics(sim::kFixedDt);
                REQUIRE(executed == 1U);
                mock_adapter.advance(sim::kFixedDt);
            }
            sim_ctrl.step_frame(kFrameDt);

            const auto& snap = mock_adapter.current_snapshot();
            const auto& cam = sim_ctrl.last_camera_output();
            const auto& ffb = sim_ctrl.last_ffb_command();
            const auto& hud = sim_ctrl.last_hud();
            res.peak_glance_rad = std::max(res.peak_glance_rad, cam.look_yaw_offset_rad);
            res.peak_speed_mps = std::max(res.peak_speed_mps, snap.speed_mps);

            fnv1a_f32(res.hash, snap.speed_mps);
            fnv1a_f32(res.hash, snap.world_pos.x);
            fnv1a_f32(res.hash, snap.world_pos.y);
            fnv1a_f32(res.hash, snap.world_rot.w);
            fnv1a_f32(res.hash, snap.world_rot.z);
            fnv1a_u32(res.hash, static_cast<std::uint32_t>(sim_ctrl.last_step().telemetry.gear));
            fnv1a_f32(res.hash, sim_ctrl.last_step().telemetry.engine_rpm);
            fnv1a_f32(res.hash, ffb.constant_torque_norm);
            fnv1a_f32(res.hash, ffb.damper_gain);
            fnv1a_f32(res.hash, cam.look_yaw_offset_rad);
            fnv1a_f32(res.hash, cam.cabin_wheel_angle_rad);
            fnv1a_bool(res.hash, cam.is_glancing);
            fnv1a_u32(res.hash, hud.count);
            for (std::uint16_t i = 0; i < hud.count; ++i) {
                fnv1a_u32(res.hash, static_cast<std::uint32_t>(hud.cmds[i].kind));
                fnv1a_u32(res.hash, hud.cmds[i].color_rgba);
                fnv1a_f32(res.hash, hud.cmds[i].x);
                fnv1a_f32(res.hash, hud.cmds[i].y);
            }
        }

        res.final_speed_mps = mock_adapter.current_snapshot().speed_mps;
        res.final_gear = sim_ctrl.last_step().telemetry.gear;
        res.ffb_count = mock_wheel.ffb_history().size();
        return res;
    };

    const ReplayResult r1 = run_scenario();
    const ReplayResult r2 = run_scenario();

    REQUIRE(r1.hash == r2.hash);
    REQUIRE(r1.ffb_count == (360U * 8U) / 3U); // exact 480->160 Hz 3:1 decimation count (960)
    REQUIRE(r1.final_gear >= 3);
    REQUIRE(r1.peak_glance_rad > 1.2f); // reached ~75 deg left glance
    REQUIRE(r1.peak_speed_mps > 18.0f);
    REQUIRE(r1.final_speed_mps < r1.peak_speed_mps);
}

TEST_CASE("FfbProcessor ingest_physics_sample handles active transitions cleanly with exact 3:1 phase",
          "[milestone2][ffb][regression]") {
    const auto cfg = load_sports_config();
    auto hw = load_g920_hw();
    hw.enable_wheelcheck_lut = false;

    ffb::FfbProcessor ffb;
    ffb.reset();

    input::WheelInputSnapshot wheel{};
    wheel.connected = true;
    sim::SatTelemetry sat{};
    sat.speed_mps = 20.0f;
    sat.rack_torque_nm = -90.0f;

    // Accumulate 2 active samples (not yet emitting)
    input::FfbCommand cmd{};
    ffb::FfbDiagnostics diag{};
    REQUIRE_FALSE(ffb.ingest_physics_sample(sat, wheel, cfg, hw, true, cmd, &diag));
    REQUIRE_FALSE(ffb.ingest_physics_sample(sat, wheel, cfg, hw, true, cmd, &diag));

    // Sudden deactivation on sample 3 must immediately emit zero disabled torque and reset decimator
    REQUIRE(ffb.ingest_physics_sample(sat, wheel, cfg, hw, false, cmd, &diag));
    REQUIRE_FALSE(cmd.enabled);
    REQUIRE(cmd.constant_torque_norm == 0.0f);
    REQUIRE(cmd.damper_gain == 0.0f);

    // Stay inactive for 1 tick -> must still emit zero disabled torque immediately
    REQUIRE(ffb.ingest_physics_sample(sat, wheel, cfg, hw, false, cmd, &diag));
    REQUIRE_FALSE(cmd.enabled);

    // Reactivate: must require 3 full active samples (false, false, true) with exact 3-sample mean
    sim::SatTelemetry s1 = sat;
    s1.rack_torque_nm = 30.0f;
    sim::SatTelemetry s2 = sat;
    s2.rack_torque_nm = 60.0f;
    sim::SatTelemetry s3 = sat;
    s3.rack_torque_nm = 90.0f;
    REQUIRE_FALSE(ffb.ingest_physics_sample(s1, wheel, cfg, hw, true, cmd, &diag));
    REQUIRE_FALSE(ffb.ingest_physics_sample(s2, wheel, cfg, hw, true, cmd, &diag));
    REQUIRE(ffb.ingest_physics_sample(s3, wheel, cfg, hw, true, cmd, &diag));
    REQUIRE(cmd.enabled);
    const float expected_col = -60.0f / std::max(cfg.steering.steer_ratio, 1.0f);
    const float expected_raw =
        (expected_col / ffb::kRefColumnTorqueNm) * cfg.ffb.gain * hw.ffb_master_gain;
    REQUIRE(diag.raw_norm == Approx(expected_raw).margin(1e-5f));
}

TEST_CASE("FfbProcessor dynamic LPF cutoff hot-reload preserves filter continuity",
          "[milestone2][ffb][dsp][regression]") {
    auto cfg = load_sports_config();
    auto hw = load_g920_hw();
    cfg.ffb.lpf_cutoff_hz = 55.0f;
    hw.ffb_lpf_cutoff_hz = 55.0f;
    cfg.ffb.slew_rate_per_s = 120.0f;
    hw.ffb_slew_rate_per_s = 120.0f;
    cfg.ffb.min_force_boost = 0.0f;
    hw.enable_wheelcheck_lut = false;

    ffb::FfbProcessor ffb;
    ffb.reset();
    input::WheelInputSnapshot wheel{};
    wheel.connected = true;

    sim::SatTelemetry sat{};
    sat.speed_mps = 25.0f;
    sat.rack_torque_nm = -0.5f * ffb::kRefColumnTorqueNm * cfg.steering.steer_ratio /
                         (cfg.ffb.gain * hw.ffb_master_gain);

    ffb::FfbDiagnostics diag{};
    for (int i = 0; i < 60; ++i) {
        (void)ffb.evaluate_160hz(sat, wheel, cfg, hw, true, &diag);
    }
    const float pre_reload = diag.filtered_norm;
    REQUIRE(pre_reload == Approx(0.5f).margin(1e-3f));

    // Hot-reload LPF cutoff mid-corner: output must remain continuous (no drop-to-zero glitch)
    cfg.ffb.lpf_cutoff_hz = 32.0f;
    hw.ffb_lpf_cutoff_hz = 32.0f;
    (void)ffb.evaluate_160hz(sat, wheel, cfg, hw, true, &diag);
    REQUIRE(diag.filtered_norm == Approx(pre_reload).margin(1e-3f));
}

TEST_CASE("VehicleSolver curb_jolt is zero on symmetric bump and oppositely signed on L vs R kerbs",
          "[milestone2][sim_core][regression]") {
    const auto cfg = load_sports_config();
    adapter::MockGameAdapter mock(cfg);

    sim::VehicleSolver solver;
    input::WheelInputSnapshot wheel{};
    wheel.connected = true;

    // 1. Symmetric bump: FL and FR have identical compression velocity -> curb_jolt == 0
    solver.reset(cfg, 20.0f, 3);
    mock.reset_on_ground(20.0f);
    auto snap = mock.current_snapshot();
    snap.wheels[0].compression_vel = 3.5f;
    snap.wheels[1].compression_vel = 3.5f;
    auto res_sym = solver.step_fixed(cfg, snap, wheel, adapter::PhysicsMode::TireForceReplace);
    REQUIRE(res_sym.sat.curb_jolt == Approx(0.0f).margin(1e-6f));

    // 2. Left kerb strike -> positive jolt; Right kerb strike -> equal opposite negative jolt
    solver.reset(cfg, 20.0f, 3);
    snap = mock.current_snapshot();
    snap.wheels[0].compression_vel = 1.6f;
    snap.wheels[1].compression_vel = 0.0f;
    const auto res_left =
        solver.step_fixed(cfg, snap, wheel, adapter::PhysicsMode::TireForceReplace);

    solver.reset(cfg, 20.0f, 3);
    snap = mock.current_snapshot();
    snap.wheels[0].compression_vel = 0.0f;
    snap.wheels[1].compression_vel = 1.6f;
    const auto res_right =
        solver.step_fixed(cfg, snap, wheel, adapter::PhysicsMode::TireForceReplace);

    REQUIRE(res_left.sat.curb_jolt > 0.5f);
    REQUIRE(res_right.sat.curb_jolt < -0.5f);
    REQUIRE(res_left.sat.curb_jolt == Approx(-res_right.sat.curb_jolt).margin(1e-5f));
}

TEST_CASE("SimController preserves wheel state on transient poll_input()==false and disables overrides on disconnect",
          "[milestone2][runtime][regression]") {
    class ContendedWheelBackend final : public input::IWheelInputBackend {
    public:
        input::MockWheelBackend inner;
        bool simulate_contention = false;

        bool initialize() override { return inner.initialize(); }
        void shutdown() override { inner.shutdown(); }
        [[nodiscard]] bool is_connected() const noexcept override { return inner.is_connected(); }
        bool poll_input(input::WheelInputSnapshot& out) noexcept override {
            if (simulate_contention) {
                return false;
            }
            return inner.poll_input(out);
        }
        bool submit_ffb(const input::FfbCommand& cmd) noexcept override {
            return inner.submit_ffb(cmd);
        }
    };

    const auto cfg = load_sports_config();
    const auto hw = load_g920_hw();
    adapter::MockGameAdapter mock_adapter(cfg);
    mock_adapter.reset_on_ground(15.0f);
    mock_adapter.set_first_person(true);

    ContendedWheelBackend wheel;
    REQUIRE(wheel.initialize());

    input::WheelInputSnapshot snap{};
    snap.connected = true;
    snap.steer_norm = 0.35f;
    snap.steer_angle_deg = 157.5f;
    snap.throttle_norm = 0.8f;
    wheel.inner.set_snapshot(snap);

    runtime::SimController sim_ctrl(mock_adapter, wheel, cfg, hw);
    sim_ctrl.reset(15.0f, 2);

    // 3 physics ticks + 1 frame with valid poll_input
    for (int i = 0; i < 3; ++i) {
        REQUIRE(sim_ctrl.step_physics(sim::kFixedDt) == 1U);
    }
    sim_ctrl.step_frame(1.0f / 60.0f);
    REQUIRE(mock_adapter.last_control_override().enabled);
    REQUIRE(mock_adapter.last_control_override().steer_norm == Approx(0.35f));
    REQUIRE(wheel.inner.last_ffb().enabled);

    // Transient poll_input() == false while still connected must preserve prior wheel state
    wheel.simulate_contention = true;
    for (int i = 0; i < 3; ++i) {
        REQUIRE(sim_ctrl.step_physics(sim::kFixedDt) == 1U);
    }
    sim_ctrl.step_frame(1.0f / 60.0f);
    REQUIRE(mock_adapter.last_control_override().enabled);
    REQUIRE(mock_adapter.last_control_override().steer_norm == Approx(0.35f));
    REQUIRE(wheel.inner.last_ffb().enabled);

    // Actual disconnect must leave ControlOverride disabled and zero FFB immediately
    wheel.simulate_contention = false;
    wheel.inner.set_connected(false);
    REQUIRE(sim_ctrl.step_physics(sim::kFixedDt) == 1U);
    sim_ctrl.step_frame(1.0f / 60.0f);
    REQUIRE_FALSE(mock_adapter.last_control_override().enabled);
    REQUIRE_FALSE(wheel.inner.last_ffb().enabled);
    REQUIRE(wheel.inner.last_ffb().constant_torque_norm == 0.0f);
}

TEST_CASE("WheelCheck LUT runtime compensation, UTF-8 BOM, mixed-delimiter/hex rejection, and odd min-force symmetry",
          "[milestone2][ffb][lut][regression]") {
    // 1. UTF-8 BOM + comma CSV loads cleanly
    std::istringstream bom_csv(
        "\xEF\xBB\xBF"
        "in,out\n"
        "0.00,0.00\n"
        "0.25,0.45\n"
        "1.00,1.00\n");
    config::Curve2D<32> lut{};
    std::string err;
    REQUIRE(ffb::parse_wheelcheck_lut(bom_csv, lut, err));
    REQUIRE(lut.count == 3U);

    // 2. Reject mixed delimiters and hex floats
    std::istringstream mixed("0.0|0.0\n0.5,0.5|1\n");
    REQUIRE_FALSE(ffb::parse_wheelcheck_lut(mixed, lut, err));
    std::istringstream hex_in("0.0,0.0\n0x1.0p-1,0.5\n1.0,1.0\n");
    REQUIRE_FALSE(ffb::parse_wheelcheck_lut(hex_in, lut, err));

    // 3. Runtime LUT path inside FfbProcessor::evaluate_160hz
    auto cfg = load_sports_config();
    auto hw = load_g920_hw();
    cfg.ffb.gain = 1.0f;
    cfg.ffb.slew_rate_per_s = 200.0f;
    cfg.ffb.lpf_cutoff_hz = 65.0f;
    hw.ffb_master_gain = 1.0f;
    hw.ffb_slew_rate_per_s = 200.0f;
    hw.ffb_lpf_cutoff_hz = 65.0f;
    hw.enable_wheelcheck_lut = true;
    std::istringstream lut_stream("0.00|0.00\n0.25|0.50\n1.00|1.00\n");
    REQUIRE(ffb::parse_wheelcheck_lut(lut_stream, hw.wheelcheck_lut, err));

    ffb::FfbProcessor ffb;
    ffb.reset();
    input::WheelInputSnapshot wheel{};
    wheel.connected = true;
    sim::SatTelemetry sat{};
    sat.speed_mps = 20.0f;
    sat.rack_torque_nm = 0.25f * ffb::kRefColumnTorqueNm * cfg.steering.steer_ratio; // negative col torque (-0.25)

    input::FfbCommand cmd{};
    for (int i = 0; i < 60; ++i) {
        cmd = ffb.evaluate_160hz(sat, wheel, cfg, hw, true);
    }
    REQUIRE(cmd.constant_torque_norm == Approx(-0.50f).margin(0.01f));

    // 4. Odd symmetry for smooth min_force_boost without LUT
    hw.enable_wheelcheck_lut = false;
    cfg.ffb.min_force_boost = 0.10f;
    ffb.reset();
    sat.rack_torque_nm = -0.05f * ffb::kRefColumnTorqueNm * cfg.steering.steer_ratio;
    input::FfbCommand pos_cmd{};
    for (int i = 0; i < 60; ++i) {
        pos_cmd = ffb.evaluate_160hz(sat, wheel, cfg, hw, true);
    }
    ffb.reset();
    sat.rack_torque_nm = 0.05f * ffb::kRefColumnTorqueNm * cfg.steering.steer_ratio;
    input::FfbCommand neg_cmd{};
    for (int i = 0; i < 60; ++i) {
        neg_cmd = ffb.evaluate_160hz(sat, wheel, cfg, hw, true);
    }
    REQUIRE(pos_cmd.constant_torque_norm > 0.05f);
    REQUIRE(neg_cmd.constant_torque_norm == Approx(-pos_cmd.constant_torque_norm).margin(1e-5f));
}

TEST_CASE("SimController multi-substep 1/60s step handles right-turn negative FFB, single shift per edge, and HotReloadCarConfig",
          "[milestone2][runtime][regression]") {
    config::HotReloadCarConfig hot_reload;
    std::string err;
    const auto cfg_root = std::filesystem::path(GTA6SIM_SOURCE_DIR) / "configs";
    REQUIRE(hot_reload.init(cfg_root, "sports_modern", err));
    const auto hw = load_g920_hw();

    adapter::MockGameAdapter mock_adapter(hot_reload.active());
    mock_adapter.reset_on_ground(22.0f);
    mock_adapter.set_first_person(true);

    input::MockWheelBackend mock_wheel;
    REQUIRE(mock_wheel.initialize());

    runtime::SimControllerConfig ctrl_cfg{};
    ctrl_cfg.physics_mode = adapter::PhysicsMode::TireForceReplace;
    ctrl_cfg.transmission_mode = sim::TransmissionMode::Sequential;
    runtime::SimController sim_ctrl(mock_adapter, mock_wheel, hot_reload.active(), hw, ctrl_cfg);
    sim_ctrl.attach_hot_reload(&hot_reload);
    sim_ctrl.reset(22.0f, 2);

    // Hold paddle shift-up while stepping dt = 1/60s (8 substeps at 480 Hz):
    // must upshift ONLY once (2 -> 3), NOT 8 times!
    input::RawWheelAxes raw{};
    raw.connected = true;
    raw.timestamp_us = 100000;
    raw.steer_raw = 0.25f; // RIGHT turn
    raw.throttle_raw = 0.6f;
    raw.buttons_mask = input::G920Conditioner::kDefaultShiftUpMask;
    mock_wheel.set_raw_axes(raw, hw);

    for (int f = 0; f < 30; ++f) {
        if (f > 0) {
            raw.timestamp_us += 16667ULL;
            raw.buttons_mask = 0; // released after frame 0
            mock_wheel.set_raw_axes(raw, hw);
        }
        // Step MockGameAdapter cleanly at 480 Hz while SimController steps 1/60s (8 substeps)
        REQUIRE(sim_ctrl.step_physics(1.0f / 60.0f) == 8U);
        for (int s = 0; s < 8; ++s) {
            mock_adapter.advance(sim::kFixedDt);
        }
        sim_ctrl.step_frame(1.0f / 60.0f);
    }

    REQUIRE(sim_ctrl.last_step().telemetry.gear == 3);
    REQUIRE(sim_ctrl.last_ffb_command().enabled);
    REQUIRE(sim_ctrl.last_ffb_command().constant_torque_norm < 0.0f);
}

TEST_CASE("G920Conditioner backwards timestamp reset and HudBuilder NaN/MPH/R/N coverage",
          "[milestone2][input][hud][regression]") {
    const auto hw = load_g920_hw();
    input::G920Conditioner cond;
    cond.reset();

    // Non-monotonic timestamp jump resets debounce & velocity cleanly
    input::RawWheelAxes raw{};
    raw.connected = true;
    raw.timestamp_us = 100000;
    raw.steer_raw = 0.4f;
    raw.buttons_mask = input::G920Conditioner::kDefaultShiftUpMask;
    input::ShiftEvents shifts{};
    (void)cond.condition(raw, hw, &shifts);
    REQUIRE(shifts.shift_up);

    // Jump backwards in time after release -> must allow next press instead of locking out
    raw.timestamp_us = 50000;
    raw.buttons_mask = 0;
    auto snap = cond.condition(raw, hw, &shifts);
    REQUIRE(snap.steer_vel_deg_s == 0.0f);

    raw.timestamp_us = 55000;
    raw.buttons_mask = input::G920Conditioner::kDefaultShiftUpMask;
    (void)cond.condition(raw, hw, &shifts);
    REQUIRE(shifts.shift_up);

    // Disconnect clears velocity & button state
    raw.connected = false;
    snap = cond.condition(raw, hw, &shifts);
    REQUIRE_FALSE(snap.connected);
    REQUIRE(snap.steer_vel_deg_s == 0.0f);

    // HudBuilder handles NaN/huge telemetry, R/N gears, MPH mode, and show_dev_strip=false
    hud::HudConfig hcfg{};
    hcfg.use_mph = true;
    hcfg.show_dev_strip = false;
    hud::HudInput hin{};
    hin.telemetry.gear = -1;
    hin.telemetry.speed_mps = std::numeric_limits<float>::infinity();
    hin.telemetry.engine_rpm = std::numeric_limits<float>::quiet_NaN();
    hin.transmission_mode = sim::TransmissionMode::Automatic;

    adapter::HudDrawList list{};
    hud::HudBuilder::build(hcfg, hin, list);
    REQUIRE(list.count > 5U);
    REQUIRE(list.count <= adapter::HudDrawList::kMaxCommands);

    auto contains_text = [&](const char* needle) {
        for (std::uint16_t i = 0; i < list.count; ++i) {
            if (list.cmds[i].kind == adapter::HudCmdKind::Text &&
                std::string(list.cmds[i].text).find(needle) != std::string::npos) {
                return true;
            }
        }
        return false;
    };
    REQUIRE(contains_text("R"));
    REQUIRE(contains_text("AUTO"));
    REQUIRE(contains_text("MPH"));
    REQUIRE_FALSE(contains_text("SHADOW"));

    hin.telemetry.gear = 0;
    hin.telemetry.speed_mps = 1000.0f; // clamps to 999 MPH
    hud::HudBuilder::build(hcfg, hin, list);
    REQUIRE(contains_text("N"));
    REQUIRE(contains_text("999 MPH"));
}
