#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <limits>
#include <string>
#include <vector>

#include "adapter/mock/mock_game_adapter.hpp"
#include "config/config_store.hpp"
#include "sim_core/drivetrain.hpp"
#include "sim_core/gearbox_fsm.hpp"
#include "sim_core/tire_model.hpp"
#include "sim_core/vehicle_solver.hpp"

using Catch::Approx;
using namespace gta6sim;
using namespace gta6sim::sim;
using namespace gta6sim::adapter;

namespace {

config::CarConfigPod load_gt3_config() {
    config::CarConfigPod cfg{};
    std::string err;
    const auto root = std::filesystem::path(GTA6SIM_SOURCE_DIR) / "configs";
    const bool ok = config::load_car_config_layered(root, "example_gt3_coupe.toml", cfg, err);
    INFO("Config load error: " << err);
    REQUIRE(ok);
    return cfg;
}

bool is_finite_vec3(const math::Vec3& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

void run_tire_sweep(const ITireModel& model,
                    const config::CarConfigPod& cfg,
                    float fz_n,
                    float vy_mps,
                    float kappa_omega_scale,
                    TireOutput& out) {
    TireState st{};
    TireInput in{};
    in.vx_mps = 25.0f;
    in.vy_mps = vy_mps;
    in.radius_m = cfg.tires.radius_front_m;
    in.omega_rad_s = (in.vx_mps / in.radius_m) * kappa_omega_scale;
    in.fz_n = fz_n;
    in.fz_nominal_n = 3500.0f;
    in.cornering_stiffness_n_rad = cfg.tires.cornering_stiffness_front_n_rad;
    in.long_stiffness_n = cfg.tires.long_stiffness_n;
    in.dt_s = kFixedDt;

    for (int i = 0; i < 240; ++i) {
        out = model.evaluate(cfg.tires, cfg.steering, in, st);
    }
}

} // namespace

TEST_CASE("Brush and Pacejka tire models enforce friction circle, load sensitivity, SAT rolloff, and relaxation",
          "[sim_core][tire]") {
    const auto cfg = load_gt3_config();
    BrushTireModel brush;
    PacejkaTireModel pacejka;

    for (const ITireModel* model : {static_cast<const ITireModel*>(&brush),
                                    static_cast<const ITireModel*>(&pacejka)}) {
        // 1. Load sensitivity: effective mu drops as Fz rises above nominal.
        TireOutput out_light{};
        TireOutput out_heavy{};
        run_tire_sweep(*model, cfg, 2000.0f, 2.0f, 1.0f, out_light);
        run_tire_sweep(*model, cfg, 6000.0f, 2.0f, 1.0f, out_heavy);
        REQUIRE(out_light.mu_effective > out_heavy.mu_effective);

        // 2. Combined slip friction circle: adding braking/drive slip cuts lateral Fy.
        TireOutput pure_lat{};
        TireOutput combined_lat{};
        run_tire_sweep(*model, cfg, 3500.0f, 2.5f, 1.0f, pure_lat);
        run_tire_sweep(*model, cfg, 3500.0f, 2.5f, 0.80f, combined_lat);
        REQUIRE(std::abs(combined_lat.fx_long_n) > 1000.0f);
        REQUIRE(std::abs(combined_lat.fy_lat_n) < std::abs(pure_lat.fy_lat_n) * 0.85f);

        // 3. Pneumatic-trail SAT peaks and drops BEFORE peak Fy as slip angle rises.
        float peak_mz = 0.0f;
        float vy_at_peak_mz = 0.0f;
        float peak_fy = 0.0f;
        float vy_at_peak_fy = 0.0f;
        for (int step = 1; step <= 45; ++step) {
            const float vy = static_cast<float>(step) * 0.25f; // up to atan2(11.25, 25) ~ 24 deg
            TireOutput sweep{};
            run_tire_sweep(*model, cfg, 3500.0f, vy, 1.0f, sweep);
            // Signed invariant: +vy (alpha > 0) produces negative Fy and negative restoring SAT.
            REQUIRE(sweep.fy_lat_n < 0.0f);
            REQUIRE(sweep.mz_sat_nm < 0.0f);
            if (std::abs(sweep.mz_sat_nm) > peak_mz) {
                peak_mz = std::abs(sweep.mz_sat_nm);
                vy_at_peak_mz = vy;
            }
            if (std::abs(sweep.fy_lat_n) > peak_fy) {
                peak_fy = std::abs(sweep.fy_lat_n);
                vy_at_peak_fy = vy;
            }
        }
        REQUIRE(peak_mz > 5.0f);
        REQUIRE(vy_at_peak_mz < vy_at_peak_fy);

        TireOutput neg_vy_sweep{};
        run_tire_sweep(*model, cfg, 3500.0f, -2.0f, 1.0f, neg_vy_sweep);
        REQUIRE(neg_vy_sweep.fy_lat_n > 0.0f);
        REQUIRE(neg_vy_sweep.mz_sat_nm > 0.0f);

        // 4. Relaxation-length ODE builds force smoothly on a step slip input.
        TireState rel_state{};
        TireInput rel_in{};
        rel_in.vx_mps = 20.0f;
        rel_in.vy_mps = 0.5f;
        rel_in.radius_m = cfg.tires.radius_front_m;
        rel_in.omega_rad_s = rel_in.vx_mps / rel_in.radius_m;
        rel_in.fz_n = 3500.0f;
        rel_in.fz_nominal_n = 3500.0f;
        rel_in.cornering_stiffness_n_rad = cfg.tires.cornering_stiffness_front_n_rad;
        rel_in.long_stiffness_n = cfg.tires.long_stiffness_n;
        rel_in.dt_s = kFixedDt;

        const TireOutput first = model->evaluate(cfg.tires, cfg.steering, rel_in, rel_state);
        const TireOutput second = model->evaluate(cfg.tires, cfg.steering, rel_in, rel_state);
        TireOutput steady{};
        for (int i = 0; i < 120; ++i) {
            steady = model->evaluate(cfg.tires, cfg.steering, rel_in, rel_state);
        }
        REQUIRE(std::abs(first.fy_lat_n) < std::abs(second.fy_lat_n));
        REQUIRE(std::abs(first.fy_lat_n) < std::abs(steady.fy_lat_n) * 0.35f);

        // 5. Low-speed stability near zero velocity and NaN input hardening.
        TireState low_state{};
        TireInput low_in = rel_in;
        low_in.vx_mps = 0.01f;
        low_in.vy_mps = -0.01f;
        low_in.omega_rad_s = 0.0f;
        for (int i = 0; i < 50; ++i) {
            const TireOutput low_out = model->evaluate(cfg.tires, cfg.steering, low_in, low_state);
            REQUIRE(std::isfinite(low_out.fx_long_n));
            REQUIRE(std::isfinite(low_out.fy_lat_n));
            REQUIRE(std::isfinite(low_out.mz_sat_nm));
            REQUIRE(std::hypot(low_out.fx_long_n, low_out.fy_lat_n) <=
                    low_out.mu_effective * low_in.fz_n + 1.0f);
        }

        TireInput nan_in = rel_in;
        nan_in.vx_mps = std::numeric_limits<float>::quiet_NaN();
        const TireOutput nan_out = model->evaluate(cfg.tires, cfg.steering, nan_in, low_state);
        REQUIRE(nan_out.fx_long_n == 0.0f);
        REQUIRE(nan_out.fy_lat_n == 0.0f);
        REQUIRE(nan_out.mz_sat_nm == 0.0f);
        REQUIRE(std::isfinite(low_state.alpha_lag_rad));
        REQUIRE(std::isfinite(low_state.kappa_lag));
    }
}

TEST_CASE("Pacejka and Brush tire models match small-slip cornering and longitudinal stiffness parity",
          "[sim_core][tire]") {
    const auto cfg = load_gt3_config();
    BrushTireModel brush;
    PacejkaTireModel pacejka;

    TireOutput brush_lat{};
    TireOutput pacejka_lat{};
    run_tire_sweep(brush, cfg, 3500.0f, 0.08f, 1.0f, brush_lat);
    run_tire_sweep(pacejka, cfg, 3500.0f, 0.08f, 1.0f, pacejka_lat);
    REQUIRE(brush_lat.fy_lat_n < -400.0f);
    REQUIRE(pacejka_lat.fy_lat_n < -400.0f);
    const float lat_rel_diff =
        std::abs(pacejka_lat.fy_lat_n - brush_lat.fy_lat_n) / std::abs(brush_lat.fy_lat_n);
    REQUIRE(lat_rel_diff < 0.08f);

    TireOutput brush_long{};
    TireOutput pacejka_long{};
    run_tire_sweep(brush, cfg, 3500.0f, 0.0f, 1.003f, brush_long);
    run_tire_sweep(pacejka, cfg, 3500.0f, 0.0f, 1.003f, pacejka_long);
    REQUIRE(brush_long.fx_long_n > 400.0f);
    REQUIRE(pacejka_long.fx_long_n > 400.0f);
    const float long_rel_diff =
        std::abs(pacejka_long.fx_long_n - brush_long.fx_long_n) / std::abs(brush_long.fx_long_n);
    REQUIRE(long_rel_diff < 0.08f);
}

TEST_CASE("GearboxFsm handles sequential shifts, over-rev rejection, reverse guard, and auto lat-G inhibit",
          "[sim_core][gearbox]") {
    const auto cfg = load_gt3_config();
    GearboxFsm fsm;

    // 1. Sequential upshift ignition cut & completion.
    fsm.reset(1);
    GearboxInput in{};
    in.mode = TransmissionMode::Sequential;
    in.throttle = 1.0f;
    in.engine_rpm = 7800.0f;
    in.vehicle_speed_mps = 22.0f;
    in.shift_up_req = true;

    GearboxOutput out = fsm.step(cfg.drivetrain, in, kFixedDt);
    REQUIRE(out.shifting);
    REQUIRE(out.ignition_cut);
    REQUIRE(out.throttle_override == Approx(0.0f));
    REQUIRE(out.gear == 1);

    in.shift_up_req = false;
    const int shift_steps = static_cast<int>(std::ceil(cfg.drivetrain.shift_time_s / kFixedDt)) + 2;
    for (int i = 0; i < shift_steps; ++i) {
        out = fsm.step(cfg.drivetrain, in, kFixedDt);
    }
    REQUIRE_FALSE(out.shifting);
    REQUIRE_FALSE(out.ignition_cut);
    REQUIRE(out.gear == 2);

    // 2. Downshift over-rev rejection latches overrev_rejected for ~0.35s.
    in.engine_rpm = 7600.0f; // 7600 * (2.95 / 2.12) = 10575 > 8200 * 1.03 = 8446
    in.shift_down_req = true;
    out = fsm.step(cfg.drivetrain, in, kFixedDt);
    REQUIRE_FALSE(out.shifting);
    REQUIRE(out.gear == 2);
    REQUIRE(out.overrev_rejected);

    in.shift_down_req = false;
    for (int i = 0; i < 100; ++i) { // ~0.208s < 0.35s
        out = fsm.step(cfg.drivetrain, in, kFixedDt);
    }
    REQUIRE(out.overrev_rejected);
    for (int i = 0; i < 100; ++i) { // > 0.35s total
        out = fsm.step(cfg.drivetrain, in, kFixedDt);
    }
    REQUIRE_FALSE(out.overrev_rejected);

    // 3. Valid downshift triggers auto-blip matching wheel speed.
    in.engine_rpm = 4500.0f; // 4500 * (2.95 / 2.12) = 6262 < 8446
    in.shift_down_req = true;
    out = fsm.step(cfg.drivetrain, in, kFixedDt);
    REQUIRE(out.shifting);
    REQUIRE(out.auto_blip);
    REQUIRE(out.throttle_override > 0.25f);
    in.shift_down_req = false;
    for (int i = 0; i < shift_steps; ++i) {
        out = fsm.step(cfg.drivetrain, in, kFixedDt);
    }
    REQUIRE(out.gear == 1);

    // 4. Reverse guard: blocked without low speed + brake > 0.15.
    fsm.reset(0);
    in = GearboxInput{};
    in.mode = TransmissionMode::Sequential;
    in.vehicle_speed_mps = 3.0f;
    in.brake = 0.5f;
    in.shift_down_req = true;
    out = fsm.step(cfg.drivetrain, in, kFixedDt);
    REQUIRE(out.gear == 0);
    REQUIRE_FALSE(out.shifting);

    in.shift_down_req = false;
    (void)fsm.step(cfg.drivetrain, in, kFixedDt);
    in.vehicle_speed_mps = 0.2f;
    in.brake = 0.4f;
    in.shift_down_req = true;
    out = fsm.step(cfg.drivetrain, in, kFixedDt);
    REQUIRE(out.shifting);
    in.shift_down_req = false;
    for (int i = 0; i < shift_steps; ++i) {
        out = fsm.step(cfg.drivetrain, in, kFixedDt);
    }
    REQUIRE(out.gear == -1);

    // 5. Automatic mode: mid-corner lateral-G upshift inhibit & hysteresis.
    fsm.reset(2);
    GearboxInput auto_in{};
    auto_in.mode = TransmissionMode::Automatic;
    auto_in.throttle = 0.7f;
    auto_in.engine_rpm = cfg.drivetrain.redline_rpm * 0.90f; // Above upshift threshold
    auto_in.lat_accel_mps2 = 7.0f; // > 5.5 m/s^2 -> inhibit upshift
    auto_in.vehicle_speed_mps = 28.0f;
    out = fsm.step(cfg.drivetrain, auto_in, kFixedDt);
    REQUIRE_FALSE(out.shifting);
    REQUIRE(out.gear == 2);

    // Straightening out allows upshift.
    auto_in.lat_accel_mps2 = 1.0f;
    out = fsm.step(cfg.drivetrain, auto_in, kFixedDt);
    REQUIRE(out.shifting);
    for (int i = 0; i < shift_steps; ++i) {
        out = fsm.step(cfg.drivetrain, auto_in, kFixedDt);
    }
    REQUIRE(out.gear == 3);

    // 6. Locked-wheel high-speed downshift must still reject over-rev via vehicle speed projection.
    fsm.reset(2);
    GearboxInput lock_in{};
    lock_in.mode = TransmissionMode::Sequential;
    lock_in.driveline_wheel_omega_rad_s = 0.0f;
    lock_in.engine_rpm = 1200.0f;
    lock_in.vehicle_speed_mps = 50.0f;
    lock_in.driven_wheel_radius_m = cfg.tires.radius_rear_m;
    lock_in.shift_down_req = true;
    out = fsm.step(cfg.drivetrain, lock_in, kFixedDt);
    REQUIRE_FALSE(out.shifting);
    REQUIRE(out.gear == 2);
    REQUIRE(out.overrev_rejected);

    // 7. Automatic mode 0 -> 1 guard blocks shifting into Drive while reversing fast.
    fsm.reset(0);
    GearboxInput rev_auto{};
    rev_auto.mode = TransmissionMode::Automatic;
    rev_auto.vehicle_speed_mps = -5.0f;
    rev_auto.shift_up_req = true;
    out = fsm.step(cfg.drivetrain, rev_auto, kFixedDt);
    REQUIRE_FALSE(out.shifting);
    REQUIRE(out.gear == 0);
}

TEST_CASE("Drivetrain models Open/LSD/Locked differentials and ABS slip regulation",
          "[sim_core][drivetrain]") {
    auto cfg = load_gt3_config();

    // 1. Differential split under asymmetric wheel speeds (left spinning faster than right).
    const float input_torque = 500.0f;
    const float omega_l = 80.0f;
    const float omega_r = 70.0f;

    cfg.drivetrain.diff_type = config::DiffType::Open;
    const auto [open_l, open_r] =
        Drivetrain::split_differential(cfg.drivetrain, input_torque, omega_l, omega_r);
    REQUIRE(open_l == Approx(250.0f));
    REQUIRE(open_r == Approx(250.0f));

    cfg.drivetrain.diff_type = config::DiffType::LSD;
    const auto [lsd_l, lsd_r] =
        Drivetrain::split_differential(cfg.drivetrain, input_torque, omega_l, omega_r);
    REQUIRE(lsd_l + lsd_r == Approx(input_torque));
    REQUIRE(lsd_r > lsd_l);
    REQUIRE(lsd_r > open_r);

    cfg.drivetrain.diff_type = config::DiffType::Locked;
    const auto [lock_l, lock_r] =
        Drivetrain::split_differential(cfg.drivetrain, input_torque, omega_l, omega_r);
    REQUIRE(lock_l + lock_r == Approx(input_torque));
    REQUIRE(lock_r > lsd_r);

    // 1b. LSD preload at zero input torque, coast lock < power lock, and reverse power sign check.
    cfg.drivetrain.diff_type = config::DiffType::LSD;
    const auto [pre_l, pre_r] =
        Drivetrain::split_differential(cfg.drivetrain, 0.0f, omega_l, omega_r);
    REQUIRE(pre_l + pre_r == Approx(0.0f));
    REQUIRE(pre_r > 20.0f);
    REQUIRE(pre_l < -20.0f);

    const auto [pwr_l, pwr_r] =
        Drivetrain::split_differential(cfg.drivetrain, 300.0f, omega_l, omega_r);
    const auto [cst_l, cst_r] =
        Drivetrain::split_differential(cfg.drivetrain, -300.0f, omega_l, omega_r);
    REQUIRE(cst_l + cst_r == Approx(-300.0f));
    REQUIRE((cst_r - cst_l) < (pwr_r - pwr_l));

    // Accelerating in reverse (negative torque * negative wheel sum >= 0) uses lsd_power_lock.
    const auto [rev_l, rev_r] =
        Drivetrain::split_differential(cfg.drivetrain, -300.0f, -omega_l, -omega_r);
    REQUIRE(rev_l + rev_r == Approx(-300.0f));
    REQUIRE(std::abs(rev_r - rev_l) == Approx(pwr_r - pwr_l));

    // 2. ABS bounds braking slip and modulates brake torque under full braking.
    MockGameAdapter adapter(cfg);
    adapter.reset_on_ground(30.0f, GroundProfile::flat());
    VehicleSolver solver;
    solver.reset(cfg, 30.0f, 4);

    input::WheelInputSnapshot full_brake{};
    full_brake.connected = true;
    full_brake.brake_norm = 1.0f;

    bool saw_abs_active = false;
    float min_slip_ratio = 0.0f;
    for (int i = 0; i < 480; ++i) {
        VehicleSnapshot snap{};
        adapter.poll_snapshot(snap);
        const auto res =
            solver.step_fixed(cfg, snap, full_brake, PhysicsMode::TireForceReplace);
        adapter.submit_physics(res.physics_cmd);
        adapter.submit_drivetrain(res.drivetrain_cmd);
        adapter.advance(kFixedDt);

        if (res.telemetry.speed_mps > 5.0f) {
            for (std::size_t w = 0; w < 4; ++w) {
                saw_abs_active = saw_abs_active || res.telemetry.abs_active[w];
                min_slip_ratio = std::min(min_slip_ratio, res.telemetry.slip_ratio[w]);
            }
        }
    }
    REQUIRE(saw_abs_active);
    REQUIRE(min_slip_ratio > -0.35f); // ABS prevents full wheel lock (-1.0)

    // 3. Contrast with ABS disabled: wheels lock up under full braking.
    cfg.brakes.abs_enabled = false;
    adapter.set_config(cfg);
    adapter.reset_on_ground(30.0f, GroundProfile::flat());
    solver.reset(cfg, 30.0f, 4);
    bool no_abs_active = false;
    float min_slip_no_abs = 0.0f;
    for (int i = 0; i < 480; ++i) {
        VehicleSnapshot snap{};
        adapter.poll_snapshot(snap);
        const auto res =
            solver.step_fixed(cfg, snap, full_brake, PhysicsMode::TireForceReplace);
        adapter.submit_physics(res.physics_cmd);
        adapter.submit_drivetrain(res.drivetrain_cmd);
        adapter.advance(kFixedDt);

        if (res.telemetry.speed_mps > 5.0f) {
            for (std::size_t w = 0; w < 4; ++w) {
                no_abs_active = no_abs_active || res.telemetry.abs_active[w];
                min_slip_no_abs = std::min(min_slip_no_abs, res.telemetry.slip_ratio[w]);
            }
        }
    }
    REQUIRE_FALSE(no_abs_active);
    REQUIRE(min_slip_no_abs < -0.85f);
}

TEST_CASE("First-gear WOT launch has smooth clutch and LSD response without 240 Hz chatter",
          "[sim_core][drivetrain]") {
    const auto cfg = load_gt3_config();
    MockGameAdapter adapter(cfg);
    adapter.reset_on_ground(0.0f, GroundProfile::flat());
    VehicleSolver solver;
    solver.reset(cfg, 0.0f, 1);

    input::WheelInputSnapshot wot{};
    wot.connected = true;
    wot.throttle_norm = 1.0f;

    float prev_rpm = 0.0f;
    float prev_d_rpm = 0.0f;
    float prev_omega_rl = 0.0f;
    float prev_d_omega_rl = 0.0f;
    bool prev_rpm_flipped = false;
    bool prev_omega_flipped = false;
    int rpm_sign_flips = 0;
    int omega_sign_flips = 0;
    int consecutive_nyquist_flips = 0;

    for (int i = 0; i < 720; ++i) {
        VehicleSnapshot snap{};
        adapter.poll_snapshot(snap);
        const auto res = solver.step_fixed(cfg, snap, wot, PhysicsMode::TireForceReplace);
        adapter.submit_physics(res.physics_cmd);
        adapter.submit_drivetrain(res.drivetrain_cmd);
        adapter.advance(kFixedDt);

        REQUIRE(std::isfinite(res.telemetry.engine_rpm));
        REQUIRE(std::isfinite(res.telemetry.wheel_omega_rad_s[2]));
        REQUIRE(std::isfinite(res.telemetry.wheel_omega_rad_s[3]));
        REQUIRE(std::abs(res.telemetry.wheel_omega_rad_s[2] - res.telemetry.wheel_omega_rad_s[3]) <
                0.05f);

        const float d_rpm = res.telemetry.engine_rpm - prev_rpm;
        const float d_omega_rl = res.telemetry.wheel_omega_rad_s[2] - prev_omega_rl;
        if (i >= 100) {
            const bool rpm_flip = (d_rpm * prev_d_rpm < -1.0f);
            const bool omega_flip = (d_omega_rl * prev_d_omega_rl < -1e-4f);
            if (rpm_flip) {
                ++rpm_sign_flips;
                if (prev_rpm_flipped) {
                    ++consecutive_nyquist_flips;
                }
            }
            if (omega_flip) {
                ++omega_sign_flips;
                if (prev_omega_flipped) {
                    ++consecutive_nyquist_flips;
                }
            }
            prev_rpm_flipped = rpm_flip;
            prev_omega_flipped = omega_flip;
        }
        prev_rpm = res.telemetry.engine_rpm;
        prev_d_rpm = d_rpm;
        prev_omega_rl = res.telemetry.wheel_omega_rad_s[2];
        prev_d_omega_rl = d_omega_rl;
    }

    REQUIRE(consecutive_nyquist_flips == 0);
    REQUIRE(rpm_sign_flips <= 10);
    REQUIRE(omega_sign_flips <= 10);
    REQUIRE(solver.last_result().telemetry.speed_mps > 8.0f);
}

TEST_CASE("VehicleSolver respects PhysicsMode output contracts", "[sim_core][solver]") {
    const auto cfg = load_gt3_config();
    MockGameAdapter adapter(cfg);
    adapter.reset_on_ground(25.0f, GroundProfile::flat());

    VehicleSnapshot snap{};
    adapter.poll_snapshot(snap);
    input::WheelInputSnapshot in{};
    in.connected = true;
    in.steer_norm = 0.2f;
    in.throttle_norm = 0.5f;

    VehicleSolver solver;
    solver.reset(cfg, 25.0f, 3);
    const auto shadow = solver.step_fixed(cfg, snap, in, PhysicsMode::ShadowTelemetry);
    REQUIRE(shadow.physics_cmd.mode == PhysicsMode::ShadowTelemetry);
    REQUIRE_FALSE(shadow.physics_cmd.suppress_native_tire_forces);
    REQUIRE(shadow.physics_cmd.external_force_world.length_sq() == Approx(0.0f));
    REQUIRE(shadow.physics_cmd.external_torque_local.length_sq() == Approx(0.0f));

    solver.reset(cfg, 25.0f, 3);
    const auto augment = solver.step_fixed(cfg, snap, in, PhysicsMode::HandlingPlusAugment);
    REQUIRE(augment.physics_cmd.mode == PhysicsMode::HandlingPlusAugment);
    REQUIRE_FALSE(augment.physics_cmd.suppress_native_tire_forces);
    REQUIRE(augment.physics_cmd.external_force_world.length() > 100.0f); // Aero drag + downforce
    REQUIRE(augment.physics_cmd.wheel_force_local[0].length_sq() == Approx(0.0f));

    solver.reset(cfg, 25.0f, 3);
    const auto replace = solver.step_fixed(cfg, snap, in, PhysicsMode::TireForceReplace);
    REQUIRE(replace.physics_cmd.mode == PhysicsMode::TireForceReplace);
    REQUIRE(replace.physics_cmd.suppress_native_tire_forces);
    REQUIRE(replace.physics_cmd.wheel_force_local[0].length() > 100.0f);
}

TEST_CASE("Unbraked low-speed free-wheel stability has zero spin chatter", "[sim_core][solver]") {
    const auto cfg = load_gt3_config();

    for (float init_speed : {0.0f, 0.5f}) {
        MockGameAdapter adapter(cfg);
        adapter.reset_on_ground(init_speed, GroundProfile::flat());
        VehicleSolver solver;
        solver.reset(cfg, init_speed, 0); // Neutral, unbraked free-rolling wheels

        input::WheelInputSnapshot coast{};
        coast.connected = true;

        std::array<float, 4> prev_omega = solver.drivetrain().state().wheel_omega;
        for (int i = 0; i < 480; ++i) {
            VehicleSnapshot snap{};
            adapter.poll_snapshot(snap);
            const auto res =
                solver.step_fixed(cfg, snap, coast, PhysicsMode::TireForceReplace);
            adapter.submit_physics(res.physics_cmd);
            adapter.submit_drivetrain(res.drivetrain_cmd);
            adapter.advance(kFixedDt);

            for (std::size_t w = 0; w < 4; ++w) {
                const float om = res.telemetry.wheel_omega_rad_s[w];
                REQUIRE(std::isfinite(om));
                REQUIRE(std::abs(om) < 3.0f);
                REQUIRE(std::abs(om - prev_omega[w]) < 0.25f);
                prev_omega[w] = om;
            }
            if (init_speed == 0.0f) {
                for (float om : res.telemetry.wheel_omega_rad_s) {
                    REQUIRE(std::abs(om) < 0.05f);
                }
            }
        }
    }
}

TEST_CASE("Closed-loop 6-DOF maneuver: 15% slope standstill hold", "[sim_core][maneuver]") {
    const auto cfg = load_gt3_config();
    MockGameAdapter adapter(cfg);
    adapter.reset_on_ground(0.0f, GroundProfile::slope_grade(0.15f));

    VehicleSolver solver;
    solver.reset(cfg, 0.0f, 1);

    const math::Vec3 start_pos = adapter.current_snapshot().world_pos;
    input::WheelInputSnapshot in{};
    in.connected = true;
    in.brake_norm = 1.0f;

    for (int i = 0; i < 480 * 3; ++i) {
        VehicleSnapshot snap{};
        adapter.poll_snapshot(snap);
        const auto res = solver.step_fixed(cfg, snap, in, PhysicsMode::TireForceReplace);
        adapter.submit_physics(res.physics_cmd);
        adapter.submit_drivetrain(res.drivetrain_cmd);
        adapter.advance(kFixedDt);
    }

    const auto& end_snap = adapter.current_snapshot();
    REQUIRE(is_finite_vec3(end_snap.world_pos));
    REQUIRE(is_finite_vec3(end_snap.linear_vel_world));
    const float displacement = (end_snap.world_pos - start_pos).length();
    REQUIRE(displacement < 0.03f);
    REQUIRE(end_snap.speed_mps < 0.05f);
}

TEST_CASE("Closed-loop 6-DOF maneuver: skidpad and ARB understeer/oversteer balance",
          "[sim_core][maneuver]") {
    struct SkidpadSummary {
        float mean_abs_yaw = 0.0f;
        float mean_yaw = 0.0f;
        float mean_lat_accel = 0.0f;
        float mean_fz_fl = 0.0f;
        float mean_fz_fr = 0.0f;
        float mean_rack_torque = 0.0f;
        float mean_roll_rad = 0.0f;
    };

    auto run_skidpad = [](float arb_front, float arb_rear) -> SkidpadSummary {
        auto cfg = load_gt3_config();
        cfg.suspension.arb_front_nm_rad = arb_front;
        cfg.suspension.arb_rear_nm_rad = arb_rear;

        MockGameAdapter adapter(cfg);
        adapter.reset_on_ground(22.0f, GroundProfile::flat());
        VehicleSolver solver;
        solver.reset(cfg, 22.0f, 3);

        input::WheelInputSnapshot in{};
        in.connected = true;
        in.steer_norm = 0.24f; // Steer right -> negative yaw rate, +lat accel, FL outer load
        in.throttle_norm = 0.40f;

        SkidpadSummary sum{};
        int count = 0;
        for (int i = 0; i < 480 * 4; ++i) {
            VehicleSnapshot snap{};
            adapter.poll_snapshot(snap);
            const auto res = solver.step_fixed(cfg, snap, in, PhysicsMode::TireForceReplace);
            adapter.submit_physics(res.physics_cmd);
            adapter.submit_drivetrain(res.drivetrain_cmd);
            adapter.advance(kFixedDt);

            REQUIRE(std::isfinite(res.telemetry.yaw_rate_rad_s));
            if (i >= 480 * 2) {
                sum.mean_abs_yaw += std::abs(res.telemetry.yaw_rate_rad_s);
                sum.mean_yaw += res.telemetry.yaw_rate_rad_s;
                sum.mean_lat_accel += res.telemetry.lat_accel_mps2;
                sum.mean_fz_fl += res.telemetry.fz_n[0];
                sum.mean_fz_fr += res.telemetry.fz_n[1];
                sum.mean_rack_torque += res.sat.rack_torque_nm;
                // Yaw-invariant body roll: right turn compresses left side (+right.z > 0).
                const float right_z =
                    adapter.current_snapshot().world_rot.rotate({1.0f, 0.0f, 0.0f}).z;
                sum.mean_roll_rad += std::asin(math::clamp(right_z, -1.0f, 1.0f));
                ++count;
            }
        }
        const float inv = 1.0f / static_cast<float>(count);
        sum.mean_abs_yaw *= inv;
        sum.mean_yaw *= inv;
        sum.mean_lat_accel *= inv;
        sum.mean_fz_fl *= inv;
        sum.mean_fz_fr *= inv;
        sum.mean_rack_torque *= inv;
        sum.mean_roll_rad *= inv;
        return sum;
    };

    const SkidpadSummary stiff_front = run_skidpad(80000.0f, 10000.0f);
    const SkidpadSummary stiff_rear = run_skidpad(10000.0f, 80000.0f);

    REQUIRE(stiff_front.mean_abs_yaw > 0.15f);
    REQUIRE(stiff_rear.mean_abs_yaw > stiff_front.mean_abs_yaw);

    // Explicit signed invariants for +steer_norm (right turn):
    for (const auto& s : {stiff_front, stiff_rear}) {
        REQUIRE(s.mean_yaw < -0.15f);
        REQUIRE(s.mean_lat_accel > 5.0f);
        REQUIRE(s.mean_fz_fl > s.mean_fz_fr);
        REQUIRE(s.mean_rack_torque > 10.0f);
        REQUIRE(s.mean_roll_rad > 0.005f);
    }
}

TEST_CASE("Closed-loop 6-DOF maneuver: step-steer stability and finite SAT",
          "[sim_core][maneuver]") {
    const auto cfg = load_gt3_config();
    MockGameAdapter adapter(cfg);
    adapter.reset_on_ground(28.0f, GroundProfile::flat());

    VehicleSolver solver;
    solver.reset(cfg, 28.0f, 4);

    float max_yaw_rate = 0.0f;
    float max_abs_rack_torque = 0.0f;
    SolverStepResult last_res{};

    for (int i = 0; i < 480 * 3; ++i) {
        VehicleSnapshot snap{};
        adapter.poll_snapshot(snap);

        input::WheelInputSnapshot in{};
        in.connected = true;
        in.steer_norm = (i >= 240) ? -0.26f : 0.0f; // Step left steer
        in.throttle_norm = 0.25f;

        last_res = solver.step_fixed(cfg, snap, in, PhysicsMode::TireForceReplace);
        adapter.submit_physics(last_res.physics_cmd);
        adapter.submit_drivetrain(last_res.drivetrain_cmd);
        adapter.advance(kFixedDt);

        REQUIRE(std::isfinite(last_res.telemetry.yaw_rate_rad_s));
        REQUIRE(std::isfinite(last_res.sat.rack_torque_nm));
        max_yaw_rate = std::max(max_yaw_rate, std::abs(last_res.telemetry.yaw_rate_rad_s));
        max_abs_rack_torque = std::max(max_abs_rack_torque, std::abs(last_res.sat.rack_torque_nm));
    }

    const auto& end_snap = adapter.current_snapshot();
    const math::Vec3 up = end_snap.world_rot.rotate({0.0f, 0.0f, 1.0f});
    REQUIRE(up.z > 0.90f);
    REQUIRE(max_yaw_rate > 0.2f);
    REQUIRE(max_yaw_rate < 2.5f);
    REQUIRE(max_abs_rack_torque > 20.0f);
    // Explicit signed invariants for -steer_norm (left turn):
    REQUIRE(last_res.telemetry.yaw_rate_rad_s > 0.2f);
    REQUIRE(last_res.telemetry.lat_accel_mps2 < -5.0f);
    REQUIRE(last_res.telemetry.fz_n[1] > last_res.telemetry.fz_n[0]);
    REQUIRE(last_res.sat.rack_torque_nm < -10.0f);
    REQUIRE(up.x > 0.005f);
}

TEST_CASE("Closed-loop 6-DOF maneuver: trail-braking forward load transfer and cornering",
          "[sim_core][maneuver]") {
    const auto cfg = load_gt3_config();
    MockGameAdapter adapter(cfg);
    adapter.reset_on_ground(26.0f, GroundProfile::flat());

    VehicleSolver solver;
    solver.reset(cfg, 26.0f, 3);

    float coast_fz_front = 0.0f;
    float coast_fz_rear = 0.0f;
    float brake_fz_front = 0.0f;
    float brake_fz_rear = 0.0f;

    for (int i = 0; i < 480 * 2; ++i) {
        VehicleSnapshot snap{};
        adapter.poll_snapshot(snap);

        input::WheelInputSnapshot in{};
        in.connected = true;
        in.steer_norm = 0.22f;
        if (i < 360) {
            in.throttle_norm = 0.15f;
        } else {
            in.brake_norm = math::clamp(static_cast<float>(i - 360) / 240.0f, 0.0f, 0.65f);
        }

        const auto res = solver.step_fixed(cfg, snap, in, PhysicsMode::TireForceReplace);
        adapter.submit_physics(res.physics_cmd);
        adapter.submit_drivetrain(res.drivetrain_cmd);
        adapter.advance(kFixedDt);

        REQUIRE(std::isfinite(res.telemetry.yaw_rate_rad_s));
        if (i == 350) {
            coast_fz_front = res.telemetry.fz_n[0] + res.telemetry.fz_n[1];
            coast_fz_rear = res.telemetry.fz_n[2] + res.telemetry.fz_n[3];
        }
        if (i == 700) {
            brake_fz_front = res.telemetry.fz_n[0] + res.telemetry.fz_n[1];
            brake_fz_rear = res.telemetry.fz_n[2] + res.telemetry.fz_n[3];
        }
    }

    REQUIRE(brake_fz_front > coast_fz_front + 500.0f);
    REQUIRE(brake_fz_rear < coast_fz_rear - 500.0f);
    REQUIRE(brake_fz_front > brake_fz_rear);
    REQUIRE(adapter.current_snapshot().speed_mps < 20.0f);
    const math::Vec3 up =
        adapter.current_snapshot().world_rot.rotate({0.0f, 0.0f, 1.0f});
    REQUIRE(up.z > 0.90f);
}

TEST_CASE("Closed-loop 6-DOF maneuver: 0.08m kerb strike at 25 m/s remains upright and stable",
          "[sim_core][maneuver]") {
    const auto cfg = load_gt3_config();
    MockGameAdapter adapter(cfg);
    adapter.reset_on_ground(25.0f, GroundProfile::kerb(15.0f, 18.0f, 0.08f));

    VehicleSolver solver;
    solver.reset(cfg, 25.0f, 4);

    float min_up_z = 1.0f;
    float max_front_fz = 0.0f;

    for (int i = 0; i < 480 * 2; ++i) {
        VehicleSnapshot snap{};
        adapter.poll_snapshot(snap);

        input::WheelInputSnapshot in{};
        in.connected = true;
        in.throttle_norm = 0.15f;

        const auto res = solver.step_fixed(cfg, snap, in, PhysicsMode::TireForceReplace);
        adapter.submit_physics(res.physics_cmd);
        adapter.submit_drivetrain(res.drivetrain_cmd);
        adapter.advance(kFixedDt);

        for (float fz : res.telemetry.fz_n) {
            REQUIRE(std::isfinite(fz));
            max_front_fz = std::max(max_front_fz, fz);
        }
        const math::Vec3 up =
            adapter.current_snapshot().world_rot.rotate({0.0f, 0.0f, 1.0f});
        min_up_z = std::min(min_up_z, up.z);
    }

    REQUIRE(min_up_z > 0.90f);
    REQUIRE(max_front_fz > 4000.0f); // Actually struck kerb
    REQUIRE(max_front_fz < 35000.0f); // Realistic peak load without discontinuity spike
    REQUIRE(std::abs(adapter.current_snapshot().angular_vel_local.x) < 1.0f);
}

TEST_CASE("Closed-loop 6-DOF maneuver: full-throttle acceleration and sequential upshifts 1->3+",
          "[sim_core][maneuver]") {
    const auto cfg = load_gt3_config();
    MockGameAdapter adapter(cfg);
    adapter.reset_on_ground(0.0f, GroundProfile::flat());

    VehicleSolver solver;
    solver.reset(cfg, 0.0f, 1);

    std::int8_t max_gear = 1;
    std::vector<float> speed_samples;
    bool prev_trigger = false;
    bool was_shifting = false;
    int post_shift_window = 0;
    float shift_start_rpm = 0.0f;
    float post_shift_min_rpm = 0.0f;
    int rpm_drop_events = 0;

    for (int i = 0; i < 480 * 7; ++i) {
        VehicleSnapshot snap{};
        adapter.poll_snapshot(snap);

        input::WheelInputSnapshot in{};
        in.connected = true;
        in.throttle_norm = 1.0f;

        const auto& last = solver.last_result().telemetry;
        const bool want_shift =
            (last.engine_rpm >= cfg.drivetrain.redline_rpm * 0.94f) &&
            (last.gear >= 1 && last.gear < static_cast<std::int8_t>(cfg.drivetrain.gear_count));

        DriverControlAux aux{};
        aux.transmission_mode = TransmissionMode::Sequential;
        aux.shift_up = want_shift && !prev_trigger;
        prev_trigger = want_shift;

        const auto res =
            solver.step_fixed(cfg, snap, in, PhysicsMode::TireForceReplace, aux);
        adapter.submit_physics(res.physics_cmd);
        adapter.submit_drivetrain(res.drivetrain_cmd);
        adapter.advance(kFixedDt);

        max_gear = std::max(max_gear, res.telemetry.gear);
        const bool is_shifting = solver.gearbox().state().shifting;
        if (is_shifting && !was_shifting) {
            shift_start_rpm = res.telemetry.engine_rpm;
            post_shift_min_rpm = res.telemetry.engine_rpm;
            post_shift_window = 40;
        } else if (post_shift_window > 0) {
            post_shift_min_rpm = std::min(post_shift_min_rpm, res.telemetry.engine_rpm);
            --post_shift_window;
            if (post_shift_window == 0 && (shift_start_rpm - post_shift_min_rpm > 800.0f)) {
                ++rpm_drop_events;
            }
        }
        was_shifting = is_shifting;

        if (i % 240 == 239) {
            speed_samples.push_back(res.telemetry.speed_mps);
        }
    }

    REQUIRE(max_gear >= 3);
    REQUIRE(rpm_drop_events >= 2);
    REQUIRE(speed_samples.back() > 40.0f);
    for (std::size_t i = 1; i < speed_samples.size(); ++i) {
        REQUIRE(speed_samples[i] > speed_samples[i - 1]);
    }
}
