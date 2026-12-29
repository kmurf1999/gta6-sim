#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>

#include "adapter/mock/mock_game_adapter.hpp"
#include "config/config_store.hpp"
#include "sim_core/vehicle_solver.hpp"

namespace {

namespace fs = std::filesystem;
using namespace gta6sim;

void print_usage(const char* prog) {
    std::cout << "Usage: " << prog << " [options]\n"
              << "  --config <path>      Car config TOML (default: configs/cars/example_gt3_coupe.toml)\n"
              << "  --maneuver <name>    skidpad | step_steer | trail_brake | slope_hold | accel_shift | kerb_strike\n"
              << "  --csv <path>         Optional output CSV telemetry path\n"
              << "  --help               Show this help\n";
}

bool load_config_from_arg(const std::string& arg, config::CarConfigPod& out, std::string& err) {
    const fs::path p(arg);
    const fs::path parent = p.parent_path();
    if (!parent.empty() && (parent.filename() == "cars" || parent.filename() == "classes")) {
        const fs::path root = parent.parent_path();
        if (!root.empty() && fs::exists(root / "global_defaults.toml")) {
            return config::load_car_config_layered(root, p.filename().string(), out, err);
        }
    }
    if (fs::exists("configs/global_defaults.toml")) {
        return config::load_car_config_layered("configs", arg, out, err);
    }
    err = "Unable to locate configs/global_defaults.toml relative to working directory or --config";
    return false;
}

} // namespace

int main(int argc, char** argv) {
    std::string config_arg = "configs/cars/example_gt3_coupe.toml";
    std::string maneuver = "skidpad";
    std::string csv_path;

    for (int i = 1; i < argc; ++i) {
        const std::string flag = argv[i];
        if (flag == "--help" || flag == "-h") {
            print_usage(argv[0]);
            return 0;
        }
        if (flag == "--config" && i + 1 < argc) {
            config_arg = argv[++i];
        } else if (flag == "--maneuver" && i + 1 < argc) {
            maneuver = argv[++i];
        } else if (flag == "--csv" && i + 1 < argc) {
            csv_path = argv[++i];
        } else {
            std::cerr << "Unknown or incomplete argument: " << flag << "\n";
            print_usage(argv[0]);
            return 1;
        }
    }

    config::CarConfigPod cfg{};
    std::string err;
    if (!load_config_from_arg(config_arg, cfg, err)) {
        std::cerr << "Config error: " << err << "\n";
        return 1;
    }

    std::ofstream csv;
    if (!csv_path.empty()) {
        csv.open(csv_path, std::ios::trunc);
        if (!csv.is_open()) {
            std::cerr << "Failed to open CSV output: " << csv_path << "\n";
            return 1;
        }
        csv << "t_s,speed_mps,lat_g,long_g,yaw_rate_rad_s,gear,engine_rpm,"
               "fz_fl,fz_fr,fz_rl,fz_rr,fx_fl,fy_fl,rack_torque_nm\n";
    }

    adapter::GroundProfile ground = adapter::GroundProfile::flat();
    float init_speed = 0.0f;
    std::int8_t init_gear = 1;
    double duration_s = 4.0;

    if (maneuver == "skidpad") {
        init_speed = 22.0f;
        init_gear = 3;
        duration_s = 5.0;
    } else if (maneuver == "step_steer") {
        init_speed = 28.0f;
        init_gear = 4;
        duration_s = 4.0;
    } else if (maneuver == "trail_brake") {
        init_speed = 26.0f;
        init_gear = 3;
        duration_s = 3.0;
    } else if (maneuver == "slope_hold") {
        ground = adapter::GroundProfile::slope_grade(0.15f);
        init_speed = 0.0f;
        init_gear = 1;
        duration_s = 3.0;
    } else if (maneuver == "accel_shift") {
        init_speed = 0.0f;
        init_gear = 1;
        duration_s = 8.0;
    } else if (maneuver == "kerb_strike") {
        ground = adapter::GroundProfile::kerb(15.0f, 18.0f, 0.08f);
        init_speed = 25.0f;
        init_gear = 4;
        duration_s = 2.5;
    } else {
        std::cerr << "Unknown maneuver: " << maneuver << "\n";
        return 1;
    }

    adapter::MockGameAdapter adapter(cfg);
    adapter.reset_on_ground(init_speed, ground);
    sim::VehicleSolver solver;
    solver.reset(cfg, init_speed, init_gear);

    const math::Vec3 start_pos = adapter.current_snapshot().world_pos;
    const std::uint64_t total_steps =
        static_cast<std::uint64_t>(std::llround(duration_s * static_cast<double>(sim::kPhysicsHz)));

    float peak_lat_g = 0.0f;
    float peak_long_g = 0.0f;
    float max_yaw_rate = 0.0f;
    std::int8_t max_gear = init_gear;
    float min_fz = 1e9f;
    float max_fz = 0.0f;
    float min_up_z = 1.0f;
    float max_roll_deg = 0.0f;
    float max_pitch_deg = 0.0f;

    sim::SolverStepResult last_res{};
    bool prev_shift_trigger = false;

    for (std::uint64_t step_idx = 0; step_idx < total_steps; ++step_idx) {
        const float t = static_cast<float>(step_idx) * sim::kFixedDt;
        adapter::VehicleSnapshot snap{};
        adapter.poll_snapshot(snap);

        input::WheelInputSnapshot in{};
        in.connected = true;
        sim::DriverControlAux aux{};

        if (maneuver == "skidpad") {
            const float ramp = math::clamp(t / 0.6f, 0.0f, 1.0f);
            in.steer_norm = 0.22f * ramp;
            in.throttle_norm = 0.38f;
            aux.transmission_mode = sim::TransmissionMode::Sequential;
        } else if (maneuver == "step_steer") {
            in.steer_norm = (t >= 0.5f) ? 0.28f : 0.0f;
            in.throttle_norm = 0.25f;
            aux.transmission_mode = sim::TransmissionMode::Sequential;
        } else if (maneuver == "trail_brake") {
            in.steer_norm = 0.22f * math::clamp(t / 0.4f, 0.0f, 1.0f);
            if (t < 1.0f) {
                in.throttle_norm = 0.25f;
            } else {
                in.brake_norm = math::clamp((t - 1.0f) / 0.8f, 0.0f, 0.65f);
            }
            aux.transmission_mode = sim::TransmissionMode::Sequential;
        } else if (maneuver == "slope_hold") {
            in.brake_norm = 1.0f;
            aux.transmission_mode = sim::TransmissionMode::Sequential;
        } else if (maneuver == "accel_shift") {
            in.throttle_norm = 1.0f;
            aux.transmission_mode = sim::TransmissionMode::Sequential;
            const bool want_shift = (last_res.telemetry.engine_rpm >= cfg.drivetrain.redline_rpm * 0.94f) &&
                                    (last_res.telemetry.gear < static_cast<std::int8_t>(cfg.drivetrain.gear_count));
            aux.shift_up = want_shift && !prev_shift_trigger;
            prev_shift_trigger = want_shift;
        } else if (maneuver == "kerb_strike") {
            in.throttle_norm = 0.18f;
            aux.transmission_mode = sim::TransmissionMode::Sequential;
        }

        last_res = solver.step_fixed(cfg, snap, in, adapter::PhysicsMode::TireForceReplace, aux);
        adapter.submit_physics(last_res.physics_cmd);
        adapter.submit_drivetrain(last_res.drivetrain_cmd);
        adapter.advance(sim::kFixedDt);

        const auto& tel = last_res.telemetry;
        peak_lat_g = std::max(peak_lat_g, std::abs(tel.lat_accel_mps2) / sim::kGravity);
        peak_long_g = std::max(peak_long_g, std::abs(tel.long_accel_mps2) / sim::kGravity);
        max_yaw_rate = std::max(max_yaw_rate, std::abs(tel.yaw_rate_rad_s));
        max_gear = std::max(max_gear, tel.gear);
        for (float fz : tel.fz_n) {
            min_fz = std::min(min_fz, fz);
            max_fz = std::max(max_fz, fz);
        }
        const auto& rot = adapter.current_snapshot().world_rot;
        const math::Vec3 up = rot.rotate({0.0f, 0.0f, 1.0f});
        const math::Vec3 right = rot.rotate({1.0f, 0.0f, 0.0f});
        const math::Vec3 fwd = rot.rotate({0.0f, 1.0f, 0.0f});
        min_up_z = std::min(min_up_z, up.z);
        const float roll_deg =
            std::abs(math::rad_to_deg(std::asin(math::clamp(right.z, -1.0f, 1.0f))));
        const float pitch_deg =
            std::abs(math::rad_to_deg(std::asin(math::clamp(fwd.z, -1.0f, 1.0f))));
        max_roll_deg = std::max(max_roll_deg, roll_deg);
        max_pitch_deg = std::max(max_pitch_deg, pitch_deg);

        if (csv.is_open() && (step_idx % 8U == 0U)) {
            csv << std::fixed << std::setprecision(4) << t << "," << tel.speed_mps << ","
                << (tel.lat_accel_mps2 / sim::kGravity) << ","
                << (tel.long_accel_mps2 / sim::kGravity) << "," << tel.yaw_rate_rad_s << ","
                << static_cast<int>(tel.gear) << "," << tel.engine_rpm << "," << tel.fz_n[0]
                << "," << tel.fz_n[1] << "," << tel.fz_n[2] << "," << tel.fz_n[3] << ","
                << tel.fx_n[0] << "," << tel.fy_n[0] << "," << last_res.sat.rack_torque_nm
                << "\n";
        }
    }

    const math::Vec3 end_pos = adapter.current_snapshot().world_pos;
    const float drift_m = (end_pos - start_pos).length();

    std::cout << std::fixed << std::setprecision(3);
    std::cout << "maneuver=" << maneuver << " car=\"" << cfg.meta.name << "\""
              << " steps=" << total_steps << " final_speed_mps=" << last_res.telemetry.speed_mps
              << " peak_lat_g=" << peak_lat_g << " peak_long_g=" << peak_long_g
              << " max_yaw_rad_s=" << max_yaw_rate << " max_gear=" << static_cast<int>(max_gear)
              << " min_fz_n=" << min_fz << " max_fz_n=" << max_fz
              << " min_up_z=" << min_up_z << " max_roll_deg=" << max_roll_deg
              << " max_pitch_deg=" << max_pitch_deg << " drift_m=" << drift_m << "\n";

    return 0;
}
