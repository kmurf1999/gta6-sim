#include "config/config_store.hpp"

#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <system_error>

namespace gta6sim::config {

namespace fs = std::filesystem;

namespace {

void check_finite(float v, const char* name, std::vector<std::string>& errors) {
    if (!std::isfinite(v)) {
        errors.emplace_back(std::string(name) + " must be finite");
    }
}

void check_positive(float v, const char* name, std::vector<std::string>& errors) {
    if (!std::isfinite(v) || v <= 0.0f) {
        errors.emplace_back(std::string(name) + " must be finite and > 0");
    }
}

void check_non_negative(float v, const char* name, std::vector<std::string>& errors) {
    if (!std::isfinite(v) || v < 0.0f) {
        errors.emplace_back(std::string(name) + " must be finite and >= 0");
    }
}

void check_range(float v, float lo, float hi, const char* name, std::vector<std::string>& errors) {
    if (!std::isfinite(v) || v < lo || v > hi) {
        std::ostringstream oss;
        oss << name << " must be in [" << lo << ", " << hi << "]";
        errors.push_back(oss.str());
    }
}

bool read_float_opt(const TomlDocument& doc, const char* key, float& dst, std::string& err) {
    const auto* e = doc.find(key);
    if (e == nullptr) {
        return true;
    }
    double val = 0.0;
    if (!doc.get_number(key, val) || !std::isfinite(val)) {
        err = std::string(key) + " (line " + std::to_string(e->line) + "): expected finite number";
        return false;
    }
    dst = static_cast<float>(val);
    return true;
}

bool read_bool_opt(const TomlDocument& doc, const char* key, bool& dst, std::string& err) {
    const auto* e = doc.find(key);
    if (e == nullptr) {
        return true;
    }
    bool val = false;
    if (!doc.get_bool(key, val)) {
        err = std::string(key) + " (line " + std::to_string(e->line) + "): expected boolean";
        return false;
    }
    dst = val;
    return true;
}

bool read_u32_opt(const TomlDocument& doc, const char* key, std::uint32_t& dst, std::string& err) {
    const auto* e = doc.find(key);
    if (e == nullptr) {
        return true;
    }
    std::int64_t val = 0;
    if (!doc.get_int(key, val) || val < 0 ||
        val > static_cast<std::int64_t>(std::numeric_limits<std::uint32_t>::max())) {
        err = std::string(key) + " (line " + std::to_string(e->line) +
              "): expected uint32 integer";
        return false;
    }
    dst = static_cast<std::uint32_t>(val);
    return true;
}

template <std::size_t N>
bool read_str_opt(const TomlDocument& doc, const char* key, char (&dst)[N], std::string& err) {
    const auto* e = doc.find(key);
    if (e == nullptr) {
        return true;
    }
    std::string val;
    if (!doc.get_string(key, val)) {
        err = std::string(key) + " (line " + std::to_string(e->line) + "): expected string";
        return false;
    }
    copy_fixed_str(dst, val.c_str());
    return true;
}

template <std::size_t N>
bool read_curve_opt(const TomlDocument& doc, const char* key, Curve2D<N>& dst, std::string& err) {
    const auto* e = doc.find(key);
    if (e == nullptr) {
        return true;
    }
    TomlArray2D arr;
    if (!doc.get_array2d(key, arr)) {
        err = std::string(key) + " (line " + std::to_string(e->line) +
              "): expected 2D array of [x, y] pairs";
        return false;
    }
    if (arr.empty() || arr.size() > N) {
        err = std::string(key) + " (line " + std::to_string(e->line) +
              "): curve point count must be in [1, " + std::to_string(N) + "]";
        return false;
    }
    dst.points.fill(CurvePoint{});
    for (std::size_t i = 0; i < arr.size(); ++i) {
        dst.points[i].x = static_cast<float>(arr[i].first);
        dst.points[i].y = static_cast<float>(arr[i].second);
    }
    dst.count = static_cast<std::uint8_t>(arr.size());
    return true;
}

struct ResolvedLayerPaths {
    fs::path global_path;
    fs::path class_path;
    fs::path car_path;
    bool has_class = false;
    bool has_car = false;
};

fs::path find_toml_candidate(const fs::path& dir, const std::string& name) {
    const fs::path direct = dir / name;
    if (fs::is_regular_file(direct)) {
        return direct;
    }
    const fs::path with_ext = dir / (name + ".toml");
    if (fs::is_regular_file(with_ext)) {
        return with_ext;
    }
    return {};
}

bool resolve_and_load_layers(const fs::path& config_root,
                             const std::string& car_file_or_class,
                             ResolvedLayerPaths& paths,
                             TomlDocument& merged_doc,
                             std::string& err) {
    paths = ResolvedLayerPaths{};
    paths.global_path = config_root / "global_defaults.toml";
    if (!fs::is_regular_file(paths.global_path)) {
        err = "missing global_defaults.toml at: " + paths.global_path.string();
        return false;
    }

    if (!parse_toml_file(paths.global_path, merged_doc, err)) {
        return false;
    }

    // Check if car_file_or_class resolves to a car file first.
    fs::path car_candidate = find_toml_candidate(config_root / "cars", car_file_or_class);
    if (car_candidate.empty() && fs::is_regular_file(fs::path(car_file_or_class))) {
        car_candidate = fs::path(car_file_or_class);
    }

    TomlDocument car_doc;
    if (!car_candidate.empty()) {
        paths.car_path = car_candidate;
        paths.has_car = true;
        if (!parse_toml_file(paths.car_path, car_doc, err)) {
            return false;
        }
        std::string class_name;
        if (car_doc.get_string("meta.class", class_name) && !class_name.empty()) {
            const fs::path cls = find_toml_candidate(config_root / "classes", class_name);
            if (cls.empty()) {
                err = "car config references unknown class '" + class_name + "'";
                return false;
            }
            paths.class_path = cls;
            paths.has_class = true;
        } else {
            // Fall back to global_defaults meta.class if present and class file exists.
            std::string default_cls;
            if (merged_doc.get_string("meta.class", default_cls) && !default_cls.empty()) {
                const fs::path cls = find_toml_candidate(config_root / "classes", default_cls);
                if (!cls.empty()) {
                    paths.class_path = cls;
                    paths.has_class = true;
                }
            }
        }
    } else {
        const fs::path cls = find_toml_candidate(config_root / "classes", car_file_or_class);
        if (cls.empty()) {
            err = "could not find car or class config '" + car_file_or_class +
                  "' under " + config_root.string();
            return false;
        }
        paths.class_path = cls;
        paths.has_class = true;
    }

    if (paths.has_class) {
        TomlDocument class_doc;
        if (!parse_toml_file(paths.class_path, class_doc, err)) {
            return false;
        }
        merged_doc.merge_from(class_doc);
    }

    if (paths.has_car) {
        merged_doc.merge_from(car_doc);
    }

    return true;
}

std::filesystem::file_time_type query_mtime(const fs::path& p, bool& exists_out) noexcept {
    std::error_code ec;
    exists_out = fs::is_regular_file(p, ec);
    if (!exists_out || ec) {
        return {};
    }
    const auto t = fs::last_write_time(p, ec);
    if (ec) {
        exists_out = false;
        return {};
    }
    return t;
}

} // namespace

bool validate_car_config(const CarConfigPod& cfg, std::vector<std::string>& errors) {
    errors.clear();

    // Meta
    if (cfg.meta.name[0] == '\0') {
        errors.emplace_back("meta.name must not be empty");
    }

    // Chassis
    check_positive(cfg.chassis.mass_kg, "chassis.mass_kg", errors);
    check_positive(cfg.chassis.inertia_pitch_kgm2, "chassis.inertia_pitch_kgm2", errors);
    check_positive(cfg.chassis.inertia_roll_kgm2, "chassis.inertia_roll_kgm2", errors);
    check_positive(cfg.chassis.inertia_yaw_kgm2, "chassis.inertia_yaw_kgm2", errors);
    check_positive(cfg.chassis.wheelbase_m, "chassis.wheelbase_m", errors);
    check_positive(cfg.chassis.track_front_m, "chassis.track_front_m", errors);
    check_positive(cfg.chassis.track_rear_m, "chassis.track_rear_m", errors);
    check_positive(cfg.chassis.cg_height_m, "chassis.cg_height_m", errors);
    check_range(cfg.chassis.front_weight_bias, 0.10f, 0.90f, "chassis.front_weight_bias", errors);
    check_non_negative(cfg.chassis.aero_cd_a, "chassis.aero_cd_a", errors);
    check_finite(cfg.chassis.aero_cl_a_front, "chassis.aero_cl_a_front", errors);
    check_finite(cfg.chassis.aero_cl_a_rear, "chassis.aero_cl_a_rear", errors);

    // Suspension
    check_positive(cfg.suspension.spring_front_n_m, "suspension.spring_front_n_m", errors);
    check_positive(cfg.suspension.spring_rear_n_m, "suspension.spring_rear_n_m", errors);
    check_positive(cfg.suspension.damper_bump_front_ns_m, "suspension.damper_bump_front_ns_m", errors);
    check_positive(cfg.suspension.damper_rebound_front_ns_m, "suspension.damper_rebound_front_ns_m", errors);
    check_positive(cfg.suspension.damper_bump_rear_ns_m, "suspension.damper_bump_rear_ns_m", errors);
    check_positive(cfg.suspension.damper_rebound_rear_ns_m, "suspension.damper_rebound_rear_ns_m", errors);
    check_non_negative(cfg.suspension.arb_front_nm_rad, "suspension.arb_front_nm_rad", errors);
    check_non_negative(cfg.suspension.arb_rear_nm_rad, "suspension.arb_rear_nm_rad", errors);
    check_positive(cfg.suspension.travel_front_m, "suspension.travel_front_m", errors);
    check_positive(cfg.suspension.travel_rear_m, "suspension.travel_rear_m", errors);

    // Tires
    if (cfg.tires.model != TireModelKind::Brush && cfg.tires.model != TireModelKind::Pacejka) {
        errors.emplace_back("tires.model has invalid enum value");
    }
    check_positive(cfg.tires.radius_front_m, "tires.radius_front_m", errors);
    check_positive(cfg.tires.radius_rear_m, "tires.radius_rear_m", errors);
    check_positive(cfg.tires.mu_peak, "tires.mu_peak", errors);
    check_positive(cfg.tires.mu_slide, "tires.mu_slide", errors);
    if (std::isfinite(cfg.tires.mu_peak) && std::isfinite(cfg.tires.mu_slide) &&
        cfg.tires.mu_slide > cfg.tires.mu_peak) {
        errors.emplace_back("tires.mu_slide must be <= tires.mu_peak");
    }
    check_positive(cfg.tires.cornering_stiffness_front_n_rad,
                   "tires.cornering_stiffness_front_n_rad", errors);
    check_positive(cfg.tires.cornering_stiffness_rear_n_rad,
                   "tires.cornering_stiffness_rear_n_rad", errors);
    check_positive(cfg.tires.long_stiffness_n, "tires.long_stiffness_n", errors);
    check_positive(cfg.tires.relaxation_length_m, "tires.relaxation_length_m", errors);
    check_non_negative(cfg.tires.load_sensitivity, "tires.load_sensitivity", errors);
    check_positive(cfg.tires.pacejka_b, "tires.pacejka_b", errors);
    check_positive(cfg.tires.pacejka_c, "tires.pacejka_c", errors);
    check_finite(cfg.tires.pacejka_e, "tires.pacejka_e", errors);

    // Drivetrain
    if (cfg.drivetrain.layout != DriveLayout::RWD &&
        cfg.drivetrain.layout != DriveLayout::FWD &&
        cfg.drivetrain.layout != DriveLayout::AWD) {
        errors.emplace_back("drivetrain.layout has invalid enum value");
    }
    if (cfg.drivetrain.diff_type != DiffType::Open &&
        cfg.drivetrain.diff_type != DiffType::LSD &&
        cfg.drivetrain.diff_type != DiffType::Locked) {
        errors.emplace_back("drivetrain.diff_type has invalid enum value");
    }
    check_positive(cfg.drivetrain.idle_rpm, "drivetrain.idle_rpm", errors);
    check_positive(cfg.drivetrain.redline_rpm, "drivetrain.redline_rpm", errors);
    check_positive(cfg.drivetrain.max_rpm, "drivetrain.max_rpm", errors);
    if (std::isfinite(cfg.drivetrain.idle_rpm) &&
        std::isfinite(cfg.drivetrain.redline_rpm) &&
        std::isfinite(cfg.drivetrain.max_rpm)) {
        if (cfg.drivetrain.idle_rpm >= cfg.drivetrain.redline_rpm) {
            errors.emplace_back("drivetrain.idle_rpm must be < drivetrain.redline_rpm");
        }
        if (cfg.drivetrain.redline_rpm > cfg.drivetrain.max_rpm) {
            errors.emplace_back("drivetrain.redline_rpm must be <= drivetrain.max_rpm");
        }
    }
    check_positive(cfg.drivetrain.engine_inertia_kgm2, "drivetrain.engine_inertia_kgm2", errors);
    check_positive(cfg.drivetrain.final_drive, "drivetrain.final_drive", errors);
    check_range(cfg.drivetrain.awd_front_split, 0.0f, 1.0f, "drivetrain.awd_front_split", errors);
    check_non_negative(cfg.drivetrain.lsd_preload_nm, "drivetrain.lsd_preload_nm", errors);
    check_range(cfg.drivetrain.lsd_power_lock, 0.0f, 1.0f, "drivetrain.lsd_power_lock", errors);
    check_range(cfg.drivetrain.lsd_coast_lock, 0.0f, 1.0f, "drivetrain.lsd_coast_lock", errors);
    if (cfg.drivetrain.gear_count < 1 || cfg.drivetrain.gear_count > 8) {
        errors.emplace_back("drivetrain.gear_count must be in [1, 8]");
    } else {
        for (std::uint8_t i = 0; i < cfg.drivetrain.gear_count; ++i) {
            if (!std::isfinite(cfg.drivetrain.gear_ratios[i]) ||
                cfg.drivetrain.gear_ratios[i] <= 0.0f) {
                errors.emplace_back("drivetrain.gear_ratios[" + std::to_string(i) +
                                    "] must be finite and > 0");
            }
        }
    }
    check_positive(cfg.drivetrain.reverse_ratio, "drivetrain.reverse_ratio", errors);
    check_non_negative(cfg.drivetrain.shift_time_s, "drivetrain.shift_time_s", errors);

    if (cfg.drivetrain.torque_curve_nm.count < 2 ||
        cfg.drivetrain.torque_curve_nm.count > cfg.drivetrain.torque_curve_nm.points.size()) {
        errors.emplace_back("drivetrain.torque_curve_nm must have between 2 and 16 points");
    } else {
        for (std::uint8_t i = 0; i < cfg.drivetrain.torque_curve_nm.count; ++i) {
            const auto& pt = cfg.drivetrain.torque_curve_nm.points[i];
            if (!std::isfinite(pt.x) || !std::isfinite(pt.y)) {
                errors.emplace_back("drivetrain.torque_curve_nm contains non-finite point");
                break;
            }
            if (pt.x < 0.0f || pt.y < 0.0f) {
                errors.emplace_back("drivetrain.torque_curve_nm points must have rpm >= 0 and torque >= 0");
                break;
            }
            if (i > 0 && pt.x <= cfg.drivetrain.torque_curve_nm.points[i - 1U].x) {
                errors.emplace_back("drivetrain.torque_curve_nm RPM values must be strictly increasing");
                break;
            }
        }
    }

    // Brakes
    check_positive(cfg.brakes.max_torque_nm, "brakes.max_torque_nm", errors);
    check_range(cfg.brakes.bias_front, 0.05f, 0.95f, "brakes.bias_front", errors);
    check_range(cfg.brakes.abs_slip_target, 0.02f, 0.50f, "brakes.abs_slip_target", errors);

    // Steering
    check_positive(cfg.steering.max_wheel_angle_deg, "steering.max_wheel_angle_deg", errors);
    check_positive(cfg.steering.max_road_wheel_deg, "steering.max_road_wheel_deg", errors);
    check_positive(cfg.steering.steer_ratio, "steering.steer_ratio", errors);
    check_range(cfg.steering.ackermann, 0.0f, 1.0f, "steering.ackermann", errors);
    check_non_negative(cfg.steering.pneumatic_trail_m, "steering.pneumatic_trail_m", errors);
    check_non_negative(cfg.steering.mechanical_trail_m, "steering.mechanical_trail_m", errors);

    // FFB
    check_non_negative(cfg.ffb.gain, "ffb.gain", errors);
    check_positive(cfg.ffb.lpf_cutoff_hz, "ffb.lpf_cutoff_hz", errors);
    check_positive(cfg.ffb.slew_rate_per_s, "ffb.slew_rate_per_s", errors);
    check_range(cfg.ffb.soft_knee_start, 0.05f, 1.0f, "ffb.soft_knee_start", errors);
    check_non_negative(cfg.ffb.damper_gain, "ffb.damper_gain", errors);
    check_non_negative(cfg.ffb.soft_lock_stiffness, "ffb.soft_lock_stiffness", errors);
    check_non_negative(cfg.ffb.min_force_boost, "ffb.min_force_boost", errors);

    return errors.empty();
}

bool apply_toml_to_car_config(const TomlDocument& doc, CarConfigPod& cfg, std::string& err) {
    // Meta
    if (!read_u32_opt(doc, "meta.model_hash", cfg.meta.model_hash, err) ||
        !read_str_opt(doc, "meta.name", cfg.meta.name, err) ||
        !read_str_opt(doc, "meta.class", cfg.meta.car_class, err) ||
        !read_u32_opt(doc, "meta.schema_version", cfg.meta.schema_version, err)) {
        return false;
    }

    // Chassis
    if (!read_float_opt(doc, "chassis.mass_kg", cfg.chassis.mass_kg, err) ||
        !read_float_opt(doc, "chassis.inertia_pitch_kgm2", cfg.chassis.inertia_pitch_kgm2, err) ||
        !read_float_opt(doc, "chassis.inertia_roll_kgm2", cfg.chassis.inertia_roll_kgm2, err) ||
        !read_float_opt(doc, "chassis.inertia_yaw_kgm2", cfg.chassis.inertia_yaw_kgm2, err) ||
        !read_float_opt(doc, "chassis.wheelbase_m", cfg.chassis.wheelbase_m, err) ||
        !read_float_opt(doc, "chassis.track_front_m", cfg.chassis.track_front_m, err) ||
        !read_float_opt(doc, "chassis.track_rear_m", cfg.chassis.track_rear_m, err) ||
        !read_float_opt(doc, "chassis.cg_height_m", cfg.chassis.cg_height_m, err) ||
        !read_float_opt(doc, "chassis.front_weight_bias", cfg.chassis.front_weight_bias, err) ||
        !read_float_opt(doc, "chassis.aero_cd_a", cfg.chassis.aero_cd_a, err) ||
        !read_float_opt(doc, "chassis.aero_cl_a_front", cfg.chassis.aero_cl_a_front, err) ||
        !read_float_opt(doc, "chassis.aero_cl_a_rear", cfg.chassis.aero_cl_a_rear, err)) {
        return false;
    }

    // Suspension
    if (!read_float_opt(doc, "suspension.spring_front_n_m", cfg.suspension.spring_front_n_m, err) ||
        !read_float_opt(doc, "suspension.spring_rear_n_m", cfg.suspension.spring_rear_n_m, err) ||
        !read_float_opt(doc, "suspension.damper_bump_front_ns_m", cfg.suspension.damper_bump_front_ns_m, err) ||
        !read_float_opt(doc, "suspension.damper_rebound_front_ns_m", cfg.suspension.damper_rebound_front_ns_m, err) ||
        !read_float_opt(doc, "suspension.damper_bump_rear_ns_m", cfg.suspension.damper_bump_rear_ns_m, err) ||
        !read_float_opt(doc, "suspension.damper_rebound_rear_ns_m", cfg.suspension.damper_rebound_rear_ns_m, err) ||
        !read_float_opt(doc, "suspension.arb_front_nm_rad", cfg.suspension.arb_front_nm_rad, err) ||
        !read_float_opt(doc, "suspension.arb_rear_nm_rad", cfg.suspension.arb_rear_nm_rad, err) ||
        !read_float_opt(doc, "suspension.travel_front_m", cfg.suspension.travel_front_m, err) ||
        !read_float_opt(doc, "suspension.travel_rear_m", cfg.suspension.travel_rear_m, err)) {
        return false;
    }

    // Tires
    if (const auto* e = doc.find("tires.model")) {
        std::string s;
        if (!doc.get_string("tires.model", s)) {
            err = "tires.model (line " + std::to_string(e->line) + "): expected string";
            return false;
        }
        if (s == "brush") {
            cfg.tires.model = TireModelKind::Brush;
        } else if (s == "pacejka") {
            cfg.tires.model = TireModelKind::Pacejka;
        } else {
            err = "tires.model (line " + std::to_string(e->line) + "): unknown model '" + s + "'";
            return false;
        }
    }
    if (!read_float_opt(doc, "tires.radius_front_m", cfg.tires.radius_front_m, err) ||
        !read_float_opt(doc, "tires.radius_rear_m", cfg.tires.radius_rear_m, err) ||
        !read_float_opt(doc, "tires.mu_peak", cfg.tires.mu_peak, err) ||
        !read_float_opt(doc, "tires.mu_slide", cfg.tires.mu_slide, err) ||
        !read_float_opt(doc, "tires.cornering_stiffness_front_n_rad", cfg.tires.cornering_stiffness_front_n_rad, err) ||
        !read_float_opt(doc, "tires.cornering_stiffness_rear_n_rad", cfg.tires.cornering_stiffness_rear_n_rad, err) ||
        !read_float_opt(doc, "tires.long_stiffness_n", cfg.tires.long_stiffness_n, err) ||
        !read_float_opt(doc, "tires.relaxation_length_m", cfg.tires.relaxation_length_m, err) ||
        !read_float_opt(doc, "tires.load_sensitivity", cfg.tires.load_sensitivity, err) ||
        !read_float_opt(doc, "tires.pacejka_b", cfg.tires.pacejka_b, err) ||
        !read_float_opt(doc, "tires.pacejka_c", cfg.tires.pacejka_c, err) ||
        !read_float_opt(doc, "tires.pacejka_e", cfg.tires.pacejka_e, err)) {
        return false;
    }

    // Drivetrain
    if (const auto* e = doc.find("drivetrain.layout")) {
        std::string s;
        if (!doc.get_string("drivetrain.layout", s)) {
            err = "drivetrain.layout (line " + std::to_string(e->line) + "): expected string";
            return false;
        }
        if (s == "rwd") {
            cfg.drivetrain.layout = DriveLayout::RWD;
        } else if (s == "fwd") {
            cfg.drivetrain.layout = DriveLayout::FWD;
        } else if (s == "awd") {
            cfg.drivetrain.layout = DriveLayout::AWD;
        } else {
            err = "drivetrain.layout (line " + std::to_string(e->line) + "): unknown layout '" + s + "'";
            return false;
        }
    }
    if (const auto* e = doc.find("drivetrain.diff_type")) {
        std::string s;
        if (!doc.get_string("drivetrain.diff_type", s)) {
            err = "drivetrain.diff_type (line " + std::to_string(e->line) + "): expected string";
            return false;
        }
        if (s == "open") {
            cfg.drivetrain.diff_type = DiffType::Open;
        } else if (s == "lsd") {
            cfg.drivetrain.diff_type = DiffType::LSD;
        } else if (s == "locked") {
            cfg.drivetrain.diff_type = DiffType::Locked;
        } else {
            err = "drivetrain.diff_type (line " + std::to_string(e->line) + "): unknown diff_type '" + s + "'";
            return false;
        }
    }
    if (!read_float_opt(doc, "drivetrain.idle_rpm", cfg.drivetrain.idle_rpm, err) ||
        !read_float_opt(doc, "drivetrain.redline_rpm", cfg.drivetrain.redline_rpm, err) ||
        !read_float_opt(doc, "drivetrain.max_rpm", cfg.drivetrain.max_rpm, err) ||
        !read_float_opt(doc, "drivetrain.engine_inertia_kgm2", cfg.drivetrain.engine_inertia_kgm2, err) ||
        !read_float_opt(doc, "drivetrain.final_drive", cfg.drivetrain.final_drive, err) ||
        !read_float_opt(doc, "drivetrain.awd_front_split", cfg.drivetrain.awd_front_split, err) ||
        !read_float_opt(doc, "drivetrain.lsd_preload_nm", cfg.drivetrain.lsd_preload_nm, err) ||
        !read_float_opt(doc, "drivetrain.lsd_power_lock", cfg.drivetrain.lsd_power_lock, err) ||
        !read_float_opt(doc, "drivetrain.lsd_coast_lock", cfg.drivetrain.lsd_coast_lock, err) ||
        !read_float_opt(doc, "drivetrain.reverse_ratio", cfg.drivetrain.reverse_ratio, err) ||
        !read_float_opt(doc, "drivetrain.shift_time_s", cfg.drivetrain.shift_time_s, err) ||
        !read_curve_opt(doc, "drivetrain.torque_curve_nm", cfg.drivetrain.torque_curve_nm, err)) {
        return false;
    }

    if (const auto* e = doc.find("drivetrain.gear_ratios")) {
        TomlArray1D ratios;
        if (!doc.get_array1d("drivetrain.gear_ratios", ratios)) {
            err = "drivetrain.gear_ratios (line " + std::to_string(e->line) + "): expected numeric array";
            return false;
        }
        if (ratios.empty() || ratios.size() > cfg.drivetrain.gear_ratios.size()) {
            err = "drivetrain.gear_ratios (line " + std::to_string(e->line) +
                  "): gear count must be in [1, 8]";
            return false;
        }
        cfg.drivetrain.gear_ratios.fill(0.0f);
        for (std::size_t i = 0; i < ratios.size(); ++i) {
            cfg.drivetrain.gear_ratios[i] = static_cast<float>(ratios[i]);
        }
        cfg.drivetrain.gear_count = static_cast<std::uint8_t>(ratios.size());
    }

    // Brakes
    if (!read_float_opt(doc, "brakes.max_torque_nm", cfg.brakes.max_torque_nm, err) ||
        !read_float_opt(doc, "brakes.bias_front", cfg.brakes.bias_front, err) ||
        !read_bool_opt(doc, "brakes.abs_enabled", cfg.brakes.abs_enabled, err) ||
        !read_float_opt(doc, "brakes.abs_slip_target", cfg.brakes.abs_slip_target, err)) {
        return false;
    }

    // Steering
    if (!read_float_opt(doc, "steering.max_wheel_angle_deg", cfg.steering.max_wheel_angle_deg, err) ||
        !read_float_opt(doc, "steering.max_road_wheel_deg", cfg.steering.max_road_wheel_deg, err) ||
        !read_float_opt(doc, "steering.steer_ratio", cfg.steering.steer_ratio, err) ||
        !read_float_opt(doc, "steering.ackermann", cfg.steering.ackermann, err) ||
        !read_float_opt(doc, "steering.pneumatic_trail_m", cfg.steering.pneumatic_trail_m, err) ||
        !read_float_opt(doc, "steering.mechanical_trail_m", cfg.steering.mechanical_trail_m, err)) {
        return false;
    }

    // FFB
    if (!read_float_opt(doc, "ffb.gain", cfg.ffb.gain, err) ||
        !read_float_opt(doc, "ffb.lpf_cutoff_hz", cfg.ffb.lpf_cutoff_hz, err) ||
        !read_float_opt(doc, "ffb.slew_rate_per_s", cfg.ffb.slew_rate_per_s, err) ||
        !read_float_opt(doc, "ffb.soft_knee_start", cfg.ffb.soft_knee_start, err) ||
        !read_float_opt(doc, "ffb.damper_gain", cfg.ffb.damper_gain, err) ||
        !read_float_opt(doc, "ffb.soft_lock_stiffness", cfg.ffb.soft_lock_stiffness, err) ||
        !read_float_opt(doc, "ffb.min_force_boost", cfg.ffb.min_force_boost, err)) {
        return false;
    }

    return true;
}

bool load_car_config_layered(const fs::path& config_root,
                             const std::string& car_file_or_class,
                             CarConfigPod& out,
                             std::string& err) {
    ResolvedLayerPaths paths;
    TomlDocument merged;
    if (!resolve_and_load_layers(config_root, car_file_or_class, paths, merged, err)) {
        return false;
    }

    CarConfigPod candidate{};
    if (!apply_toml_to_car_config(merged, candidate, err)) {
        return false;
    }

    std::vector<std::string> errors;
    if (!validate_car_config(candidate, errors)) {
        std::ostringstream oss;
        oss << "car config validation failed:";
        for (const auto& e : errors) {
            oss << "\n  - " << e;
        }
        err = oss.str();
        return false;
    }

    out = candidate;
    return true;
}

bool validate_g920_hardware_config(const G920HardwareConfig& cfg,
                                   std::vector<std::string>& errors) {
    errors.clear();
    check_positive(cfg.wheel_range_deg, "wheel.range_deg", errors);
    check_range(cfg.wheel_lock_deg, 0.0f, 1080.0f, "wheel.lock_deg", errors);
    check_range(cfg.steer_deadzone, 0.0f, 0.25f, "wheel.steer_deadzone", errors);
    check_range(cfg.throttle_deadzone, 0.0f, 0.25f, "pedals.throttle_deadzone", errors);
    check_range(cfg.throttle_max_cutoff, 0.35f, 1.0f, "pedals.throttle_max_cutoff", errors);
    check_range(cfg.brake_deadzone, 0.0f, 0.25f, "pedals.brake_deadzone", errors);
    check_range(cfg.brake_max_cutoff, 0.35f, 1.0f, "pedals.brake_max_cutoff", errors);
    check_range(cfg.brake_force_factor, 0.0f, 4.0f, "pedals.brake_force_factor", errors);
    check_range(cfg.clutch_deadzone, 0.0f, 0.25f, "pedals.clutch_deadzone", errors);
    check_range(cfg.clutch_max_cutoff, 0.35f, 1.0f, "pedals.clutch_max_cutoff", errors);
    check_non_negative(cfg.ffb_master_gain, "ffb.master_gain", errors);
    check_range(cfg.ffb_damping, 0.0f, 1.0f, "ffb.damping", errors);
    check_range(cfg.ffb_min_force, 0.0f, 0.35f, "ffb.min_force", errors);
    check_positive(cfg.ffb_lpf_cutoff_hz, "ffb.lpf_cutoff_hz", errors);
    check_positive(cfg.ffb_slew_rate_per_s, "ffb.slew_rate_per_s", errors);
    check_non_negative(cfg.ffb_soft_lock_stiffness, "ffb.soft_lock_stiffness", errors);
    check_range(cfg.ffb_center_gamma, kFfbCenterGammaMin, kFfbCenterGammaMax, "ffb.center_gamma", errors);
    check_range(cfg.tire_audio_volume, 0.0f, 1.0f, "audio.tire_scrub_volume", errors);

    if (cfg.brake_rubber_curve.count < 2 ||
        cfg.brake_rubber_curve.count > cfg.brake_rubber_curve.points.size()) {
        errors.emplace_back("pedals.brake_rubber_curve must have 2..8 points");
    } else {
        for (std::uint8_t i = 0; i < cfg.brake_rubber_curve.count; ++i) {
            const auto& pt = cfg.brake_rubber_curve.points[i];
            if (!std::isfinite(pt.x) || !std::isfinite(pt.y) ||
                pt.x < 0.0f || pt.x > 1.0f || pt.y < 0.0f || pt.y > 1.0f) {
                errors.emplace_back("pedals.brake_rubber_curve points must lie in [0, 1]");
                break;
            }
            if (i > 0 && pt.x <= cfg.brake_rubber_curve.points[i - 1U].x) {
                errors.emplace_back("pedals.brake_rubber_curve x must be strictly increasing");
                break;
            }
        }
    }
    return errors.empty();
}

bool load_g920_hardware_config(const fs::path& path,
                               G920HardwareConfig& out,
                               std::string& err) {
    TomlDocument doc;
    if (!parse_toml_file(path, doc, err)) {
        return false;
    }

    G920HardwareConfig cfg{};
    if (!read_float_opt(doc, "wheel.range_deg", cfg.wheel_range_deg, err) ||
        !read_float_opt(doc, "wheel.lock_deg", cfg.wheel_lock_deg, err) ||
        !read_float_opt(doc, "wheel.steer_deadzone", cfg.steer_deadzone, err) ||
        !read_float_opt(doc, "pedals.throttle_deadzone", cfg.throttle_deadzone, err) ||
        !read_float_opt(doc, "pedals.throttle_max_cutoff", cfg.throttle_max_cutoff, err) ||
        !read_float_opt(doc, "pedals.brake_deadzone", cfg.brake_deadzone, err) ||
        !read_float_opt(doc, "pedals.brake_max_cutoff", cfg.brake_max_cutoff, err) ||
        !read_float_opt(doc, "pedals.brake_force_factor", cfg.brake_force_factor, err) ||
        !read_float_opt(doc, "pedals.clutch_deadzone", cfg.clutch_deadzone, err) ||
        !read_float_opt(doc, "pedals.clutch_max_cutoff", cfg.clutch_max_cutoff, err) ||
        !read_curve_opt(doc, "pedals.brake_rubber_curve", cfg.brake_rubber_curve, err) ||
        !read_float_opt(doc, "ffb.master_gain", cfg.ffb_master_gain, err) ||
        !read_float_opt(doc, "ffb.damping", cfg.ffb_damping, err) ||
        !read_float_opt(doc, "ffb.min_force", cfg.ffb_min_force, err) ||
        !read_float_opt(doc, "ffb.lpf_cutoff_hz", cfg.ffb_lpf_cutoff_hz, err) ||
        !read_float_opt(doc, "ffb.slew_rate_per_s", cfg.ffb_slew_rate_per_s, err) ||
        !read_float_opt(doc, "ffb.soft_lock_stiffness", cfg.ffb_soft_lock_stiffness, err) ||
        !read_float_opt(doc, "ffb.center_gamma", cfg.ffb_center_gamma, err) ||
        !read_float_opt(doc, "audio.tire_scrub_volume", cfg.tire_audio_volume, err) ||
        !read_bool_opt(doc, "ffb.invert", cfg.invert_ffb, err) ||
        !read_bool_opt(doc, "wheel.rpm_leds_enabled", cfg.rpm_leds_enabled, err) ||
        !read_bool_opt(doc, "hud.use_mph", cfg.use_mph, err) ||
        !read_bool_opt(doc, "drivetrain.sequential_mode", cfg.sequential_mode, err) ||
        !read_bool_opt(doc, "ffb.enable_wheelcheck_lut", cfg.enable_wheelcheck_lut, err) ||
        !read_str_opt(doc, "ffb.wheelcheck_lut_path", cfg.wheelcheck_lut_path, err)) {
        return false;
    }

    std::vector<std::string> errors;
    if (!validate_g920_hardware_config(cfg, errors)) {
        std::ostringstream oss;
        oss << "G920 hardware config validation failed:";
        for (const auto& e : errors) {
            oss << "\n  - " << e;
        }
        err = oss.str();
        return false;
    }

    out = cfg;
    return true;
}

bool load_car_setup_overrides(const fs::path& config_root,
                              const std::string& profile_name,
                              LiveSetupOverrides& io_ov,
                              std::string& err) {
    err.clear();
    if (profile_name.empty()) {
        return false;
    }
    std::error_code ec;
    const fs::path path = config_root / "setups" / (profile_name + ".toml");
    if (!fs::is_regular_file(path, ec) || ec) {
        return false;
    }

    TomlDocument doc;
    if (!parse_toml_file(path, doc, err)) {
        return false;
    }

    LiveSetupOverrides candidate = io_ov;
    reset_per_car_setup(candidate);

    if (!read_float_opt(doc, "setup.brake_bias_delta", candidate.brake_bias_delta, err) ||
        !read_float_opt(doc, "setup.lsd_power_lock_delta", candidate.lsd_power_lock_delta, err) ||
        !read_float_opt(doc, "setup.rear_grip_balance_delta", candidate.rear_grip_balance_delta, err) ||
        !read_float_opt(doc, "setup.ffb_gain_scale", candidate.ffb_gain_scale, err)) {
        return false;
    }

    if (const auto* e = doc.find("setup.abs_mode"); e != nullptr) {
        std::int64_t v = -1;
        if (!doc.get_int("setup.abs_mode", v)) {
            err = "setup.abs_mode: expected integer (-1, 0, or 1)";
            return false;
        }
        candidate.abs_mode = static_cast<std::int8_t>(std::clamp<std::int64_t>(v, -1, 1));
    }
    if (const auto* e = doc.find("setup.tc_level"); e != nullptr) {
        std::int64_t v = 0;
        if (!doc.get_int("setup.tc_level", v)) {
            err = "setup.tc_level: expected integer (0..5)";
            return false;
        }
        candidate.tc_level = static_cast<std::int8_t>(std::clamp<std::int64_t>(v, 0, 5));
    }

    clamp_live_setup(candidate);
    io_ov = candidate;
    return true;
}

bool save_car_setup_overrides(const fs::path& config_root,
                              const std::string& profile_name,
                              const LiveSetupOverrides& ov,
                              std::string& err) {
    err.clear();
    if (profile_name.empty()) {
        err = "empty car profile name";
        return false;
    }

    LiveSetupOverrides clean = ov;
    clamp_live_setup(clean);

    std::ostringstream oss;
    oss << std::fixed << std::setprecision(4);
    oss << "# Per-car live setup saved from APEX VI (F10 -> Car Setup).\n\n";
    oss << "[setup]\n";
    oss << "brake_bias_delta = " << clean.brake_bias_delta << "\n";
    oss << "abs_mode = " << static_cast<int>(clean.abs_mode) << "\n";
    oss << "tc_level = " << static_cast<int>(clean.tc_level) << "\n";
    oss << "lsd_power_lock_delta = " << clean.lsd_power_lock_delta << "\n";
    oss << "rear_grip_balance_delta = " << clean.rear_grip_balance_delta << "\n";
    oss << "ffb_gain_scale = " << clean.ffb_gain_scale << "\n";

    std::error_code ec;
    const fs::path dir = config_root / "setups";
    fs::create_directories(dir, ec);
    if (ec) {
        err = "failed to create setups directory: " + dir.string();
        return false;
    }
    const fs::path dst = dir / (profile_name + ".toml");
    const fs::path tmp = dst.string() + ".tmp";
    {
        std::ofstream ofs(tmp, std::ios::binary | std::ios::trunc);
        if (!ofs.is_open()) {
            err = "failed to open temp setup file: " + tmp.string();
            return false;
        }
        const std::string content = oss.str();
        ofs.write(content.data(), static_cast<std::streamsize>(content.size()));
        if (!ofs.good()) {
            err = "failed to write temp setup file: " + tmp.string();
            return false;
        }
    }

    ec.clear();
    fs::rename(tmp, dst, ec);
    if (ec) {
        ec.clear();
        fs::copy_file(tmp, dst, fs::copy_options::overwrite_existing, ec);
        std::error_code rm_ec;
        fs::remove(tmp, rm_ec);
        if (ec) {
            err = "failed to replace setup file: " + dst.string();
            return false;
        }
    }
    return true;
}

bool HotReloadCarConfig::init(const fs::path& config_root,
                              const std::string& car_file_or_class,
                              std::string& err) {
    ResolvedLayerPaths paths;
    TomlDocument merged;
    if (!resolve_and_load_layers(config_root, car_file_or_class, paths, merged, err)) {
        return false;
    }

    CarConfigPod cfg{};
    if (!apply_toml_to_car_config(merged, cfg, err)) {
        return false;
    }

    std::vector<std::string> errors;
    if (!validate_car_config(cfg, errors)) {
        std::ostringstream oss;
        oss << "car config validation failed:";
        for (const auto& e : errors) {
            oss << "\n  - " << e;
        }
        err = oss.str();
        return false;
    }

    config_root_ = config_root;
    car_file_or_class_ = car_file_or_class;

    global_.path = paths.global_path;
    global_.mtime = query_mtime(global_.path, global_.exists);

    class_.path = paths.has_class ? paths.class_path : fs::path{};
    class_.mtime = paths.has_class ? query_mtime(class_.path, class_.exists)
                                   : fs::file_time_type{};
    if (!paths.has_class) {
        class_.exists = false;
    }

    car_.path = paths.has_car ? paths.car_path : fs::path{};
    car_.mtime = paths.has_car ? query_mtime(car_.path, car_.exists)
                               : fs::file_time_type{};
    if (!paths.has_car) {
        car_.exists = false;
    }

    buffers_[0] = cfg;
    buffers_[1] = cfg;
    active_idx_.store(0U, std::memory_order_release);
    err.clear();
    return true;
}

bool HotReloadCarConfig::poll_reload(std::string& err) {
    err.clear();

    auto changed = [](const TrackedFile& tf) noexcept {
        if (tf.path.empty()) {
            return false;
        }
        bool now_exists = false;
        const auto now_mtime = query_mtime(tf.path, now_exists);
        return (now_exists != tf.exists) || (now_exists && now_mtime != tf.mtime);
    };

    if (!changed(global_) && !changed(class_) && !changed(car_)) {
        return false;
    }

    ResolvedLayerPaths paths;
    TomlDocument merged;
    if (!resolve_and_load_layers(config_root_, car_file_or_class_, paths, merged, err)) {
        return false;
    }

    CarConfigPod candidate{};
    if (!apply_toml_to_car_config(merged, candidate, err)) {
        return false;
    }

    std::vector<std::string> errors;
    if (!validate_car_config(candidate, errors)) {
        std::ostringstream oss;
        oss << "hot-reload validation failed:";
        for (const auto& e : errors) {
            oss << "\n  - " << e;
        }
        err = oss.str();
        return false;
    }

    const std::uint32_t next_idx = 1U - (active_idx_.load(std::memory_order_relaxed) & 1U);
    buffers_[next_idx] = candidate;
    active_idx_.store(next_idx, std::memory_order_release);

    global_.path = paths.global_path;
    global_.mtime = query_mtime(global_.path, global_.exists);

    class_.path = paths.has_class ? paths.class_path : fs::path{};
    class_.mtime = paths.has_class ? query_mtime(class_.path, class_.exists)
                                   : fs::file_time_type{};
    if (!paths.has_class) {
        class_.exists = false;
    }

    car_.path = paths.has_car ? paths.car_path : fs::path{};
    car_.mtime = paths.has_car ? query_mtime(car_.path, car_.exists)
                               : fs::file_time_type{};
    if (!paths.has_car) {
        car_.exists = false;
    }

    return true;
}

} // namespace gta6sim::config
