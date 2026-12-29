#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>
#include <vector>

#include "config/config_store.hpp"
#include "config/toml_parser.hpp"

using Catch::Approx;
using namespace gta6sim::config;
namespace fs = std::filesystem;

namespace {

fs::path source_configs_dir() {
    return fs::path(GTA6SIM_SOURCE_DIR) / "configs";
}

struct TempDirGuard {
    fs::path path;

    explicit TempDirGuard(const std::string& name) {
        const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
        path = fs::temp_directory_path() / (name + "_" + std::to_string(stamp));
        fs::create_directories(path);
    }

    ~TempDirGuard() {
        std::error_code ec;
        fs::remove_all(path, ec);
    }
};

void write_text_file(const fs::path& p, const std::string& content) {
    std::ofstream ofs(p, std::ios::binary | std::ios::trunc);
    REQUIRE(ofs.is_open());
    ofs << content;
    ofs.flush();
    REQUIRE(ofs.good());
}

void bump_mtime(const fs::path& p, std::chrono::seconds delta = std::chrono::seconds(2)) {
    std::error_code ec;
    const auto cur = fs::last_write_time(p, ec);
    REQUIRE_FALSE(ec);
    fs::last_write_time(p, cur + delta, ec);
    REQUIRE_FALSE(ec);
}

} // namespace

TEST_CASE("TOML parser handles sections, hex ints, comments, and multi-line curves", "[config][toml]") {
    const std::string sample = R"toml(
# Top-level comment
[meta]
model_hash = 0x4A19B2C3 # trailing comment
name = "Test # Not A Comment"
class = 'gt3'
active = true

[drivetrain]
gear_ratios = [
  3.10, # 1st
  2.05, # 2nd
  1.45,
]
torque_curve_nm = [
  [1000, 220],
  [4500, 380.5], # mid-range peak
  [7500, 320],
]
)toml";

    TomlDocument doc;
    std::string err;
    REQUIRE(parse_toml_string(sample, doc, err, "sample.toml"));
    REQUIRE(err.empty());

    std::int64_t hash = 0;
    REQUIRE(doc.get_int("meta.model_hash", hash));
    REQUIRE(hash == 0x4A19B2C3LL);

    std::string name;
    REQUIRE(doc.get_string("meta.name", name));
    REQUIRE(name == "Test # Not A Comment");

    std::string cls;
    REQUIRE(doc.get_string("meta.class", cls));
    REQUIRE(cls == "gt3");

    bool active = false;
    REQUIRE(doc.get_bool("meta.active", active));
    REQUIRE(active);

    TomlArray1D ratios;
    REQUIRE(doc.get_array1d("drivetrain.gear_ratios", ratios));
    REQUIRE(ratios.size() == 3);
    REQUIRE(ratios[1] == Approx(2.05));

    TomlArray2D curve;
    REQUIRE(doc.get_array2d("drivetrain.torque_curve_nm", curve));
    REQUIRE(curve.size() == 3);
    REQUIRE(curve[1].first == Approx(4500.0));
    REQUIRE(curve[1].second == Approx(380.5));
}

TEST_CASE("TOML parser reports line-numbered errors on malformed input", "[config][toml]") {
    const std::string bad_toml =
        "[meta]\n"
        "name = \"ok\"\n"
        "bad_line_without_equals\n";

    TomlDocument doc;
    std::string err;
    REQUIRE_FALSE(parse_toml_string(bad_toml, doc, err, "broken.toml"));
    REQUIRE(err.find("broken.toml:3:") != std::string::npos);

    const std::string bad_hex =
        "[meta]\n"
        "model_hash = 0xZZZZ\n";
    REQUIRE_FALSE(parse_toml_string(bad_hex, doc, err, "hex.toml"));
    REQUIRE(err.find("hex.toml:2:") != std::string::npos);
}

TEST_CASE("Layered car config inheritance and starter configs validate cleanly", "[config][store]") {
    const fs::path root = source_configs_dir();

    // Verify all shipped class configs and car config
    for (const char* target :
         {"sports_modern", "gt3", "muscle_classic", "sedan", "suv", "rally", "example_gt3_coupe"}) {
        INFO("Loading config target: " << target);
        CarConfigPod cfg{};
        std::string err;
        REQUIRE(load_car_config_layered(root, target, cfg, err));
        REQUIRE(err.empty());
    }

    // Verify exact 3-layer merge on example_gt3_coupe
    CarConfigPod gt3_coupe{};
    std::string err;
    REQUIRE(load_car_config_layered(root, "example_gt3_coupe", gt3_coupe, err));

    // Car overrides
    REQUIRE(gt3_coupe.meta.model_hash == 0x4A19B2C3U);
    REQUIRE(std::string(gt3_coupe.meta.name) == "Example GT3 Coupe");
    REQUIRE(std::string(gt3_coupe.meta.car_class) == "gt3");
    REQUIRE(gt3_coupe.chassis.mass_kg == Approx(1245.0f));
    REQUIRE(gt3_coupe.brakes.bias_front == Approx(0.585f));
    REQUIRE(gt3_coupe.ffb.gain == Approx(0.92f));

    // Inherited from classes/gt3.toml
    REQUIRE(gt3_coupe.chassis.aero_cl_a_rear == Approx(1.45f));
    REQUIRE(gt3_coupe.steering.max_wheel_angle_deg == Approx(270.0f));
    REQUIRE(gt3_coupe.drivetrain.redline_rpm == Approx(8200.0f));

    // Inherited from global_defaults.toml
    REQUIRE(gt3_coupe.meta.schema_version == 1U);
    REQUIRE(gt3_coupe.drivetrain.reverse_ratio == Approx(3.18f));
    REQUIRE(gt3_coupe.ffb.soft_knee_start == Approx(0.80f));

    // G920 hardware default config validates cleanly
    G920HardwareConfig hw{};
    REQUIRE(load_g920_hardware_config(root / "hardware" / "g920_default.toml", hw, err));
    REQUIRE(hw.wheel_range_deg == Approx(900.0f));
    REQUIRE(hw.brake_rubber_curve.eval(0.65f) == Approx(0.42f));
    REQUIRE(hw.brake_rubber_curve.eval(1.0f) == Approx(1.0f));
}

TEST_CASE("CarConfigPod validation rejects invalid physical invariants", "[config][validate]") {
    CarConfigPod valid{};
    std::vector<std::string> errors;
    REQUIRE(validate_car_config(valid, errors));
    REQUIRE(errors.empty());

    SECTION("NaN mass rejected") {
        CarConfigPod cfg = valid;
        cfg.chassis.mass_kg = std::numeric_limits<float>::quiet_NaN();
        REQUIRE_FALSE(validate_car_config(cfg, errors));
        REQUIRE_FALSE(errors.empty());
    }

    SECTION("Non-positive mass rejected") {
        CarConfigPod cfg = valid;
        cfg.chassis.mass_kg = 0.0f;
        REQUIRE_FALSE(validate_car_config(cfg, errors));
    }

    SECTION("Non-monotonic torque curve rejected") {
        CarConfigPod cfg = valid;
        cfg.drivetrain.torque_curve_nm.points[1].x = cfg.drivetrain.torque_curve_nm.points[0].x;
        REQUIRE_FALSE(validate_car_config(cfg, errors));
    }

    SECTION("Invalid brake bias rejected") {
        CarConfigPod cfg = valid;
        cfg.brakes.bias_front = 0.99f;
        REQUIRE_FALSE(validate_car_config(cfg, errors));

        cfg.brakes.bias_front = 0.01f;
        REQUIRE_FALSE(validate_car_config(cfg, errors));
    }

    SECTION("Invalid RPM ordering rejected") {
        CarConfigPod cfg = valid;
        cfg.drivetrain.idle_rpm = cfg.drivetrain.redline_rpm;
        REQUIRE_FALSE(validate_car_config(cfg, errors));
    }

    SECTION("mu_slide > mu_peak rejected") {
        CarConfigPod cfg = valid;
        cfg.tires.mu_slide = cfg.tires.mu_peak + 0.05f;
        REQUIRE_FALSE(validate_car_config(cfg, errors));
    }
}

TEST_CASE("HotReloadCarConfig swaps atomically on valid edit and preserves prior config on error",
          "[config][hotreload]") {
    TempDirGuard tmp("gta6sim_hotreload_test");
    fs::copy(source_configs_dir(), tmp.path, fs::copy_options::recursive);

    HotReloadCarConfig store;
    std::string err;
    REQUIRE(store.init(tmp.path, "example_gt3_coupe", err));
    REQUIRE(err.empty());
    REQUIRE(store.active().chassis.mass_kg == Approx(1245.0f));

    // Unchanged poll returns false with empty error
    REQUIRE_FALSE(store.poll_reload(err));
    REQUIRE(err.empty());

    const fs::path car_file = store.car_path();

    // Valid edit reloads into alternate buffer and updates active()
    write_text_file(car_file,
                    "[meta]\n"
                    "model_hash = 0x4A19B2C3\n"
                    "name = \"Example GT3 Coupe\"\n"
                    "class = \"gt3\"\n"
                    "[chassis]\n"
                    "mass_kg = 1260.0\n"
                    "[brakes]\n"
                    "bias_front = 0.595\n"
                    "[ffb]\n"
                    "gain = 0.90\n");
    bump_mtime(car_file, std::chrono::seconds(2));

    REQUIRE(store.poll_reload(err));
    REQUIRE(err.empty());
    REQUIRE(store.active().chassis.mass_kg == Approx(1260.0f));
    REQUIRE(store.active().brakes.bias_front == Approx(0.595f));
    REQUIRE(store.active().ffb.gain == Approx(0.90f));

    // Corrupt syntax preserves prior valid config (1260 kg)
    write_text_file(car_file, "[meta]\nname = \"broken\n");
    bump_mtime(car_file, std::chrono::seconds(4));

    REQUIRE_FALSE(store.poll_reload(err));
    REQUIRE_FALSE(err.empty());
    REQUIRE(store.active().chassis.mass_kg == Approx(1260.0f));
    REQUIRE(store.active().brakes.bias_front == Approx(0.595f));

    // Semantic validation failure also preserves prior valid config
    write_text_file(car_file,
                    "[meta]\n"
                    "model_hash = 0x4A19B2C3\n"
                    "name = \"Example GT3 Coupe\"\n"
                    "class = \"gt3\"\n"
                    "[chassis]\n"
                    "mass_kg = -500.0\n");
    bump_mtime(car_file, std::chrono::seconds(6));

    REQUIRE_FALSE(store.poll_reload(err));
    REQUIRE_FALSE(err.empty());
    REQUIRE(store.active().chassis.mass_kg == Approx(1260.0f));

    // Recovery edit succeeds
    write_text_file(car_file,
                    "[meta]\n"
                    "model_hash = 0x4A19B2C3\n"
                    "name = \"Example GT3 Coupe\"\n"
                    "class = \"gt3\"\n"
                    "[chassis]\n"
                    "mass_kg = 1275.0\n");
    bump_mtime(car_file, std::chrono::seconds(8));

    REQUIRE(store.poll_reload(err));
    REQUIRE(err.empty());
    REQUIRE(store.active().chassis.mass_kg == Approx(1275.0f));
}
