#pragma once

#include <atomic>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

#include "config/car_config.hpp"
#include "config/live_setup_overrides.hpp"
#include "config/toml_parser.hpp"

namespace gta6sim::config {

bool validate_car_config(const CarConfigPod& cfg, std::vector<std::string>& errors);

bool apply_toml_to_car_config(const TomlDocument& doc, CarConfigPod& cfg, std::string& err);

bool load_car_config_layered(const std::filesystem::path& config_root,
                             const std::string& car_file_or_class,
                             CarConfigPod& out,
                             std::string& err);

bool validate_g920_hardware_config(const G920HardwareConfig& cfg,
                                   std::vector<std::string>& errors);

bool load_g920_hardware_config(const std::filesystem::path& path,
                               G920HardwareConfig& out,
                               std::string& err);

/// Loads saved per-car setup overrides from `<config_root>/setups/<profile_name>.toml`.
/// Returns true if a saved setup existed and loaded cleanly; false if missing or invalid
/// (leaving per-car fields at defaults on missing file, with `err` empty when simply absent).
bool load_car_setup_overrides(const std::filesystem::path& config_root,
                              const std::string& profile_name,
                              LiveSetupOverrides& io_ov,
                              std::string& err);

/// Atomically writes per-car setup overrides to `<config_root>/setups/<profile_name>.toml`.
bool save_car_setup_overrides(const std::filesystem::path& config_root,
                              const std::string& profile_name,
                              const LiveSetupOverrides& ov,
                              std::string& err);

class HotReloadCarConfig {
public:
    HotReloadCarConfig() = default;
    HotReloadCarConfig(const HotReloadCarConfig&) = delete;
    HotReloadCarConfig& operator=(const HotReloadCarConfig&) = delete;

    bool init(const std::filesystem::path& config_root,
              const std::string& car_file_or_class,
              std::string& err);

    /// Lock-free read of the currently active validated CarConfigPod.
    [[nodiscard]] const CarConfigPod& active() const noexcept {
        const std::uint32_t idx = active_idx_.load(std::memory_order_acquire);
        return buffers_[idx & 1U];
    }

    /**
     * Polls mtimes for all 3 config layers (global_defaults, class, car).
     * Returns true if a file changed and was validly reloaded & swapped.
     * Returns false if unchanged (err empty) or on parse/validation failure (err populated),
     * leaving active() untouched on failure.
     */
    bool poll_reload(std::string& err);

    [[nodiscard]] const std::filesystem::path& global_path() const noexcept { return global_.path; }
    [[nodiscard]] const std::filesystem::path& class_path() const noexcept { return class_.path; }
    [[nodiscard]] const std::filesystem::path& car_path() const noexcept { return car_.path; }

private:
    struct TrackedFile {
        std::filesystem::path path;
        std::filesystem::file_time_type mtime{};
        bool exists = false;
    };

    CarConfigPod buffers_[2]{};
    std::atomic<std::uint32_t> active_idx_{0};

    std::filesystem::path config_root_;
    std::string car_file_or_class_;
    TrackedFile global_;
    TrackedFile class_;
    TrackedFile car_;
};

} // namespace gta6sim::config
