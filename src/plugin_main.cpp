#ifndef _WIN32
#error "plugin_main.cpp is Windows-only and must not be built on non-WIN32 targets."
#endif

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <vise.h>
#include <vise_game.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <system_error>
#include <vector>

#include "adapter/vise/vise_game_adapter.hpp"
#include "adapter/vise/vise_overlay_ui.hpp"
#include "audio/tire_audio_synth.hpp"
#include "config/car_spawn_catalog.hpp"
#include "config/config_store.hpp"
#include "config/live_setup_overrides.hpp"
#include "ffb_core/wheelcheck_lut.hpp"
#include "input/dinput8/dinput8_g920_backend.hpp"
#include "runtime/sim_controller.hpp"

namespace {

enum KeyActionBit : std::uint32_t {
    kKeyToggleDevStrip = 1U << 0,
    kKeyToggleModMenu = 1U << 1,
    kKeyGainDown = 1U << 2,
    kKeyGainUp = 1U << 3,
    kKeyLpfDown = 1U << 4,
    kKeyLpfUp = 1U << 5,
    kKeyInvertFfb = 1U << 6,
    kKeyToggleBrakeAxis = 1U << 7,
    kKeySaveHwConfig = 1U << 8,
    kKeyMenuUp = 1U << 9,
    kKeyMenuDown = 1U << 10,
    kKeyMenuLeft = 1U << 11,
    kKeyMenuRight = 1U << 12,
    kKeyAutoFfb = 1U << 13,
    kKeyTestFfbPulse = 1U << 14,
    kKeySpawnConfirm = 1U << 15,
    kKeyMenuClose = 1U << 16,
    kKeyTabPrev = 1U << 17,
    kKeyTabNext = 1U << 18,
};

struct PluginState {
    const vise_host_api_v1* host = nullptr;
    vise_handle_t tick_handle{};
    vise_handle_t key_handle{};
    std::filesystem::path cfg_root{};
    std::filesystem::path hw_cfg_path{};
    gta6sim::config::HotReloadCarConfig hot_reload{};
    gta6sim::config::LiveSetupOverrides live_setup{};
    gta6sim::config::CarConfigPod effective_car_cfg{};
    gta6sim::config::G920HardwareConfig hw_cfg{};
    gta6sim::runtime::SimControllerConfig ctrl_cfg{};
    gta6sim::adapter::vise::ViseGameAdapter adapter{};
    gta6sim::input::dinput8::DInput8G920Backend wheel{};
    gta6sim::audio::TireAudioSynth tire_audio{};
    bool led_escape_logged = false;
    std::uint32_t active_wheel_vid_pid = 0U;
    gta6sim::input::WheelDeviceProfile active_wheel_profile =
        gta6sim::input::kGenericFfbWheelProfile;
    std::uint64_t installed_addon_mask = 0ULL;
    bool addon_probe_done = false;
    std::unique_ptr<gta6sim::runtime::SimController> controller{};
    std::chrono::steady_clock::time_point last_tick{};
    std::uint32_t frame_counter = 0;

    std::atomic<std::uint32_t> pending_keys{0U};
    std::atomic<std::int32_t> pending_quick_spawn_idx{-1};
    std::atomic<bool> mod_menu_open{false};
    std::atomic<std::uint8_t> mod_menu_tab_atomic{0U};
    std::uint64_t active_model_hash64 = 0ULL;
    std::uint32_t active_vehicle_class = 0xFFFFFFFFU;
    std::uint32_t last_vehicle_entity_id = 0U;
    std::uint32_t handling_applied_veh_id = 0U;
    bool handling_applied_mode2 = false;
    bool setup_dirty = true;
    bool use_pacejka = true;
    std::uint32_t prev_wheel_buttons = 0U;
    bool prev_pov_up = false;
    float lights_pulse_s = 0.0f;
    float cam_view_pulse_s = 0.0f;
    std::uint8_t mod_menu_tab = 0U;
    std::int32_t mod_menu_row = 0;
    std::uint8_t spawner_category = 0U;
    std::int32_t spawner_selected_entry = 0;
    float ffb_peak_unit_torque = 0.0f;
    float ffb_pulse_timer_s = 0.0f;
    std::uint64_t ffb_pulse_seq = 0ULL;
    gta6sim::ffb::FfbDiagnostics live_ffb_diag{};
    float ffb_dbg_log_accum_s = 0.0f;
    float hitch_log_cooldown_s = 0.0f;
    std::string active_profile{"sports_modern"};
    std::string status_banner{};
    float status_banner_ttl_s = 0.0f;
};

std::atomic<PluginState*> g_state{nullptr};
std::atomic<bool> g_shutting_down{false};

void on_live_ffb_sink(void* user,
                      float mz_left_nm,
                      float mz_right_nm,
                      float curb_jolt,
                      float speed_mps,
                      bool active) noexcept {
    auto* wheel = static_cast<gta6sim::input::dinput8::DInput8G920Backend*>(user);
    if (wheel == nullptr) {
        return;
    }
    gta6sim::input::dinput8::LiveFfbPacket pkt{};
    pkt.mz_left_nm = mz_left_nm;
    pkt.mz_right_nm = mz_right_nm;
    pkt.curb_jolt = curb_jolt;
    pkt.speed_mps = speed_mps;
    pkt.active = active;
    wheel->submit_live_sat_physics(pkt);
}

[[nodiscard]] constexpr vise_str_view_t make_literal_view(const char* text,
                                                          std::size_t len) noexcept {
    return {text, len};
}

template <std::size_t N>
[[nodiscard]] constexpr vise_str_view_t make_view(const char (&lit)[N]) noexcept {
    return make_literal_view(lit, N - 1U);
}

[[nodiscard]] inline bool host_has_slot(const vise_host_api_v1* host,
                                        std::size_t offset,
                                        std::size_t slot_size) noexcept {
    return host != nullptr && host->size >= offset + slot_size;
}

[[nodiscard]] inline bool host_has_capability(const vise_host_api_v1* host,
                                              const char* cap_name) noexcept {
    if (!host_has_slot(host,
                       offsetof(vise_host_api_v1, query_capability),
                       sizeof(host->query_capability)) ||
        host->query_capability == nullptr) {
        return false;
    }
    std::int32_t present = 0;
    const vise_str_view_t view{cap_name, std::strlen(cap_name)};
    return host->query_capability(host->ctx, view, &present) == VISE_OK && present != 0;
}

[[nodiscard]] const char* map_vehicle_class_to_profile(std::uint32_t veh_class) noexcept {
    switch (veh_class) {
    case 0U:  // Compacts
    case 1U:  // Sedans
    case 12U: // Vans
        return "sedan";
    case 2U:  // SUVs
    case 10U: // Industrial
    case 11U: // Utility
    case 17U: // Service
    case 18U: // Emergency
    case 19U: // Military
    case 20U: // Commercial
        return "suv";
    case 3U: // Coupes
    case 6U: // Sports
        return "sports_modern";
    case 4U: // Muscle
    case 5U: // Sports Classics
        return "muscle_classic";
    case 7U:  // Super
    case 22U: // Open Wheel
        return "gt3";
    case 9U: // Off-Road
        return "rally";
    default:
        return "sports_modern";
    }
}

[[nodiscard]] std::string resolve_car_profile_name(const std::filesystem::path& cfg_root,
                                                   std::uint64_t model_hash64,
                                                   std::uint32_t vehicle_class) {
    if (model_hash64 != 0ULL) {
        std::error_code ec;
        char stem64[24]{};
        std::snprintf(
            stem64, sizeof(stem64), "0x%016llx", static_cast<unsigned long long>(model_hash64));
        const std::filesystem::path p64 = cfg_root / "cars" / (std::string(stem64) + ".toml");
        if (std::filesystem::is_regular_file(p64, ec)) {
            return std::string(stem64);
        }
        ec.clear();
        char stem32[16]{};
        std::snprintf(stem32,
                      sizeof(stem32),
                      "0x%08x",
                      static_cast<unsigned>(model_hash64 & 0xFFFFFFFFULL));
        const std::filesystem::path p32 = cfg_root / "cars" / (std::string(stem32) + ".toml");
        if (std::filesystem::is_regular_file(p32, ec)) {
            return std::string(stem32);
        }
    }
    return std::string(map_vehicle_class_to_profile(vehicle_class));
}

[[nodiscard]] bool save_g920_hardware_toml(const std::filesystem::path& path,
                                           const gta6sim::config::G920HardwareConfig& hw) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(3);
    oss << "# Logitech G920 / G923 hardware calibration & iRacing-style FFB defaults.\n\n";
    oss << "[wheel]\n";
    oss << "range_deg = " << hw.wheel_range_deg << "\n";
    oss << "lock_deg = " << hw.wheel_lock_deg << "\n";
    oss << "steer_deadzone = " << hw.steer_deadzone << "\n";
    oss << "rpm_leds_enabled = " << (hw.rpm_leds_enabled ? "true" : "false") << "\n\n";
    oss << "[pedals]\n";
    oss << "throttle_deadzone = " << hw.throttle_deadzone << "\n";
    oss << "throttle_max_cutoff = " << hw.throttle_max_cutoff << "\n";
    oss << "brake_deadzone = " << hw.brake_deadzone << "\n";
    oss << "brake_max_cutoff = " << hw.brake_max_cutoff << "\n";
    oss << "brake_force_factor = " << hw.brake_force_factor << "\n";
    oss << "clutch_deadzone = " << hw.clutch_deadzone << "\n";
    oss << "clutch_max_cutoff = " << hw.clutch_max_cutoff << "\n";
    oss << "brake_rubber_curve = [\n";
    for (std::uint8_t i = 0; i < hw.brake_rubber_curve.count; ++i) {
        const auto& pt = hw.brake_rubber_curve.points[i];
        oss << "  [" << pt.x << ", " << pt.y << "]";
        if (i + 1U < hw.brake_rubber_curve.count) {
            oss << ",";
        }
        oss << "\n";
    }
    oss << "]\n\n";
    oss << "[ffb]\n";
    oss << "master_gain = " << hw.ffb_master_gain << "\n";
    oss << "damping = " << hw.ffb_damping << "\n";
    oss << "min_force = " << hw.ffb_min_force << "\n";
    oss << "lpf_cutoff_hz = " << hw.ffb_lpf_cutoff_hz << "\n";
    oss << "slew_rate_per_s = " << hw.ffb_slew_rate_per_s << "\n";
    oss << "soft_lock_stiffness = " << hw.ffb_soft_lock_stiffness << "\n";
    oss << "center_gamma = " << hw.ffb_center_gamma << "\n";
    oss << "invert = " << (hw.invert_ffb ? "true" : "false") << "\n";
    oss << "enable_wheelcheck_lut = " << (hw.enable_wheelcheck_lut ? "true" : "false") << "\n";
    oss << "wheelcheck_lut_path = \"" << hw.wheelcheck_lut_path << "\"\n\n";
    oss << "[audio]\n";
    oss << "tire_scrub_volume = " << hw.tire_audio_volume << "\n\n";
    oss << "[hud]\n";
    oss << "use_mph = " << (hw.use_mph ? "true" : "false") << "\n\n";
    oss << "[drivetrain]\n";
    oss << "sequential_mode = " << (hw.sequential_mode ? "true" : "false") << "\n";

    std::error_code ec;
    std::filesystem::create_directories(path.parent_path(), ec);
    const std::filesystem::path tmp_path = path.string() + ".tmp";
    {
        std::ofstream ofs(tmp_path, std::ios::binary | std::ios::trunc);
        if (!ofs.is_open()) {
            return false;
        }
        const std::string content = oss.str();
        ofs.write(content.data(), static_cast<std::streamsize>(content.size()));
        if (!ofs.good()) {
            return false;
        }
    }
    ec.clear();
    std::filesystem::rename(tmp_path, path, ec);
    if (ec) {
        ec.clear();
        std::filesystem::copy_file(tmp_path, path, std::filesystem::copy_options::overwrite_existing, ec);
        std::filesystem::remove(tmp_path);
        return !ec;
    }
    return true;
}

std::filesystem::path resolve_configs_root() {
    HMODULE self_mod = nullptr;
    if (GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS |
                               GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                           reinterpret_cast<LPCWSTR>(&resolve_configs_root),
                           &self_mod) &&
        self_mod != nullptr) {
        wchar_t mod_path[MAX_PATH]{};
        const DWORD len = GetModuleFileNameW(self_mod, mod_path, MAX_PATH);
        if (len > 0U && len < MAX_PATH) {
            std::error_code ec;
            const std::filesystem::path dll_dir = std::filesystem::path(mod_path).parent_path();
            const std::filesystem::path local_cfg = dll_dir / "configs";
            if (std::filesystem::is_directory(local_cfg, ec)) {
                return local_cfg;
            }
            ec.clear();
            const std::filesystem::path parent_cfg = dll_dir.parent_path() / "configs";
            if (std::filesystem::is_directory(parent_cfg, ec)) {
                return parent_cfg;
            }
        }
    }
    return std::filesystem::path("configs");
}

void VISE_CALL on_key_callback(void* user,
                               std::uint32_t vk_code,
                               std::int32_t down,
                               std::uint32_t modifiers) {
    if (down == 0 || (modifiers & VISE_KEY_MOD_REPEAT) != 0U ||
        g_shutting_down.load(std::memory_order_acquire)) {
        return;
    }
    auto* st = static_cast<PluginState*>(user);
    if (st == nullptr || st != g_state.load(std::memory_order_acquire)) {
        return;
    }

    std::uint32_t bit = 0U;
    switch (vk_code) {
    case VK_HOME:
        bit = kKeyToggleDevStrip;
        break;
    case VK_F4:
        if ((modifiers & VISE_KEY_MOD_ALT) == 0U) {
            bit = kKeyToggleModMenu;
        }
        break;
    default:
        break;
    }

    if (bit == 0U && st->mod_menu_open.load(std::memory_order_acquire)) {
        const bool on_spawner_tab =
            (st->mod_menu_tab_atomic.load(std::memory_order_acquire) ==
             gta6sim::adapter::vise::ModMenuState::kTabCarSpawner);
        switch (vk_code) {
        case 'Q':
            bit = kKeyTabPrev;
            break;
        case 'E':
        case VK_TAB:
            bit = kKeyTabNext;
            break;
        case VK_UP:
            bit = kKeyMenuUp;
            break;
        case VK_DOWN:
            bit = kKeyMenuDown;
            break;
        case VK_LEFT:
            bit = kKeyMenuLeft;
            break;
        case VK_RIGHT:
            bit = kKeyMenuRight;
            break;
        case VK_RETURN:
        case VK_SPACE:
            if (on_spawner_tab) {
                bit = kKeySpawnConfirm;
            }
            break;
        case VK_OEM_4: // '['
            if (!on_spawner_tab) {
                bit = kKeyGainDown;
            }
            break;
        case VK_OEM_6: // ']'
            if (!on_spawner_tab) {
                bit = kKeyGainUp;
            }
            break;
        case VK_OEM_COMMA: // ','
            if (!on_spawner_tab) {
                bit = kKeyLpfDown;
            }
            break;
        case VK_OEM_PERIOD: // '.'
            if (!on_spawner_tab) {
                bit = kKeyLpfUp;
            }
            break;
        case 'A':
            if (!on_spawner_tab) {
                bit = kKeyAutoFfb;
            }
            break;
        case 'T':
            if (!on_spawner_tab) {
                bit = kKeyTestFfbPulse;
            }
            break;
        case 'I':
            if (!on_spawner_tab) {
                bit = kKeyInvertFfb;
            }
            break;
        case 'B':
            if (!on_spawner_tab) {
                bit = kKeyToggleBrakeAxis;
            }
            break;
        case 'S':
            if (!on_spawner_tab) {
                bit = kKeySaveHwConfig;
            }
            break;
        case VK_ESCAPE:
            bit = kKeyMenuClose;
            break;
        default:
            if (on_spawner_tab && vk_code >= '1' && vk_code <= '9') {
                st->pending_quick_spawn_idx.store(
                    static_cast<std::int32_t>(vk_code - '1'), std::memory_order_release);
                bit = kKeySpawnConfirm;
            }
            break;
        }
    }

    if (bit != 0U) {
        st->pending_keys.fetch_or(bit, std::memory_order_acq_rel);
    }
}

void set_banner(PluginState& st, const char* msg) {
    st.status_banner = (msg != nullptr) ? msg : "";
    st.status_banner_ttl_s = 4.0f;
}

void toggle_transmission_mode(PluginState& st, bool& ctrl_dirty) {
    const bool to_seq =
        (st.ctrl_cfg.transmission_mode != gta6sim::sim::TransmissionMode::Sequential);
    st.ctrl_cfg.transmission_mode = to_seq ? gta6sim::sim::TransmissionMode::Sequential
                                           : gta6sim::sim::TransmissionMode::Automatic;
    st.adapter.set_sequential_mode(to_seq);
    ctrl_dirty = true;
    set_banner(st, to_seq ? "Transmission: SEQUENTIAL" : "Transmission: AUTOMATIC");
}

void probe_installed_addons(PluginState& st) {
    std::uint64_t mask = 0ULL;
    for (std::size_t i = 0; i < gta6sim::config::kSpawnCarCount; ++i) {
        if (gta6sim::config::kSpawnCarCatalog[i].is_addon &&
            st.adapter.is_model_in_cdimage(gta6sim::config::kSpawnCarCatalog[i].model_hash64)) {
            mask |= (1ULL << i);
        }
    }
    st.installed_addon_mask = mask;
    st.addon_probe_done = true;
}

void process_pending_hotkeys(PluginState& st) {
    const std::uint32_t keys = st.pending_keys.exchange(0U, std::memory_order_acq_rel);
    if (keys == 0U) {
        return;
    }

    bool ctrl_dirty = false;
    bool hw_dirty = false;

    if ((keys & kKeyToggleDevStrip) != 0U) {
        st.ctrl_cfg.hud.show_dev_strip = !st.ctrl_cfg.hud.show_dev_strip;
        ctrl_dirty = true;
        set_banner(st, st.ctrl_cfg.hud.show_dev_strip ? "Dev strip: ON" : "Dev strip: OFF");
    }
    if ((keys & kKeyToggleModMenu) != 0U) {
        const bool next = !st.mod_menu_open.load(std::memory_order_acquire);
        if (next) {
            probe_installed_addons(st);
        }
        st.mod_menu_open.store(next, std::memory_order_release);
    }
    if ((keys & kKeyMenuClose) != 0U) {
        st.mod_menu_open.store(false, std::memory_order_release);
    }
    if ((keys & kKeyGainDown) != 0U) {
        st.hw_cfg.ffb_master_gain = std::clamp(st.hw_cfg.ffb_master_gain - 0.05f, 0.05f, 2.0f);
        hw_dirty = true;
        set_banner(st, "FFB master_gain decreased");
    }
    if ((keys & kKeyGainUp) != 0U) {
        st.hw_cfg.ffb_master_gain = std::clamp(st.hw_cfg.ffb_master_gain + 0.05f, 0.05f, 2.0f);
        hw_dirty = true;
        set_banner(st, "FFB master_gain increased");
    }
    if ((keys & kKeyLpfDown) != 0U) {
        st.hw_cfg.ffb_lpf_cutoff_hz = std::clamp(st.hw_cfg.ffb_lpf_cutoff_hz - 5.0f, 10.0f, 80.0f);
        hw_dirty = true;
        set_banner(st, "FFB LPF cutoff decreased");
    }
    if ((keys & kKeyLpfUp) != 0U) {
        st.hw_cfg.ffb_lpf_cutoff_hz = std::clamp(st.hw_cfg.ffb_lpf_cutoff_hz + 5.0f, 10.0f, 80.0f);
        hw_dirty = true;
        set_banner(st, "FFB LPF cutoff increased");
    }

    const bool mod_open_now = st.mod_menu_open.load(std::memory_order_acquire);
    constexpr std::uint8_t kTabs = gta6sim::adapter::vise::ModMenuState::kTabCount;
    constexpr std::uint8_t kCatCount =
        static_cast<std::uint8_t>(gta6sim::config::SpawnCategory::Count);

    if (mod_open_now && (keys & kKeyTabPrev) != 0U) {
        st.mod_menu_tab = static_cast<std::uint8_t>((st.mod_menu_tab + kTabs - 1U) % kTabs);
        st.mod_menu_tab_atomic.store(st.mod_menu_tab, std::memory_order_release);
        st.mod_menu_row = 0;
        if (st.mod_menu_tab == gta6sim::adapter::vise::ModMenuState::kTabCarSpawner) {
            probe_installed_addons(st);
        }
    }
    if (mod_open_now && (keys & kKeyTabNext) != 0U) {
        st.mod_menu_tab = static_cast<std::uint8_t>((st.mod_menu_tab + 1U) % kTabs);
        st.mod_menu_tab_atomic.store(st.mod_menu_tab, std::memory_order_release);
        st.mod_menu_row = 0;
        if (st.mod_menu_tab == gta6sim::adapter::vise::ModMenuState::kTabCarSpawner) {
            probe_installed_addons(st);
        }
    }

    const bool on_spawner_tab =
        mod_open_now && (st.mod_menu_tab == gta6sim::adapter::vise::ModMenuState::kTabCarSpawner);

    if ((keys & kKeyMenuUp) != 0U) {
        if (on_spawner_tab) {
            const auto cat = static_cast<gta6sim::config::SpawnCategory>(st.spawner_category);
            const std::int32_t count = static_cast<std::int32_t>(
                gta6sim::config::count_cars_in_category(cat, st.installed_addon_mask));
            if (count > 0) {
                st.spawner_selected_entry = (st.spawner_selected_entry + count - 1) % count;
            }
        } else if (mod_open_now) {
            const std::int32_t rows =
                gta6sim::adapter::vise::ModMenuState::row_count_for_tab(st.mod_menu_tab);
            if (rows > 0) {
                st.mod_menu_row = (st.mod_menu_row + rows - 1) % rows;
            }
        }
    }
    if ((keys & kKeyMenuDown) != 0U) {
        if (on_spawner_tab) {
            const auto cat = static_cast<gta6sim::config::SpawnCategory>(st.spawner_category);
            const std::int32_t count = static_cast<std::int32_t>(
                gta6sim::config::count_cars_in_category(cat, st.installed_addon_mask));
            if (count > 0) {
                st.spawner_selected_entry = (st.spawner_selected_entry + 1) % count;
            }
        } else if (mod_open_now) {
            const std::int32_t rows =
                gta6sim::adapter::vise::ModMenuState::row_count_for_tab(st.mod_menu_tab);
            if (rows > 0) {
                st.mod_menu_row = (st.mod_menu_row + 1) % rows;
            }
        }
    }

    if (mod_open_now && (keys & (kKeyMenuLeft | kKeyMenuRight)) != 0U) {
        const float dir = ((keys & kKeyMenuRight) != 0U) ? 1.0f : -1.0f;
        const int step_i = (dir > 0.0f) ? 1 : -1;

        if (on_spawner_tab) {
            if ((keys & kKeyMenuLeft) != 0U) {
                st.spawner_category =
                    static_cast<std::uint8_t>((st.spawner_category + kCatCount - 1U) % kCatCount);
            } else {
                st.spawner_category =
                    static_cast<std::uint8_t>((st.spawner_category + 1U) % kCatCount);
            }
            st.spawner_selected_entry = 0;
        } else if (st.mod_menu_tab == gta6sim::adapter::vise::ModMenuState::kTabCarSetup) {
            switch (st.mod_menu_row) {
            case 0: { // Brake Bias (+/- 0.5%)
                st.live_setup.brake_bias_delta += dir * 0.005f;
                gta6sim::config::clamp_live_setup(st.live_setup);
                st.setup_dirty = true;
                const auto preview =
                    gta6sim::config::apply_live_setup(st.hot_reload.active(), st.live_setup);
                char msg[64]{};
                std::snprintf(msg,
                              sizeof(msg),
                              "Brake Bias: %.1f%% Front",
                              static_cast<double>(preview.brakes.bias_front * 100.0f));
                set_banner(st, msg);
                break;
            }
            case 1: { // ABS: -1 (Car Default) <-> 1 (ON) <-> 0 (OFF)
                static constexpr std::int8_t kAbsCycle[3] = {-1, 1, 0};
                int cur_idx = 0;
                for (int i = 0; i < 3; ++i) {
                    if (kAbsCycle[i] == st.live_setup.abs_mode) {
                        cur_idx = i;
                        break;
                    }
                }
                const int next_idx = (cur_idx + step_i + 3) % 3;
                st.live_setup.abs_mode = kAbsCycle[next_idx];
                gta6sim::config::clamp_live_setup(st.live_setup);
                st.setup_dirty = true;
                if (st.live_setup.abs_mode == 1) {
                    set_banner(st, "ABS: ON (Forced)");
                } else if (st.live_setup.abs_mode == 0) {
                    set_banner(st, "ABS: OFF (Forced)");
                } else {
                    set_banner(st, "ABS: Car Default");
                }
                break;
            }
            case 2: { // Traction Control (0=OFF, 1..5)
                st.live_setup.tc_level = static_cast<std::int8_t>(
                    std::clamp<int>(static_cast<int>(st.live_setup.tc_level) + step_i, 0, 5));
                gta6sim::config::clamp_live_setup(st.live_setup);
                st.setup_dirty = true;
                if (st.live_setup.tc_level <= 0) {
                    set_banner(st, "Traction Control: OFF");
                } else {
                    char msg[48]{};
                    std::snprintf(msg, sizeof(msg), "Traction Control: TC %d", static_cast<int>(st.live_setup.tc_level));
                    set_banner(st, msg);
                }
                break;
            }
            case 3: { // Diff Power Lock (+/- 5%)
                st.live_setup.lsd_power_lock_delta += dir * 0.05f;
                gta6sim::config::clamp_live_setup(st.live_setup);
                st.setup_dirty = true;
                const auto preview =
                    gta6sim::config::apply_live_setup(st.hot_reload.active(), st.live_setup);
                char msg[64]{};
                std::snprintf(msg,
                              sizeof(msg),
                              "Diff Power Lock: %.0f%%",
                              static_cast<double>(preview.drivetrain.lsd_power_lock * 100.0f));
                set_banner(st, msg);
                break;
            }
            case 4: { // Handling Balance (+/- 1%)
                st.live_setup.rear_grip_balance_delta += dir * 0.01f;
                gta6sim::config::clamp_live_setup(st.live_setup);
                st.setup_dirty = true;
                const float bal = st.live_setup.rear_grip_balance_delta;
                if (std::abs(bal) < 0.004f) {
                    set_banner(st, "Handling Balance: Neutral");
                } else {
                    char msg[64]{};
                    std::snprintf(msg,
                                  sizeof(msg),
                                  "Handling Balance: +%d%% %s",
                                  static_cast<int>(std::lround(std::abs(bal) * 100.0f)),
                                  (bal < 0.0f) ? "Oversteer" : "Understeer");
                    set_banner(st, msg);
                }
                break;
            }
            case 5: { // Car FFB Scale (Per-Car Gain Trim, +/- 5%)
                st.live_setup.ffb_gain_scale += dir * 0.05f;
                gta6sim::config::clamp_live_setup(st.live_setup);
                st.setup_dirty = true;
                char msg[64]{};
                std::snprintf(msg,
                              sizeof(msg),
                              "Car FFB Scale: %.0f%% (press S to save)",
                              static_cast<double>(st.live_setup.ffb_gain_scale * 100.0f));
                set_banner(st, msg);
                break;
            }
            case 6: { // Transmission (SEQ / AUTO)
                toggle_transmission_mode(st, ctrl_dirty);
                st.hw_cfg.sequential_mode =
                    (st.ctrl_cfg.transmission_mode == gta6sim::sim::TransmissionMode::Sequential);
                break;
            }
            case 7: { // Physics & Tire Model: M3 Pacejka -> M3 Brush -> M2 Handling -> M1 Shadow
                struct PhysChoice {
                    gta6sim::adapter::PhysicsMode mode;
                    bool pacejka;
                    const char* banner;
                };
                static constexpr PhysChoice kChoices[4] = {
                    {gta6sim::adapter::PhysicsMode::TireForceReplace, true, "Physics: M3 Pacejka MF"},
                    {gta6sim::adapter::PhysicsMode::TireForceReplace, false, "Physics: M3 Analytic Brush"},
                    {gta6sim::adapter::PhysicsMode::HandlingPlusAugment, true, "Physics: M2 Handling+Aero"},
                    {gta6sim::adapter::PhysicsMode::ShadowTelemetry, true, "Physics: M1 Shadow"},
                };
                const auto max_m = st.adapter.max_supported_mode();
                int cur = 3;
                if (st.ctrl_cfg.physics_mode == gta6sim::adapter::PhysicsMode::TireForceReplace) {
                    cur = st.use_pacejka ? 0 : 1;
                } else if (st.ctrl_cfg.physics_mode == gta6sim::adapter::PhysicsMode::HandlingPlusAugment) {
                    cur = 2;
                }
                int next = cur;
                for (int tries = 0; tries < 4; ++tries) {
                    next = (next + step_i + 4) % 4;
                    if (static_cast<int>(kChoices[next].mode) <= static_cast<int>(max_m)) {
                        break;
                    }
                }
                st.ctrl_cfg.physics_mode = kChoices[next].mode;
                st.use_pacejka = kChoices[next].pacejka;
                st.handling_applied_mode2 = false;
                st.handling_applied_veh_id = 0U;
                ctrl_dirty = true;
                set_banner(st, kChoices[next].banner);
                break;
            }
            default:
                break;
            }
        } else if (st.mod_menu_tab == gta6sim::adapter::vise::ModMenuState::kTabWheelFfb) {
            switch (st.mod_menu_row) {
            case 0:
                st.hw_cfg.ffb_master_gain =
                    std::clamp(st.hw_cfg.ffb_master_gain + dir * 0.05f, 0.0f, 2.0f);
                hw_dirty = true;
                set_banner(st, "Updated FFB Strength");
                break;
            case 1:
                st.hw_cfg.ffb_damping = std::clamp(st.hw_cfg.ffb_damping + dir * 0.05f, 0.0f, 1.0f);
                hw_dirty = true;
                set_banner(st, "Updated FFB Damping");
                break;
            case 2:
                st.hw_cfg.ffb_lpf_cutoff_hz =
                    std::clamp(st.hw_cfg.ffb_lpf_cutoff_hz + dir * 2.0f, 10.0f, 80.0f);
                hw_dirty = true;
                set_banner(st, "Updated FFB Smoothing (LPF)");
                break;
            case 3:
                st.hw_cfg.ffb_min_force =
                    std::clamp(st.hw_cfg.ffb_min_force + dir * 0.01f, 0.0f, 0.25f);
                hw_dirty = true;
                set_banner(st, "Updated FFB Min Force");
                break;
            case 4: {
                st.live_setup.ffb_center_gamma += dir * 0.05f;
                gta6sim::config::clamp_live_setup(st.live_setup);
                st.wheel.set_ffb_center_gamma(st.live_setup.ffb_center_gamma);
                char msg[64]{};
                std::snprintf(msg,
                              sizeof(msg),
                              "G923 Center Feel: %.2f",
                              static_cast<double>(st.live_setup.ffb_center_gamma));
                set_banner(st, msg);
                break;
            }
            case 5: { // Max Wheel Angle: AUTO (<180) / 360..900 step 30
                if (st.hw_cfg.wheel_lock_deg < 180.0f) {
                    st.hw_cfg.wheel_lock_deg = (dir > 0.0f) ? 360.0f : 900.0f;
                } else {
                    const float next = st.hw_cfg.wheel_lock_deg + dir * 30.0f;
                    st.hw_cfg.wheel_lock_deg = (next < 360.0f) ? 0.0f : std::min(next, 900.0f);
                }
                hw_dirty = true;
                set_banner(st, "Updated Max Wheel Angle");
                break;
            }
            case 6:
                st.hw_cfg.ffb_soft_lock_stiffness =
                    std::clamp(st.hw_cfg.ffb_soft_lock_stiffness + dir * 0.05f, 0.0f, 1.0f);
                hw_dirty = true;
                set_banner(st, "Updated Soft-Lock Stiffness");
                break;
            case 7:
                st.live_setup.rpm_leds_enabled = !st.live_setup.rpm_leds_enabled;
                set_banner(st,
                           st.live_setup.rpm_leds_enabled ? "Wheel RPM Shift LEDs: ON"
                                                          : "Wheel RPM Shift LEDs: OFF");
                break;
            case 8: {
                const bool next = !st.wheel.invert_ffb();
                st.hw_cfg.invert_ffb = next;
                st.wheel.set_invert_ffb(next);
                hw_dirty = true;
                set_banner(st, next ? "FFB Polarity: INVERTED" : "FFB Polarity: NORMAL");
                break;
            }
            default:
                break;
            }
        } else { // Tab 2: Pedals & Audio (8 rows)
            switch (st.mod_menu_row) {
            case 0:
                st.hw_cfg.brake_max_cutoff =
                    std::clamp(st.hw_cfg.brake_max_cutoff + dir * 0.02f, 0.40f, 1.0f);
                hw_dirty = true;
                set_banner(st, "Updated Brake Max Cutoff");
                break;
            case 1:
                st.hw_cfg.brake_force_factor =
                    std::clamp(st.hw_cfg.brake_force_factor + dir * 0.10f, 1.0f, 3.5f);
                hw_dirty = true;
                set_banner(st, "Updated Brake Force Curve");
                break;
            case 2:
                st.hw_cfg.brake_deadzone =
                    std::clamp(st.hw_cfg.brake_deadzone + dir * 0.005f, 0.0f, 0.15f);
                hw_dirty = true;
                set_banner(st, "Updated Brake Deadzone");
                break;
            case 3:
                st.hw_cfg.throttle_max_cutoff =
                    std::clamp(st.hw_cfg.throttle_max_cutoff + dir * 0.02f, 0.60f, 1.0f);
                hw_dirty = true;
                set_banner(st, "Updated Throttle Max Cutoff");
                break;
            case 4:
                st.hw_cfg.clutch_max_cutoff =
                    std::clamp(st.hw_cfg.clutch_max_cutoff + dir * 0.02f, 0.60f, 1.0f);
                hw_dirty = true;
                set_banner(st, "Updated Clutch Max Cutoff");
                break;
            case 5:
                st.hw_cfg.tire_audio_volume =
                    std::clamp(st.hw_cfg.tire_audio_volume + dir * 0.05f, 0.0f, 1.0f);
                hw_dirty = true;
                set_banner(st, "Updated Tire Scrub Audio");
                break;
            case 6:
                st.live_setup.use_mph = !st.live_setup.use_mph;
                st.ctrl_cfg.hud.use_mph = st.live_setup.use_mph;
                ctrl_dirty = true;
                set_banner(st, st.live_setup.use_mph ? "Speed Units: MPH" : "Speed Units: KM/H");
                break;
            default:
                break;
            }
        }
    }

    if ((keys & kKeyAutoFfb) != 0U) {
        if (st.ffb_peak_unit_torque > 0.15f) {
            st.hw_cfg.ffb_master_gain =
                std::clamp(0.82f / st.ffb_peak_unit_torque, 0.10f, 1.50f);
            st.ffb_peak_unit_torque = 0.0f;
            hw_dirty = true;
            char msg[96]{};
            std::snprintf(msg,
                          sizeof(msg),
                          "Auto-FFB set Strength to %.0f%%",
                          static_cast<double>(st.hw_cfg.ffb_master_gain * 100.0f));
            set_banner(st, msg);
        } else {
            set_banner(st, "Auto-FFB: drive a couple corners first");
        }
    }
    if ((keys & kKeyTestFfbPulse) != 0U) {
        st.ffb_pulse_timer_s = 0.45f;
        st.wheel.set_live_sat_mode(false);
        set_banner(st, "FFB Test Pulse: +0.30 RIGHT (0.45s) - watch wheel dir!");
    }
    if ((keys & kKeyInvertFfb) != 0U) {
        const bool next = !st.wheel.invert_ffb();
        st.hw_cfg.invert_ffb = next;
        st.wheel.set_invert_ffb(next);
        hw_dirty = true;
        set_banner(st, next ? "FFB Polarity: INVERTED" : "FFB Polarity: NORMAL");
    }
    if ((keys & kKeyToggleBrakeAxis) != 0U) {
        const bool next = !st.wheel.brake_uses_z();
        st.wheel.set_brake_uses_z(next);
        set_banner(st, next ? "Brake axis: DIJOFS_Z (lZ)" : "Brake axis: DIJOFS_RZ (lRz)");
    }
    if ((keys & kKeySaveHwConfig) != 0U) {
        st.hw_cfg.ffb_center_gamma = st.live_setup.ffb_center_gamma;
        st.hw_cfg.rpm_leds_enabled = st.live_setup.rpm_leds_enabled;
        st.hw_cfg.use_mph = st.live_setup.use_mph;
        st.hw_cfg.sequential_mode =
            (st.ctrl_cfg.transmission_mode == gta6sim::sim::TransmissionMode::Sequential);
        const bool hw_ok = save_g920_hardware_toml(st.hw_cfg_path, st.hw_cfg);
        std::string setup_err;
        bool car_ok = false;
        if (!st.active_profile.empty()) {
            car_ok = gta6sim::config::save_car_setup_overrides(
                st.cfg_root, st.active_profile, st.live_setup, setup_err);
        }
        if (hw_ok && car_ok) {
            const auto* cat_car =
                gta6sim::config::find_spawn_car_by_hash(st.active_model_hash64);
            const char* cname =
                (cat_car != nullptr && cat_car->display_name != nullptr)
                    ? cat_car->display_name
                    : st.active_profile.c_str();
            char msg[96]{};
            std::snprintf(msg, sizeof(msg), "Saved wheel config + setup for %s", cname);
            set_banner(st, msg);
            st.adapter.log(gta6sim::adapter::LogLevel::Info, msg);
        } else if (hw_ok) {
            set_banner(st, "Saved configs/hardware/g920_default.toml");
            st.adapter.log(gta6sim::adapter::LogLevel::Info,
                           "Saved updated G920 calibration to g920_default.toml.");
        } else {
            set_banner(st, "ERROR: failed to save g920_default.toml");
            st.adapter.log(gta6sim::adapter::LogLevel::Warn,
                           "Failed to write g920_default.toml.");
        }
    }
    if ((keys & kKeySpawnConfirm) != 0U && on_spawner_tab) {
        const auto cat = static_cast<gta6sim::config::SpawnCategory>(st.spawner_category);
        const std::int32_t cat_count = static_cast<std::int32_t>(
            gta6sim::config::count_cars_in_category(cat, st.installed_addon_mask));
        const std::int32_t quick_idx =
            st.pending_quick_spawn_idx.exchange(-1, std::memory_order_acq_rel);
        std::int32_t target_idx = st.spawner_selected_entry;
        if (quick_idx >= 0) {
            if (quick_idx < cat_count) {
                target_idx = quick_idx;
                st.spawner_selected_entry = quick_idx;
            } else {
                target_idx = -1;
            }
        }
        if (target_idx >= 0 && target_idx < cat_count) {
            const auto* car = gta6sim::config::get_car_in_category(
                cat, static_cast<std::size_t>(target_idx), st.installed_addon_mask);
            if (car != nullptr) {
                st.mod_menu_open.store(false, std::memory_order_release);
                if (st.adapter.request_spawn_vehicle(car->model_hash64, car->display_name)) {
                    char msg[96]{};
                    std::snprintf(msg,
                                  sizeof(msg),
                                  "Spawning: %s (%s)",
                                  car->display_name,
                                  car->spec_tag);
                    set_banner(st, msg);
                } else {
                    set_banner(st, "Spawn unavailable (natives not live or spawn busy)");
                }
            }
        }
    } else {
        (void)st.pending_quick_spawn_idx.exchange(-1, std::memory_order_acq_rel);
    }

    if (ctrl_dirty && st.controller != nullptr) {
        st.controller->set_config(st.ctrl_cfg);
    }
    if (hw_dirty) {
        st.wheel.set_hardware_config(st.hw_cfg);
        if (st.controller != nullptr) {
            st.controller->set_hardware_config(st.hw_cfg);
        }
    }
}

void VISE_CALL on_tick_callback(void* user, double dt_seconds) {
    if (g_shutting_down.load(std::memory_order_acquire)) {
        return;
    }
    auto* st = static_cast<PluginState*>(user);
    if (st == nullptr || st != g_state.load(std::memory_order_acquire) || st->controller == nullptr) {
        return;
    }

    const auto now = std::chrono::steady_clock::now();
    float dt_s = 0.0f;
    if (std::isfinite(dt_seconds) && dt_seconds > 0.0) {
        dt_s = static_cast<float>(dt_seconds);
    } else {
        dt_s = std::chrono::duration<float>(now - st->last_tick).count();
    }
    st->last_tick = now;
    dt_s = std::clamp(dt_s, 0.0f, 0.1f);

    if (st->status_banner_ttl_s > 0.0f) {
        st->status_banner_ttl_s = std::max(0.0f, st->status_banner_ttl_s - dt_s);
        if (st->status_banner_ttl_s <= 0.0f) {
            st->status_banner.clear();
        }
    }

    process_pending_hotkeys(*st);

    // Sync detected racing wheel profile (Logitech, Thrustmaster, Fanatec, MOZA, Simagic, Generic)
    // so paddle/handbrake masks and FFB defaults adapt automatically on connect/hot-swap.
    {
        gta6sim::input::WheelDeviceProfile prof{};
        if (st->wheel.is_connected() && st->wheel.poll_device_profile(prof)) {
            const std::uint32_t vp =
                (static_cast<std::uint32_t>(prof.vid) << 16U) | static_cast<std::uint32_t>(prof.pid);
            if (vp != st->active_wheel_vid_pid && vp != 0U) {
                st->active_wheel_vid_pid = vp;
                st->active_wheel_profile = prof;
                st->ctrl_cfg.shift_up_button_mask = prof.shift_up_mask;
                st->ctrl_cfg.shift_down_button_mask = prof.shift_down_mask;
                st->ctrl_cfg.handbrake_button_mask = prof.handbrake_mask;
                st->controller->set_config(st->ctrl_cfg);
                if (prof.vid != gta6sim::input::kVidLogitech) {
                    st->wheel.set_invert_ffb(prof.default_invert_ffb);
                }
                char wbuf[160]{};
                std::snprintf(wbuf,
                              sizeof(wbuf),
                              "Detected wheel: %s (VID=0x%04X PID=0x%04X, esc_leds=%d).",
                              prof.display_name,
                              static_cast<unsigned int>(prof.vid),
                              static_cast<unsigned int>(prof.pid),
                              prof.supports_logitech_escape_leds ? 1 : 0);
                st->adapter.log(gta6sim::adapter::LogLevel::Info, wbuf);
            }
        }
    }

    const auto& active_car = st->hot_reload.active();
    const float eff_half_lock =
        (st->hw_cfg.wheel_lock_deg >= 180.0f)
            ? (0.5f * st->hw_cfg.wheel_lock_deg)
            : active_car.steering.max_wheel_angle_deg;
    st->adapter.set_steer_lock_scale(st->hw_cfg.wheel_range_deg * 0.5f, eff_half_lock);
    const auto t0 = std::chrono::steady_clock::now();
    st->adapter.begin_tick(dt_s, active_car.chassis.mass_kg, active_car.chassis.front_weight_bias);
    const auto t1 = std::chrono::steady_clock::now();

    // Dynamic vehicle profile lookup & Mode 2 HandlingPlusAugment sync when entering/switching cars.
    const auto& live_snap = st->adapter.last_snapshot();
    if (live_snap.in_vehicle) {
        const std::uint64_t mh64 = st->adapter.last_model_hash64();
        const std::uint32_t vc = st->adapter.last_vehicle_class();
        const bool entered_new_entity =
            (live_snap.vehicle_entity_id != 0U &&
             live_snap.vehicle_entity_id != st->last_vehicle_entity_id);
        bool did_controller_reset = false;
        if (mh64 != st->active_model_hash64 || vc != st->active_vehicle_class) {
            st->active_model_hash64 = mh64;
            st->active_vehicle_class = vc;
            st->handling_applied_veh_id = 0U;
            // Reset per-car setup overrides and auto-load saved setup for this car if present.
            gta6sim::config::reset_per_car_setup(st->live_setup);
            st->setup_dirty = true;
            const std::string desired_profile = resolve_car_profile_name(st->cfg_root, mh64, vc);
            std::string setup_err;
            const bool loaded_saved_setup = gta6sim::config::load_car_setup_overrides(
                st->cfg_root, desired_profile, st->live_setup, setup_err);
            if (!setup_err.empty()) {
                st->adapter.log(gta6sim::adapter::LogLevel::Warn, setup_err.c_str());
            }
            if (desired_profile != st->active_profile) {
                std::string err;
                if (st->hot_reload.init(st->cfg_root, desired_profile, err)) {
                    st->active_profile = desired_profile;
                    st->effective_car_cfg =
                        gta6sim::config::apply_live_setup(st->hot_reload.active(), st->live_setup);
                    st->controller->reset(live_snap.speed_mps, 1);
                    did_controller_reset = true;
                    char log_buf[192]{};
                    std::snprintf(log_buf,
                                  sizeof(log_buf),
                                  "Switched car profile to '%s' (model=0x%016llX, class=%u, saved_setup=%d).",
                                  desired_profile.c_str(),
                                  static_cast<unsigned long long>(mh64),
                                  vc,
                                  loaded_saved_setup ? 1 : 0);
                    st->adapter.log(gta6sim::adapter::LogLevel::Info, log_buf);
                } else if (!err.empty()) {
                    st->adapter.log(gta6sim::adapter::LogLevel::Warn, err.c_str());
                }
            } else if (loaded_saved_setup) {
                st->effective_car_cfg =
                    gta6sim::config::apply_live_setup(st->hot_reload.active(), st->live_setup);
            }
        }
        if (entered_new_entity) {
            st->last_vehicle_entity_id = live_snap.vehicle_entity_id;
            if (!did_controller_reset) {
                st->controller->reset(live_snap.speed_mps, 1);
            }
        }

        const bool want_m2 =
            (st->ctrl_cfg.physics_mode == gta6sim::adapter::PhysicsMode::HandlingPlusAugment) &&
            live_snap.is_player_driving;
        if (want_m2 && (!st->handling_applied_mode2 ||
                        st->handling_applied_veh_id != live_snap.vehicle_entity_id)) {
            const auto& car = st->effective_car_cfg;
            gta6sim::adapter::HandlingOverride ov{};
            ov.enabled = true;
            ov.model_hash = live_snap.model_hash;
            ov.mass_kg = car.chassis.mass_kg;
            ov.drag_coeff = car.chassis.aero_cd_a;
            ov.grip_scale = std::clamp(car.tires.mu_peak / 1.35f, 0.85f, 1.35f);
            ov.brake_force_scale = std::clamp(car.brakes.max_torque_nm / 5200.0f, 0.8f, 1.4f);
            ov.suspension_stiffness_scale =
                std::clamp(car.suspension.spring_front_n_m / 90000.0f, 0.7f, 1.8f);
            ov.steer_lock_deg = car.steering.max_road_wheel_deg;
            (void)st->adapter.apply_handling_override(ov);
            st->handling_applied_mode2 = true;
            st->handling_applied_veh_id = live_snap.vehicle_entity_id;
        } else if (!want_m2 && st->handling_applied_mode2) {
            gta6sim::adapter::HandlingOverride ov{};
            ov.enabled = false;
            (void)st->adapter.apply_handling_override(ov);
            st->handling_applied_mode2 = false;
            st->handling_applied_veh_id = 0U;
        }
    } else {
        st->last_vehicle_entity_id = 0U;
        if (st->handling_applied_mode2) {
            gta6sim::adapter::HandlingOverride ov{};
            ov.enabled = false;
            (void)st->adapter.apply_handling_override(ov);
            st->handling_applied_mode2 = false;
            st->handling_applied_veh_id = 0U;
        }
    }

    if ((++st->frame_counter & 63U) == 0U) {
        std::string err;
        if (st->hot_reload.poll_reload(err)) {
            st->setup_dirty = true;
        } else if (!err.empty()) {
            st->adapter.log(gta6sim::adapter::LogLevel::Warn, err.c_str());
        }

        // Optional one-shot sandbox command file (deleted immediately after execution).
        std::error_code ec;
        const std::filesystem::path cmd_path = st->cfg_root.parent_path() / "gta6_sim_oneshot.txt";
        if (std::filesystem::exists(cmd_path, ec) && !ec) {
            std::ifstream in(cmd_path);
            std::string line;
            std::vector<std::string> cmds;
            while (std::getline(in, line)) {
                if (!line.empty() && line.back() == '\r') {
                    line.pop_back();
                }
                if (!line.empty()) {
                    cmds.push_back(line);
                }
            }
            in.close();
            (void)std::filesystem::remove(cmd_path, ec);
            for (const auto& cmd : cmds) {
                std::istringstream iss(cmd);
                std::string verb;
                iss >> verb;
                if (verb == "day") {
                    if (st->adapter.set_clock_time(12, 0)) {
                        set_banner(*st, "Time set to Daytime (12:00)");
                    }
                } else if (verb == "time") {
                    int h = 12, m = 0;
                    if (iss >> h >> m && st->adapter.set_clock_time(h, m)) {
                        char msg[64]{};
                        std::snprintf(msg, sizeof(msg), "Time set to %02d:%02d", h, m);
                        set_banner(*st, msg);
                    }
                } else if (verb == "max_cash") {
                    std::int64_t bal = -1;
                    if (st->adapter.give_max_wallet_cash(bal)) {
                        char msg[64]{};
                        std::snprintf(msg, sizeof(msg), "Wallet Cash: $%lld",
                                      static_cast<long long>(bal));
                        set_banner(*st, msg);
                    }
                } else if (verb == "loadout") {
                    if (st->adapter.request_stealth_loadout()) {
                        set_banner(*st, "Granting Stealth Loadout...");
                    }
                } else if (verb == "restock") {
                    if (st->adapter.request_restock_bombs_zombix()) {
                        set_banner(*st, "Restocking Grenades, Bombs & Zombix...");
                    }
                } else if (verb == "sniper_jet") {
                    if (st->adapter.request_sniper_parachute_jet()) {
                        set_banner(*st, "Granting Silenced Sniper, Parachute & Jet...");
                    }
                } else if (verb == "airport_jet") {
                    if (st->adapter.request_airport_jet()) {
                        set_banner(*st, "Teleporting to VCIA Airport Runway...");
                    }
                } else if (verb == "heli_kit") {
                    if (st->adapter.request_heli_kit()) {
                        set_banner(*st, "Spawning Volatus Heli, Parachute, Snap Gun & Meds...");
                    }
                } else if (verb == "snap_gun") {
                    if (st->adapter.give_snap_gun_once()) {
                        set_banner(*st, "Granted: Snap Gun (tool_snap_gun)");
                    }
                } else if (verb == "third_person") {
                    if (st->adapter.force_third_person_once()) {
                        set_banner(*st, "Cleared native First-Person camera latch");
                    }
                }
            }
        }
    }

    // Apply live black-box setup overrides onto active car config for Mode 3, SimController, and FFB.
    st->effective_car_cfg =
        gta6sim::config::apply_live_setup(st->hot_reload.active(), st->live_setup);
    if (st->setup_dirty) {
        st->wheel.set_ffb_car_config(st->effective_car_cfg);
        st->setup_dirty = false;
    }
    st->wheel.set_ffb_center_gamma(st->live_setup.ffb_center_gamma);

    const bool mode3_active =
        (st->ctrl_cfg.physics_mode == gta6sim::adapter::PhysicsMode::TireForceReplace);
    st->adapter.set_tire_replace_config(
        st->effective_car_cfg,
        mode3_active,
        st->use_pacejka,
        gta6sim::config::tc_slip_threshold(st->live_setup.tc_level));
    st->controller->set_hud_live_meta(st->effective_car_cfg.brakes.bias_front,
                                      st->live_setup.tc_level,
                                      st->adapter.last_surface_label(),
                                      st->adapter.last_m3_abs_active());

    const auto t2 = std::chrono::steady_clock::now();
    (void)st->controller->step_physics(dt_s);
    const auto t3 = std::chrono::steady_clock::now();

    // Forward shift ignition cut into Mode 3 physics hook.
    st->adapter.set_shift_ignition_cut(st->controller->last_step().telemetry.ignition_cut);

    // Poll single-clock 250 Hz FFB diagnostics and update HUD external FFB state before step_frame.
    (void)st->wheel.poll_ffb_diagnostics(st->live_ffb_diag);
    const bool driving_ok = live_snap.in_vehicle && live_snap.is_player_driving &&
                            st->controller->last_wheel_snapshot().connected;
    st->controller->set_external_ffb_diagnostics(st->live_ffb_diag, driving_ok);

    // In Mode 1/2, publish 1 LiveFfbPacket per tick via the script-thread-only Seqlock.
    // In Mode 3, detour_apply_wheel_tire_force publishes directly via the physics-thread-only Seqlock.
    // Atomic gates (use_m3_live_sat_, ffb_driving_active_) prevent any multi-writer Seqlock race!
    const bool m3_live_active =
        (st->ctrl_cfg.physics_mode == gta6sim::adapter::PhysicsMode::TireForceReplace) &&
        st->adapter.hook_tire_live() && driving_ok && st->adapter.cwheel_live();
    if (st->ffb_pulse_timer_s <= 0.0f) {
        st->wheel.set_use_m3_live_sat(m3_live_active);
        st->wheel.set_ffb_driving_active(driving_ok);
        if (driving_ok && !m3_live_active) {
            const auto& sat = st->controller->last_step().sat;
            gta6sim::input::dinput8::LiveFfbPacket pkt{};
            pkt.mz_left_nm = sat.mz_left_nm;
            pkt.mz_right_nm = sat.mz_right_nm;
            pkt.curb_jolt = sat.curb_jolt;
            pkt.speed_mps = sat.speed_mps;
            pkt.active = true;
            st->wheel.submit_live_sat_script(pkt);
        }
    }

    st->controller->step_frame(dt_s);
    const auto t4 = std::chrono::steady_clock::now();

    if (st->hitch_log_cooldown_s > 0.0f) {
        st->hitch_log_cooldown_s = std::max(0.0f, st->hitch_log_cooldown_s - dt_s);
    }
    const auto total_us = std::chrono::duration_cast<std::chrono::microseconds>(t4 - t0).count();
    if (total_us > 18000 && st->hitch_log_cooldown_s <= 0.0f) {
        st->hitch_log_cooldown_s = 3.0f;
        const auto u_begin = std::chrono::duration_cast<std::chrono::microseconds>(t1 - t0).count();
        const auto u_mid = std::chrono::duration_cast<std::chrono::microseconds>(t2 - t1).count();
        const auto u_phys = std::chrono::duration_cast<std::chrono::microseconds>(t3 - t2).count();
        const auto u_frame = std::chrono::duration_cast<std::chrono::microseconds>(t4 - t3).count();
        char hbuf[160]{};
        std::snprintf(hbuf,
                      sizeof(hbuf),
                      "HITCH: total=%lldus begin=%lldus mid=%lldus phys=%lldus frame=%lldus",
                      static_cast<long long>(total_us),
                      static_cast<long long>(u_begin),
                      static_cast<long long>(u_mid),
                      static_cast<long long>(u_phys),
                      static_cast<long long>(u_frame));
        st->adapter.log(gta6sim::adapter::LogLevel::Info, hbuf);
    }

    // Update realistic per-gear idle lugging speed for sequential anti-7th-gear dead-stop guard.
    // (Gear ratio & shift cut/blip are already published in lockstep inside submit_drivetrain().)
    {
        const auto& car = st->effective_car_cfg;
        const std::int8_t cur_g = st->controller->last_step().telemetry.gear;
        float idle_spd = 2.5f;
        if (cur_g >= 1 && car.drivetrain.gear_count > 0U) {
            const int max_g_idx = static_cast<int>(
                std::min<std::size_t>(car.drivetrain.gear_count,
                                      car.drivetrain.gear_ratios.size())) - 1;
            const std::size_t idx =
                static_cast<std::size_t>(std::clamp<int>(cur_g - 1, 0, max_g_idx));
            const float gr = std::max(car.drivetrain.gear_ratios[idx], 0.3f);
            const float fd = std::max(car.drivetrain.final_drive, 1.0f);
            const auto live_r = [](float sr, float fb) noexcept {
                return (std::isfinite(sr) && sr > 0.12f && sr < 1.25f) ? sr : std::max(fb, 0.25f);
            };
            const float rf = 0.5f * (live_r(live_snap.wheels[0].radius_m, car.tires.radius_front_m) +
                                     live_r(live_snap.wheels[1].radius_m, car.tires.radius_front_m));
            const float rr = 0.5f * (live_r(live_snap.wheels[2].radius_m, car.tires.radius_rear_m) +
                                     live_r(live_snap.wheels[3].radius_m, car.tires.radius_rear_m));
            float r_w = rr;
            if (car.drivetrain.layout == gta6sim::config::DriveLayout::FWD) {
                r_w = rf;
            } else if (car.drivetrain.layout == gta6sim::config::DriveLayout::AWD) {
                r_w = gta6sim::math::lerp(rr, rf, std::clamp(car.drivetrain.awd_front_split, 0.0f, 1.0f));
            }
            const float idle_rad_s = car.drivetrain.idle_rpm * (2.0f * gta6sim::math::kPi / 60.0f);
            idle_spd = (idle_rad_s * r_w) / (gr * fd);
        }
        st->adapter.set_gear_lugging_speed(idle_spd);
    }

    // Unified RPM / Redline / Max RPM single source of truth shared by Bottom-Right HUD,
    // Home DevStrip, 3D dash tachometer sync, and Logitech wheel shift LEDs.
    const auto& step_unified = st->controller->last_step();
    const auto& car_unified = st->effective_car_cfg;
    const bool mode3_rpm_live =
        (st->ctrl_cfg.physics_mode == gta6sim::adapter::PhysicsMode::TireForceReplace) &&
        driving_ok &&
        std::isfinite(step_unified.telemetry.engine_rpm) &&
        step_unified.telemetry.engine_rpm > 100.0f;
    const float unified_rpm =
        mode3_rpm_live
            ? step_unified.telemetry.engine_rpm
            : ((live_snap.engine_rpm > 100.0f) ? live_snap.engine_rpm
                                               : step_unified.telemetry.engine_rpm);
    const float unified_max_rpm =
        mode3_rpm_live
            ? car_unified.drivetrain.max_rpm
            : ((live_snap.engine_redline_rpm > 1500.0f) ? live_snap.engine_redline_rpm
                                                        : car_unified.drivetrain.max_rpm);
    const float unified_red_rpm =
        mode3_rpm_live
            ? car_unified.drivetrain.redline_rpm
            : ((live_snap.engine_redline_rpm > 1500.0f)
                   ? (live_snap.engine_redline_rpm * 0.94f)
                   : car_unified.drivetrain.redline_rpm);
    const std::int8_t unified_gear =
        (driving_ok || live_snap.current_gear == 0)
            ? step_unified.telemetry.gear
            : static_cast<std::int8_t>(live_snap.current_gear);

    // Feed unified sim RPM into Logitech wheel shift LEDs and procedural tire/surface DSP.
    {
        const float led_first =
            std::max(car_unified.drivetrain.idle_rpm + 400.0f, unified_red_rpm * 0.45f);
        const float led_red = std::max(led_first + 800.0f, unified_red_rpm * 0.96f);
        st->wheel.set_rpm_led_target(unified_rpm,
                                     led_first,
                                     led_red,
                                     live_snap.in_vehicle && live_snap.is_player_driving &&
                                         st->live_setup.rpm_leds_enabled);
        if (!st->led_escape_logged && st->live_setup.rpm_leds_enabled &&
            live_snap.in_vehicle && live_snap.is_player_driving) {
            const std::int32_t lhr = st->wheel.last_led_escape_hr();
            if (lhr != 1) {
                st->led_escape_logged = true;
                char lbuf[192]{};
                std::snprintf(lbuf,
                              sizeof(lbuf),
                              "Logitech DirectInput Escape RPM LEDs: hr=0x%08X (%s) sim=%.0f/%.0f nat=%.0f/%.0f led=[%.0f..%.0f].",
                              static_cast<unsigned int>(lhr),
                              (lhr >= 0) ? "OK" : "unsupported",
                              static_cast<double>(unified_rpm),
                              static_cast<double>(unified_red_rpm),
                              static_cast<double>(live_snap.engine_rpm),
                              static_cast<double>(live_snap.engine_redline_rpm),
                              static_cast<double>(led_first),
                              static_cast<double>(led_red));
                st->adapter.log(gta6sim::adapter::LogLevel::Info, lbuf);
            }
        }

        gta6sim::audio::TireAudioInput a_in{};
        a_in.active = live_snap.in_vehicle && live_snap.is_player_driving;
        a_in.master_volume = st->hw_cfg.tire_audio_volume;
        a_in.speed_mps = live_snap.speed_mps;
        a_in.front_util = step_unified.sat.front_friction_util;
        a_in.rear_util = step_unified.sat.rear_friction_util;
        a_in.front_slip_rad = std::abs(step_unified.sat.front_slip_angle_peak_rad);
        a_in.rear_slip_rad = std::abs(step_unified.sat.rear_slip_angle_peak_rad);
        a_in.offroad = st->adapter.last_offroad_factor();
        a_in.wet_factor = st->adapter.last_wet_factor();
        a_in.kerb_thump = st->adapter.last_kerb_thump();
        a_in.impact_thump = st->adapter.last_crash_thud();
        a_in.front_slip_ratio = st->adapter.last_m3_front_slip_ratio();
        a_in.rear_slip_ratio = st->adapter.last_m3_rear_slip_ratio();
        st->tire_audio.update(a_in);
    }

    // Optional [T] hardware polarity test pulse (+0.30 RIGHT command).
    if (st->ffb_pulse_timer_s > 0.0f) {
        st->ffb_pulse_timer_s = std::max(0.0f, st->ffb_pulse_timer_s - dt_s);
        gta6sim::input::FfbCommand pulse{};
        pulse.sequence = ++st->ffb_pulse_seq;
        pulse.enabled = (st->ffb_pulse_timer_s > 0.0f);
        pulse.constant_torque_norm = pulse.enabled ? 0.30f : 0.0f;
        pulse.damper_gain = 0.10f;
        (void)st->wheel.submit_ffb(pulse);
        if (st->ffb_pulse_timer_s <= 0.0f) {
            st->wheel.set_live_sat_mode(true);
        }
    }

    // Periodic compact FFB telemetry diagnostic line (only when Home DevStrip is active).
    if (st->ctrl_cfg.hud.show_dev_strip && live_snap.in_vehicle && live_snap.is_player_driving &&
        live_snap.speed_mps > 3.0f) {
        st->ffb_dbg_log_accum_s += dt_s;
        if (st->ffb_dbg_log_accum_s >= 0.40f) {
            st->ffb_dbg_log_accum_s = 0.0f;
            const auto& ws = st->controller->last_wheel_snapshot();
            const auto& step = st->controller->last_step();
            const auto& fd = st->live_ffb_diag;
            const auto v_loc = live_snap.world_rot.conjugate().rotate(live_snap.linear_vel_world);
            char dbg[240]{};
            std::snprintf(
                dbg,
                sizeof(dbg),
                "FFBDBG: str=%+.1fd vel=%+.0f vLoc=(%+.1f,%+.1f) omZ=%+.2f slp=%+.2f rack=%+.0f raw=%+.2f out=%+.2f inv=%d",
                static_cast<double>(ws.steer_angle_deg),
                static_cast<double>(ws.steer_vel_deg_s),
                static_cast<double>(v_loc.x),
                static_cast<double>(v_loc.y),
                static_cast<double>(live_snap.angular_vel_local.z),
                static_cast<double>(step.sat.front_slip_angle_peak_rad),
                static_cast<double>(step.sat.rack_torque_nm),
                static_cast<double>(fd.raw_norm),
                static_cast<double>(fd.final_torque_norm),
                st->wheel.invert_ffb() ? 1 : 0);
            st->adapter.log(gta6sim::adapter::LogLevel::Info, dbg);
        }
    }

    // Track decaying peak unit FFB torque while driving for iRacing-style [A] Auto-FFB.
    if (live_snap.in_vehicle && live_snap.is_player_driving && live_snap.speed_mps > 3.0f) {
        const float raw_abs = std::abs(st->live_ffb_diag.raw_norm);
        const float unit_t = raw_abs / std::max(st->hw_cfg.ffb_master_gain, 0.05f);
        st->ffb_peak_unit_torque = std::max(st->ffb_peak_unit_torque * (1.0f - 0.02f * dt_s), unit_t);
    }

    // G923 Xbox wheel buttons while in vehicle: X (bit 2) toggles driver door, Y (bit 3) exits vehicle.
    const auto& post_wheel = st->controller->last_wheel_snapshot();
    const bool mod_open = st->mod_menu_open.load(std::memory_order_acquire);
    const float half_lock = std::max(eff_half_lock, 90.0f);
    const float steer_trace =
        std::clamp(post_wheel.steer_angle_deg / half_lock, -1.0f, 1.0f);
    if (live_snap.in_vehicle) {
        st->adapter.push_input_trace(
            post_wheel.throttle_norm, post_wheel.brake_norm, post_wheel.clutch_norm, steer_trace);

        const auto& step_tel = st->controller->last_step().telemetry;
        gta6sim::adapter::vise::DrivingHudState dh{};
        dh.gear = unified_gear;
        dh.sequential_mode =
            (st->ctrl_cfg.transmission_mode == gta6sim::sim::TransmissionMode::Sequential);
        dh.use_mph = st->live_setup.use_mph;
        const bool solver_abs = step_tel.abs_active[0] || step_tel.abs_active[1] ||
                                step_tel.abs_active[2] || step_tel.abs_active[3];
        dh.abs_active = solver_abs || st->adapter.last_m3_abs_active();
        dh.overrev_rejected = step_tel.overrev_rejected;
        dh.ffb_clipping = st->live_ffb_diag.is_clipping;
        dh.show_dev_strip = st->ctrl_cfg.hud.show_dev_strip;
        dh.tc_level = st->live_setup.tc_level;
        dh.speed_mps = live_snap.speed_mps;
        dh.engine_rpm = unified_rpm;
        dh.redline_rpm = unified_red_rpm;
        dh.max_rpm = unified_max_rpm;
        dh.brake_bias_front = st->effective_car_cfg.brakes.bias_front;
        dh.steer_norm = steer_trace;
        dh.ffb_load_norm = std::clamp(std::abs(st->live_ffb_diag.final_torque_norm), 0.0f, 1.0f);
        if (const char* surf = st->adapter.last_surface_label(); surf != nullptr) {
            gta6sim::config::copy_fixed_str(dh.surface_label, surf);
        }
        st->adapter.update_driving_hud(dh);
    } else {
        st->adapter.clear_input_trace();
    }
    // G923 Xbox wheel in-car controls (0-indexed DirectInput rgbButtons[]):
    //   A (bit 0, hold)          = Handbrake (Mode 3 rear lock + RB)
    //   B (bit 1, tap/hold)      = Radio (tap = next station; hold + D-Pad = aim Radio Wheel, release = select)
    //   X (bit 2, tap)           = Toggle Driver Door
    //   Y (bit 3, tap)           = Exit Vehicle
    //   Menu (bit 6) / View (7)  = Native GTA VI Pause/Map & Camera View (untouched!)
    //   LSB (bit 9, tap)         = Left Turn Signal (blinker)
    //   RSB (bit 8, tap)         = Right Turn Signal (blinker)
    //   D-Pad Up (tap)           = Headlights (Off / Low / High beams)
    //   Dial Enter (bit 22, hold)= Horn (L3)
    //   + / - (bits 18 / 19)     = Live Brake Bias (+0.5% / -0.5%)
    //   Dial CW/CCW (bits 20/21) = Live Traction Control (OFF / TC 1-5)
    const std::uint32_t btns = post_wheel.connected ? post_wheel.buttons_mask : 0U;
    const std::uint32_t rising = btns & ~st->prev_wheel_buttons;
    st->prev_wheel_buttons = btns;
    const bool pov_up_now = post_wheel.connected && (post_wheel.pov == gta6sim::input::PovDir::Up);
    const bool pov_up_rising = pov_up_now && !st->prev_pov_up;
    st->prev_pov_up = pov_up_now;
    if (st->lights_pulse_s > 0.0f) {
        st->lights_pulse_s = std::max(0.0f, st->lights_pulse_s - dt_s);
    }
    if (st->cam_view_pulse_s > 0.0f) {
        st->cam_view_pulse_s = std::max(0.0f, st->cam_view_pulse_s - dt_s);
    }

    if (live_snap.in_vehicle && live_snap.is_player_driving) {
        const bool radio_held = (btns & (1U << 1)) != 0U;

        if ((rising & (1U << 2)) != 0U) {
            (void)st->adapter.toggle_driver_door();
        }
        if ((rising & (1U << 3)) != 0U) {
            (void)st->adapter.exit_current_vehicle();
        }
        // LSB (bit 9) = Left Blinker, RSB (bit 8) = Right Blinker
        if ((rising & (1U << 9)) != 0U) {
            if (st->adapter.toggle_turn_signal(true)) {
                set_banner(*st, st->adapter.left_blinker_on() ? "Left Blinker: ON" : "Left Blinker: OFF");
            }
        }
        if ((rising & (1U << 8)) != 0U) {
            if (st->adapter.toggle_turn_signal(false)) {
                set_banner(*st, st->adapter.right_blinker_on() ? "Right Blinker: ON" : "Right Blinker: OFF");
            }
        }
        // D-Pad Up (when not holding B Radio Wheel) = Headlights
        if (pov_up_rising && !radio_held) {
            st->lights_pulse_s = 0.12f;
        }

        // G923 + / - Rocker (0-indexed bits 18 / 19) -> Live Brake Bias (+/- 0.5%)
        if ((rising & (1U << 18)) != 0U) {
            st->live_setup.brake_bias_delta =
                std::clamp(st->live_setup.brake_bias_delta + 0.005f, -0.15f, 0.15f);
            st->setup_dirty = true;
            const auto eff = gta6sim::config::apply_live_setup(st->hot_reload.active(), st->live_setup);
            char msg[64]{};
            std::snprintf(msg, sizeof(msg), "Brake Bias: %.1f%% Front",
                          static_cast<double>(eff.brakes.bias_front * 100.0f));
            set_banner(*st, msg);
        } else if ((rising & (1U << 19)) != 0U) {
            st->live_setup.brake_bias_delta =
                std::clamp(st->live_setup.brake_bias_delta - 0.005f, -0.15f, 0.15f);
            st->setup_dirty = true;
            const auto eff = gta6sim::config::apply_live_setup(st->hot_reload.active(), st->live_setup);
            char msg[64]{};
            std::snprintf(msg, sizeof(msg), "Brake Bias: %.1f%% Front",
                          static_cast<double>(eff.brakes.bias_front * 100.0f));
            set_banner(*st, msg);
        }

        // G923 Red 24-pt Dial CW/CCW (0-indexed bits 20/21) -> Live TC
        if ((rising & (1U << 20)) != 0U) {
            st->live_setup.tc_level =
                static_cast<std::int8_t>(std::clamp<int>(st->live_setup.tc_level + 1, 0, 5));
            char msg[64]{};
            if (st->live_setup.tc_level == 0) {
                std::snprintf(msg, sizeof(msg), "Traction Control: OFF");
            } else {
                std::snprintf(msg, sizeof(msg), "Traction Control: TC %d",
                              static_cast<int>(st->live_setup.tc_level));
            }
            set_banner(*st, msg);
        } else if ((rising & (1U << 21)) != 0U) {
            st->live_setup.tc_level =
                static_cast<std::int8_t>(std::clamp<int>(st->live_setup.tc_level - 1, 0, 5));
            char msg[64]{};
            if (st->live_setup.tc_level == 0) {
                std::snprintf(msg, sizeof(msg), "Traction Control: OFF");
            } else {
                std::snprintf(msg, sizeof(msg), "Traction Control: TC %d",
                              static_cast<int>(st->live_setup.tc_level));
            }
            set_banner(*st, msg);
        }

        // Dial Center Enter (bit 22, hold) = Horn
        const bool horn_held = (btns & (1U << 22)) != 0U;
        const float hb_wheel = ((btns & (1U << 0)) != 0U) ? 1.0f : 0.0f;

        // While holding B (Radio Wheel open), map 8-way G923 D-Pad directly onto Right Stick
        // (+0x4A0/+0x4A4 -> SetRightStick -> +0x40/+0x44) ONLY while actively pressed so releasing
        // the D-Pad immediately returns Right Stick to center and never spams left/right!
        bool radio_stick_on = false;
        float radio_rx = 0.0f;
        float radio_ry = 0.0f;
        if (radio_held) {
            gta6sim::input::dinput8::G920RawDiagnostics raw_d{};
            if (st->wheel.poll_raw_diagnostics(raw_d) && raw_d.raw_pov < 36000U) {
                const float ang_rad =
                    (static_cast<float>(raw_d.raw_pov) * 0.01f) * (gta6sim::math::kPi / 180.0f);
                radio_rx = std::sin(ang_rad);
                radio_ry = -std::cos(ang_rad);
                radio_stick_on = true;
            }
        }
        st->adapter.set_wheel_aux_controls(horn_held,
                                           st->lights_pulse_s > 0.0f,
                                           radio_held,
                                           st->cam_view_pulse_s > 0.0f,
                                           hb_wheel,
                                           radio_stick_on,
                                           radio_rx,
                                           radio_ry);
    } else {
        st->lights_pulse_s = 0.0f;
        st->cam_view_pulse_s = 0.0f;
        st->adapter.set_wheel_aux_controls(false, false, false, false, 0.0f);
    }

    // Publish clean 3-tab Mod Menu state (F11) to overlay render thread.
    gta6sim::adapter::vise::ModMenuState mm{};
    mm.open = mod_open;
    if (mod_open) {
        gta6sim::input::dinput8::G920RawDiagnostics raw{};
        (void)st->wheel.poll_raw_diagnostics(raw);
        const auto& wheel_snap = st->controller->last_wheel_snapshot();
        const auto& ffb_diag = st->live_ffb_diag;

        mm.active_tab = st->mod_menu_tab;
        mm.selected_row = st->mod_menu_row;
        const auto* catalog_car =
            gta6sim::config::find_spawn_car_by_hash(st->active_model_hash64);
        const char* car_label = nullptr;
        if (catalog_car != nullptr && catalog_car->display_name != nullptr) {
            car_label = catalog_car->display_name;
        } else if (st->effective_car_cfg.meta.name[0] != '\0') {
            car_label = st->effective_car_cfg.meta.name;
        } else {
            car_label = st->active_profile.c_str();
        }
        gta6sim::config::copy_fixed_str(mm.car_name, car_label);
        mm.wheel_connected = raw.connected;
        mm.rpm_leds_connected = st->wheel.rpm_leds_supported();
        mm.sequential_mode =
            (st->ctrl_cfg.transmission_mode == gta6sim::sim::TransmissionMode::Sequential);
        mm.physics_mode = static_cast<std::uint8_t>(st->ctrl_cfg.physics_mode);
        mm.use_pacejka = st->use_pacejka;
        mm.in_vehicle = live_snap.in_vehicle;

        mm.steer_deg = wheel_snap.steer_angle_deg;
        mm.wheel_lock_deg = st->hw_cfg.wheel_lock_deg;
        mm.throttle_norm = wheel_snap.throttle_norm;
        mm.brake_norm = wheel_snap.brake_norm;
        mm.clutch_norm = wheel_snap.clutch_norm;
        mm.ffb_torque_sent = raw.last_torque_sent;
        mm.ffb_clipping = ffb_diag.is_clipping;

        // Tab 0 — Car Setup
        mm.brake_bias_pct = st->effective_car_cfg.brakes.bias_front * 100.0f;
        mm.abs_mode = (st->live_setup.abs_mode == 1)
                          ? 1U
                          : ((st->live_setup.abs_mode == 0) ? 2U : 0U);
        mm.tc_level = st->live_setup.tc_level;
        mm.lsd_power_lock_pct = st->effective_car_cfg.drivetrain.lsd_power_lock * 100.0f;
        mm.rear_grip_balance_delta = st->live_setup.rear_grip_balance_delta;
        mm.car_ffb_scale = st->live_setup.ffb_gain_scale;

        // Tab 1 — Wheel & FFB
        mm.ffb_master_gain = st->hw_cfg.ffb_master_gain;
        mm.ffb_damping = st->hw_cfg.ffb_damping;
        mm.ffb_lpf_cutoff_hz = st->hw_cfg.ffb_lpf_cutoff_hz;
        mm.ffb_min_force = st->hw_cfg.ffb_min_force;
        mm.center_gamma = st->live_setup.ffb_center_gamma;
        mm.ffb_soft_lock = st->hw_cfg.ffb_soft_lock_stiffness;
        mm.rpm_leds_enabled = st->live_setup.rpm_leds_enabled;
        mm.invert_ffb = raw.invert_ffb;

        // Tab 2 — Pedals & Audio
        mm.brake_max_cutoff = st->hw_cfg.brake_max_cutoff;
        mm.brake_force_factor = st->hw_cfg.brake_force_factor;
        mm.brake_deadzone = st->hw_cfg.brake_deadzone;
        mm.throttle_max_cutoff = st->hw_cfg.throttle_max_cutoff;
        mm.clutch_max_cutoff = st->hw_cfg.clutch_max_cutoff;
        mm.tire_audio_volume = st->hw_cfg.tire_audio_volume;
        mm.use_mph = st->live_setup.use_mph;

        // Tab 3 — Car Spawner
        constexpr std::uint8_t kCatCount =
            static_cast<std::uint8_t>(gta6sim::config::SpawnCategory::Count);
        mm.spawner_active_category = st->spawner_category;
        mm.spawner_category_count = kCatCount;
        for (std::uint8_t c = 0U; c < kCatCount; ++c) {
            gta6sim::config::copy_fixed_str(
                mm.spawner_category_names[c], gta6sim::config::kSpawnCategoryNames[c]);
        }
        const auto active_cat = static_cast<gta6sim::config::SpawnCategory>(st->spawner_category);
        const std::size_t cat_total =
            gta6sim::config::count_cars_in_category(active_cat, st->installed_addon_mask);
        mm.spawner_entry_count = static_cast<std::uint8_t>(
            std::min<std::size_t>(
                cat_total, gta6sim::adapter::vise::ModMenuState::kMaxSpawnerEntries));
        mm.spawner_selected_entry = (mm.spawner_entry_count > 0U)
                                        ? std::clamp<std::int32_t>(
                                              st->spawner_selected_entry,
                                              0,
                                              static_cast<std::int32_t>(mm.spawner_entry_count) - 1)
                                        : 0;
        for (std::uint8_t i = 0U; i < mm.spawner_entry_count; ++i) {
            const auto* car =
                gta6sim::config::get_car_in_category(active_cat, i, st->installed_addon_mask);
            if (car != nullptr) {
                gta6sim::config::copy_fixed_str(mm.spawner_entries[i].name, car->display_name);
                gta6sim::config::copy_fixed_str(mm.spawner_entries[i].spec, car->spec_tag);
            }
        }

        gta6sim::config::copy_fixed_str(mm.status_banner, st->status_banner.c_str());
    }
    st->adapter.update_mod_menu_overlay(mm);
    st->adapter.update_toast_banner(st->status_banner.c_str());
}

} // namespace

VISE_PLUGIN_ENTRY(const vise_host_api_v1* host, vise_plugin_info_v1* info) {
    if (host == nullptr || info == nullptr) {
        return VISE_ERR_INVALID_ARG;
    }
    if (host->abi_major != VISE_ABI_MAJOR ||
        !host_has_slot(host,
                       offsetof(vise_host_api_v1, unregister_tick),
                       sizeof(host->unregister_tick))) {
        return VISE_ERR_ABI_MISMATCH;
    }
    if (host->register_tick == nullptr || host->unregister_tick == nullptr) {
        return VISE_ERR_NOT_SUPPORTED;
    }
    if (g_state.load(std::memory_order_acquire) != nullptr) {
        return VISE_ERR_ALREADY_REGISTERED;
    }

    g_shutting_down.store(false, std::memory_order_release);

    auto state = std::make_unique<PluginState>();
    state->host = host;
    if (!state->adapter.initialize(host)) {
        return VISE_ERR_INTERNAL;
    }

    state->cfg_root = resolve_configs_root();
    state->hw_cfg_path = state->cfg_root / "hardware" / "g920_default.toml";

    std::string err;
    if (!state->hot_reload.init(state->cfg_root, state->active_profile, err)) {
        state->adapter.log(gta6sim::adapter::LogLevel::Error, err.c_str());
        state->adapter.shutdown();
        return VISE_ERR_NOT_FOUND;
    }

    if (std::filesystem::is_regular_file(state->hw_cfg_path)) {
        if (!gta6sim::config::load_g920_hardware_config(state->hw_cfg_path, state->hw_cfg, err)) {
            state->adapter.log(gta6sim::adapter::LogLevel::Warn, err.c_str());
        }
    }

    if (state->hw_cfg.enable_wheelcheck_lut && state->hw_cfg.wheelcheck_lut_path[0] != '\0') {
        std::filesystem::path lut_path(state->hw_cfg.wheelcheck_lut_path);
        if (lut_path.is_relative() && !std::filesystem::is_regular_file(lut_path)) {
            const std::filesystem::path rel_to_cfg_parent = state->cfg_root.parent_path() / lut_path;
            if (std::filesystem::is_regular_file(rel_to_cfg_parent)) {
                lut_path = rel_to_cfg_parent;
            }
        }
        if (!gta6sim::ffb::load_wheelcheck_lut_csv(lut_path, state->hw_cfg.wheelcheck_lut, err)) {
            state->adapter.log(gta6sim::adapter::LogLevel::Warn, err.c_str());
        }
    }

    state->live_setup.ffb_center_gamma = state->hw_cfg.ffb_center_gamma;
    state->live_setup.rpm_leds_enabled = state->hw_cfg.rpm_leds_enabled;
    state->live_setup.use_mph = state->hw_cfg.use_mph;
    {
        std::string setup_err;
        (void)gta6sim::config::load_car_setup_overrides(
            state->cfg_root, state->active_profile, state->live_setup, setup_err);
    }
    gta6sim::config::clamp_live_setup(state->live_setup);

    state->effective_car_cfg =
        gta6sim::config::apply_live_setup(state->hot_reload.active(), state->live_setup);
    state->setup_dirty = false;

    state->wheel.set_background_coop(true);
    state->wheel.set_invert_ffb(state->hw_cfg.invert_ffb);
    state->wheel.set_hardware_config(state->hw_cfg);
    state->wheel.set_ffb_car_config(state->effective_car_cfg);
    state->wheel.set_ffb_center_gamma(state->live_setup.ffb_center_gamma);
    state->wheel.set_live_sat_mode(true);
    (void)state->wheel.initialize();
    (void)state->tire_audio.initialize();

    state->ctrl_cfg.physics_mode = state->adapter.max_supported_mode();
    state->ctrl_cfg.transmission_mode = state->hw_cfg.sequential_mode
                                            ? gta6sim::sim::TransmissionMode::Sequential
                                            : gta6sim::sim::TransmissionMode::Automatic;
    state->ctrl_cfg.hud.show_dev_strip = false;
    state->ctrl_cfg.hud.use_mph = state->live_setup.use_mph;
    // Live-SAT single-clock 250 Hz FFB runs natively on DInput8G920Backend's wheel thread.
    state->ctrl_cfg.ffb_enabled = false;
    state->adapter.set_sequential_mode(state->hw_cfg.sequential_mode);
    // Logitech G920 / G923 Xbox wheel DirectInput button bits: RB (Right Paddle) = bit 4, LB (Left Paddle) = bit 5.
    state->ctrl_cfg.shift_up_button_mask = (1U << 4);
    state->ctrl_cfg.shift_down_button_mask = (1U << 5);
    // Keep camera centered unless D-pad glance is held so mouse look remains free.
    state->ctrl_cfg.camera.slip_look_ahead_gain = 0.0f;

    // Bind SimController to effective_car_cfg (updated every tick with hot-reload + live setup overrides).
    state->controller = std::make_unique<gta6sim::runtime::SimController>(
        state->adapter, state->wheel, state->effective_car_cfg, state->hw_cfg, state->ctrl_cfg);
    // Mark external 250 Hz FFB active immediately so SimController never touches wheel_.submit_ffb().
    state->controller->set_external_ffb_diagnostics(gta6sim::ffb::FfbDiagnostics{}, false);
    state->adapter.set_live_ffb_sink(&on_live_ffb_sink, &state->wheel);
    state->last_tick = std::chrono::steady_clock::now();

    PluginState* raw_state = state.get();
    // Publish g_state BEFORE registering tick/key callbacks so concurrent callbacks see it immediately.
    g_state.store(raw_state, std::memory_order_release);

    vise_handle_t tick_handle{};
    const vise_status_t reg_status =
        host->register_tick(host->ctx, &on_tick_callback, raw_state, &tick_handle);
    if (reg_status != VISE_OK) {
        g_state.store(nullptr, std::memory_order_release);
        state->adapter.set_live_ffb_sink(nullptr, nullptr);
        state->adapter.shutdown();
        state->controller.reset();
        state->tire_audio.shutdown();
        state->wheel.shutdown();
        return reg_status;
    }
    state->tick_handle = tick_handle;

    if (host_has_capability(host, "keyboard") &&
        host_has_slot(host, offsetof(vise_host_api_v1, register_key), sizeof(host->register_key)) &&
        host->register_key != nullptr) {
        vise_handle_t key_handle{};
        if (host->register_key(host->ctx, &on_key_callback, raw_state, &key_handle) == VISE_OK &&
            vise_handle_valid(key_handle)) {
            state->key_handle = key_handle;
        }
    }

    (void)state.release();

    // Report ABI minor 0 so any VISE 1.x host accepts this plugin; optional ABI 1.1..1.6
    // slots are probed dynamically by host->size and query_capability.
    info->size = sizeof(*info);
    info->abi_major = VISE_ABI_MAJOR;
    info->abi_minor = 0U;
    info->name = make_view("gta6-sim");
    info->version = make_view("0.1.0");
    info->author = make_view("kmurf1999");

    raw_state->adapter.log(
        gta6sim::adapter::LogLevel::Info,
        "gta6-sim loaded (F4=Mod Menu, Home=DevStrip).");
    return VISE_OK;
}

VISE_PLUGIN_SHUTDOWN(const vise_host_api_v1* host) {
    g_shutting_down.store(true, std::memory_order_release);

    PluginState* st = g_state.load(std::memory_order_acquire);
    if (st == nullptr || (host != nullptr && host != st->host)) {
        return;
    }

    if (st->host != nullptr && vise_handle_valid(st->key_handle) &&
        host_has_slot(st->host,
                      offsetof(vise_host_api_v1, unregister_key),
                      sizeof(st->host->unregister_key)) &&
        st->host->unregister_key != nullptr) {
        (void)st->host->unregister_key(st->host->ctx, st->key_handle);
        st->key_handle = vise_handle_t{};
    }

    if (st->host != nullptr && vise_handle_valid(st->tick_handle) &&
        st->host->unregister_tick != nullptr) {
        (void)st->host->unregister_tick(st->host->ctx, st->tick_handle);
        st->tick_handle = vise_handle_t{};
    }

    st->adapter.log(gta6sim::adapter::LogLevel::Info, "gta6-sim plugin shutting down.");

    g_state.store(nullptr, std::memory_order_release);
    // Zero driving gate, clear & drain live FFB sink, and uninstall physics hooks BEFORE wheel/HID shutdown!
    st->wheel.set_ffb_driving_active(false);
    st->adapter.set_live_ffb_sink(nullptr, nullptr);
    st->adapter.shutdown();
    st->controller.reset();
    st->tire_audio.shutdown();
    st->wheel.shutdown();
    delete st;
}
