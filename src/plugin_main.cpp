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

#include <atomic>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <system_error>

#include "adapter/vise/vise_game_adapter.hpp"
#include "config/config_store.hpp"
#include "ffb_core/wheelcheck_lut.hpp"
#include "input/dinput8/dinput8_g920_backend.hpp"
#include "runtime/sim_controller.hpp"

namespace {

struct PluginState {
    const ViseApi* api = nullptr;
    gta6sim::config::HotReloadCarConfig hot_reload{};
    gta6sim::config::G920HardwareConfig hw_cfg{};
    gta6sim::adapter::vise::ViseGameAdapter adapter{};
    gta6sim::input::dinput8::DInput8G920Backend wheel{};
    std::unique_ptr<gta6sim::runtime::SimController> controller{};
    std::chrono::steady_clock::time_point last_tick{};
    std::uint32_t frame_counter = 0;
};

PluginState* g_state = nullptr;
std::atomic<bool> g_shutting_down{false};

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

void VISE_CC on_tick_callback() {
    if (g_shutting_down.load(std::memory_order_acquire)) {
        return;
    }
    PluginState* st = g_state;
    if (st == nullptr || st->controller == nullptr) {
        return;
    }

    const auto now = std::chrono::steady_clock::now();
    const float dt_s = std::chrono::duration<float>(now - st->last_tick).count();
    st->last_tick = now;

    if ((++st->frame_counter & 63U) == 0U) {
        std::string err;
        if (!st->hot_reload.poll_reload(err) && !err.empty()) {
            st->adapter.log(gta6sim::adapter::LogLevel::Warn, err.c_str());
        }
    }

    (void)st->controller->step_physics(dt_s);
    st->controller->step_frame(dt_s);
}

} // namespace

extern "C" VISE_PLUGIN_EXPORT bool VISE_CC VISE_PLUGIN_ENTRY(const ViseApi* api) {
    if (api == nullptr || g_state != nullptr) {
        return false;
    }

    g_shutting_down.store(false, std::memory_order_release);

    auto state = std::make_unique<PluginState>();
    state->api = api;
    if (!state->adapter.initialize(api)) {
        return false;
    }

    const std::filesystem::path cfg_root = resolve_configs_root();
    std::string err;
    if (!state->hot_reload.init(cfg_root, "sports_modern", err)) {
        state->adapter.log(gta6sim::adapter::LogLevel::Error, err.c_str());
        return false;
    }

    const std::filesystem::path hw_path = cfg_root / "hardware" / "g920_default.toml";
    if (std::filesystem::is_regular_file(hw_path)) {
        if (!gta6sim::config::load_g920_hardware_config(hw_path, state->hw_cfg, err)) {
            state->adapter.log(gta6sim::adapter::LogLevel::Warn, err.c_str());
        }
    }

    if (state->hw_cfg.enable_wheelcheck_lut && state->hw_cfg.wheelcheck_lut_path[0] != '\0') {
        std::filesystem::path lut_path(state->hw_cfg.wheelcheck_lut_path);
        if (lut_path.is_relative() && !std::filesystem::is_regular_file(lut_path)) {
            const std::filesystem::path rel_to_cfg_parent = cfg_root.parent_path() / lut_path;
            if (std::filesystem::is_regular_file(rel_to_cfg_parent)) {
                lut_path = rel_to_cfg_parent;
            }
        }
        if (!gta6sim::ffb::load_wheelcheck_lut_csv(lut_path, state->hw_cfg.wheelcheck_lut, err)) {
            state->adapter.log(gta6sim::adapter::LogLevel::Warn, err.c_str());
        }
    }

    state->wheel.set_hardware_config(state->hw_cfg);
    (void)state->wheel.initialize();

    gta6sim::runtime::SimControllerConfig ctrl_cfg{};
    ctrl_cfg.physics_mode = state->adapter.max_supported_mode();
    ctrl_cfg.transmission_mode = gta6sim::sim::TransmissionMode::Sequential;

    state->controller = std::make_unique<gta6sim::runtime::SimController>(
        state->adapter, state->wheel, state->hot_reload.active(), state->hw_cfg, ctrl_cfg);
    state->controller->attach_hot_reload(&state->hot_reload);
    state->last_tick = std::chrono::steady_clock::now();

    g_state = state.release();
    if (api->register_tick != nullptr) {
        api->register_tick(&on_tick_callback);
    }
    return true;
}

extern "C" VISE_PLUGIN_EXPORT void VISE_CC VISE_PLUGIN_SHUTDOWN() {
    g_shutting_down.store(true, std::memory_order_release);

    PluginState* st = g_state;
    if (st == nullptr) {
        return;
    }

    if (st->api != nullptr && st->api->unregister_tick != nullptr) {
        st->api->unregister_tick(&on_tick_callback);
    }

    g_state = nullptr;
    st->controller.reset();
    st->wheel.shutdown();
    st->adapter.shutdown();
    delete st;
}
