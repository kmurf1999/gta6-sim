#include "input/dinput8/dinput8_g920_backend.hpp"

#ifndef _WIN32
#error "dinput8_g920_backend.cpp is Windows-only and must not be built on non-WIN32 targets."
#endif

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef DIRECTINPUT_VERSION
#define DIRECTINPUT_VERSION 0x0800
#endif

#include <windows.h>
#include <dinput.h>
#include <mmsystem.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <cwchar>
#include <filesystem>
#include <iterator>

namespace gta6sim::input::dinput8 {

namespace {

using DirectInput8CreateFn = HRESULT(WINAPI*)(HINSTANCE, DWORD, REFIID, LPVOID*, LPUNKNOWN);

// Local DIJOYSTATE2 data format eliminates any static import dependency on dinput8.lib/dinput8.dll
// (which would defeat System32 dynamic loading) while avoiding missing c_dfDIJoystick2 linkage.
const DIOBJECTDATAFORMAT kJoystick2Objects[] = {
    {&GUID_XAxis, offsetof(DIJOYSTATE2, lX), DIDFT_AXIS | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL, DIDOI_ASPECTPOSITION},
    {&GUID_YAxis, offsetof(DIJOYSTATE2, lY), DIDFT_AXIS | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL, DIDOI_ASPECTPOSITION},
    {&GUID_ZAxis, offsetof(DIJOYSTATE2, lZ), DIDFT_AXIS | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL, DIDOI_ASPECTPOSITION},
    {&GUID_RxAxis, offsetof(DIJOYSTATE2, lRx), DIDFT_AXIS | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL, DIDOI_ASPECTPOSITION},
    {&GUID_RyAxis, offsetof(DIJOYSTATE2, lRy), DIDFT_AXIS | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL, DIDOI_ASPECTPOSITION},
    {&GUID_RzAxis, offsetof(DIJOYSTATE2, lRz), DIDFT_AXIS | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL, DIDOI_ASPECTPOSITION},
    {&GUID_Slider, offsetof(DIJOYSTATE2, rglSlider[0]), DIDFT_AXIS | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL, DIDOI_ASPECTPOSITION},
    {&GUID_Slider, offsetof(DIJOYSTATE2, rglSlider[1]), DIDFT_AXIS | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL, DIDOI_ASPECTPOSITION},
    {&GUID_POV, offsetof(DIJOYSTATE2, rgdwPOV[0]), DIDFT_POV | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL, 0},
    {&GUID_POV, offsetof(DIJOYSTATE2, rgdwPOV[1]), DIDFT_POV | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL, 0},
    {&GUID_POV, offsetof(DIJOYSTATE2, rgdwPOV[2]), DIDFT_POV | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL, 0},
    {&GUID_POV, offsetof(DIJOYSTATE2, rgdwPOV[3]), DIDFT_POV | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL, 0},
    {nullptr, offsetof(DIJOYSTATE2, rgbButtons[0]), DIDFT_BUTTON | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL, 0},
    {nullptr, offsetof(DIJOYSTATE2, rgbButtons[1]), DIDFT_BUTTON | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL, 0},
    {nullptr, offsetof(DIJOYSTATE2, rgbButtons[2]), DIDFT_BUTTON | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL, 0},
    {nullptr, offsetof(DIJOYSTATE2, rgbButtons[3]), DIDFT_BUTTON | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL, 0},
    {nullptr, offsetof(DIJOYSTATE2, rgbButtons[4]), DIDFT_BUTTON | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL, 0},
    {nullptr, offsetof(DIJOYSTATE2, rgbButtons[5]), DIDFT_BUTTON | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL, 0},
    {nullptr, offsetof(DIJOYSTATE2, rgbButtons[6]), DIDFT_BUTTON | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL, 0},
    {nullptr, offsetof(DIJOYSTATE2, rgbButtons[7]), DIDFT_BUTTON | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL, 0},
    {nullptr, offsetof(DIJOYSTATE2, rgbButtons[8]), DIDFT_BUTTON | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL, 0},
    {nullptr, offsetof(DIJOYSTATE2, rgbButtons[9]), DIDFT_BUTTON | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL, 0},
    {nullptr, offsetof(DIJOYSTATE2, rgbButtons[10]), DIDFT_BUTTON | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL, 0},
    {nullptr, offsetof(DIJOYSTATE2, rgbButtons[11]), DIDFT_BUTTON | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL, 0},
    {nullptr, offsetof(DIJOYSTATE2, rgbButtons[12]), DIDFT_BUTTON | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL, 0},
    {nullptr, offsetof(DIJOYSTATE2, rgbButtons[13]), DIDFT_BUTTON | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL, 0},
    {nullptr, offsetof(DIJOYSTATE2, rgbButtons[14]), DIDFT_BUTTON | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL, 0},
    {nullptr, offsetof(DIJOYSTATE2, rgbButtons[15]), DIDFT_BUTTON | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL, 0},
    {nullptr, offsetof(DIJOYSTATE2, rgbButtons[16]), DIDFT_BUTTON | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL, 0},
    {nullptr, offsetof(DIJOYSTATE2, rgbButtons[17]), DIDFT_BUTTON | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL, 0},
    {nullptr, offsetof(DIJOYSTATE2, rgbButtons[18]), DIDFT_BUTTON | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL, 0},
    {nullptr, offsetof(DIJOYSTATE2, rgbButtons[19]), DIDFT_BUTTON | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL, 0},
    {nullptr, offsetof(DIJOYSTATE2, rgbButtons[20]), DIDFT_BUTTON | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL, 0},
    {nullptr, offsetof(DIJOYSTATE2, rgbButtons[21]), DIDFT_BUTTON | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL, 0},
    {nullptr, offsetof(DIJOYSTATE2, rgbButtons[22]), DIDFT_BUTTON | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL, 0},
    {nullptr, offsetof(DIJOYSTATE2, rgbButtons[23]), DIDFT_BUTTON | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL, 0},
    {nullptr, offsetof(DIJOYSTATE2, rgbButtons[24]), DIDFT_BUTTON | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL, 0},
    {nullptr, offsetof(DIJOYSTATE2, rgbButtons[25]), DIDFT_BUTTON | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL, 0},
    {nullptr, offsetof(DIJOYSTATE2, rgbButtons[26]), DIDFT_BUTTON | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL, 0},
    {nullptr, offsetof(DIJOYSTATE2, rgbButtons[27]), DIDFT_BUTTON | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL, 0},
    {nullptr, offsetof(DIJOYSTATE2, rgbButtons[28]), DIDFT_BUTTON | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL, 0},
    {nullptr, offsetof(DIJOYSTATE2, rgbButtons[29]), DIDFT_BUTTON | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL, 0},
    {nullptr, offsetof(DIJOYSTATE2, rgbButtons[30]), DIDFT_BUTTON | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL, 0},
    {nullptr, offsetof(DIJOYSTATE2, rgbButtons[31]), DIDFT_BUTTON | DIDFT_ANYINSTANCE | DIDFT_OPTIONAL, 0},
};

const DIDATAFORMAT kDiJoystick2DataFormat = {
    sizeof(DIDATAFORMAT),
    sizeof(DIOBJECTDATAFORMAT),
    DIDF_ABSAXIS,
    sizeof(DIJOYSTATE2),
    static_cast<DWORD>(std::size(kJoystick2Objects)),
    const_cast<LPDIOBJECTDATAFORMAT>(kJoystick2Objects),
};

struct EnumContext {
    GUID instance_guid{};
    bool found = false;
};

struct FindHwndContext {
    DWORD pid = 0;
    HWND found = nullptr;
};

BOOL CALLBACK enum_g920_callback(LPCDIDEVICEINSTANCEW inst, LPVOID ctx_ptr) noexcept {
    if (inst == nullptr || ctx_ptr == nullptr) {
        return DIENUM_CONTINUE;
    }
    const std::uint32_t vid_pid = static_cast<std::uint32_t>(inst->guidProduct.Data1);
    const std::uint16_t vid = static_cast<std::uint16_t>(vid_pid & 0xFFFFU);
    const std::uint16_t pid = static_cast<std::uint16_t>((vid_pid >> 16U) & 0xFFFFU);
    if (vid == DInput8G920Backend::kLogitechVid && pid == DInput8G920Backend::kG920Pid) {
        auto* ctx = static_cast<EnumContext*>(ctx_ptr);
        ctx->instance_guid = inst->guidInstance;
        ctx->found = true;
        return DIENUM_STOP;
    }
    return DIENUM_CONTINUE;
}

BOOL CALLBACK enum_process_hwnd_callback(HWND hwnd, LPARAM lparam) noexcept {
    auto* ctx = reinterpret_cast<FindHwndContext*>(lparam);
    if (ctx == nullptr) {
        return FALSE;
    }
    DWORD wnd_pid = 0;
    (void)GetWindowThreadProcessId(hwnd, &wnd_pid);
    if (wnd_pid == ctx->pid && IsWindowVisible(hwnd) && GetWindow(hwnd, GW_OWNER) == nullptr) {
        ctx->found = hwnd;
        return FALSE;
    }
    return TRUE;
}

[[nodiscard]] HWND find_process_main_hwnd() noexcept {
    FindHwndContext ctx{GetCurrentProcessId(), nullptr};
    (void)EnumWindows(enum_process_hwnd_callback, reinterpret_cast<LPARAM>(&ctx));
    return ctx.found;
}

struct ScopedTimerResolution {
    explicit ScopedTimerResolution(UINT period_ms) noexcept : period_(period_ms) {
        active_ = (timeBeginPeriod(period_) == TIMERR_NOERROR);
    }
    ~ScopedTimerResolution() {
        if (active_) {
            (void)timeEndPeriod(period_);
        }
    }
    ScopedTimerResolution(const ScopedTimerResolution&) = delete;
    ScopedTimerResolution& operator=(const ScopedTimerResolution&) = delete;

private:
    UINT period_ = 1U;
    bool active_ = false;
};

[[nodiscard]] std::uint64_t steady_now_us() noexcept {
    const auto now = std::chrono::steady_clock::now().time_since_epoch();
    return static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(now).count());
}

[[nodiscard]] PovDir decode_dinput_pov(DWORD pov_hundredths_deg) noexcept {
    if (LOWORD(pov_hundredths_deg) == 0xFFFFU) {
        return PovDir::Center;
    }
    const DWORD deg = (pov_hundredths_deg / 100U) % 360U;
    if (deg >= 315U || deg < 45U) {
        return PovDir::Up;
    }
    if (deg >= 45U && deg < 135U) {
        return PovDir::Right;
    }
    if (deg >= 135U && deg < 225U) {
        return PovDir::Down;
    }
    return PovDir::Left;
}

void set_axis_range_0_65535(IDirectInputDevice8W* dev, DWORD offset) noexcept {
    DIPROPRANGE range{};
    range.diph.dwSize = sizeof(DIPROPRANGE);
    range.diph.dwHeaderSize = sizeof(DIPROPHEADER);
    range.diph.dwObj = offset;
    range.diph.dwHow = DIPH_BYOFFSET;
    range.lMin = 0;
    range.lMax = 65535;
    (void)dev->SetProperty(DIPROP_RANGE, &range.diph);
}

} // namespace

struct DInput8G920Backend::Impl {
    HMODULE dinput8_dll = nullptr;
    IDirectInput8W* di8 = nullptr;
    IDirectInputDevice8W* device = nullptr;
    IDirectInputEffect* constant_fx = nullptr;
    IDirectInputEffect* damper_fx = nullptr;
    G920Conditioner conditioner{};

    float last_torque_sent = 0.0f;
    float last_damper_sent = -1.0f;
    bool ffb_started = false;
    bool damper_started = false;

    void send_zero_torque() noexcept {
        if (constant_fx != nullptr) {
            DICONSTANTFORCE cf{};
            cf.lMagnitude = 0;
            DIEFFECT eff{};
            eff.dwSize = sizeof(eff);
            eff.cbTypeSpecificParams = sizeof(cf);
            eff.lpvTypeSpecificParams = &cf;
            (void)constant_fx->SetParameters(&eff, DIEP_TYPESPECIFICPARAMS | DIEP_NORESTART);
            (void)constant_fx->Stop();
        }
        if (damper_fx != nullptr) {
            (void)damper_fx->Stop();
        }
        last_torque_sent = 0.0f;
        last_damper_sent = -1.0f;
        ffb_started = false;
        damper_started = false;
    }

    void release_device() noexcept {
        send_zero_torque();
        if (constant_fx != nullptr) {
            constant_fx->Release();
            constant_fx = nullptr;
        }
        if (damper_fx != nullptr) {
            damper_fx->Release();
            damper_fx = nullptr;
        }
        if (device != nullptr) {
            (void)device->Unacquire();
            device->Release();
            device = nullptr;
        }
    }

    void release_all() noexcept {
        release_device();
        if (di8 != nullptr) {
            di8->Release();
            di8 = nullptr;
        }
        if (dinput8_dll != nullptr) {
            FreeLibrary(dinput8_dll);
            dinput8_dll = nullptr;
        }
    }

    bool open_device(HWND hwnd, bool background_coop) noexcept {
        if (di8 == nullptr) {
            return false;
        }
        const HWND coop_hwnd = (hwnd != nullptr) ? hwnd : find_process_main_hwnd();
        if (coop_hwnd == nullptr) {
            return false;
        }

        EnumContext ctx{};
        if (FAILED(di8->EnumDevices(DI8DEVCLASS_GAMECTRL,
                                    enum_g920_callback,
                                    &ctx,
                                    DIEDFL_ATTACHEDONLY)) ||
            !ctx.found) {
            return false;
        }

        if (FAILED(di8->CreateDevice(ctx.instance_guid, &device, nullptr)) || device == nullptr) {
            device = nullptr;
            return false;
        }
        if (FAILED(device->SetDataFormat(&kDiJoystick2DataFormat))) {
            release_device();
            return false;
        }

        const DWORD coop_flags =
            DISCL_EXCLUSIVE | (background_coop ? DISCL_BACKGROUND : DISCL_FOREGROUND);
        if (FAILED(device->SetCooperativeLevel(coop_hwnd, coop_flags))) {
            release_device();
            return false;
        }

        // Normalize steering and pedal axes to [0, 65535].
        set_axis_range_0_65535(device, DIJOFS_X);
        set_axis_range_0_65535(device, DIJOFS_Y);
        set_axis_range_0_65535(device, DIJOFS_RZ);
        set_axis_range_0_65535(device, DIJOFS_SLIDER(0));

        // Disable hardware centering spring so sim_core owns 100% of steering feel.
        DIPROPDWORD autocenter{};
        autocenter.diph.dwSize = sizeof(DIPROPDWORD);
        autocenter.diph.dwHeaderSize = sizeof(DIPROPHEADER);
        autocenter.diph.dwObj = 0;
        autocenter.diph.dwHow = DIPH_DEVICE;
        autocenter.dwData = DIPROPAUTOCENTER_OFF;
        (void)device->SetProperty(DIPROP_AUTOCENTER, &autocenter.diph);

        // Configure constant-force effect on X axis (non-zero Cartesian direction vector required).
        DWORD axes[1] = {DIJOFS_X};
        LONG dir[1] = {1};
        DICONSTANTFORCE cf{};
        cf.lMagnitude = 0;
        DIEFFECT cf_eff{};
        cf_eff.dwSize = sizeof(DIEFFECT);
        cf_eff.dwFlags = DIEFF_CARTESIAN | DIEFF_OBJECTOFFSETS;
        cf_eff.dwDuration = INFINITE;
        cf_eff.dwGain = DI_FFNOMINALMAX;
        cf_eff.dwTriggerButton = DIEB_NOTRIGGER;
        cf_eff.cAxes = 1;
        cf_eff.rgdwAxes = axes;
        cf_eff.rglDirection = dir;
        cf_eff.cbTypeSpecificParams = sizeof(cf);
        cf_eff.lpvTypeSpecificParams = &cf;
        if (FAILED(device->CreateEffect(GUID_ConstantForce, &cf_eff, &constant_fx, nullptr))) {
            constant_fx = nullptr;
        }

        // Configure damper condition effect on X axis.
        DICONDITION damp{};
        damp.lPositiveCoefficient = 0;
        damp.lNegativeCoefficient = 0;
        damp.dwPositiveSaturation = DI_FFNOMINALMAX;
        damp.dwNegativeSaturation = DI_FFNOMINALMAX;
        DIEFFECT damp_eff{};
        damp_eff.dwSize = sizeof(DIEFFECT);
        damp_eff.dwFlags = DIEFF_CARTESIAN | DIEFF_OBJECTOFFSETS;
        damp_eff.dwDuration = INFINITE;
        damp_eff.dwGain = DI_FFNOMINALMAX;
        damp_eff.dwTriggerButton = DIEB_NOTRIGGER;
        damp_eff.cAxes = 1;
        damp_eff.rgdwAxes = axes;
        damp_eff.rglDirection = dir;
        damp_eff.cbTypeSpecificParams = sizeof(damp);
        damp_eff.lpvTypeSpecificParams = &damp;
        if (FAILED(device->CreateEffect(GUID_Damper, &damp_eff, &damper_fx, nullptr))) {
            damper_fx = nullptr;
        }

        (void)device->Acquire();
        conditioner.reset();
        return true;
    }
};

DInput8G920Backend::DInput8G920Backend(const config::G920HardwareConfig& hw_cfg) noexcept
    : hw_seqlock_(hw_cfg) {}

DInput8G920Backend::~DInput8G920Backend() {
    shutdown();
}

void DInput8G920Backend::set_hardware_config(const config::G920HardwareConfig& hw_cfg) noexcept {
    hw_seqlock_.write(hw_cfg);
}

void DInput8G920Backend::set_target_hwnd(void* hwnd) noexcept {
    target_hwnd_.store(hwnd, std::memory_order_release);
}

void DInput8G920Backend::set_background_coop(bool background) noexcept {
    background_coop_.store(background, std::memory_order_release);
}

bool DInput8G920Backend::initialize() {
    if (running_.load(std::memory_order_acquire)) {
        return true;
    }

    auto* impl = new Impl{};

    // Load %SystemRoot%\System32\dinput8.dll explicitly to avoid ASI directory DLL hijacking.
    wchar_t sys_dir[MAX_PATH]{};
    const UINT len = GetSystemDirectoryW(sys_dir, MAX_PATH);
    if (len == 0U || len >= MAX_PATH) {
        delete impl;
        return false;
    }
    const std::filesystem::path dll_path = std::filesystem::path(sys_dir) / L"dinput8.dll";

    impl->dinput8_dll = LoadLibraryW(dll_path.c_str());
    if (impl->dinput8_dll == nullptr) {
        delete impl;
        return false;
    }

    const auto create_fn = reinterpret_cast<DirectInput8CreateFn>(
        GetProcAddress(impl->dinput8_dll, "DirectInput8Create"));
    if (create_fn == nullptr) {
        impl->release_all();
        delete impl;
        return false;
    }

    if (FAILED(create_fn(GetModuleHandleW(nullptr),
                         DIRECTINPUT_VERSION,
                         IID_IDirectInput8W,
                         reinterpret_cast<LPVOID*>(&impl->di8),
                         nullptr)) ||
        impl->di8 == nullptr) {
        impl->release_all();
        delete impl;
        return false;
    }

    impl_ = impl;
    connected_.store(
        impl_->open_device(static_cast<HWND>(target_hwnd_.load(std::memory_order_acquire)),
                           background_coop_.load(std::memory_order_acquire)),
        std::memory_order_release);

    running_.store(true, std::memory_order_release);
    worker_ = std::thread(&DInput8G920Backend::worker_loop, this);
    return true;
}

void DInput8G920Backend::shutdown() {
    if (!running_.exchange(false, std::memory_order_acq_rel)) {
        if (impl_ != nullptr) {
            impl_->release_all();
            delete impl_;
            impl_ = nullptr;
        }
        return;
    }

    if (worker_.joinable()) {
        worker_.join();
    }
    if (impl_ != nullptr) {
        impl_->release_all();
        delete impl_;
        impl_ = nullptr;
    }
    connected_.store(false, std::memory_order_release);
    input_seqlock_.write(WheelInputSnapshot{});
}

bool DInput8G920Backend::is_connected() const noexcept {
    return connected_.load(std::memory_order_acquire);
}

bool DInput8G920Backend::poll_input(WheelInputSnapshot& out) noexcept {
    return input_seqlock_.try_read(out);
}

bool DInput8G920Backend::submit_ffb(const FfbCommand& cmd) noexcept {
    ffb_seqlock_.write(cmd);
    return is_connected();
}

void DInput8G920Backend::worker_loop() noexcept {
    ScopedTimerResolution timer_res(1U);
    std::uint32_t backoff_ms = 20U;
    FfbCommand cmd{};
    config::G920HardwareConfig hw{};

    while (running_.load(std::memory_order_acquire)) {
        if (impl_->device == nullptr) {
            const bool opened = impl_->open_device(
                static_cast<HWND>(target_hwnd_.load(std::memory_order_acquire)),
                background_coop_.load(std::memory_order_acquire));
            connected_.store(opened, std::memory_order_release);
            if (!opened) {
                input_seqlock_.write(WheelInputSnapshot{});
                std::this_thread::sleep_for(std::chrono::milliseconds(backoff_ms));
                backoff_ms = std::min(backoff_ms * 2U, 500U);
                continue;
            }
            backoff_ms = 20U;
        }

        HRESULT hr = impl_->device->Poll();
        if (FAILED(hr)) {
            if (hr == DIERR_INPUTLOST || hr == DIERR_NOTACQUIRED) {
                impl_->send_zero_torque();
                hr = impl_->device->Acquire();
                if (FAILED(hr)) {
                    connected_.store(false, std::memory_order_release);
                    input_seqlock_.write(WheelInputSnapshot{});
                    std::this_thread::sleep_for(std::chrono::milliseconds(backoff_ms));
                    backoff_ms = std::min(backoff_ms * 2U, 250U);
                    continue;
                }
                backoff_ms = 20U;
            }
        }

        DIJOYSTATE2 js{};
        hr = impl_->device->GetDeviceState(sizeof(js), &js);
        if (FAILED(hr)) {
            impl_->send_zero_torque();
            if (hr == DIERR_INPUTLOST || hr == DIERR_NOTACQUIRED) {
                (void)impl_->device->Acquire();
            } else {
                impl_->release_device();
            }
            connected_.store(false, std::memory_order_release);
            input_seqlock_.write(WheelInputSnapshot{});
            std::this_thread::sleep_for(std::chrono::milliseconds(backoff_ms));
            backoff_ms = std::min(backoff_ms * 2U, 250U);
            continue;
        }

        connected_.store(true, std::memory_order_release);
        backoff_ms = 20U;
        (void)hw_seqlock_.try_read(hw);

        RawWheelAxes raw{};
        raw.connected = true;
        raw.timestamp_us = steady_now_us();
        raw.steer_raw = (static_cast<float>(js.lX) - 32767.5f) / 32767.5f;
        raw.throttle_raw = 1.0f - (static_cast<float>(js.lY) / 65535.0f);
        raw.brake_raw = 1.0f - (static_cast<float>(js.lRz) / 65535.0f);
        raw.clutch_raw = 1.0f - (static_cast<float>(js.rglSlider[0]) / 65535.0f);
        raw.pov = decode_dinput_pov(js.rgdwPOV[0]);
        for (std::uint32_t b = 0; b < 32U; ++b) {
            if ((js.rgbButtons[b] & 0x80U) != 0U) {
                raw.buttons_mask |= (1U << b);
            }
        }

        const WheelInputSnapshot snap = impl_->conditioner.condition(raw, hw);
        input_seqlock_.write(snap);

        (void)ffb_seqlock_.try_read(cmd);
        if (!cmd.enabled) {
            impl_->send_zero_torque();
        } else {
            const float safe_torque =
                std::isfinite(cmd.constant_torque_norm) ? cmd.constant_torque_norm : 0.0f;
            const float torque = std::clamp(safe_torque, -1.0f, 1.0f);
            if (impl_->constant_fx != nullptr &&
                (!impl_->ffb_started || std::abs(torque - impl_->last_torque_sent) > 0.002f)) {
                DICONSTANTFORCE cf{};
                cf.lMagnitude = static_cast<LONG>(std::lround(torque * DI_FFNOMINALMAX));
                DIEFFECT eff{};
                eff.dwSize = sizeof(eff);
                eff.cbTypeSpecificParams = sizeof(cf);
                eff.lpvTypeSpecificParams = &cf;
                const DWORD flags = DIEP_TYPESPECIFICPARAMS |
                                    (impl_->ffb_started ? DIEP_NORESTART : DIEP_START);
                const HRESULT fx_hr = impl_->constant_fx->SetParameters(&eff, flags);
                if (SUCCEEDED(fx_hr)) {
                    impl_->ffb_started = true;
                    impl_->last_torque_sent = torque;
                } else if (fx_hr == DIERR_INPUTLOST || fx_hr == DIERR_NOTACQUIRED) {
                    impl_->ffb_started = false;
                }
            }

            const float safe_damper = std::isfinite(cmd.damper_gain) ? cmd.damper_gain : 0.0f;
            const float damper = std::clamp(safe_damper, 0.0f, 1.0f);
            if (impl_->damper_fx != nullptr &&
                (!impl_->damper_started || std::abs(damper - impl_->last_damper_sent) > 0.005f)) {
                const LONG coeff = static_cast<LONG>(std::lround(damper * DI_FFNOMINALMAX));
                DICONDITION cond{};
                cond.lPositiveCoefficient = coeff;
                cond.lNegativeCoefficient = coeff;
                cond.dwPositiveSaturation = DI_FFNOMINALMAX;
                cond.dwNegativeSaturation = DI_FFNOMINALMAX;
                DIEFFECT eff{};
                eff.dwSize = sizeof(eff);
                eff.cbTypeSpecificParams = sizeof(cond);
                eff.lpvTypeSpecificParams = &cond;
                const DWORD flags = DIEP_TYPESPECIFICPARAMS |
                                    (impl_->damper_started ? DIEP_NORESTART : DIEP_START);
                const HRESULT damp_hr = impl_->damper_fx->SetParameters(&eff, flags);
                if (SUCCEEDED(damp_hr)) {
                    impl_->damper_started = true;
                    impl_->last_damper_sent = damper;
                } else if (damp_hr == DIERR_INPUTLOST || damp_hr == DIERR_NOTACQUIRED) {
                    impl_->damper_started = false;
                }
            }
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }

    if (impl_ != nullptr) {
        impl_->send_zero_torque();
    }
}

} // namespace gta6sim::input::dinput8
