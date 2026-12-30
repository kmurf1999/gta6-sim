#pragma once

#include <atomic>
#include <cstdint>
#include <thread>
#include <type_traits>

#include "config/car_config.hpp"
#include "ffb_core/ffb_processor.hpp"
#include "input/g920_calibration.hpp"
#include "input/input_backend.hpp"
#include "input/wheel_profiles.hpp"
#include "math/seqlock.hpp"

namespace gta6sim::input::dinput8 {

struct LiveFfbPacket {
    float mz_left_nm = 0.0f;
    float mz_right_nm = 0.0f;
    float curb_jolt = 0.0f;
    float speed_mps = 0.0f;
    std::uint64_t timestamp_us = 0;
    bool active = false;
};

static_assert(std::is_trivially_copyable_v<LiveFfbPacket>,
              "LiveFfbPacket must be trivially copyable");

struct RpmLedTarget {
    float current_rpm = 0.0f;
    float first_led_rpm = 5500.0f;
    float redline_rpm = 8500.0f;
    bool active = false;
};

static_assert(std::is_trivially_copyable_v<RpmLedTarget>,
              "RpmLedTarget must be trivially copyable");

struct G920RawDiagnostics {
    bool connected = false;
    bool has_constant_fx = false;
    bool has_damper_fx = false;
    bool invert_ffb = false;
    bool brake_uses_z = false;
    std::int32_t raw_lx = 32768;
    std::int32_t raw_ly = 65535;
    std::int32_t raw_lz = 65535;
    std::int32_t raw_lrz = 65535;
    std::int32_t raw_slider0 = 65535;
    std::uint32_t raw_pov = 0xFFFFFFFFU;
    std::uint32_t buttons_mask = 0;
    float last_torque_sent = 0.0f;
    float last_damper_sent = 0.0f;
};

static_assert(std::is_trivially_copyable_v<G920RawDiagnostics>,
              "G920RawDiagnostics must be trivially copyable");

class DInput8G920Backend final : public IWheelInputBackend {
public:
    static constexpr std::uint16_t kLogitechVid = 0x046DU;
    static constexpr std::uint16_t kG920Pid = 0xC262U;
    static constexpr std::uint16_t kG923XboxPid = 0xC26EU;
    static constexpr std::uint16_t kG923PsPid = 0xC266U;
    static constexpr std::uint16_t kG29Pid = 0xC24FU;

    [[nodiscard]] static constexpr bool is_supported_logitech_wheel_pid(std::uint16_t pid) noexcept {
        return pid == kG920Pid || pid == kG923XboxPid || pid == kG923PsPid || pid == kG29Pid;
    }

    explicit DInput8G920Backend(const config::G920HardwareConfig& hw_cfg = {}) noexcept;
    ~DInput8G920Backend() override;

    DInput8G920Backend(const DInput8G920Backend&) = delete;
    DInput8G920Backend& operator=(const DInput8G920Backend&) = delete;

    void set_hardware_config(const config::G920HardwareConfig& hw_cfg) noexcept;
    void set_live_sat_mode(bool enabled) noexcept;
    void set_use_m3_live_sat(bool enabled) noexcept;
    void set_ffb_driving_active(bool active) noexcept;
    // Sole writer = RAGE physics thread (detour_apply_wheel_tire_force).
    void submit_live_sat_physics(const LiveFfbPacket& pkt) noexcept;
    // Sole writer = VISE script thread (on_tick_callback).
    void submit_live_sat_script(const LiveFfbPacket& pkt) noexcept;
    void set_ffb_car_config(const config::CarConfigPod& car_cfg) noexcept;
    void set_ffb_center_gamma(float gamma) noexcept;
    void set_rpm_led_target(float current_rpm,
                            float first_led_rpm,
                            float redline_rpm,
                            bool active) noexcept;
    [[nodiscard]] bool rpm_leds_supported() const noexcept;
    [[nodiscard]] std::int32_t last_led_escape_hr() const noexcept;
    bool poll_device_profile(WheelDeviceProfile& out) const noexcept;
    bool poll_ffb_diagnostics(ffb::FfbDiagnostics& out) const noexcept;
    void set_target_hwnd(void* hwnd) noexcept;
    void set_background_coop(bool background) noexcept;
    void set_invert_ffb(bool invert) noexcept;
    [[nodiscard]] bool invert_ffb() const noexcept;
    void set_brake_uses_z(bool use_z) noexcept;
    [[nodiscard]] bool brake_uses_z() const noexcept;
    bool poll_raw_diagnostics(G920RawDiagnostics& out) const noexcept;

    bool initialize() override;
    void shutdown() override;
    [[nodiscard]] bool is_connected() const noexcept override;
    bool poll_input(WheelInputSnapshot& out) noexcept override;
    bool submit_ffb(const FfbCommand& cmd) noexcept override;

private:
    struct Impl;

    void worker_loop() noexcept;

    math::Seqlock<WheelInputSnapshot> input_seqlock_{};
    math::Seqlock<FfbCommand> ffb_seqlock_{};
    math::Seqlock<LiveFfbPacket> m3_live_sat_seqlock_{};
    math::Seqlock<LiveFfbPacket> script_live_sat_seqlock_{};
    math::Seqlock<config::CarConfigPod> car_cfg_seqlock_{};
    math::Seqlock<ffb::FfbDiagnostics> ffb_diag_seqlock_{};
    math::Seqlock<config::G920HardwareConfig> hw_seqlock_{};
    math::Seqlock<G920RawDiagnostics> diag_seqlock_{};
    math::Seqlock<RpmLedTarget> rpm_led_seqlock_{};
    math::Seqlock<WheelDeviceProfile> profile_seqlock_{};

    std::atomic<bool> running_{false};
    std::atomic<bool> connected_{false};
    std::atomic<bool> rpm_leds_supported_{false};
    std::atomic<std::int32_t> last_led_escape_hr_{1};
    std::atomic<bool> live_sat_mode_{false};
    std::atomic<bool> use_m3_live_sat_{false};
    std::atomic<bool> ffb_driving_active_{false};
    std::atomic<bool> background_coop_{false};
    // Logitech G920/G923 Windows DirectInput (+dir[0]=1) pushes LEFT on positive lMagnitude,
    // opposite of FfbProcessor (+ = RIGHT), so default to inverted polarity (toggleable via [I]).
    std::atomic<bool> invert_ffb_{true};
    std::atomic<bool> brake_uses_z_{false};
    std::atomic<float> ffb_center_gamma_{1.00f};
    std::atomic<void*> target_hwnd_{nullptr};

    std::thread worker_{};
    Impl* impl_ = nullptr;
};

} // namespace gta6sim::input::dinput8
