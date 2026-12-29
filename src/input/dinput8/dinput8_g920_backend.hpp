#pragma once

#include <atomic>
#include <cstdint>
#include <thread>

#include "config/car_config.hpp"
#include "input/g920_calibration.hpp"
#include "input/input_backend.hpp"
#include "math/seqlock.hpp"

namespace gta6sim::input::dinput8 {

class DInput8G920Backend final : public IWheelInputBackend {
public:
    static constexpr std::uint16_t kLogitechVid = 0x046DU;
    static constexpr std::uint16_t kG920Pid = 0xC262U;

    explicit DInput8G920Backend(const config::G920HardwareConfig& hw_cfg = {}) noexcept;
    ~DInput8G920Backend() override;

    DInput8G920Backend(const DInput8G920Backend&) = delete;
    DInput8G920Backend& operator=(const DInput8G920Backend&) = delete;

    void set_hardware_config(const config::G920HardwareConfig& hw_cfg) noexcept;
    void set_target_hwnd(void* hwnd) noexcept;
    void set_background_coop(bool background) noexcept;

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
    math::Seqlock<config::G920HardwareConfig> hw_seqlock_{};

    std::atomic<bool> running_{false};
    std::atomic<bool> connected_{false};
    std::atomic<bool> background_coop_{false};
    std::atomic<void*> target_hwnd_{nullptr};

    std::thread worker_{};
    Impl* impl_ = nullptr;
};

} // namespace gta6sim::input::dinput8
