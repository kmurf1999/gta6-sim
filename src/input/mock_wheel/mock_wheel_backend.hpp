#pragma once

#include <vector>

#include "config/car_config.hpp"
#include "input/g920_calibration.hpp"
#include "input/input_backend.hpp"

namespace gta6sim::input {

class MockWheelBackend final : public IWheelInputBackend {
public:
    bool initialize() override;
    void shutdown() override;
    [[nodiscard]] bool is_connected() const noexcept override;
    bool poll_input(WheelInputSnapshot& out) noexcept override;
    bool submit_ffb(const FfbCommand& cmd) noexcept override;

    void set_connected(bool connected) noexcept;
    void set_snapshot(const WheelInputSnapshot& snap) noexcept;
    void set_raw_axes(const RawWheelAxes& raw,
                      const config::G920HardwareConfig& hw,
                      ShiftEvents* out_shifts = nullptr) noexcept;

    [[nodiscard]] const WheelInputSnapshot& snapshot() const noexcept { return snapshot_; }
    [[nodiscard]] const std::vector<FfbCommand>& ffb_history() const noexcept {
        return ffb_history_;
    }
    [[nodiscard]] const FfbCommand& last_ffb() const noexcept { return last_ffb_; }
    void clear_ffb_history() noexcept { ffb_history_.clear(); }

private:
    bool initialized_ = false;
    WheelInputSnapshot snapshot_{};
    G920Conditioner conditioner_{};
    FfbCommand last_ffb_{};
    std::vector<FfbCommand> ffb_history_{};
};

} // namespace gta6sim::input
