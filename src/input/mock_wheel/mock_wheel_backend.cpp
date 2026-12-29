#include "input/mock_wheel/mock_wheel_backend.hpp"

namespace gta6sim::input {

bool MockWheelBackend::initialize() {
    initialized_ = true;
    conditioner_.reset();
    return true;
}

void MockWheelBackend::shutdown() {
    initialized_ = false;
    snapshot_.connected = false;
}

bool MockWheelBackend::is_connected() const noexcept {
    return initialized_ && snapshot_.connected;
}

bool MockWheelBackend::poll_input(WheelInputSnapshot& out) noexcept {
    if (!initialized_) {
        out = WheelInputSnapshot{};
        return false;
    }
    out = snapshot_;
    return true;
}

bool MockWheelBackend::submit_ffb(const FfbCommand& cmd) noexcept {
    if (!initialized_) {
        return false;
    }
    last_ffb_ = cmd;
    ffb_history_.push_back(cmd);
    return true;
}

void MockWheelBackend::set_connected(bool connected) noexcept {
    snapshot_.connected = connected;
}

void MockWheelBackend::set_snapshot(const WheelInputSnapshot& snap) noexcept {
    snapshot_ = snap;
}

void MockWheelBackend::set_raw_axes(const RawWheelAxes& raw,
                                    const config::G920HardwareConfig& hw,
                                    ShiftEvents* out_shifts) noexcept {
    snapshot_ = conditioner_.condition(raw, hw, out_shifts);
}

} // namespace gta6sim::input
