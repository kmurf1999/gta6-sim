#include "adapter/vise/vise_game_adapter.hpp"

#ifndef _WIN32
#error "vise_game_adapter.cpp is Windows-only and must not be built on non-WIN32 targets."
#endif

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>

// VISE C11 ABI SDK header (placed by user in third_party/vise/include/vise.h).
#include <vise.h>

#include <cstring>
#include <limits>

namespace gta6sim::adapter::vise {

namespace {

[[nodiscard]] inline const ViseApi* as_vise_api(const void* ptr) noexcept {
    return static_cast<const ViseApi*>(ptr);
}

[[nodiscard]] inline bool is_readable_memory(std::uintptr_t addr, std::size_t bytes) noexcept {
    if (addr == 0U || bytes == 0U) {
        return false;
    }
    if (addr > std::numeric_limits<std::uintptr_t>::max() - bytes) {
        return false;
    }
    MEMORY_BASIC_INFORMATION mbi{};
    if (VirtualQuery(reinterpret_cast<LPCVOID>(addr), &mbi, sizeof(mbi)) != sizeof(mbi)) {
        return false;
    }
    if (mbi.State != MEM_COMMIT) {
        return false;
    }
    constexpr DWORD kReadableMask = PAGE_READONLY | PAGE_READWRITE | PAGE_WRITECOPY |
                                    PAGE_EXECUTE_READ | PAGE_EXECUTE_READWRITE |
                                    PAGE_EXECUTE_WRITECOPY;
    if ((mbi.Protect & PAGE_GUARD) != 0U || (mbi.Protect & kReadableMask) == 0U) {
        return false;
    }
    const std::uintptr_t base_addr = reinterpret_cast<std::uintptr_t>(mbi.BaseAddress);
    if (base_addr > std::numeric_limits<std::uintptr_t>::max() - mbi.RegionSize) {
        return false;
    }
    const std::uintptr_t region_end = base_addr + mbi.RegionSize;
    return region_end >= addr && (region_end - addr) >= bytes;
}

} // namespace

ViseGameAdapter::~ViseGameAdapter() {
    shutdown();
}

bool ViseGameAdapter::verify_pe_timestamp() noexcept {
    HMODULE main_mod = GetModuleHandleW(nullptr);
    if (main_mod == nullptr) {
        return false;
    }
    module_base_ = reinterpret_cast<std::uintptr_t>(main_mod);

    if (!is_readable_memory(module_base_, sizeof(IMAGE_DOS_HEADER))) {
        return false;
    }
    const auto* dos = reinterpret_cast<const IMAGE_DOS_HEADER*>(module_base_);
    if (dos->e_magic != IMAGE_DOS_SIGNATURE || dos->e_lfanew <= 0 ||
        dos->e_lfanew > 0x10000000L) {
        return false;
    }
    const std::uintptr_t nt_addr = module_base_ + static_cast<std::uintptr_t>(dos->e_lfanew);
    if (!is_readable_memory(nt_addr, sizeof(IMAGE_NT_HEADERS64))) {
        return false;
    }
    const auto* nt = reinterpret_cast<const IMAGE_NT_HEADERS64*>(nt_addr);
    if (nt->Signature != IMAGE_NT_SIGNATURE ||
        nt->OptionalHeader.Magic != IMAGE_NT_OPTIONAL_HDR64_MAGIC) {
        return false;
    }
    return nt->FileHeader.TimeDateStamp == kExpectedPeTimestamp;
}

bool ViseGameAdapter::verify_rva_signature(const RvaByteCheck& check) const noexcept {
    if (check.rva == 0ULL || check.length == 0U || check.length > check.expected.size()) {
        return false;
    }
    const std::uintptr_t addr = resolve_rva(module_base_, check.rva);
    if (!is_readable_memory(addr, check.length)) {
        return false;
    }
    return std::memcmp(reinterpret_cast<const void*>(addr), check.expected.data(), check.length) == 0;
}

void ViseGameAdapter::install_verified_hooks() noexcept {
    // Baseline Mode 1 (ShadowTelemetry) capabilities available via VISE C11 ABI + scrThread.
    caps_ = AdapterCaps::TelemetryRead | AdapterCaps::HudOverlay;
    max_mode_ = PhysicsMode::ShadowTelemetry;

    if (!pe_verified_) {
        log(LogLevel::Warn,
            "PE TimeDateStamp mismatch (expected 1794606036); degrading to read-only ShadowTelemetry.");
        return;
    }

    // Mode 2 hooks remain gated on byte-verified 1.0.2.1 prologues (populated via Windows RE).
    const RvaByteCheck steer_check{kRvaDirectSteerHook, {}, 0};
    const RvaByteCheck gearbox_check{kRvaBaseGearboxHook, {}, 0};
    const RvaByteCheck cabin_check{kRvaCabinWheelAnim, {}, 0};
    const RvaByteCheck physics_substep_check{kRvaPhysicsSubstepTbd, {}, 0};
    const RvaByteCheck tire_suppress_check{kRvaCWheelTireForceSuppressTbd, {}, 0};

    if (verify_rva_signature(steer_check) && verify_rva_signature(gearbox_check)) {
        caps_ |= AdapterCaps::ControlOverride | AdapterCaps::DrivetrainWrite |
                 AdapterCaps::HandlingWrite | AdapterCaps::ExternalForceImpulse;
        max_mode_ = PhysicsMode::HandlingPlusAugment;
    }

    if (verify_rva_signature(cabin_check)) {
        caps_ |= AdapterCaps::CabinWheelSync | AdapterCaps::CameraLook;
    }

    // Mode 3 requires both physics sub-step and CWheel force suppression sites to pass byte checks.
    if (has_cap(caps_, AdapterCaps::HandlingWrite) &&
        verify_rva_signature(physics_substep_check) &&
        verify_rva_signature(tire_suppress_check)) {
        caps_ |= AdapterCaps::TireForceReplace;
        max_mode_ = PhysicsMode::TireForceReplace;
    }
}

bool ViseGameAdapter::initialize(const void* vise_api) noexcept {
    if (vise_api == nullptr) {
        return false;
    }
    api_ = vise_api;
    pe_verified_ = verify_pe_timestamp();
    install_verified_hooks();
    initialized_ = true;
    log(LogLevel::Info, "ViseGameAdapter initialized.");
    return true;
}

void ViseGameAdapter::shutdown() noexcept {
    if (!initialized_) {
        return;
    }
    pending_hud_.clear();
    caps_ = AdapterCaps::None;
    max_mode_ = PhysicsMode::ShadowTelemetry;
    initialized_ = false;
    api_ = nullptr;
}

bool ViseGameAdapter::poll_snapshot(VehicleSnapshot& out) noexcept {
    out = VehicleSnapshot{};
    if (!initialized_ || !has_cap(caps_, AdapterCaps::TelemetryRead)) {
        return false;
    }
    // TODO(Milestone 3 Windows Bring-Up): populate from scrThread (0x03DE2550) native bridge +
    // ECS 0x32 drivetrain state and phArchetypePhys / CWheel contact descriptors.
    return false;
}

bool ViseGameAdapter::submit_physics(const PhysicsCommand& /*cmd*/) noexcept {
    if (!initialized_) {
        return false;
    }
    if (!has_cap(caps_, AdapterCaps::ExternalForceImpulse) &&
        !has_cap(caps_, AdapterCaps::TireForceReplace)) {
        return false;
    }
    // TODO(Milestone 3/4): apply HandlingPlusAugment or TireForceReplace inside verified sub-step.
    return true;
}

bool ViseGameAdapter::submit_drivetrain(const DrivetrainCommand& /*cmd*/) noexcept {
    if (!initialized_ || !has_cap(caps_, AdapterCaps::DrivetrainWrite)) {
        return false;
    }
    // TODO(Milestone 3): write RPM/gear/clutch into ECS 0x32 / 0x05199C60 hook.
    return true;
}

bool ViseGameAdapter::submit_controls(const ControlOverride& /*cmd*/) noexcept {
    if (!initialized_ || !has_cap(caps_, AdapterCaps::ControlOverride)) {
        return false;
    }
    // TODO(Milestone 3): feed 0x05135CA0 direct steer, 0x03D00CA0 cabin wheel, and FPV look offsets.
    return true;
}

bool ViseGameAdapter::apply_handling_override(const HandlingOverride& /*cmd*/) noexcept {
    if (!initialized_ || !has_cap(caps_, AdapterCaps::HandlingWrite)) {
        return false;
    }
    // TODO(Milestone 3): lookup handling via 0x0519E820 SwissTable & patch Chassis/Wheels descriptors.
    return true;
}

void ViseGameAdapter::submit_hud(const HudDrawList& list) noexcept {
    pending_hud_ = list;
    if (!initialized_ || !has_cap(caps_, AdapterCaps::HudOverlay)) {
        return;
    }
    const ViseApi* vise = as_vise_api(api_);
    if (vise == nullptr || vise->draw == nullptr) {
        return;
    }

    const vise_draw_api_v1* draw = vise->draw;
    for (std::uint16_t i = 0; i < pending_hud_.count; ++i) {
        const HudCmd& cmd = pending_hud_.cmds[i];
        switch (cmd.kind) {
        case HudCmdKind::Rect:
            if (draw->draw_rect != nullptr) {
                draw->draw_rect(cmd.x, cmd.y, cmd.w_or_x2, cmd.h_or_y2, cmd.color_rgba);
            }
            break;
        case HudCmdKind::Line:
            if (draw->draw_line != nullptr) {
                draw->draw_line(
                    cmd.x, cmd.y, cmd.w_or_x2, cmd.h_or_y2, cmd.param1, cmd.color_rgba);
            }
            break;
        case HudCmdKind::Text:
            if (draw->draw_text != nullptr) {
                draw->draw_text(cmd.x, cmd.y, cmd.color_rgba, cmd.text, cmd.param1);
            }
            break;
        case HudCmdKind::Arc:
            if (draw->draw_arc != nullptr) {
                draw->draw_arc(cmd.x,
                               cmd.y,
                               cmd.w_or_x2,
                               cmd.param1,
                               cmd.param2,
                               cmd.h_or_y2,
                               cmd.color_rgba);
            }
            break;
        }
    }
}

void ViseGameAdapter::log(LogLevel level, const char* msg) noexcept {
    if (msg == nullptr) {
        return;
    }
    const ViseApi* vise = as_vise_api(api_);
    if (vise != nullptr && vise->log != nullptr) {
        vise->log(static_cast<int>(level), msg);
    }
}

} // namespace gta6sim::adapter::vise
