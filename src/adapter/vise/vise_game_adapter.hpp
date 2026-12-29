#pragma once

#include <cstdint>

#include "adapter/game_adapter.hpp"
#include "adapter/vise/vise_offsets_1021.hpp"

namespace gta6sim::adapter::vise {

// Explicit 16-byte aligned RAGE scrThread (0x03DE2550) marshaling slots.
struct alignas(16) ScrVector3 {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    float pad = 0.0f;

    [[nodiscard]] static constexpr ScrVector3 from_vec3(const math::Vec3& v) noexcept {
        return {v.x, v.y, v.z, 0.0f};
    }

    [[nodiscard]] constexpr math::Vec3 to_vec3() const noexcept { return {x, y, z}; }
};

struct alignas(16) ScrGuid {
    std::uint64_t low = 0;
    std::uint64_t high = 0;
};

static_assert(sizeof(ScrVector3) == 16 && alignof(ScrVector3) == 16,
              "ScrVector3 must match 16-byte RAGE scrThread slot");
static_assert(sizeof(ScrGuid) == 16 && alignof(ScrGuid) == 16,
              "ScrGuid must match 16-byte RAGE scrThread slot");

class ViseGameAdapter final : public IGameAdapter {
public:
    ViseGameAdapter() noexcept = default;
    ~ViseGameAdapter() override;

    ViseGameAdapter(const ViseGameAdapter&) = delete;
    ViseGameAdapter& operator=(const ViseGameAdapter&) = delete;

    /**
     * Binds to VISE C11 API struct (const ViseApi*), validates PE TimeDateStamp == 1794606036,
     * and byte-verifies candidate RVAs with graceful degradation (Mode 3 -> 2 -> 1).
     */
    bool initialize(const void* vise_api) noexcept;
    void shutdown() noexcept;

    [[nodiscard]] bool is_initialized() const noexcept { return initialized_; }
    [[nodiscard]] bool pe_verified() const noexcept { return pe_verified_; }
    [[nodiscard]] PhysicsMode max_supported_mode() const noexcept { return max_mode_; }

    // IGameAdapter
    [[nodiscard]] AdapterCaps capabilities() const noexcept override { return caps_; }
    bool poll_snapshot(VehicleSnapshot& out) noexcept override;
    bool submit_physics(const PhysicsCommand& cmd) noexcept override;
    bool submit_drivetrain(const DrivetrainCommand& cmd) noexcept override;
    bool submit_controls(const ControlOverride& cmd) noexcept override;
    bool apply_handling_override(const HandlingOverride& cmd) noexcept override;
    void submit_hud(const HudDrawList& list) noexcept override;
    void log(LogLevel level, const char* msg) noexcept override;

private:
    bool verify_pe_timestamp() noexcept;
    bool verify_rva_signature(const RvaByteCheck& check) const noexcept;
    void install_verified_hooks() noexcept;

    const void* api_ = nullptr;
    std::uintptr_t module_base_ = 0;
    bool initialized_ = false;
    bool pe_verified_ = false;
    AdapterCaps caps_ = AdapterCaps::None;
    PhysicsMode max_mode_ = PhysicsMode::ShadowTelemetry;
    HudDrawList pending_hud_{};
};

} // namespace gta6sim::adapter::vise
