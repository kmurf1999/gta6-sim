#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace gta6sim::adapter::vise {

// Verified target binary metadata: GTA VI 1.0.2.1 (game_scarlett_master.exe)
inline constexpr std::uint32_t kExpectedPeTimestamp = 1794606036U;
inline constexpr std::uint64_t kNominalImageBase = 0x140000000ULL;

// Verified 1.0.2.1 community RVAs (must pass byte-signature check before hooking/patching)
inline constexpr std::uint64_t kRvaScrThread = 0x03DE2550ULL;
inline constexpr std::uint64_t kRvaDirectSteerHook = 0x05135CA0ULL;
inline constexpr std::uint64_t kRvaBaseGearboxHook = 0x05199C60ULL;
inline constexpr std::uint64_t kRvaCabinWheelAnim = 0x03D00CA0ULL;
inline constexpr std::uint64_t kRvaHandlingSwissTable = 0x0519E820ULL;
inline constexpr std::uint64_t kRvaChassisHandlingData = 0x06DC9DC8ULL;
inline constexpr std::uint64_t kRvaWheelsHandlingData = 0x06DC9BC0ULL;
inline constexpr std::uint64_t kRvaBikeHandlingData = 0x06CD95C0ULL;

// RAGE 9 ECS component tags & phArchetypePhys member offsets
inline constexpr std::uint32_t kEcsDrivetrainComponentId = 0x32U;
inline constexpr std::uint32_t kOffsetPhArchetypeField4C = 0x4CU;
inline constexpr std::uint32_t kOffsetPhArchetypeField60 = 0x60U;
inline constexpr std::uint32_t kOffsetPhArchetypeField6C = 0x6CU;

// TBD (Windows RE Sprint): Mode 2 / Mode 3 slots remain 0 until verified in Ghidra/x64dbg/ReClass.
// ViseGameAdapter checks for non-zero RVA + valid expected-byte signature before enabling capabilities.
inline constexpr std::uint64_t kRvaPhysicsSubstepTbd = 0ULL;
inline constexpr std::uint64_t kRvaCWheelTireForceSuppressTbd = 0ULL;
inline constexpr std::uint64_t kRvaSteerAssistNopTbd = 0ULL;

inline constexpr std::uint32_t kOffsetCWheelContactGroundedTbd = 0U;
inline constexpr std::uint32_t kOffsetCWheelCompressionTbd = 0U;
inline constexpr std::uint32_t kOffsetCWheelCompressionVelTbd = 0U;
inline constexpr std::uint32_t kOffsetCWheelLoadTbd = 0U;
inline constexpr std::uint32_t kOffsetCWheelOmegaTbd = 0U;
inline constexpr std::uint32_t kOffsetCWheelSteerAngleTbd = 0U;
inline constexpr std::uint32_t kOffsetCWheelSurfaceIdTbd = 0U;

struct RvaByteCheck {
    std::uint64_t rva = 0;
    std::array<std::uint8_t, 16> expected{};
    std::uint8_t length = 0; // 0 = unverified/disabled until RE populated
};

[[nodiscard]] constexpr std::uintptr_t resolve_rva(std::uintptr_t module_base,
                                                   std::uint64_t rva) noexcept {
    return (module_base != 0U && rva != 0ULL) ? (module_base + static_cast<std::uintptr_t>(rva))
                                              : 0U;
}

} // namespace gta6sim::adapter::vise
