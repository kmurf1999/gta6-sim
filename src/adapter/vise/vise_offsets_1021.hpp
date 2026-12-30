#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace gta6sim::adapter::vise {

// Verified target binary metadata: GTA VI 1.0.2.1 (game_scarlett_master.exe)
inline constexpr std::uint32_t kExpectedPeTimestamp = 1794606036U;
inline constexpr std::uint64_t kNominalImageBase = 0x140000000ULL;

// Verified 1.0.2.1 RVAs (all verified against game_scarlett_master.exe TimeDateStamp=1794606036)
inline constexpr std::uint64_t kRvaScrThread = 0x03DE2550ULL;
inline constexpr std::uint64_t kRvaIoPadSetLeftStick = 0x001FEC90ULL;
inline constexpr std::uint64_t kRvaSpeedSteerCurve = 0x040EA6A0ULL;
inline constexpr std::uint64_t kRvaPedGetVehicle = 0x04DD7510ULL;
inline constexpr std::uint64_t kRvaDirectSteerHook = 0x05135CA0ULL;
inline constexpr std::uint64_t kRvaBaseGearboxHook = 0x05199C60ULL;
inline constexpr std::uint64_t kRvaCabinWheelAnim = 0x03D00CA0ULL;
inline constexpr std::uint64_t kRvaCabinWheelRetAddr = 0x03D00CA5ULL;
inline constexpr std::uint64_t kRvaSetComponentRotation = 0x0528A840ULL;
inline constexpr std::uint64_t kRvaHandlingSwissTable = 0x0519E820ULL;
inline constexpr std::uint64_t kRvaChassisHandlingData = 0x06DC9DC8ULL;
inline constexpr std::uint64_t kRvaWheelsHandlingData = 0x06DC9BC0ULL;
inline constexpr std::uint64_t kRvaBikeHandlingData = 0x06CD95C0ULL;

// Verified 1.0.2.1 globals & ECS drivetrain link tables
inline constexpr std::uint64_t kRvaGLocalPed = 0x0AB56E38ULL;
inline constexpr std::uint64_t kRvaVehCompStride = 0x0ABBDFE4ULL;
inline constexpr std::uint64_t kRvaVehCompMap = 0x0ABBDFF0ULL;
inline constexpr std::uint64_t kRvaVehCompPools = 0x0ABBE000ULL;
inline constexpr std::uint64_t kRvaDrivetrainSimVtable = 0x061FA1C0ULL;

// Expected instruction prologues verified against 1.0.2.1 game_scarlett_master.exe
inline constexpr std::array<std::uint8_t, 12> kBytesIoPadSetLeftStick = {
    0x56, 0x48, 0x83, 0xEC, 0x60, 0xC5, 0x78, 0x29, 0x44, 0x24, 0x50, 0xC5};
inline constexpr std::array<std::uint8_t, 12> kBytesSpeedSteerCurve = {
    0x48, 0x83, 0xEC, 0x48, 0xC5, 0xF8, 0x29, 0x7C, 0x24, 0x30, 0xC5, 0xF8};
inline constexpr std::array<std::uint8_t, 12> kBytesDirectSteer = {
    0x41, 0x57, 0x41, 0x56, 0x41, 0x55, 0x41, 0x54, 0x56, 0x57, 0x55, 0x53};
inline constexpr std::array<std::uint8_t, 16> kBytesBaseGearbox = {
    0x41, 0x57, 0x41, 0x56, 0x41, 0x55, 0x41, 0x54, 0x56, 0x57, 0x55, 0x53,
    0x48, 0x81, 0xEC, 0x58};
inline constexpr std::array<std::uint8_t, 12> kBytesPedGetVehicle = {
    0x48, 0x83, 0xEC, 0x28, 0xE8, 0x27, 0x00, 0x00, 0x00, 0x48, 0x85, 0xC0};
inline constexpr std::array<std::uint8_t, 16> kBytesSetComponentRotation = {
    0x41, 0x57, 0x41, 0x56, 0x41, 0x55, 0x41, 0x54, 0x56, 0x57, 0x55, 0x53,
    0x48, 0x81, 0xEC, 0xB8};

// RAGE 9 ECS component tags & verified 1.0.2.1 struct offsets
inline constexpr std::uint32_t kEcsDrivetrainComponentId = 0x32U;
inline constexpr std::uint32_t kEcsHandleMask = 0x003E0000U;
inline constexpr std::uint32_t kEcsPedTag = 0x00060000U;
inline constexpr std::uint32_t kEcsVehicleTag = 0x00040000U;
inline constexpr std::uint32_t kEcsInvalidIndexMask = 0x0001FFFFU;
inline constexpr std::uint32_t kOffsetEntityEcsHandle = 0x9CU;
inline constexpr std::uint32_t kOffsetDtOwner = 0x08U;
inline constexpr std::uint32_t kOffsetDtNumWheels = 0x94U;
inline constexpr std::uint32_t kOffsetDtWheelArray = 0x98U;
inline constexpr std::uint32_t kOffsetDtSim = 0xC0U;
inline constexpr std::uint32_t kOffsetSimGearbox = 0x30D8U;

// Verified 1.0.2.1 CWheel contact & suspension offsets (via comp32 +0x94/+0x98)
inline constexpr std::uint32_t kOffsetCWheelOffroad = 0xBCU;
inline constexpr std::uint32_t kOffsetCWheelSuspComp = 0x940U;
inline constexpr std::uint32_t kOffsetCWheelFlags = 0x1190U;
inline constexpr std::uint32_t kCWheelFlagGrounded = 0x8U;
inline constexpr std::uint32_t kOffsetCWheelSurfaceHash = 0x139CU;
inline constexpr std::uint32_t kOffsetCWheelWaterDepth = 0x13D8U;
inline constexpr std::uint32_t kOffsetGbRatioTable = 0x28U;
inline constexpr std::uint32_t kOffsetGbClutchMul = 0x58U;
inline constexpr std::uint32_t kOffsetGbFinalDrive = 0x78U;
inline constexpr std::uint32_t kOffsetGbEffectiveRatio = 0x84U;
inline constexpr std::uint32_t kOffsetGbEngaged = 0xC4U;
inline constexpr std::uint32_t kOffsetGbWanted = 0xCCU;
inline constexpr std::uint32_t kOffsetGbGears = 0xD4U;
inline constexpr std::uint32_t kOffsetGbHighest = 0xD8U;
inline constexpr std::uint32_t kOffsetGbLowest = 0xDCU;
inline constexpr std::uint32_t kOffsetGbReverse = 0xE4U;
inline constexpr std::uint32_t kOffsetGbFirst = 0xE8U;
inline constexpr std::uint32_t kOffsetGbElectricFlag = 0xF5U;

inline constexpr std::uint32_t kOffsetIoPadButtons = 0x30U;
inline constexpr std::uint32_t kOffsetIoPadLeftX = 0x38U;
inline constexpr std::uint32_t kOffsetIoPadRightX = 0x40U;
inline constexpr std::uint32_t kOffsetIoPadRightY = 0x44U;
inline constexpr std::uint32_t kOffsetIoPadLeftTrigger = 0x48U;
inline constexpr std::uint32_t kOffsetIoPadRightTrigger = 0x4CU;
inline constexpr std::uint32_t kOffsetIoPadLbAnalog = 0x50U;
inline constexpr std::uint32_t kOffsetIoPadRbAnalog = 0x54U;
// Raw un-deadzoned right stick fed to ioPad::SetRightStick (0x020CD2B0) right after SetLeftStick.
inline constexpr std::uint32_t kOffsetIoPadRawRightX = 0x4A0U;
inline constexpr std::uint32_t kOffsetIoPadRawRightY = 0x4A4U;

inline constexpr std::uint32_t kOffsetPhArchetypeField4C = 0x4CU;
inline constexpr std::uint32_t kOffsetPhArchetypeField60 = 0x60U;
inline constexpr std::uint32_t kOffsetPhArchetypeField6C = 0x6CU;

// Verified 1.0.2.1 Mode 3 (TireForceReplace) physics substep RVAs & struct offsets
inline constexpr std::uint64_t kRvaDrivetrainSimUpdate = 0x051332F0ULL;
inline constexpr std::uint64_t kRvaVehiclePhysicsSubstep = 0x0026F7A0ULL;
inline constexpr std::uint64_t kRvaTireFrictionSolver = 0x024F83F0ULL;
inline constexpr std::uint64_t kRvaApplyWheelTireForce = 0x050A4DA0ULL;
inline constexpr std::uint64_t kRvaApplyForceAndTorque = 0x05193BD0ULL;

inline constexpr std::array<std::uint8_t, 16> kBytesApplyWheelTireForce = {
    0x41, 0x57, 0x41, 0x56, 0x41, 0x55, 0x41, 0x54, 0x56, 0x57, 0x55, 0x53,
    0x48, 0x81, 0xEC, 0xB8};

// Verified 1.0.2.1 SimSubstepCtx / DrivetrainSim / SimState / WheelDyn / CWheel offsets
inline constexpr std::uint32_t kOffsetDtSimState = 0x2E30U;       // SimState* = DrivetrainSim* + 0x2E30
inline constexpr std::uint32_t kOffsetSimCtxCfg = 0x08U;          // [ctx + 0x08] = SimConfig*
inline constexpr std::uint32_t kOffsetSimCtxState = 0x10U;        // [ctx + 0x10] = SimState*
inline constexpr std::uint32_t kOffsetSimCfgNumWheels = 0x64U;    // [sim_cfg + 0x64] = int32 num_wheels
inline constexpr std::uint32_t kOffsetSimCfgForceScale = 0x98U;   // [sim_cfg + 0x98] = float force_scale
inline constexpr std::uint32_t kOffsetSimCfgCWheelArray = 0x2E8U; // [sim_cfg + 0x2E8 + i*8] = CWheel*
inline constexpr std::uint32_t kOffsetSimStateWheelDyn = 0x1110U; // [sim_state + 0x1110 + i*8] = WheelDyn*
inline constexpr std::uint32_t kOffsetWheelDynNormalLoad = 0xDCU; // [wheel_dyn + 0xDC] = float Fz (Newtons)
inline constexpr std::uint32_t kOffsetCWheelRadius = 0x1290U;     // [cwheel + 0x1290] = float wheel radius (m)

// Remaining optional RE slots (unused when 0).
inline constexpr std::uint64_t kRvaSteerAssistNopTbd = 0ULL;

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
