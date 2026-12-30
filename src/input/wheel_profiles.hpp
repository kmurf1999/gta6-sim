#pragma once

#include <cstdint>
#include <iterator>
#include <type_traits>

namespace gta6sim::input {

/// Declarative per-wheel hardware profile (cross-platform, zero heap allocations).
/// To add support for a new DirectInput8 wheel, append a single entry to kWheelProfiles[].
/// Matching checks exact (vid, pid) first, then vendor-wide (vid, 0x0000), and finally
/// falls back to kGenericFfbWheelProfile for any DI8DEVTYPE_DRIVING FFB device.
struct WheelDeviceProfile {
    std::uint16_t vid = 0U;
    std::uint16_t pid = 0U; // 0x0000 = vendor-wide wildcard
    const char* display_name = "Generic FFB Wheel";
    bool default_invert_ffb = false;           // Logitech Win32 DirectInput pushes LEFT on +mag
    bool supports_logitech_escape_leds = false; // Official Logitech DirectInput Escape (dwCommand=0)
    bool has_logitech_xbox_aux_buttons = false; // G920/G923 Xbox: +/-, Red Dial, LSB/RSB, A/B/X/Y
    std::uint32_t shift_up_mask = (1U << 4);
    std::uint32_t shift_down_mask = (1U << 5);
    std::uint32_t handbrake_mask = (1U << 0);
};

static_assert(std::is_trivially_copyable_v<WheelDeviceProfile>,
              "WheelDeviceProfile must be trivially copyable for Seqlock handoff");

inline constexpr std::uint16_t kVidLogitech = 0x046DU;
inline constexpr std::uint16_t kVidThrustmaster = 0x044FU;
inline constexpr std::uint16_t kVidFanatec = 0x0EB7U;
inline constexpr std::uint16_t kVidMoza = 0x346EU;
inline constexpr std::uint16_t kVidSimagic = 0x3670U;
inline constexpr std::uint16_t kVidSimagicLegacy = 0x0483U;
inline constexpr std::uint16_t kVidSimucube = 0x16D0U;
inline constexpr std::uint16_t kVidCammus = 0x3416U;

inline constexpr WheelDeviceProfile kGenericFfbWheelProfile{
    0x0000U, 0x0000U, "Generic FFB Wheel", false, false, false, (1U << 4), (1U << 5), (1U << 0),
};

inline constexpr WheelDeviceProfile kWheelProfiles[] = {
    // --- Logitech ---
    {kVidLogitech, 0xC26EU, "Logitech G923 Xbox", true, true, true, (1U << 4), (1U << 5), (1U << 0)},
    {kVidLogitech, 0xC262U, "Logitech G920", true, false, true, (1U << 4), (1U << 5), (1U << 0)},
    {kVidLogitech, 0xC266U, "Logitech G923 PS", true, true, false, (1U << 4), (1U << 5), (1U << 1)},
    {kVidLogitech, 0xC24FU, "Logitech G29", true, true, false, (1U << 4), (1U << 5), (1U << 1)},
    {kVidLogitech, 0xC29BU, "Logitech G27", true, true, false, (1U << 4), (1U << 5), (1U << 6)},
    {kVidLogitech, 0xC299U, "Logitech G25", true, false, false, (1U << 4), (1U << 5), (1U << 6)},
    {kVidLogitech, 0xC29AU, "Logitech DFGT", true, false, false, (1U << 4), (1U << 5), (1U << 1)},
    {kVidLogitech, 0xC268U, "Logitech G PRO PS", true, true, false, (1U << 4), (1U << 5), (1U << 1)},
    {kVidLogitech, 0xC272U, "Logitech G PRO Xbox", true, true, true, (1U << 4), (1U << 5), (1U << 0)},

    // --- Thrustmaster ---
    {kVidThrustmaster, 0xB66EU, "Thrustmaster T300RS", false, false, false, (1U << 1), (1U << 0), (1U << 2)},
    {kVidThrustmaster, 0xB669U, "Thrustmaster TX", false, false, false, (1U << 1), (1U << 0), (1U << 2)},
    {kVidThrustmaster, 0xB681U, "Thrustmaster T-GT", false, false, false, (1U << 1), (1U << 0), (1U << 2)},
    {kVidThrustmaster, 0xB677U, "Thrustmaster T150", false, false, false, (1U << 1), (1U << 0), (1U << 2)},
    {kVidThrustmaster, 0xB67FU, "Thrustmaster TMX", false, false, false, (1U << 1), (1U << 0), (1U << 2)},
    {kVidThrustmaster, 0xB696U, "Thrustmaster T248", false, false, false, (1U << 1), (1U << 0), (1U << 2)},
    {kVidThrustmaster, 0xB65EU, "Thrustmaster T500RS", false, false, false, (1U << 1), (1U << 0), (1U << 2)},
    {kVidThrustmaster, 0xB69BU, "Thrustmaster T818", false, false, false, (1U << 1), (1U << 0), (1U << 2)},
    {kVidThrustmaster, 0x0000U, "Thrustmaster Wheel", false, false, false, (1U << 1), (1U << 0), (1U << 2)},

    // --- Fanatec ---
    {kVidFanatec, 0x0020U, "Fanatec CSL DD", false, false, false, (1U << 4), (1U << 5), (1U << 0)},
    {kVidFanatec, 0x0004U, "Fanatec CSW v2.5", false, false, false, (1U << 4), (1U << 5), (1U << 0)},
    {kVidFanatec, 0x0E03U, "Fanatec CSL Elite", false, false, false, (1U << 4), (1U << 5), (1U << 0)},
    {kVidFanatec, 0x0006U, "Fanatec Podium DD1", false, false, false, (1U << 4), (1U << 5), (1U << 0)},
    {kVidFanatec, 0x0007U, "Fanatec Podium DD2", false, false, false, (1U << 4), (1U << 5), (1U << 0)},
    {kVidFanatec, 0x0000U, "Fanatec Wheel", false, false, false, (1U << 4), (1U << 5), (1U << 0)},

    // --- Direct-Drive Brands (Vendor-Wide Wildcards) ---
    {kVidMoza, 0x0000U, "MOZA Direct Drive", false, false, false, (1U << 12), (1U << 13), (1U << 0)},
    {kVidSimagic, 0x0000U, "Simagic Wheel", false, false, false, (1U << 4), (1U << 5), (1U << 0)},
    {kVidSimagicLegacy, 0x0522U, "Simagic Alpha", false, false, false, (1U << 4), (1U << 5), (1U << 0)},
    {kVidSimucube, 0x0000U, "Simucube Wheel", false, false, false, (1U << 4), (1U << 5), (1U << 0)},
    {kVidCammus, 0x0000U, "CAMMUS Wheel", false, false, false, (1U << 4), (1U << 5), (1U << 0)},
};

/// Returns true if (vid, pid) matches any known racing wheel profile (exact or vendor wildcard).
[[nodiscard]] constexpr bool is_known_wheel_vid_pid(std::uint16_t vid, std::uint16_t pid) noexcept {
    if (vid == 0U) {
        return false;
    }
    for (const auto& prof : kWheelProfiles) {
        if (prof.vid == vid && (prof.pid == pid || prof.pid == 0U)) {
            return true;
        }
    }
    return false;
}

/// Resolves the best WheelDeviceProfile for (vid, pid): exact match -> vendor wildcard -> generic.
[[nodiscard]] constexpr WheelDeviceProfile find_wheel_profile(std::uint16_t vid,
                                                              std::uint16_t pid) noexcept {
    if (vid != 0U) {
        for (const auto& prof : kWheelProfiles) {
            if (prof.vid == vid && prof.pid == pid && prof.pid != 0U) {
                return prof;
            }
        }
        for (const auto& prof : kWheelProfiles) {
            if (prof.vid == vid && prof.pid == 0U) {
                return prof;
            }
        }
    }
    WheelDeviceProfile generic = kGenericFfbWheelProfile;
    generic.vid = vid;
    generic.pid = pid;
    return generic;
}

} // namespace gta6sim::input
