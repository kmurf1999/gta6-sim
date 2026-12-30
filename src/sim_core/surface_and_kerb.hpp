#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <type_traits>

#include "math/vec3.hpp"

namespace gta6sim::sim {

enum class SurfaceKind : std::uint8_t {
    Asphalt = 0,
    PaintedKerb,
    Concrete,
    GravelDirt,
    Grass,
    SandMud,
    WetAsphalt,
};

struct SurfaceProps {
    SurfaceKind kind = SurfaceKind::Asphalt;
    float grip_scale = 1.0f;
    float rolling_resist_mult = 1.0f;
    float rumble_amp = 0.0f;      // [0, 1] subtle FFB/audio surface texture amplitude
    float rumble_freq_hz = 18.0f; // Hz nominal surface texture ripple frequency
    const char* label = "ASPHALT";
};

static_assert(std::is_trivially_copyable_v<SurfaceProps>,
              "SurfaceProps must be trivially copyable");

struct KerbCrashState {
    bool initialized = false;
    float prev_comp_fl = 0.0f;
    float prev_comp_fr = 0.0f;
    float prev_comp_rl = 0.0f;
    float prev_comp_rr = 0.0f;

    float ffb_bump_env = 0.0f;
    float kerb_activity_env = 0.0f;
    float kerb_side_bias = 0.0f;
    float kerb_thump_env = 0.0f;

    float crash_ffb_env = 0.0f;
    float crash_thud_env = 0.0f;
    float prev_crash_mag = 0.0f;
    float crash_kick_sign = 1.0f;

    float rumble_phase = 0.0f;
};

static_assert(std::is_trivially_copyable_v<KerbCrashState>,
              "KerbCrashState must be trivially copyable");

struct KerbCrashOutput {
    float ffb_jolt_norm = 0.0f;    // [-1.0, +1.0], positive = right wheel hit / right pull
    float audio_kerb_thump = 0.0f; // [0, 1]
    float audio_crash_thud = 0.0f; // [0, 1]
    float kerb_activity = 0.0f;    // [0, 1] when riding a painted/rumble curb
};

static_assert(std::is_trivially_copyable_v<KerbCrashOutput>,
              "KerbCrashOutput must be trivially copyable");

namespace surface_detail {

[[nodiscard]] inline float finite_or(float v, float fallback = 0.0f) noexcept {
    return std::isfinite(v) ? v : fallback;
}

[[nodiscard]] inline float smoothstep(float edge0, float edge1, float x) noexcept {
    const float span = std::max(edge1 - edge0, 1e-5f);
    const float t = math::clamp((x - edge0) / span, 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

[[nodiscard]] inline float deadband_signed(float v, float db) noexcept {
    const float av = std::abs(v);
    if (av <= db) {
        return 0.0f;
    }
    return std::copysign(av - db, v);
}

[[nodiscard]] inline float flush_denormal(float v, float eps = 1e-4f) noexcept {
    return (std::abs(v) < eps) ? 0.0f : v;
}

// Compile-time lowercase Jenkins one-at-a-time hash matching RAGE material name hashing.
[[nodiscard]] constexpr std::uint32_t joaat_lower(const char* s) noexcept {
    std::uint32_t hash = 0U;
    if (s == nullptr) {
        return 0U;
    }
    while (*s != '\0') {
        char c = *s++;
        if (c >= 'A' && c <= 'Z') {
            c = static_cast<char>(c + ('a' - 'A'));
        }
        hash += static_cast<std::uint8_t>(c);
        hash += (hash << 10U);
        hash ^= (hash >> 6U);
    }
    hash += (hash << 3U);
    hash ^= (hash >> 11U);
    hash += (hash << 15U);
    return hash;
}

[[nodiscard]] constexpr bool match_hash_kind(std::uint32_t h, SurfaceKind& out_kind) noexcept {
    if (h == 0U) {
        return false;
    }
    switch (h) {
        case joaat_lower("CONCRETE"):
        case joaat_lower("CONCRETE_PAVEMENT"):
        case joaat_lower("CONCRETE_DUSTY"):
        case joaat_lower("CONCRETE_POTHOLE"):
        case joaat_lower("PAVING_SLABS"):
        case joaat_lower("SIDEWALK"):
            out_kind = SurfaceKind::Concrete;
            return true;

        case joaat_lower("KERB"):
        case joaat_lower("CURB"):
        case joaat_lower("RUMBLE_STRIP"):
        case joaat_lower("TARMAC_PAINTED"):
            out_kind = SurfaceKind::PaintedKerb;
            return true;

        case joaat_lower("GRAVEL_SMALL"):
        case joaat_lower("GRAVEL_LARGE"):
        case joaat_lower("GRAVEL_DEEP"):
        case joaat_lower("GRAVEL_TRAIN_TRACK"):
        case joaat_lower("DIRT_TRACK"):
        case joaat_lower("SOIL"):
        case joaat_lower("CLAY_HARD"):
            out_kind = SurfaceKind::GravelDirt;
            return true;

        case joaat_lower("GRASS"):
        case joaat_lower("GRASS_SHORT"):
        case joaat_lower("GRASS_LONG"):
        case joaat_lower("BUSHS"):
            out_kind = SurfaceKind::Grass;
            return true;

        case joaat_lower("SAND_LOOSE"):
        case joaat_lower("SAND_COMPACT"):
        case joaat_lower("SAND_WET"):
        case joaat_lower("SAND_DRY_DEEP"):
        case joaat_lower("SAND_WET_DEEP"):
        case joaat_lower("MUD_HARD"):
        case joaat_lower("MUD_SOFT"):
        case joaat_lower("MUD_DEEP"):
        case joaat_lower("MARSH"):
        case joaat_lower("MARSH_DEEP"):
            out_kind = SurfaceKind::SandMud;
            return true;

        case joaat_lower("PUDDLE"):
        case joaat_lower("WATER"):
            out_kind = SurfaceKind::WetAsphalt;
            return true;

        default:
            return false;
    }
}

} // namespace surface_detail

[[nodiscard]] constexpr SurfaceProps surface_kind_defaults(SurfaceKind kind) noexcept {
    switch (kind) {
        case SurfaceKind::Asphalt:
            return {SurfaceKind::Asphalt, 1.00f, 1.00f, 0.00f, 18.0f, "ASPHALT"};
        case SurfaceKind::PaintedKerb:
            return {SurfaceKind::PaintedKerb, 0.90f, 1.15f, 0.55f, 30.0f, "KERB"};
        case SurfaceKind::Concrete:
            return {SurfaceKind::Concrete, 0.97f, 1.05f, 0.06f, 22.0f, "CONCRETE"};
        case SurfaceKind::GravelDirt:
            return {SurfaceKind::GravelDirt, 0.66f, 2.20f, 0.42f, 34.0f, "GRAVEL"};
        case SurfaceKind::Grass:
            return {SurfaceKind::Grass, 0.56f, 2.60f, 0.26f, 16.0f, "GRASS"};
        case SurfaceKind::SandMud:
            return {SurfaceKind::SandMud, 0.48f, 3.80f, 0.34f, 12.0f, "SAND/MUD"};
        case SurfaceKind::WetAsphalt:
            return {SurfaceKind::WetAsphalt, 0.78f, 1.25f, 0.05f, 20.0f, "WET"};
        default:
            return {SurfaceKind::Asphalt, 1.00f, 1.00f, 0.00f, 18.0f, "ASPHALT"};
    }
}

[[nodiscard]] constexpr const char* surface_kind_label(SurfaceKind kind) noexcept {
    return surface_kind_defaults(kind).label;
}

/**
 * Classifies road / off-road / kerb / wet tire contact properties smoothly and deterministically.
 * Grip and rolling resistance interpolate continuously across transitional offroad_factor,
 * water_depth_m, and kerb_step_indicator so wheel forces never teleport discontinuously.
 */
[[nodiscard]] inline SurfaceProps classify_surface(std::uint32_t surface_hash,
                                                   float offroad_factor,
                                                   float water_depth_m,
                                                   float kerb_step_indicator = 0.0f) noexcept {
    const float off = math::clamp(surface_detail::finite_or(offroad_factor, 0.0f), 0.0f, 1.0f);
    const float water = math::clamp(surface_detail::finite_or(water_depth_m, 0.0f), 0.0f, 2.0f);
    const float kerb = math::clamp(surface_detail::finite_or(kerb_step_indicator, 0.0f), 0.0f, 1.0f);

    SurfaceKind hash_kind = SurfaceKind::Asphalt;
    const bool has_known_hash = surface_detail::match_hash_kind(surface_hash, hash_kind);

    const SurfaceProps kAsphalt = surface_kind_defaults(SurfaceKind::Asphalt);
    const SurfaceProps kConcrete = surface_kind_defaults(SurfaceKind::Concrete);
    const SurfaceProps kKerb = surface_kind_defaults(SurfaceKind::PaintedKerb);
    const SurfaceProps kGravel = surface_kind_defaults(SurfaceKind::GravelDirt);
    const SurfaceProps kGrass = surface_kind_defaults(SurfaceKind::Grass);
    const SurfaceProps kSand = surface_kind_defaults(SurfaceKind::SandMud);

    // 1. Paved baseline (Asphalt or known Concrete hash).
    const SurfaceProps paved =
        (has_known_hash && hash_kind == SurfaceKind::Concrete) ? kConcrete : kAsphalt;

    float grip = paved.grip_scale;
    float rr = paved.rolling_resist_mult;
    float rumble_amp = paved.rumble_amp;
    float rumble_freq = paved.rumble_freq_hz;

    // 2. Smooth off-road progression: Paved -> GravelDirt -> Grass -> SandMud.
    const bool hash_is_offroad =
        has_known_hash && (hash_kind == SurfaceKind::GravelDirt ||
                           hash_kind == SurfaceKind::Grass ||
                           hash_kind == SurfaceKind::SandMud);

    if (hash_is_offroad) {
        const SurfaceProps target = surface_kind_defaults(hash_kind);
        const float t_off = surface_detail::smoothstep(0.02f, 0.35f, off);
        grip = math::lerp(paved.grip_scale, target.grip_scale, t_off);
        rr = math::lerp(paved.rolling_resist_mult, target.rolling_resist_mult, t_off);
        rumble_amp = math::lerp(paved.rumble_amp, target.rumble_amp, t_off);
        rumble_freq = math::lerp(paved.rumble_freq_hz, target.rumble_freq_hz, t_off);
    } else if (off > 0.0f) {
        if (off <= 0.45f) {
            const float t = surface_detail::smoothstep(0.02f, 0.45f, off);
            grip = math::lerp(paved.grip_scale, kGravel.grip_scale, t);
            rr = math::lerp(paved.rolling_resist_mult, kGravel.rolling_resist_mult, t);
            rumble_amp = math::lerp(paved.rumble_amp, kGravel.rumble_amp, t);
            rumble_freq = math::lerp(paved.rumble_freq_hz, kGravel.rumble_freq_hz, t);
        } else if (off <= 0.78f) {
            const float t = surface_detail::smoothstep(0.45f, 0.78f, off);
            grip = math::lerp(kGravel.grip_scale, kGrass.grip_scale, t);
            rr = math::lerp(kGravel.rolling_resist_mult, kGrass.rolling_resist_mult, t);
            rumble_amp = math::lerp(kGravel.rumble_amp, kGrass.rumble_amp, t);
            rumble_freq = math::lerp(kGravel.rumble_freq_hz, kGrass.rumble_freq_hz, t);
        } else {
            const float t = surface_detail::smoothstep(0.78f, 1.00f, off);
            grip = math::lerp(kGrass.grip_scale, kSand.grip_scale, t);
            rr = math::lerp(kGrass.rolling_resist_mult, kSand.rolling_resist_mult, t);
            rumble_amp = math::lerp(kGrass.rumble_amp, kSand.rumble_amp, t);
            rumble_freq = math::lerp(kGrass.rumble_freq_hz, kSand.rumble_freq_hz, t);
        }
    }

    // 3. Smooth painted-kerb overlay (only active on/near paved road edges).
    const float hash_kerb_boost =
        (has_known_hash && hash_kind == SurfaceKind::PaintedKerb) ? 0.75f : 0.0f;
    const float kerb_eff =
        std::max(kerb, hash_kerb_boost) * (1.0f - surface_detail::smoothstep(0.28f, 0.60f, off));
    if (kerb_eff > 0.0f) {
        const float target_kerb_grip = std::min(grip, kKerb.grip_scale);
        const float target_kerb_rr = std::max(rr, kKerb.rolling_resist_mult);
        const float target_kerb_amp = std::max(rumble_amp, kKerb.rumble_amp);
        grip = math::lerp(grip, target_kerb_grip, kerb_eff);
        rr = math::lerp(rr, target_kerb_rr, kerb_eff);
        rumble_amp = math::lerp(rumble_amp, target_kerb_amp, kerb_eff);
        rumble_freq = math::lerp(rumble_freq, kKerb.rumble_freq_hz, kerb_eff);
    }

    // 4. Smooth standing-water / wet-road overlay (damp -> wet asphalt 0.78 -> deep puddle drag).
    const float eff_water =
        (has_known_hash && hash_kind == SurfaceKind::WetAsphalt) ? std::max(water, 0.05f) : water;
    const float wet_t = surface_detail::smoothstep(0.002f, 0.05f, eff_water);
    const float puddle_t = surface_detail::smoothstep(0.05f, 0.25f, eff_water);
    if (wet_t > 0.0f) {
        grip *= math::lerp(1.0f, 0.78f, wet_t) * math::lerp(1.0f, 0.78f, puddle_t);
        rr = rr * math::lerp(1.0f, 1.25f, wet_t) + 1.40f * puddle_t;
        rumble_amp = std::max(rumble_amp, 0.05f * wet_t + 0.14f * puddle_t);
        if (kerb_eff < 0.25f && off < 0.15f) {
            rumble_freq = math::lerp(rumble_freq, 20.0f, wet_t);
        }
    }

    // 5. Discrete classification kind & label for telemetry / HUD.
    SurfaceKind kind = SurfaceKind::Asphalt;
    if (hash_is_offroad && off >= 0.18f) {
        kind = hash_kind;
    } else if (off >= 0.80f) {
        kind = SurfaceKind::SandMud;
    } else if (off >= 0.50f) {
        kind = SurfaceKind::Grass;
    } else if (off >= 0.20f) {
        kind = SurfaceKind::GravelDirt;
    } else if (kerb_eff >= 0.35f) {
        kind = SurfaceKind::PaintedKerb;
    } else if (wet_t >= 0.30f) {
        kind = SurfaceKind::WetAsphalt;
    } else if (has_known_hash && hash_kind == SurfaceKind::Concrete) {
        kind = SurfaceKind::Concrete;
    } else {
        kind = SurfaceKind::Asphalt;
    }

    SurfaceProps out{};
    out.kind = kind;
    out.grip_scale = math::clamp(grip, 0.25f, 1.05f);
    out.rolling_resist_mult = math::clamp(rr, 1.00f, 6.00f);
    out.rumble_amp = math::clamp(rumble_amp, 0.0f, 1.0f);
    out.rumble_freq_hz = math::clamp(rumble_freq, 8.0f, 60.0f);
    out.label = surface_kind_label(kind);
    return out;
}

/**
 * Evaluates frame-rate-independent kerb steering tug, apex kerb rumble, symmetric bump thump,
 * and directional crash shock from 4-wheel suspension compression + crash delta signals.
 *
 * Sign convention:
 *   ffb_jolt_norm > 0 => right wheel bump / rightward steering column pull
 *   ffb_jolt_norm < 0 => left wheel bump / leftward steering column pull
 */
[[nodiscard]] inline KerbCrashOutput evaluate_kerb_and_crash(
    KerbCrashState& st,
    float dt,
    float speed_mps,
    float comp_fl,
    float comp_fr,
    float comp_rl,
    float comp_rr,
    float offroad_avg,
    float water_avg,
    float raw_crash_lat_jolt,
    float raw_crash_fwd_jolt) noexcept {
    constexpr float kMaxValidDt = 0.10f;
    constexpr float kMinValidDt = 1e-5f;
    constexpr float kSuspVelDeadband = 0.25f; // m/s: eliminates flat-asphalt suspension noise
    constexpr float kMaxSuspVel = 12.0f;      // m/s safety bound
    constexpr float kTwoPi = 2.0f * math::kPi;

    const bool comps_finite = std::isfinite(comp_fl) && std::isfinite(comp_fr) &&
                              std::isfinite(comp_rl) && std::isfinite(comp_rr);
    const float c_fl = comps_finite ? math::clamp(comp_fl, -1.0f, 2.0f) : 0.0f;
    const float c_fr = comps_finite ? math::clamp(comp_fr, -1.0f, 2.0f) : 0.0f;
    const float c_rl = comps_finite ? math::clamp(comp_rl, -1.0f, 2.0f) : 0.0f;
    const float c_rr = comps_finite ? math::clamp(comp_rr, -1.0f, 2.0f) : 0.0f;

    // Reset cleanly on invalid/large dt (pause, hitch, respawn) or uninitialized state.
    if (!std::isfinite(dt) || dt <= kMinValidDt || dt > kMaxValidDt || !comps_finite) {
        st = KerbCrashState{};
        if (comps_finite) {
            st.prev_comp_fl = c_fl;
            st.prev_comp_fr = c_fr;
            st.prev_comp_rl = c_rl;
            st.prev_comp_rr = c_rr;
            st.initialized = true;
        }
        return {};
    }

    if (!st.initialized) {
        st = KerbCrashState{};
        st.prev_comp_fl = c_fl;
        st.prev_comp_fr = c_fr;
        st.prev_comp_rl = c_rl;
        st.prev_comp_rr = c_rr;
        st.initialized = true;
        return {};
    }

    const float spd = math::clamp(surface_detail::finite_or(speed_mps, 0.0f), 0.0f, 150.0f);
    const float offroad = math::clamp(surface_detail::finite_or(offroad_avg, 0.0f), 0.0f, 1.0f);
    const float water = math::clamp(surface_detail::finite_or(water_avg, 0.0f), 0.0f, 2.0f);
    const float crash_lat = math::clamp(surface_detail::finite_or(raw_crash_lat_jolt, 0.0f), -4.0f, 4.0f);
    const float crash_fwd = math::clamp(surface_detail::finite_or(raw_crash_fwd_jolt, 0.0f), -4.0f, 4.0f);

    // 1. Per-wheel suspension compression velocity (m/s).
    const float inv_dt = 1.0f / dt;
    const float v_fl = math::clamp((c_fl - st.prev_comp_fl) * inv_dt, -kMaxSuspVel, kMaxSuspVel);
    const float v_fr = math::clamp((c_fr - st.prev_comp_fr) * inv_dt, -kMaxSuspVel, kMaxSuspVel);
    const float v_rl = math::clamp((c_rl - st.prev_comp_rl) * inv_dt, -kMaxSuspVel, kMaxSuspVel);
    const float v_rr = math::clamp((c_rr - st.prev_comp_rr) * inv_dt, -kMaxSuspVel, kMaxSuspVel);

    st.prev_comp_fl = c_fl;
    st.prev_comp_fr = c_fr;
    st.prev_comp_rl = c_rl;
    st.prev_comp_rr = c_rr;

    // Deadband small suspension noise (< 0.25 m/s) so flat asphalt produces zero oscillation.
    const float db_fl = surface_detail::deadband_signed(v_fl, kSuspVelDeadband);
    const float db_fr = surface_detail::deadband_signed(v_fr, kSuspVelDeadband);
    const float db_rl = surface_detail::deadband_signed(v_rl, kSuspVelDeadband);
    const float db_rr = surface_detail::deadband_signed(v_rr, kSuspVelDeadband);

    const float spd_gate = surface_detail::smoothstep(2.0f, 8.0f, spd);
    const float spd_norm = math::clamp(spd / 55.0f, 0.0f, 1.0f);

    // 2. Asymmetric front bump -> signed steering-column tug (+ = right wheel hit / right pull).
    const float asym_front_raw = v_fr - v_fl;
    const float asym_front_db = surface_detail::deadband_signed(asym_front_raw, kSuspVelDeadband);
    const float asym_rear_db = surface_detail::deadband_signed(v_rr - v_rl, kSuspVelDeadband);

    const float bump_kick = math::clamp(asym_front_db * 0.24f, -0.78f, 0.78f) * spd_gate;
    if (std::abs(bump_kick) > std::abs(st.ffb_bump_env) ||
        (bump_kick * st.ffb_bump_env < 0.0f && std::abs(bump_kick) > 0.15f)) {
        const float atk = 1.0f - std::exp(-dt / 0.012f);
        st.ffb_bump_env += atk * (bump_kick - st.ffb_bump_env);
    } else {
        st.ffb_bump_env *= std::exp(-dt / 0.055f);
    }
    st.ffb_bump_env = surface_detail::flush_denormal(st.ffb_bump_env);

    // 3. Apex kerb riding activity & speed-modulated 22-38 Hz rumble ripple.
    const float asym_energy =
        std::max(std::abs(asym_front_db), 0.75f * std::abs(asym_rear_db));
    const float kerb_drive =
        math::clamp(asym_energy / 1.75f, 0.0f, 1.0f) * spd_gate * (1.0f - 0.60f * offroad);

    if (kerb_drive > st.kerb_activity_env) {
        const float atk = 1.0f - std::exp(-dt / 0.020f);
        st.kerb_activity_env += atk * (kerb_drive - st.kerb_activity_env);
    } else {
        st.kerb_activity_env *= std::exp(-dt / 0.135f);
    }
    st.kerb_activity_env = surface_detail::flush_denormal(st.kerb_activity_env);

    // Track signed kerb side (+1 = right wheels on kerb, -1 = left wheels on kerb).
    const float side_input =
        (std::abs(asym_front_db) > 0.0f)
            ? math::clamp(asym_front_db / 1.5f, -1.0f, 1.0f)
            : math::clamp(asym_rear_db / 1.5f, -1.0f, 1.0f);
    if (std::abs(side_input) > 0.01f) {
        const float side_atk = 1.0f - std::exp(-dt / 0.030f);
        st.kerb_side_bias += side_atk * (side_input - st.kerb_side_bias);
    } else {
        st.kerb_side_bias *= std::exp(-dt / 0.180f);
    }
    st.kerb_side_bias = surface_detail::flush_denormal(st.kerb_side_bias);

    const float rumble_freq_hz = math::lerp(22.0f, 38.0f, spd_norm);
    st.rumble_phase += kTwoPi * rumble_freq_hz * dt;
    if (st.rumble_phase >= kTwoPi) {
        st.rumble_phase -= kTwoPi * std::floor(st.rumble_phase / kTwoPi);
    }

    float kerb_ripple = 0.0f;
    if (st.kerb_activity_env > 0.005f) {
        // Serrated apex curb harmonic ripple + mild directional climb tug.
        const float wave =
            0.78f * std::sin(st.rumble_phase) + 0.22f * std::sin(2.0f * st.rumble_phase);
        kerb_ripple =
            (0.22f * wave + 0.10f * st.kerb_side_bias) * st.kerb_activity_env * spd_gate;
    }

    // Subtle offroad gravel / deep-puddle texture ripple (strictly 0 on dry flat asphalt).
    float surface_ripple = 0.0f;
    const float off_tex = surface_detail::smoothstep(0.15f, 0.75f, offroad);
    const float puddle_tex = surface_detail::smoothstep(0.08f, 0.25f, water);
    if ((off_tex > 0.0f || puddle_tex > 0.0f) && spd_gate > 0.0f) {
        const float tex_amp = std::max(0.06f * off_tex, 0.04f * puddle_tex) * spd_gate;
        surface_ripple = tex_amp * std::sin(st.rumble_phase * 1.15f);
    }

    // 4. Symmetric front/rear & single-wheel impact hits -> low-end audio_kerb_thump.
    const float sym_front_db =
        surface_detail::deadband_signed(0.5f * (v_fl + v_fr), kSuspVelDeadband);
    const float sym_rear_db =
        surface_detail::deadband_signed(0.5f * (v_rl + v_rr), kSuspVelDeadband);
    const float sym_hit = std::max(std::abs(sym_front_db), std::abs(sym_rear_db));

    auto bump_weight = [](float db_v) noexcept -> float {
        // Upward wheel compression hits the tire/bumpstop harder than droop rebound.
        return (db_v >= 0.0f) ? db_v : (0.45f * std::abs(db_v));
    };
    const float wheel_hit = std::max(
        std::max(bump_weight(db_fl), bump_weight(db_fr)),
        std::max(bump_weight(db_rl), bump_weight(db_rr)));

    const float thump_impulse =
        math::clamp((0.65f * sym_hit + 0.50f * wheel_hit) / 2.5f, 0.0f, 1.0f) * spd_gate;

    st.kerb_thump_env *= std::exp(-dt / 0.065f);
    if (thump_impulse > st.kerb_thump_env) {
        st.kerb_thump_env = thump_impulse;
    }
    st.kerb_thump_env = surface_detail::flush_denormal(st.kerb_thump_env);

    // 5. Directional crash shock -> sharp decaying steering kick + audio_crash_thud.
    const float crash_mag = math::clamp(std::hypot(crash_lat, crash_fwd), 0.0f, 1.0f);
    float crash_kick = 0.0f;
    if (crash_mag > 0.02f) {
        if (std::abs(crash_lat) > 0.05f) {
            const float sign = (crash_lat >= 0.0f) ? 1.0f : -1.0f;
            crash_kick = sign * math::clamp(
                                    std::abs(crash_lat) + 0.30f * std::abs(crash_fwd), 0.0f, 1.0f);
        } else {
            // Pure frontal/rear hit: flip deterministic kick polarity on each new impact edge.
            if (crash_mag > st.prev_crash_mag + 0.12f) {
                st.crash_kick_sign = -st.crash_kick_sign;
            }
            crash_kick = st.crash_kick_sign * math::clamp(0.60f * std::abs(crash_fwd), 0.0f, 1.0f);
        }
    }
    st.prev_crash_mag = crash_mag;

    st.crash_ffb_env *= std::exp(-dt / 0.065f);
    if (std::abs(crash_kick) >= std::abs(st.crash_ffb_env)) {
        st.crash_ffb_env = crash_kick;
    }
    st.crash_ffb_env = surface_detail::flush_denormal(st.crash_ffb_env);

    st.crash_thud_env *= std::exp(-dt / 0.095f);
    if (crash_mag > st.crash_thud_env) {
        st.crash_thud_env = crash_mag;
    }
    st.crash_thud_env = surface_detail::flush_denormal(st.crash_thud_env);

    KerbCrashOutput out{};
    out.ffb_jolt_norm =
        math::clamp(st.ffb_bump_env + kerb_ripple + surface_ripple + st.crash_ffb_env, -1.0f, 1.0f);
    out.audio_kerb_thump = math::clamp(st.kerb_thump_env, 0.0f, 1.0f);
    out.audio_crash_thud = math::clamp(st.crash_thud_env, 0.0f, 1.0f);
    out.kerb_activity = math::clamp(st.kerb_activity_env, 0.0f, 1.0f);
    return out;
}

} // namespace gta6sim::sim
