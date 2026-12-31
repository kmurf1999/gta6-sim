#include "adapter/vise/vise_game_adapter.hpp"
#include "sim_core/tire_common.hpp"
#include "sim_core/tire_model.hpp"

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
#include <intrin.h>

// VISE C11 ABI & verified GTA VI 1.0.2.1 native SDK headers (third_party/vise/include/).
#include <vise.h>
#include <vise_builtins.hpp>
#include <vise_game.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <limits>

namespace gta6sim::adapter::vise {

namespace {

constexpr float kGravity = 9.80665f;
constexpr float kRadSToRpm = 60.0f / (2.0f * math::kPi);
constexpr std::uint64_t kModelCometS2Hash64 = 0xF061C09618DF81F2ULL; // "comet7" (Pfister Comet S2)
static_assert(::vise::game::model_hash64("comet7") == kModelCometS2Hash64,
              "comet7 MM3-64 model hash must match 1.0.2.1 catalog");

// Exact Win64 signatures for VISE ABI 1.6 register_hook detours (1.0.2.1 verified).
using SetLeftStickFn = void(__cdecl*)(std::uint8_t* io_pad, float x, float y);
using SpeedSteerCurveFn = float(__cdecl*)(float x0, float x1, float x2, float x3);
using SetSteerAnglesFn = std::uint64_t(__cdecl*)(void* comp32,
                                                 float steer_left_pos,
                                                 float arg2,
                                                 float assist_offset,
                                                 std::uint32_t mode,
                                                 std::uint64_t a6,
                                                 std::uint64_t a7,
                                                 std::uint64_t a8);
using BaseGearboxFn = std::uint64_t(__cdecl*)(void* gb,
                                              float throttle,
                                              float idle_rad,
                                              float top_rad,
                                              float revs_rad,
                                              std::uint64_t a6,
                                              std::uint64_t a7,
                                              std::uint64_t a8,
                                              std::uint64_t a9,
                                              std::uint64_t a10,
                                              std::uint64_t a11,
                                              std::uint64_t a12,
                                              std::uint64_t a13,
                                              std::uint64_t a14,
                                              std::uint64_t a15,
                                              std::uint64_t a16);
using PedGetVehicleFn = std::uintptr_t(__cdecl*)(std::uint32_t ped_ecs_id);
using SetComponentRotationFn = void(__cdecl*)(void* veh,
                                              std::int32_t bone_idx,
                                              std::uint32_t axis_mode,
                                              float angle_rad,
                                              std::uint64_t arg5,
                                              std::uint64_t arg6,
                                              std::uint64_t arg7);
using ApplyWheelTireForceFn = void(__cdecl*)(std::uint8_t* ctx,
                                             std::int32_t wheel_idx,
                                             const float* local_fxy_block64,
                                             const float* arg4,
                                             const float* patch_vel_vec4,
                                             const float* wheel_omega_ptr,
                                             float dt);

[[nodiscard]] inline std::uint64_t steady_now_us() noexcept {
    const auto now = std::chrono::steady_clock::now().time_since_epoch();
    return static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(now).count());
}

// Static, immortal hook state (safe if a game thread is still inside a detour during unload).
struct HookSharedState {
    SetLeftStickFn orig_set_left_stick = nullptr;
    SpeedSteerCurveFn orig_speed_steer_curve = nullptr;
    SetSteerAnglesFn orig_set_steer_angles = nullptr;
    BaseGearboxFn orig_base_gearbox = nullptr;
    SetComponentRotationFn orig_set_comp_rot = nullptr;
    ApplyWheelTireForceFn orig_apply_wheel_tire_force = nullptr;

    std::atomic<bool> ctrl_active{false};
    std::atomic<bool> drivetrain_active{false};
    std::atomic<bool> sequential_mode{true};
    std::atomic<bool> tire_replace_active{false};
    std::atomic<bool> shift_ign_cut{false};
    std::atomic<bool> shift_auto_blip{false};
    std::atomic<std::uintptr_t> drivetrain_sim_vtable{0U};
    std::atomic<std::uintptr_t> player_veh{0U};
    std::atomic<std::uintptr_t> player_comp32{0U};
    std::atomic<std::uintptr_t> player_cwheel0{0U};
    std::atomic<std::uintptr_t> player_gb{0U};
    std::atomic<std::uintptr_t> cabin_wheel_ret_addr{0U};
    std::atomic<std::uint64_t> last_cabin_hook_us{0ULL};
    std::atomic<std::uint64_t> last_tick_us{0ULL};

    std::atomic<LiveFfbSinkFn> live_ffb_sink{nullptr};
    std::atomic<void*> live_ffb_user{nullptr};
    std::atomic<std::uint32_t> live_ffb_in_flight{0U};

    math::Seqlock<TireHookParams> tire_params_seqlock{};
    // Sole writer: physics thread inside detour_apply_wheel_tire_force!
    math::Seqlock<LiveSubstepTireTelemetry> m3_tel_seqlock{};

    std::atomic<float> steer_norm{0.0f};      // + right, - left
    std::atomic<float> steer_lock_scale{1.0f};
    std::atomic<float> cabin_wheel_right_rad{0.0f}; // + right radians for 0x03D00CA0
    std::atomic<float> throttle_norm{0.0f};   // [0, 1]
    std::atomic<float> brake_norm{0.0f};      // [0, 1]
    std::atomic<float> handbrake_norm{0.0f};  // [0, 1]
    std::atomic<float> aux_handbrake_norm{0.0f}; // [0, 1] from wheel A button
    std::atomic<bool> pad_horn{false};        // L3 (bit 9, +0x6C)
    std::atomic<bool> pad_lights{false};      // D-Pad Right (bit 13, +0x7C)
    std::atomic<bool> pad_radio{false};       // D-Pad Left (bit 15, +0x84)
    std::atomic<bool> pad_cam_view{false};    // View/Select (bit 8, +0x68)
    std::atomic<bool> pad_radio_stick{false}; // Drive Right Stick (+0x40/+0x44) while holding Radio
    std::atomic<float> pad_radio_rx{0.0f};
    std::atomic<float> pad_radio_ry{0.0f};
    std::atomic<float> forward_speed_mps{0.0f};
    std::atomic<float> gear_idle_speed_mps{2.5f};
    std::atomic<float> sim_eff_ratio{0.0f};
    std::atomic<float> sim_max_rpm{0.0f};
    std::atomic<float> crash_impact_jolt{0.0f};
    std::atomic<std::int32_t> target_gear{1}; // -1=R, 0=N, 1..N=fwd
    std::atomic<float> clutch_engagement{1.0f};
    std::atomic<float> native_engine_rpm{0.0f};
    std::atomic<float> native_top_rpm{0.0f};
    std::atomic<float> native_effective_ratio{0.0f};
    std::atomic<float> synced_effective_ratio{0.0f};
    std::atomic<std::int32_t> native_engaged_gear{0}; // -1=R, 1..N=fwd, 0=unknown
    std::atomic<std::int32_t> native_fwd_gears{0};
    std::atomic<std::uint64_t> gb_hook_hits{0ULL};
};

HookSharedState g_hooks{};

void clear_and_drain_live_ffb_sink() noexcept {
    g_hooks.live_ffb_sink.store(nullptr, std::memory_order_seq_cst);
    std::uint32_t spins = 0U;
    while (g_hooks.live_ffb_in_flight.load(std::memory_order_acquire) != 0U) {
        if (++spins < 64U) {
            _mm_pause();
        } else {
            SwitchToThread();
        }
    }
    g_hooks.live_ffb_user.store(nullptr, std::memory_order_release);
}

void reset_hook_targets() noexcept {
    clear_and_drain_live_ffb_sink();
    g_hooks.ctrl_active.store(false, std::memory_order_release);
    g_hooks.drivetrain_active.store(false, std::memory_order_release);
    g_hooks.tire_replace_active.store(false, std::memory_order_release);
    g_hooks.shift_ign_cut.store(false, std::memory_order_relaxed);
    g_hooks.shift_auto_blip.store(false, std::memory_order_relaxed);
    g_hooks.drivetrain_sim_vtable.store(0U, std::memory_order_release);
    g_hooks.player_veh.store(0U, std::memory_order_release);
    g_hooks.player_comp32.store(0U, std::memory_order_release);
    g_hooks.player_cwheel0.store(0U, std::memory_order_release);
    g_hooks.player_gb.store(0U, std::memory_order_release);
    g_hooks.cabin_wheel_ret_addr.store(0U, std::memory_order_release);
    g_hooks.last_cabin_hook_us.store(0ULL, std::memory_order_relaxed);
    g_hooks.tire_params_seqlock.write(TireHookParams{});
    // NOTE: NEVER write g_hooks.m3_tel_seqlock here — physics thread is its sole writer!
    g_hooks.native_effective_ratio.store(0.0f, std::memory_order_relaxed);
    g_hooks.steer_norm.store(0.0f, std::memory_order_relaxed);
    g_hooks.cabin_wheel_right_rad.store(0.0f, std::memory_order_relaxed);
    g_hooks.throttle_norm.store(0.0f, std::memory_order_relaxed);
    g_hooks.brake_norm.store(0.0f, std::memory_order_relaxed);
    g_hooks.handbrake_norm.store(0.0f, std::memory_order_relaxed);
    g_hooks.aux_handbrake_norm.store(0.0f, std::memory_order_relaxed);
    g_hooks.pad_horn.store(false, std::memory_order_relaxed);
    g_hooks.pad_lights.store(false, std::memory_order_relaxed);
    g_hooks.pad_radio.store(false, std::memory_order_relaxed);
    g_hooks.pad_cam_view.store(false, std::memory_order_relaxed);
    g_hooks.pad_radio_stick.store(false, std::memory_order_relaxed);
    g_hooks.pad_radio_rx.store(0.0f, std::memory_order_relaxed);
    g_hooks.pad_radio_ry.store(0.0f, std::memory_order_relaxed);
    g_hooks.forward_speed_mps.store(0.0f, std::memory_order_relaxed);
    g_hooks.gear_idle_speed_mps.store(2.5f, std::memory_order_relaxed);
    g_hooks.sim_eff_ratio.store(0.0f, std::memory_order_relaxed);
    g_hooks.sim_max_rpm.store(0.0f, std::memory_order_relaxed);
    g_hooks.crash_impact_jolt.store(0.0f, std::memory_order_relaxed);
    g_hooks.target_gear.store(1, std::memory_order_relaxed);
    g_hooks.clutch_engagement.store(1.0f, std::memory_order_relaxed);
    g_hooks.native_engine_rpm.store(0.0f, std::memory_order_relaxed);
    g_hooks.native_top_rpm.store(0.0f, std::memory_order_relaxed);
    g_hooks.native_effective_ratio.store(0.0f, std::memory_order_relaxed);
    g_hooks.synced_effective_ratio.store(0.0f, std::memory_order_relaxed);
    g_hooks.native_engaged_gear.store(0, std::memory_order_relaxed);
    g_hooks.native_fwd_gears.store(0, std::memory_order_relaxed);
    g_hooks.gb_hook_hits.store(0ULL, std::memory_order_relaxed);
}

[[nodiscard]] inline bool ptr_looks_valid(std::uintptr_t p) noexcept {
    return p >= 0x10000ULL && p < 0x7FFFFFFFFFFFULL && (p & 3ULL) == 0ULL;
}

void __cdecl detour_set_left_stick(std::uint8_t* io_pad, float x, float y) {
    const SetLeftStickFn orig = g_hooks.orig_set_left_stick;
    if (orig != nullptr) {
        orig(io_pad, x, y);
    }
    if (io_pad == nullptr || !g_hooks.ctrl_active.load(std::memory_order_acquire)) {
        return;
    }
    const std::uint64_t last_tick = g_hooks.last_tick_us.load(std::memory_order_relaxed);
    if (last_tick == 0ULL || (steady_now_us() - last_tick) > 120000ULL) {
        // Script tick is paused (Pause Menu / Map open) -> pass wheel/D-Pad/A/B straight through.
        return;
    }

    const float steer = math::clamp(g_hooks.steer_norm.load(std::memory_order_relaxed), -1.0f, 1.0f);
    // Overwrite steer/LT/RT directly while driving with G923 so runner SDL3 inverted resting
    // pedal axes (65535 -> 1.0) can never stick the accelerator on.
    *reinterpret_cast<float*>(io_pad + kOffsetIoPadLeftX) = steer;

    const float gas = math::clamp(g_hooks.throttle_norm.load(std::memory_order_relaxed), 0.0f, 1.0f);
    const float brk = math::clamp(g_hooks.brake_norm.load(std::memory_order_relaxed), 0.0f, 1.0f);
    float hb = std::max(
        math::clamp(g_hooks.handbrake_norm.load(std::memory_order_relaxed), 0.0f, 1.0f),
        math::clamp(g_hooks.aux_handbrake_norm.load(std::memory_order_relaxed), 0.0f, 1.0f));

    const bool seq = g_hooks.sequential_mode.load(std::memory_order_relaxed);
    const std::int32_t gear = g_hooks.target_gear.load(std::memory_order_relaxed);
    const float v_fwd = g_hooks.forward_speed_mps.load(std::memory_order_relaxed);
    const float gear_idle_v = g_hooks.gear_idle_speed_mps.load(std::memory_order_relaxed);

    // Realistic high-gear lugging / anti-7th-gear-launch guard in sequential mode.
    float gas_eff = gas;
    if (seq && gear >= 2 && gear_idle_v > 1.0f) {
        const float lug_ratio = std::max(v_fwd, 0.0f) / gear_idle_v;
        if (gear >= 3 && lug_ratio < 0.45f) {
            // Way below idle RPM for 3rd..7th gear: refuse dead-stop launch.
            gas_eff = 0.0f;
        } else if (gear == 2 && lug_ratio < 0.55f) {
            gas_eff = gas * (0.18f + 0.82f * (lug_ratio / 0.55f));
        } else if (gear >= 3 && lug_ratio < 0.85f) {
            const float t = math::clamp((lug_ratio - 0.45f) / 0.40f, 0.0f, 1.0f);
            gas_eff = gas * (0.12f + 0.88f * t);
        }
    }

    const bool mode3_on = g_hooks.tire_replace_active.load(std::memory_order_relaxed);
    const bool shift_cut = g_hooks.shift_ign_cut.load(std::memory_order_relaxed);
    const bool shift_blip = g_hooks.shift_auto_blip.load(std::memory_order_relaxed);

    float rt_out = gas_eff;
    if (gear >= 1 && shift_cut) {
        // Cut native throttle during upshift ignition-cut so native engine never flares between gears.
        rt_out = 0.0f;
    } else if (gear >= 1 && shift_blip) {
        rt_out = std::max(rt_out, 0.55f);
    }
    float lt_out = brk;
    if (gear == -1) {
        // Reverse gear (both SEQ and AUTO): accelerator drives backwards via LT; brake stops cleanly.
        lt_out = gas;
        if (brk > 0.08f) {
            if (v_fwd < -0.4f) {
                rt_out = brk;
            } else {
                rt_out = 0.0f;
                hb = std::max(hb, brk);
            }
        } else {
            rt_out = 0.0f;
        }
    } else if (mode3_on && gear >= 0) {
        // Mode 3 closed-loop physics already handles 100% of forward braking & standstill hold on
        // all 4 wheels; suppress native LT/RB on brake so GTA VI never triggers drive-by aim /
        // flip-off / binoculars when pressing the G923 brake pedal.
        lt_out = 0.0f;
    } else if (gear >= 0 && brk > 0.08f && v_fwd < 0.35f) {
        // Mode 1/2 stopped in forward gear or Neutral: hold with brakes instead of LT auto-reverse.
        lt_out = 0.0f;
        hb = std::max(hb, brk);
    }

    auto* lt_ptr = reinterpret_cast<float*>(io_pad + kOffsetIoPadLeftTrigger);
    auto* rt_ptr = reinterpret_cast<float*>(io_pad + kOffsetIoPadRightTrigger);
    *lt_ptr = lt_out;
    *rt_ptr = rt_out;

    auto* btns = reinterpret_cast<std::uint32_t*>(io_pad + kOffsetIoPadButtons);
    if (lt_out > 0.05f) {
        *btns |= (1U << 0);
    } else {
        *btns &= ~(1U << 0);
    }
    if (rt_out > 0.05f) {
        *btns |= (1U << 1);
    } else {
        *btns &= ~(1U << 1);
    }
    // Suppress LB (bit 2, +0x50: drive-by aim / flip-off), B/Circle (bit 5, +0x5C: cinematic cam
    // so B can control Radio cleanly), A/Cross (bit 6, +0x60: duck so A can control Handbrake),
    // and Square/X (bit 7, +0x64: cycle drive-by weapon onto binoculars/guns).
    *btns &= ~((1U << 2) | (1U << 5) | (1U << 6) | (1U << 7));
    *reinterpret_cast<float*>(io_pad + kOffsetIoPadLbAnalog) = 0.0f;
    *reinterpret_cast<float*>(io_pad + 0x5CU) = 0.0f;
    *reinterpret_cast<float*>(io_pad + 0x60U) = 0.0f;
    *reinterpret_cast<float*>(io_pad + 0x64U) = 0.0f;

    // Overwrite RB (handbrake) cleanly so Right Paddle upshifts (RB on G923 Xbox) never yank
    // the handbrake while shifting.
    auto* rb_ptr = reinterpret_cast<float*>(io_pad + kOffsetIoPadRbAnalog);
    if (hb > 0.06f) {
        if (hb > 0.10f) {
            *btns |= (1U << 3); // RB handbrake
        } else {
            *btns &= ~(1U << 3);
        }
        *rb_ptr = hb;
    } else {
        *btns &= ~(1U << 3);
        *rb_ptr = 0.0f;
    }

    // G923 wheel auxiliary in-car controls (0 ns direct io_pad injection, zero native hitches).
    // Note: View (bit 8, +0x68) and Menu/Start (bit 11, +0x74) are left untouched so native GTA VI
    // Pause/Map and Camera View work directly from the wheel's Two Squares & Hamburger buttons!
    if (g_hooks.pad_cam_view.load(std::memory_order_relaxed)) {
        *btns |= (1U << 8); // View / Select (cycle camera)
        *reinterpret_cast<float*>(io_pad + 0x68U) = 1.0f;
    }

    // Overwrite L3 (bit 9, +0x6C = Horn) strictly from Dial Center Enter so LSB toggles Left
    // Blinker cleanly without also honking; clear R3 (bit 10, +0x70 = Look Behind) while driving
    // so RSB toggles Right Blinker cleanly (FPV Look Behind uses D-Pad Down).
    if (g_hooks.pad_horn.load(std::memory_order_relaxed)) {
        *btns |= (1U << 9);
        *reinterpret_cast<float*>(io_pad + 0x6CU) = 1.0f;
    } else {
        *btns &= ~(1U << 9);
        *reinterpret_cast<float*>(io_pad + 0x6CU) = 0.0f;
    }
    *btns &= ~(1U << 10);
    *reinterpret_cast<float*>(io_pad + 0x70U) = 0.0f;

    // Overwrite D-Pad (bits 12..15, +0x78..+0x84) while driving so D-Pad Up (Headlights) never
    // pulls up the phone, D-Pad Left/Right/Down (FPV glance & Radio Wheel aim) never trigger
    // native phone/minimap/radio accidents, and our explicit pulses drive Headlights & Radio cleanly.
    *btns &= ~((1U << 12) | (1U << 13) | (1U << 14) | (1U << 15));
    *reinterpret_cast<float*>(io_pad + 0x78U) = 0.0f;
    *reinterpret_cast<float*>(io_pad + 0x7CU) = 0.0f;
    *reinterpret_cast<float*>(io_pad + 0x80U) = 0.0f;
    *reinterpret_cast<float*>(io_pad + 0x84U) = 0.0f;

    if (g_hooks.pad_lights.load(std::memory_order_relaxed)) {
        *btns |= (1U << 13); // D-Pad Right (headlights / high beams)
        *reinterpret_cast<float*>(io_pad + 0x7CU) = 1.0f;
    }
    if (g_hooks.pad_radio.load(std::memory_order_relaxed)) {
        *btns |= (1U << 15); // D-Pad Left (next radio station / hold for radio wheel)
        *reinterpret_cast<float*>(io_pad + 0x84U) = 1.0f;
    }
    if (g_hooks.pad_radio_stick.load(std::memory_order_relaxed)) {
        const float rx =
            math::clamp(g_hooks.pad_radio_rx.load(std::memory_order_relaxed), -1.0f, 1.0f);
        const float ry =
            math::clamp(g_hooks.pad_radio_ry.load(std::memory_order_relaxed), -1.0f, 1.0f);
        // ioPad::Update calls SetRightStick(io_pad, [io_pad+0x4A0], [io_pad+0x4A4]) immediately
        // after SetLeftStick returns, so write BOTH the raw inputs (+0x4A0/+0x4A4) and the
        // post-deadzone fields (+0x40/+0x44) so SetRightStick preserves our Radio Wheel aim!
        *reinterpret_cast<float*>(io_pad + kOffsetIoPadRawRightX) = rx;
        *reinterpret_cast<float*>(io_pad + kOffsetIoPadRawRightY) = ry;
        *reinterpret_cast<float*>(io_pad + kOffsetIoPadRightX) = rx;
        *reinterpret_cast<float*>(io_pad + kOffsetIoPadRightY) = ry;
    }
}

float __cdecl detour_speed_steer_curve(float x0, float x1, float x2, float x3) {
    const SpeedSteerCurveFn orig = g_hooks.orig_speed_steer_curve;
    const float out = (orig != nullptr) ? orig(x0, x1, x2, x3) : x0;
    if (g_hooks.ctrl_active.load(std::memory_order_acquire) && std::isfinite(x0)) {
        const float steer = g_hooks.steer_norm.load(std::memory_order_relaxed);
        if (std::abs(steer) > 0.01f && std::abs(x0) > 0.01f) {
            return x0;
        }
    }
    return out;
}

std::uint64_t __cdecl detour_set_steer_angles(void* comp32,
                                              float steer_left_pos,
                                              float arg2,
                                              float assist_offset,
                                              std::uint32_t mode,
                                              std::uint64_t a6,
                                              std::uint64_t a7,
                                              std::uint64_t a8) {
    if (g_hooks.ctrl_active.load(std::memory_order_acquire)) {
        const std::uintptr_t player_comp = g_hooks.player_comp32.load(std::memory_order_acquire);
        if (player_comp != 0U && reinterpret_cast<std::uintptr_t>(comp32) == player_comp &&
            (mode == 1U || mode == 2U)) {
            const float steer_r = g_hooks.steer_norm.load(std::memory_order_relaxed);
            if (std::isfinite(steer_r)) {
                // Speed-progressive steering rack: full ±45 deg parking/city lock below 10 m/s
                // (~22 mph), smoothly tightening to ~0.56x (~±25 deg / ~11:1 GT/sports rack) above
                // 32 m/s (~72 mph) so high-speed driving requires real wheel angle instead of twitchy flicks.
                const float spd_fwd =
                    std::abs(g_hooks.forward_speed_mps.load(std::memory_order_relaxed));
                const float t_rack = math::clamp((spd_fwd - 10.0f) / 22.0f, 0.0f, 1.0f);
                const float rack_smooth = t_rack * t_rack * (3.0f - 2.0f * t_rack);
                const float rack_scale = math::lerp(1.0f, 0.56f, rack_smooth);
                // SetSteerAngles convention is positive-left; wheel input is positive-right.
                steer_left_pos = math::clamp(-steer_r * rack_scale, -1.0f, 1.0f);
                assist_offset = 0.0f;
            }
        }
    }
    const SetSteerAnglesFn orig = g_hooks.orig_set_steer_angles;
    return (orig != nullptr)
               ? orig(comp32, steer_left_pos, arg2, assist_offset, mode, a6, a7, a8)
               : 0ULL;
}

std::uint64_t __cdecl detour_base_gearbox(void* gb,
                                          float throttle,
                                          float idle_rad,
                                          float top_rad,
                                          float revs_rad,
                                          std::uint64_t a6,
                                          std::uint64_t a7,
                                          std::uint64_t a8,
                                          std::uint64_t a9,
                                          std::uint64_t a10,
                                          std::uint64_t a11,
                                          std::uint64_t a12,
                                          std::uint64_t a13,
                                          std::uint64_t a14,
                                          std::uint64_t a15,
                                          std::uint64_t a16) {
    const BaseGearboxFn orig = g_hooks.orig_base_gearbox;
    if (orig == nullptr) {
        return 0ULL;
    }

    const std::uintptr_t gb_addr = reinterpret_cast<std::uintptr_t>(gb);
    const std::uintptr_t player_gb = g_hooks.player_gb.load(std::memory_order_acquire);
    const bool is_player = (player_gb != 0U && gb_addr == player_gb);

    if (!is_player || !g_hooks.drivetrain_active.load(std::memory_order_acquire)) {
        return orig(gb, throttle, idle_rad, top_rad, revs_rad, a6, a7, a8, a9, a10, a11, a12, a13,
                    a14, a15, a16);
    }

    if (std::isfinite(revs_rad) && revs_rad >= 0.0f) {
        g_hooks.native_engine_rpm.store(revs_rad * kRadSToRpm, std::memory_order_relaxed);
    }
    if (std::isfinite(top_rad) && top_rad > 10.0f) {
        g_hooks.native_top_rpm.store(top_rad * kRadSToRpm, std::memory_order_relaxed);
    }

    auto* p = static_cast<std::uint8_t*>(gb);
    const std::int32_t gears = *reinterpret_cast<const std::int32_t*>(p + kOffsetGbGears);
    const std::int32_t first_raw = *reinterpret_cast<const std::int32_t*>(p + kOffsetGbFirst);
    const std::int32_t rev_raw = *reinterpret_cast<const std::int32_t*>(p + kOffsetGbReverse);
    if (gears < 2 || gears > 16 || first_raw < 0 || first_raw >= gears) {
        return orig(gb, throttle, idle_rad, top_rad, revs_rad, a6, a7, a8, a9, a10, a11, a12, a13,
                    a14, a15, a16);
    }

    const std::int32_t first_fwd = std::max<std::int32_t>(first_raw, 1);
    const std::int32_t rev_idx = std::clamp<std::int32_t>(rev_raw, 0, gears - 1);
    const std::int32_t top_gear = std::max<std::int32_t>(gears - 1, first_fwd);
    g_hooks.native_fwd_gears.store(top_gear - first_fwd + 1, std::memory_order_relaxed);

    const float eff_now = *reinterpret_cast<const float*>(p + kOffsetGbEffectiveRatio);
    if (std::isfinite(eff_now)) {
        g_hooks.native_effective_ratio.store(eff_now, std::memory_order_relaxed);
    }

    const std::int32_t engaged_now = *reinterpret_cast<const std::int32_t*>(p + kOffsetGbEngaged);
    const std::int32_t logical_engaged =
        (engaged_now == rev_idx) ? -1 : std::max<std::int32_t>(1, engaged_now - first_fwd + 1);
    g_hooks.native_engaged_gear.store(logical_engaged, std::memory_order_relaxed);

    const bool seq = g_hooks.sequential_mode.load(std::memory_order_relaxed);
    const std::int32_t cmd_gear = g_hooks.target_gear.load(std::memory_order_relaxed);
    const float clutch_eng = g_hooks.clutch_engagement.load(std::memory_order_relaxed);
    const bool shift_cut = g_hooks.shift_ign_cut.load(std::memory_order_relaxed);
    const bool shift_blip = g_hooks.shift_auto_blip.load(std::memory_order_relaxed);
    const float gas = math::clamp(g_hooks.throttle_norm.load(std::memory_order_relaxed), 0.0f, 1.0f);
    const float v_fwd = g_hooks.forward_speed_mps.load(std::memory_order_relaxed);
    const float gear_idle_v = g_hooks.gear_idle_speed_mps.load(std::memory_order_relaxed);
    const bool high_gear_stall_bog =
        seq && (cmd_gear >= 3 && gear_idle_v > 1.0f && (std::max(v_fwd, 0.0f) / gear_idle_v) < 0.45f);

    auto* engaged_ptr = reinterpret_cast<std::int32_t*>(p + kOffsetGbEngaged);
    auto* wanted_ptr = reinterpret_cast<std::int32_t*>(p + kOffsetGbWanted);
    auto* lowest_ptr = reinterpret_cast<std::int32_t*>(p + kOffsetGbLowest);
    auto* highest_ptr = reinterpret_cast<std::int32_t*>(p + kOffsetGbHighest);
    const std::int32_t saved_lo = *lowest_ptr;
    const std::int32_t saved_hi = *highest_ptr;

    std::int32_t held_native = first_fwd;
    if (cmd_gear < 0) {
        held_native = rev_idx;
        // BaseGearbox (0x05199C60) treats throttle >= 0.0f as a forward request and flips
        // wanted_gear -> first_fwd, zeroing effective_ratio when engaged != wanted sign.
        // Force strictly negative throttle so Reverse stays locked with full drive ratio.
        throttle = -std::max(gas, 1e-4f);
        *wanted_ptr = rev_idx;
    } else if (cmd_gear >= 1) {
        held_native = std::clamp<std::int32_t>(first_fwd + cmd_gear - 1, first_fwd, top_gear);
        if (throttle < 0.0f) {
            throttle = 0.0f;
        }
        if (shift_cut) {
            throttle = 0.0f;
        } else if (shift_blip) {
            throttle = std::max(throttle, 0.55f);
        }
    } else {
        // Neutral: keep forward band (never Reverse) and zero clutch coupling so engine revs freely.
        held_native = first_fwd;
        if (throttle < 0.0f) {
            throttle = 0.0f;
        }
    }

    *lowest_ptr = held_native;
    *highest_ptr = held_native;
    if (cmd_gear == 0 || clutch_eng < 0.30f) {
        *reinterpret_cast<float*>(p + kOffsetGbClutchMul) = 0.0f;
    } else if (high_gear_stall_bog) {
        // Prevent GTA VI's arcade torque converter from slipping away from a dead stop in 3rd..7th.
        throttle = std::min(throttle, 0.03f);
        *reinterpret_cast<float*>(p + kOffsetGbClutchMul) = 0.02f;
    }

    const std::uint64_t ret = orig(gb, throttle, idle_rad, top_rad, revs_rad, a6, a7, a8, a9, a10,
                                   a11, a12, a13, a14, a15, a16);

    if (cmd_gear < 0) {
        // Prevent BaseGearbox's |throttle| < 0.1 low-speed forward fallback (0x0519ADCD) from
        // oscillating engaged/wanted between R and 1 or zeroing effective_ratio (+0x84).
        *wanted_ptr = rev_idx;
        *engaged_ptr = rev_idx;
        const auto* ratios = *reinterpret_cast<const float* const*>(p + kOffsetGbRatioTable);
        if (ptr_looks_valid(reinterpret_cast<std::uintptr_t>(ratios)) && clutch_eng >= 0.30f) {
            const float final_drive = *reinterpret_cast<const float*>(p + kOffsetGbFinalDrive);
            const float rev_eff = ratios[rev_idx] * final_drive;
            if (std::isfinite(rev_eff)) {
                *reinterpret_cast<float*>(p + kOffsetGbEffectiveRatio) = rev_eff;
            }
        }
        if (clutch_eng < 0.30f) {
            *reinterpret_cast<float*>(p + kOffsetGbClutchMul) = 0.0f;
        }
    } else if (cmd_gear == 0) {
        *reinterpret_cast<float*>(p + kOffsetGbClutchMul) = 0.0f;
        *reinterpret_cast<float*>(p + kOffsetGbEffectiveRatio) = 0.0f;
    } else {
        // Always snap engaged/wanted gear & synced effective_ratio on forward gears (even during
        // brief upshift clutch_eng < 0.30 transitions!) so 3D dash gear & tach never lag or jump.
        *wanted_ptr = held_native;
        *engaged_ptr = held_native;
        if (clutch_eng < 0.30f) {
            *reinterpret_cast<float*>(p + kOffsetGbClutchMul) = 0.0f;
        }
        if (!high_gear_stall_bog) {
            const float sim_eff = g_hooks.sim_eff_ratio.load(std::memory_order_relaxed);
            const float sim_max = g_hooks.sim_max_rpm.load(std::memory_order_relaxed);
            if (std::isfinite(sim_eff) && sim_eff > 0.1f && std::isfinite(sim_max) &&
                sim_max > 1000.0f && std::isfinite(top_rad) && top_rad > 10.0f) {
                const float native_top = top_rad * kRadSToRpm;
                const float synced_eff =
                    math::clamp(sim_eff * (native_top / sim_max), 0.5f, 35.0f);
                *reinterpret_cast<float*>(p + kOffsetGbEffectiveRatio) = synced_eff;
                g_hooks.synced_effective_ratio.store(synced_eff, std::memory_order_relaxed);
            }
        }
    }

    const std::int32_t post_engaged = *engaged_ptr;
    const std::int32_t post_logical =
        (cmd_gear == 0)
            ? 0
            : ((post_engaged == rev_idx) ? -1
                                         : std::max<std::int32_t>(1, post_engaged - first_fwd + 1));
    g_hooks.native_engaged_gear.store(post_logical, std::memory_order_relaxed);
    g_hooks.gb_hook_hits.fetch_add(1ULL, std::memory_order_relaxed);
    *lowest_ptr = saved_lo;
    *highest_ptr = saved_hi;
    return ret;
}

void __cdecl detour_set_component_rotation(void* veh,
                                           std::int32_t bone_idx,
                                           std::uint32_t axis_mode,
                                           float angle_rad,
                                           std::uint64_t arg5,
                                           std::uint64_t arg6,
                                           std::uint64_t arg7) {
    const std::uintptr_t expected_ret = g_hooks.cabin_wheel_ret_addr.load(std::memory_order_acquire);
    if (expected_ret != 0U &&
        reinterpret_cast<std::uintptr_t>(_ReturnAddress()) == expected_ret) {
        const std::uintptr_t pv = g_hooks.player_veh.load(std::memory_order_acquire);
        if (pv != 0U && reinterpret_cast<std::uintptr_t>(veh) == pv) {
            g_hooks.last_cabin_hook_us.store(steady_now_us(), std::memory_order_relaxed);
            if (g_hooks.ctrl_active.load(std::memory_order_acquire)) {
                const float target_rad =
                    g_hooks.cabin_wheel_right_rad.load(std::memory_order_relaxed);
                if (std::isfinite(target_rad)) {
                    constexpr float kMaxCabinRad = 7.8539816f; // 450 deg
                    angle_rad = math::clamp(target_rad, -kMaxCabinRad, kMaxCabinRad);
                }
            }
        }
    }
    const SetComponentRotationFn orig = g_hooks.orig_set_comp_rot;
    if (orig != nullptr) {
        orig(veh, bone_idx, axis_mode, angle_rad, arg5, arg6, arg7);
    }
}

// Physics-thread-only closed-loop wheel-spin, ABS, relaxation-length, params cache, and static-mass states.
std::array<sim::TireState, 4> g_m3_tire_states{};
std::array<float, 4> g_m3_wheel_omega{};
std::array<bool, 4> g_m3_wheel_omega_init{};
std::array<float, 4> g_m3_abs_mod{1.0f, 1.0f, 1.0f, 1.0f};
float g_m3_abs_pulse_phase = 0.0f;
float g_m3_shift_tq_scale = 1.0f;
float g_m3_static_fz_front = 0.0f;
float g_m3_static_fz_rear = 0.0f;
float g_m3_long_g_ema = 0.0f;
std::uintptr_t g_m3_last_cwheel0 = 0U;
TireHookParams g_m3_cached_params{};
bool g_m3_has_cached_params = false;
LiveSubstepTireTelemetry g_m3_tel_scratch{};
const sim::BrushTireModel g_m3_brush_model{};
const sim::PacejkaTireModel g_m3_pacejka_model{};

[[nodiscard]] inline bool vec3_all_finite(const math::Vec3& v) noexcept {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

void publish_m3_live_ffb(float v_long, float v_lat, float dt) noexcept {
    struct InFlightGuard {
        std::atomic<std::uint32_t>& counter;
        explicit InFlightGuard(std::atomic<std::uint32_t>& c) noexcept : counter(c) {
            counter.fetch_add(1U, std::memory_order_seq_cst);
        }
        ~InFlightGuard() {
            counter.fetch_sub(1U, std::memory_order_release);
        }
        InFlightGuard(const InFlightGuard&) = delete;
        InFlightGuard& operator=(const InFlightGuard&) = delete;
    };

    const InFlightGuard guard(g_hooks.live_ffb_in_flight);
    const LiveFfbSinkFn sink = g_hooks.live_ffb_sink.load(std::memory_order_acquire);
    if (sink == nullptr) {
        return;
    }
    void* const user = g_hooks.live_ffb_user.load(std::memory_order_acquire);

    const float speed_mps =
        g_m3_tel_scratch.has_sim_kinematics
            ? g_m3_tel_scratch.vel_world.length()
            : std::hypot(std::isfinite(v_long) ? v_long : 0.0f,
                         std::isfinite(v_lat) ? v_lat : 0.0f);

    // Tactile 14 Hz symmetric steering-rim pulse while front racing-ABS is actively modulating.
    float abs_pulse = 0.0f;
    const bool front_abs = (g_m3_abs_mod[0] < 0.96f || g_m3_abs_mod[1] < 0.96f);
    if (front_abs && speed_mps > 4.0f) {
        const float safe_dt = (std::isfinite(dt) && dt > 1e-5f && dt < 0.05f) ? dt : 0.01f;
        g_m3_abs_pulse_phase += 14.0f * 2.0f * math::kPi * safe_dt;
        if (g_m3_abs_pulse_phase > 2.0f * math::kPi) {
            g_m3_abs_pulse_phase -= 2.0f * math::kPi;
        }
        const float min_mod = std::min(g_m3_abs_mod[0], g_m3_abs_mod[1]);
        const float depth = math::clamp((0.96f - min_mod) / 0.35f, 0.45f, 1.0f);
        abs_pulse = 0.34f * depth * std::sin(g_m3_abs_pulse_phase);
    } else {
        g_m3_abs_pulse_phase = 0.0f;
    }

    // Unified kerb tug + 22-38 Hz curb rumble + directional crash shock + 14 Hz ABS pulse.
    const float kerb_crash_jolt = g_hooks.crash_impact_jolt.load(std::memory_order_relaxed);
    const float base_jolt = std::isfinite(kerb_crash_jolt) ? kerb_crash_jolt : 0.0f;
    const float total_jolt = math::clamp(base_jolt + abs_pulse, -1.0f, 1.0f);

    sink(user,
         g_m3_tel_scratch.mz_sat_nm[0],
         g_m3_tel_scratch.mz_sat_nm[1],
         total_jolt,
         speed_mps,
         true);
}

[[nodiscard]] math::Quat basis_to_quat(const math::Vec3& r,
                                       const math::Vec3& f,
                                       const math::Vec3& u) noexcept {
    // Columns of 3x3 rotation matrix R = [r, f, u] (local +X=right, +Y=forward, +Z=up -> world).
    const float m00 = r.x, m01 = f.x, m02 = u.x;
    const float m10 = r.y, m11 = f.y, m12 = u.y;
    const float m20 = r.z, m21 = f.z, m22 = u.z;
    const float trace = m00 + m11 + m22;
    math::Quat q{};
    if (trace > 0.0f) {
        const float s = std::sqrt(trace + 1.0f) * 2.0f;
        q.w = 0.25f * s;
        q.x = (m21 - m12) / s;
        q.y = (m02 - m20) / s;
        q.z = (m10 - m01) / s;
    } else if (m00 > m11 && m00 > m22) {
        const float s = std::sqrt(std::max(1.0f + m00 - m11 - m22, 1e-6f)) * 2.0f;
        q.w = (m21 - m12) / s;
        q.x = 0.25f * s;
        q.y = (m01 + m10) / s;
        q.z = (m02 + m20) / s;
    } else if (m11 > m22) {
        const float s = std::sqrt(std::max(1.0f + m11 - m00 - m22, 1e-6f)) * 2.0f;
        q.w = (m02 - m20) / s;
        q.x = (m01 + m10) / s;
        q.y = 0.25f * s;
        q.z = (m12 + m21) / s;
    } else {
        const float s = std::sqrt(std::max(1.0f + m22 - m00 - m11, 1e-6f)) * 2.0f;
        q.w = (m10 - m01) / s;
        q.x = (m02 + m20) / s;
        q.y = (m12 + m21) / s;
        q.z = 0.25f * s;
    }
    return q.normalized();
}

void __cdecl detour_apply_wheel_tire_force(std::uint8_t* ctx,
                                           std::int32_t wheel_idx,
                                           const float* local_fxy_block64,
                                           const float* arg4,
                                           const float* patch_vel_vec4,
                                           const float* wheel_omega_ptr,
                                           float dt) {
    const ApplyWheelTireForceFn orig = g_hooks.orig_apply_wheel_tire_force;
    if (orig == nullptr) {
        return;
    }

    if (ctx == nullptr || local_fxy_block64 == nullptr || patch_vel_vec4 == nullptr ||
        wheel_omega_ptr == nullptr || wheel_idx < 0 || wheel_idx >= 4) {
        orig(ctx, wheel_idx, local_fxy_block64, arg4, patch_vel_vec4, wheel_omega_ptr, dt);
        return;
    }

    // Match player vehicle via CWheel[0] pointer (immune to RAGE DrivetrainSim double-buffering!).
    const std::uintptr_t target_cw0 = g_hooks.player_cwheel0.load(std::memory_order_acquire);
    if (target_cw0 == 0U) {
        orig(ctx, wheel_idx, local_fxy_block64, arg4, patch_vel_vec4, wheel_omega_ptr, dt);
        return;
    }

    const std::uintptr_t sim_cfg =
        *reinterpret_cast<const std::uintptr_t*>(ctx + kOffsetSimCtxCfg);
    const std::uintptr_t sim_state =
        *reinterpret_cast<const std::uintptr_t*>(ctx + kOffsetSimCtxState);
    if (!ptr_looks_valid(sim_cfg) || !ptr_looks_valid(sim_state)) {
        orig(ctx, wheel_idx, local_fxy_block64, arg4, patch_vel_vec4, wheel_omega_ptr, dt);
        return;
    }

    // Gate Mode 3 strictly on 4-wheeled vehicles (never corrupt bikes / 6x6 / trailers).
    const std::int32_t sim_num_wheels =
        *reinterpret_cast<const std::int32_t*>(sim_cfg + kOffsetSimCfgNumWheels);
    if (sim_num_wheels != 4) {
        orig(ctx, wheel_idx, local_fxy_block64, arg4, patch_vel_vec4, wheel_omega_ptr, dt);
        return;
    }

    const std::uintptr_t cw0 =
        *reinterpret_cast<const std::uintptr_t*>(sim_cfg + kOffsetSimCfgCWheelArray);
    if (cw0 != target_cw0) {
        orig(ctx, wheel_idx, local_fxy_block64, arg4, patch_vel_vec4, wheel_omega_ptr, dt);
        return;
    }

    const std::size_t wi = static_cast<std::size_t>(wheel_idx);
    const std::uintptr_t wheel_dyn = *reinterpret_cast<const std::uintptr_t*>(
        sim_state + kOffsetSimStateWheelDyn + wi * sizeof(std::uintptr_t));
    const std::uintptr_t cwheel = *reinterpret_cast<const std::uintptr_t*>(
        sim_cfg + kOffsetSimCfgCWheelArray + wi * sizeof(std::uintptr_t));
    if (!ptr_looks_valid(wheel_dyn) || !ptr_looks_valid(cwheel)) {
        orig(ctx, wheel_idx, local_fxy_block64, arg4, patch_vel_vec4, wheel_omega_ptr, dt);
        return;
    }

    if (g_m3_last_cwheel0 != cw0) {
        g_m3_last_cwheel0 = cw0;
        g_m3_tire_states.fill(sim::TireState{});
        g_m3_wheel_omega.fill(0.0f);
        g_m3_wheel_omega_init.fill(false);
        g_m3_abs_mod.fill(1.0f);
        g_m3_abs_pulse_phase = 0.0f;
        g_m3_static_fz_front = 0.0f;
        g_m3_static_fz_rear = 0.0f;
        g_m3_long_g_ema = 0.0f;
        g_m3_tel_scratch = LiveSubstepTireTelemetry{};
    }

    // Capture exact live SimState rigid-body kinematics (+0x200..+0x250) on wheel 0
    // (before airborne check so jumps stay smooth and never stall telemetry).
    if (wi == 0U) {
        const auto* sv = reinterpret_cast<const float*>(sim_state + 0x200U);
        const math::Vec3 vw{sv[0], sv[1], sv[2]};
        const math::Vec3 ow{sv[4], sv[5], sv[6]};
        const math::Vec3 rw{sv[8], sv[9], sv[10]};
        const math::Vec3 fw{sv[12], sv[13], sv[14]};
        const math::Vec3 uw{sv[16], sv[17], sv[18]};
        const math::Vec3 pw{sv[20], sv[21], sv[22]};
        const float rw_sq = rw.length_sq();
        const float fw_sq = fw.length_sq();
        const float uw_sq = uw.length_sq();
        if (vec3_all_finite(vw) && vec3_all_finite(ow) && vec3_all_finite(rw) &&
            vec3_all_finite(fw) && vec3_all_finite(uw) && vec3_all_finite(pw) &&
            rw_sq > 0.5f && rw_sq < 1.5f &&
            fw_sq > 0.5f && fw_sq < 1.5f &&
            uw_sq > 0.5f && uw_sq < 1.5f) {
            g_m3_tel_scratch.vel_world = vw;
            g_m3_tel_scratch.omega_world = ow;
            g_m3_tel_scratch.right_world = rw;
            g_m3_tel_scratch.forward_world = fw;
            g_m3_tel_scratch.up_world = uw;
            g_m3_tel_scratch.pos_world = pw;
            g_m3_tel_scratch.has_sim_kinematics = true;
        }
    }

    // Cache TireHookParams on the physics thread so Seqlock contention never causes 1-substep dropouts.
    TireHookParams tmp_params{};
    if (g_hooks.tire_params_seqlock.try_read(tmp_params)) {
        g_m3_cached_params = tmp_params;
        g_m3_has_cached_params = true;
    }
    const bool has_params = g_m3_has_cached_params;
    const TireHookParams& params = g_m3_cached_params;
    const bool mode3_on =
        has_params && params.enabled && g_hooks.tire_replace_active.load(std::memory_order_acquire);
    const bool want_m3_ffb = mode3_on && g_hooks.ctrl_active.load(std::memory_order_acquire);

    const float fz_n = *reinterpret_cast<const float*>(wheel_dyn + kOffsetWheelDynNormalLoad);
    const float radius_m = *reinterpret_cast<const float*>(cwheel + kOffsetCWheelRadius);
    const float sim_cfg_scale = *reinterpret_cast<const float*>(sim_cfg + kOffsetSimCfgForceScale);
    const float v_lat = patch_vel_vec4[0];
    const float v_long = patch_vel_vec4[1];
    const float nat_omega = *wheel_omega_ptr;
    const float nat_fy = local_fxy_block64[0];
    const float nat_fx = local_fxy_block64[1];

    // Smooth ~18 ms DCT torque ramp across shift ignition-cut / clutch transitions (updated on
    // wi == 0 BEFORE airborne early-return so lifting FL over a kerb can never freeze torque!).
    if (wi == 0U) {
        // Self-heal active double-buffered BaseGearbox* directly on the physics thread via
        // DrivetrainSim* = sim_state - kOffsetDtSimState -> +kOffsetSimGearbox.
        const std::uintptr_t dt_vtbl = g_hooks.drivetrain_sim_vtable.load(std::memory_order_relaxed);
        if (dt_vtbl != 0U && sim_state > kOffsetDtSimState) {
            const std::uintptr_t dt_sim_phys = sim_state - kOffsetDtSimState;
            if (*reinterpret_cast<const std::uintptr_t*>(dt_sim_phys) == dt_vtbl) {
                const std::uintptr_t gb_phys =
                    *reinterpret_cast<const std::uintptr_t*>(dt_sim_phys + kOffsetSimGearbox);
                if (ptr_looks_valid(gb_phys) &&
                    gb_phys != g_hooks.player_gb.load(std::memory_order_relaxed)) {
                    const std::int32_t g_cnt =
                        *reinterpret_cast<const std::int32_t*>(gb_phys + kOffsetGbGears);
                    const std::uint8_t g_elec =
                        *reinterpret_cast<const std::uint8_t*>(gb_phys + kOffsetGbElectricFlag);
                    if (g_elec != 1U && g_cnt >= 2 && g_cnt <= 16) {
                        g_hooks.player_gb.store(gb_phys, std::memory_order_release);
                    }
                }
            }
        }
        const float clutch_pre =
            math::clamp(g_hooks.clutch_engagement.load(std::memory_order_relaxed), 0.0f, 1.0f);
        const bool ign_pre = g_hooks.shift_ign_cut.load(std::memory_order_relaxed);
        const std::int32_t gear_pre = g_hooks.target_gear.load(std::memory_order_relaxed);
        const float target_shift_scale =
            (mode3_on && gear_pre >= 1 && !ign_pre) ? clutch_pre : 0.0f;
        const float safe_dt_shift = (std::isfinite(dt) && dt > 1e-5f && dt < 0.05f) ? dt : 0.01f;
        const float alpha_shift = math::clamp(safe_dt_shift / 0.018f, 0.05f, 1.0f);
        g_m3_shift_tq_scale += alpha_shift * (target_shift_scale - g_m3_shift_tq_scale);
    }

    // Airborne wheel hygiene: zero per-wheel telemetry & SAT so mid-air steering goes properly light.
    if (std::isfinite(fz_n) && fz_n <= 15.0f && std::isfinite(dt) && dt > 1e-5f && dt < 0.05f) {
        g_m3_tire_states[wi] = sim::TireState{};
        g_m3_abs_mod[wi] = 1.0f;
        g_m3_tel_scratch.fz_n[wi] = 0.0f;
        g_m3_tel_scratch.mz_sat_nm[wi] = 0.0f;
        g_m3_tel_scratch.friction_util[wi] = 0.0f;
        g_m3_tel_scratch.slip_angle_rad[wi] = 0.0f;
        g_m3_tel_scratch.slip_ratio[wi] = 0.0f;
        g_m3_tel_scratch.app_fy_n[wi] = 0.0f;
        g_m3_tel_scratch.app_fx_n[wi] = 0.0f;
        g_m3_tel_scratch.wheel_mask &= static_cast<std::uint8_t>(~(1U << wi));
        g_m3_tel_scratch.abs_active =
            (g_m3_abs_mod[0] < 0.96f || g_m3_abs_mod[1] < 0.96f ||
             g_m3_abs_mod[2] < 0.96f || g_m3_abs_mod[3] < 0.96f);
        g_m3_tel_scratch.front_abs_active =
            (g_m3_abs_mod[0] < 0.96f || g_m3_abs_mod[1] < 0.96f);
        g_m3_tel_scratch.substep_dt = dt;
        ++g_m3_tel_scratch.hit_count;
        if (wi == 1U && want_m3_ffb) {
            publish_m3_live_ffb(v_long, v_lat, dt);
        }
        if (wi == 3U) {
            g_hooks.m3_tel_seqlock.write(g_m3_tel_scratch);
        }
        orig(ctx, wheel_idx, local_fxy_block64, arg4, patch_vel_vec4, wheel_omega_ptr, dt);
        return;
    }

    if (!std::isfinite(fz_n) || !std::isfinite(radius_m) || !std::isfinite(v_lat) ||
        !std::isfinite(v_long) || !std::isfinite(nat_omega) || !std::isfinite(nat_fy) ||
        !std::isfinite(nat_fx) || !std::isfinite(dt) || fz_n <= 15.0f || fz_n >= 80000.0f ||
        radius_m <= 0.12f || radius_m >= 1.25f || dt <= 1e-5f || dt >= 0.05f) {
        orig(ctx, wheel_idx, local_fxy_block64, arg4, patch_vel_vec4, wheel_omega_ptr, dt);
        return;
    }

    // Read live driver & drivetrain controls.
    const float gas = math::clamp(g_hooks.throttle_norm.load(std::memory_order_relaxed), 0.0f, 1.0f);
    const float brk = math::clamp(g_hooks.brake_norm.load(std::memory_order_relaxed), 0.0f, 1.0f);
    const float hb = std::max(
        math::clamp(g_hooks.handbrake_norm.load(std::memory_order_relaxed), 0.0f, 1.0f),
        math::clamp(g_hooks.aux_handbrake_norm.load(std::memory_order_relaxed), 0.0f, 1.0f));
    const float clutch_eng =
        math::clamp(g_hooks.clutch_engagement.load(std::memory_order_relaxed), 0.0f, 1.0f);
    const bool seq = g_hooks.sequential_mode.load(std::memory_order_relaxed);
    // Drive Mode 3 gear directly from GearboxFsm (handles both SEQ and AUTO cleanly!).
    const std::int32_t gear = g_hooks.target_gear.load(std::memory_order_relaxed);

    const std::uint32_t surface_hash =
        *reinterpret_cast<const std::uint32_t*>(cwheel + kOffsetCWheelSurfaceHash);
    const float raw_offroad = *reinterpret_cast<const float*>(cwheel + kOffsetCWheelOffroad);
    const float raw_water = *reinterpret_cast<const float*>(cwheel + kOffsetCWheelWaterDepth);
    const float off_c = std::isfinite(raw_offroad) ? math::clamp(raw_offroad, 0.0f, 1.0f) : 0.0f;
    const float wat_c =
        (std::isfinite(raw_water) && raw_water > 0.03f && raw_water < 1.5f) ? raw_water : 0.0f;
    const sim::SurfaceProps surf = sim::classify_surface(surface_hash, off_c, wat_c, 0.0f);
    const float surf_grip = surf.grip_scale;

    // Calm, slowly-filtered static vehicle mass estimator (tau = 3.0s; once initialized, gated on
    // calm coasting brk < 0.05 && gas < 0.15 so braking pitch/launch squat never corrupts Fz_nom).
    const bool is_front = (wi < 2U);
    if (wi == 3U && (g_m3_tel_scratch.wheel_mask & 0x07U) == 0x07U) {
        const float f_sum = g_m3_tel_scratch.fz_n[0] + g_m3_tel_scratch.fz_n[1];
        const float r_sum = g_m3_tel_scratch.fz_n[2] + fz_n;
        const float tot = f_sum + r_sum;
        if (tot > 4000.0f && tot < 140000.0f && std::abs(v_lat) < 1.2f) {
            if (g_m3_static_fz_front <= 100.0f || g_m3_static_fz_rear <= 100.0f) {
                g_m3_static_fz_front = 0.5f * f_sum;
                g_m3_static_fz_rear = 0.5f * r_sum;
            } else if (brk < 0.05f && gas < 0.15f && std::abs(v_long) < 15.0f) {
                const float a_calm = math::clamp(dt / 3.0f, 0.0f, 0.05f);
                g_m3_static_fz_front += a_calm * (0.5f * f_sum - g_m3_static_fz_front);
                g_m3_static_fz_rear += a_calm * (0.5f * r_sum - g_m3_static_fz_rear);
            }
        }
    }

    const float static_fz_f =
        (g_m3_static_fz_front > 500.0f) ? g_m3_static_fz_front : params.fz_nom_front;
    const float static_fz_r =
        (g_m3_static_fz_rear > 500.0f) ? g_m3_static_fz_rear : params.fz_nom_rear;
    const float static_fz_corner = is_front ? static_fz_f : static_fz_r;
    const float static_total_fz = 2.0f * (static_fz_f + static_fz_r);
    const float static_mass_kg = std::max(static_total_fz / kGravity, 500.0f);
    const float mass_scale =
        math::clamp(static_mass_kg / std::max(params.mass_kg, 600.0f), 0.70f, 3.00f);

    // Guarantee directional straight-line stability (positive understeer gradient: b_real*Cr > a_real*Cf)
    // using GTA VI's ACTUAL rigid-body CG lever arms (derived from live static Fz equilibrium:
    // a_real * static_fz_f == b_real * static_fz_r). Using the TOML's theoretical CG instead of
    // GTA VI's real rigid-body CG breaks yaw equilibrium whenever a car's native CG sits rearward.
    const float real_front_frac =
        math::clamp((2.0f * static_fz_f) / std::max(static_total_fz, 1000.0f), 0.28f, 0.72f);
    const float cfg_nom_tot = std::max(params.fz_nom_front + params.fz_nom_rear, 1000.0f);
    const float cfg_front_frac = math::clamp(params.fz_nom_front / cfg_nom_tot, 0.28f, 0.72f);
    const float a_frac = 1.0f - real_front_frac; // Real CG distance from front axle / L
    const float b_frac = real_front_frac;        // Real CG distance from rear axle / L
    float cy_front = params.tires.cornering_stiffness_front_n_rad * mass_scale;
    float cy_rear = params.tires.cornering_stiffness_rear_n_rad * mass_scale;
    const float min_stable_rear_cy = cy_front * (a_frac / std::max(b_frac, 0.25f)) * 1.10f;
    if (cy_rear < min_stable_rear_cy) {
        cy_rear = min_stable_rear_cy;
    }

    // Static-mass CFL pre-eval stiffness cap (replaces zero-crossing-notching post-eval clamp).
    const float m_corner_static = std::max(static_fz_corner / kGravity, 50.0f);
    const float cy_cfl = 0.45f * (m_corner_static / dt) * std::max(std::abs(v_long), 2.0f);
    const float cy_eff = std::min(is_front ? cy_front : cy_rear, cy_cfl);

    // Zero-sum rear-engine static weight-bias alignment (ONLY shifts load rearward when the car's
    // real config is more rear-biased than GTA VI's chassis, e.g. 40/60 911 GT3 RS on 46/54 Comet;
    // never shifts static load forward off the rear axle, which would violate a_real*Fz_f == b_real*Fz_r
    // and induce artificial limit oversteer on 50/50 and front-engine cars!) plus longitudinal transfer:
    //  - Accel (+g): +4.8%/g per wheel rearward squat for authentic RWD/rear-engine launch dig.
    //  - Trail braking (-g, capped at 0.50g): gentle +3.2%/g nose-loading (~6.4% axle shift max)
    //    so light 15-30% trail braking pivots the car smoothly on its nose while hard straight-line
    //    stops stay rock-solid.
    if (wi == 0U) {
        const float fx_sum = g_m3_tel_scratch.app_fx_n[0] + g_m3_tel_scratch.app_fx_n[1] +
                             g_m3_tel_scratch.app_fx_n[2] + g_m3_tel_scratch.app_fx_n[3];
        const float raw_long_g =
            (static_total_fz > 1000.0f && std::isfinite(fx_sum))
                ? math::clamp(fx_sum / static_total_fz, -1.5f, 1.3f)
                : 0.0f;
        const float a_lg = math::clamp(dt / 0.075f, 0.05f, 0.50f);
        g_m3_long_g_ema += a_lg * (raw_long_g - g_m3_long_g_ema);
    }
    float bias_delta_fz = 0.0f;
    if (cfg_front_frac < real_front_frac) {
        const float target_static_corner =
            0.5f * static_total_fz * (is_front ? cfg_front_frac : (1.0f - cfg_front_frac));
        bias_delta_fz = math::clamp(target_static_corner - static_fz_corner,
                                    -0.25f * static_fz_corner,
                                    0.25f * static_fz_corner);
    }
    const float squat_g = std::max(g_m3_long_g_ema, 0.0f);
    const float dive_g = math::clamp(-g_m3_long_g_ema, 0.0f, 0.55f);
    const float xfer_corner_fz =
        (is_front ? -1.0f : 1.0f) *
        (static_total_fz * (0.048f * squat_g - 0.042f * dive_g));
    const float fz_balanced =
        (fz_n > 200.0f) ? math::clamp(fz_n + bias_delta_fz + xfer_corner_fz, 0.35f * fz_n, 1.85f * fz_n)
                        : fz_n;

    // Mode 3 virtual aero downforce (increases effective tire contact load & peak force at speed).
    constexpr float kAirDensity = 1.225f;
    const float v_fwd_pos = std::max(v_long, 0.0f);
    const float cl_axle = is_front ? params.aero_cl_a_front : params.aero_cl_a_rear;
    const float fz_aero =
        (fz_n > 200.0f)
            ? std::min(0.5f * kAirDensity * v_fwd_pos * v_fwd_pos * 0.5f * cl_axle * mass_scale,
                       1.2f * static_fz_corner)
            : 0.0f;
    const float fz_eff = fz_balanced + fz_aero;

    // Yield longitudinal closed-loop only on Reverse (gear == -1).
    // Works identically in both SEQ and AUTO modes (GearboxFsm controls target_gear in both!).
    const bool closed_loop_long = mode3_on && (gear >= 0);

    // Only reset wheel omega on init, mode-off, open-loop, or true idle standstill (fixes launch reset).
    const float v_hub = std::hypot(v_long, v_lat);
    if (!g_m3_wheel_omega_init[wi] || !mode3_on || !closed_loop_long ||
        (v_hub < 0.35f && gas < 0.05f && brk < 0.05f)) {
        g_m3_wheel_omega[wi] = (std::abs(v_long) > 0.2f) ? (v_long / radius_m) : nat_omega;
        g_m3_wheel_omega_init[wi] = true;
    }

    // Per-axle drive torque split.
    float axle_share = 0.0f;
    const float awd_fs = math::clamp(params.drivetrain.awd_front_split, 0.1f, 0.9f);
    if (params.drivetrain.layout == config::DriveLayout::RWD) {
        axle_share = is_front ? 0.0f : 1.0f;
    } else if (params.drivetrain.layout == config::DriveLayout::FWD) {
        axle_share = is_front ? 1.0f : 0.0f;
    } else {
        axle_share = is_front ? awd_fs : (1.0f - awd_fs);
    }
    const float drive_share = 0.5f * axle_share;

    // Kinematic + 1st-gear launch RPM, lugging guard, ignition cut, and lift-off engine braking.
    const float idle_r = std::max(params.drivetrain.idle_rpm, 800.0f);
    const float red_r = std::max(params.drivetrain.redline_rpm, idle_r + 2000.0f);
    const float max_r = std::max(params.drivetrain.max_rpm, red_r + 150.0f);
    float total_ratio = 0.0f;
    float axle_drive_tq = 0.0f;

    if (closed_loop_long && gear >= 1 && drive_share > 0.0f && clutch_eng > 0.20f &&
        params.drivetrain.gear_count > 0U) {
        const int max_g_idx = static_cast<int>(
            std::min<std::size_t>(params.drivetrain.gear_count,
                                  params.drivetrain.gear_ratios.size())) - 1;
        const std::size_t g_idx = static_cast<std::size_t>(std::clamp<int>(gear - 1, 0, max_g_idx));
        const float gr = std::max(params.drivetrain.gear_ratios[g_idx], 0.3f);
        total_ratio = gr * std::max(params.drivetrain.final_drive, 1.0f);

        float driven_om = 0.5f * (g_m3_wheel_omega[2] + g_m3_wheel_omega[3]);
        if (params.drivetrain.layout == config::DriveLayout::FWD) {
            driven_om = 0.5f * (g_m3_wheel_omega[0] + g_m3_wheel_omega[1]);
        } else if (params.drivetrain.layout == config::DriveLayout::AWD) {
            const float f_om = 0.5f * (g_m3_wheel_omega[0] + g_m3_wheel_omega[1]);
            const float r_om = 0.5f * (g_m3_wheel_omega[2] + g_m3_wheel_omega[3]);
            driven_om = math::lerp(r_om, f_om, awd_fs);
        }

        const float kin_rpm = std::max(driven_om, 0.0f) * total_ratio * kRadSToRpm;
        // 1st-gear PDK/clutch launch slips cleanly into the meat of the torque curve (~58% rev range).
        const float launch_rpm = idle_r + gas * 0.58f * (red_r - idle_r);
        const float rpm_eff = std::max(kin_rpm, (gear == 1) ? launch_rpm : idle_r);

        // Lugging guard below idle speed in 2nd..7th gears (sequential mode only; AUTO downshifts).
        float lug = 1.0f;
        if (seq && gear >= 3 && kin_rpm < idle_r * 0.90f) {
            const float rl = math::clamp(kin_rpm / (idle_r * 0.90f), 0.0f, 1.0f);
            lug = rl * rl * 0.50f;
        } else if (seq && gear == 2 && kin_rpm < idle_r * 0.60f) {
            lug = 0.40f + 0.60f * math::clamp(kin_rpm / (idle_r * 0.60f), 0.0f, 1.0f);
        }

        // Use raw torque curve here and apply the single soft rev-limiter inside the 4-substep
        // loop per wheel (avoids double-multiplying the rev-limiter falloff).
        const float wot_tq = (params.drivetrain.torque_curve_nm.count > 0U)
                                 ? std::max(0.0f, params.drivetrain.torque_curve_nm.eval(rpm_eff))
                                 : 350.0f;
        const float t_eng = wot_tq * gas *
                            math::clamp(g_m3_shift_tq_scale, 0.0f, 1.0f) * lug * mass_scale;
        axle_drive_tq = t_eng * total_ratio * 0.89f * axle_share;

        // Smooth lift-off engine braking above 2.5 m/s.
        if (gas < 0.08f && v_long > 2.5f) {
            const float lift = 1.0f - (gas / 0.08f);
            const float t_ebrake =
                (18.0f + 0.0075f * std::max(rpm_eff - idle_r, 0.0f)) * lift * mass_scale;
            axle_drive_tq -= t_ebrake * total_ratio * axle_share;
        }
    }

    const float brake_bias = is_front ? math::clamp(params.brakes.bias_front, 0.35f, 0.85f)
                                      : (1.0f - math::clamp(params.brakes.bias_front, 0.35f, 0.85f));
    // 1.38x hydraulic headroom ensures real calipers can saturate peak high-grip + high-downforce
    // front tires around 65-80% pedal and cleanly engage racing ABS (or lock up when ABS is OFF).
    const float t_brake_base =
        (brk > 0.02f) ? (brk * (params.brakes.max_torque_nm * 1.38f) * mass_scale * brake_bias)
                      : 0.0f;
    const float t_hb_base = (!is_front && hb > 0.06f) ? (hb * 2800.0f * mass_scale) : 0.0f;

    // 4 internal substeps (~400 Hz) with reflected engine flywheel inertia & full Salisbury LSD.
    constexpr int kInternalSteps = 4;
    const float sub_dt = dt * (1.0f / static_cast<float>(kInternalSteps));
    float wheel_inertia_eff = (is_front ? 1.25f : 1.45f) * mass_scale;
    if (closed_loop_long && drive_share > 0.0f && gear >= 1 && clutch_eng > 0.20f &&
        total_ratio > 0.0f) {
        const float i_eng = std::max(params.drivetrain.engine_inertia_kgm2, 0.08f);
        const float i_refl =
            std::min(i_eng * total_ratio * total_ratio * drive_share * clutch_eng, 12.0f) *
            mass_scale;
        wheel_inertia_eff += i_refl;
    }
    const float inv_inertia = 1.0f / std::max(wheel_inertia_eff, 0.5f);

    const float free_om = v_long / radius_m;
    float max_om = std::max(free_om + 95.0f, 120.0f);
    if (drive_share > 0.0f && gear >= 1 && total_ratio > 0.1f) {
        const float redline_om = max_r / (total_ratio * kRadSToRpm);
        max_om = std::max(redline_om, free_om + 15.0f);
    }

    const sim::ITireModel& model =
        params.use_pacejka ? static_cast<const sim::ITireModel&>(g_m3_pacejka_model)
                           : static_cast<const sim::ITireModel&>(g_m3_brush_model);

    sim::TireInput t_in{};
    t_in.vx_mps = v_long;
    t_in.vy_mps = v_lat;
    t_in.fz_n = fz_eff;
    t_in.radius_m = radius_m;
    t_in.fz_nominal_n = std::max(static_fz_corner, 800.0f);
    t_in.cornering_stiffness_n_rad = cy_eff;
    t_in.long_stiffness_n = params.tires.long_stiffness_n * mass_scale;
    t_in.surface_grip_scale = surf_grip;
    t_in.wheel_inertia_kgm2 = wheel_inertia_eff;
    t_in.brake_hold_torque_nm = 0.0f;
    t_in.dt_s = sub_dt;

    const std::size_t peer_wi = wi ^ 1U;
    float sum_fx = 0.0f;
    float sum_fy = 0.0f;
    sim::TireOutput last_out{};

    for (int sub = 0; sub < kInternalSteps; ++sub) {
        float t_drive_sub = 0.5f * axle_drive_tq;
        if (closed_loop_long && axle_share > 0.0f) {
            // Per-wheel soft rev-limiter inside the 4-substep loop.
            if (t_drive_sub > 0.0f && gear >= 1 && total_ratio > 0.1f) {
                const float sub_rpm =
                    std::max(g_m3_wheel_omega[wi], 0.0f) * total_ratio * kRadSToRpm;
                if (sub_rpm > red_r) {
                    const float lim_span = std::max(max_r - red_r, 150.0f);
                    const float sub_lim =
                        math::clamp(1.0f - (sub_rpm - red_r) / lim_span, 0.0f, 1.0f);
                    t_drive_sub *= sub_lim;
                }
            }

            // Full Salisbury LSD (preload + power_lock + coast_lock) with explicit-Euler stability bound.
            // On AWD cars, use a lightly-damped front diff (20% lock) so front steered wheels never
            // torque-steer yank the FFB wheel during hard launches or automatic gear shifts.
            const float diff_axle_scale =
                (params.drivetrain.layout == config::DriveLayout::AWD && is_front) ? 0.20f : 1.0f;
            const float d_om = g_m3_wheel_omega[wi] - g_m3_wheel_omega[peer_wi];
            const float max_stable_lock =
                0.32f * (wheel_inertia_eff / sub_dt) * std::abs(d_om);
            float lock_tq = 0.0f;
            if (params.drivetrain.diff_type == config::DiffType::LSD) {
                const float om_sum = g_m3_wheel_omega[wi] + g_m3_wheel_omega[peer_wi];
                const bool is_power = (std::abs(om_sum) > 0.2f)
                                          ? ((axle_drive_tq * om_sum) >= 0.0f)
                                          : (axle_drive_tq >= 0.0f);
                const float lock_coeff =
                    is_power ? math::clamp(params.drivetrain.lsd_power_lock, 0.0f, 1.0f)
                             : math::clamp(params.drivetrain.lsd_coast_lock, 0.0f, 1.0f);
                const float preload =
                    std::max(params.drivetrain.lsd_preload_nm, 0.0f) * mass_scale * axle_share;
                const float bias_max =
                    (preload + lock_coeff * std::abs(axle_drive_tq)) * diff_axle_scale;
                const float raw_lock = 0.5f * bias_max * std::tanh(d_om / 2.0f);
                lock_tq = math::clamp(raw_lock, -max_stable_lock, max_stable_lock);
            } else if (params.drivetrain.diff_type == config::DiffType::Locked) {
                const float cap = std::min(2000.0f * mass_scale * diff_axle_scale, max_stable_lock);
                lock_tq = math::clamp(150.0f * mass_scale * diff_axle_scale * d_om, -cap, cap);
            }
            t_drive_sub -= lock_tq;

            // Progressive Traction Control (slip-ratio wheelspin limiter when tc_slip_limit > 0).
            // Active down to 0.5 m/s with a smooth 0.35 floor so it acts like launch control off
            // the line instead of spinning freely 0-8 mph then bogging abruptly.
            if (params.tc_slip_limit > 0.01f && gear >= 1 && t_drive_sub > 0.0f && v_long > 0.5f) {
                const float slip_pos = std::max(
                    0.0f,
                    (g_m3_wheel_omega[wi] * radius_m - v_long) / std::max(std::abs(v_long), 2.5f));
                if (slip_pos > params.tc_slip_limit) {
                    t_drive_sub *=
                        math::clamp(1.0f - (slip_pos - params.tc_slip_limit) / 0.16f, 0.35f, 1.0f);
                }
            }
        }

        const float est_brk = t_brake_base * g_m3_abs_mod[wi] + t_hb_base;
        t_in.omega_rad_s = closed_loop_long ? g_m3_wheel_omega[wi] : nat_omega;
        t_in.brake_hold_torque_nm =
            (closed_loop_long && std::abs(g_m3_wheel_omega[wi]) < 0.25f &&
             est_brk > std::abs(t_drive_sub) + 1.0f)
                ? std::max(0.0f, est_brk - std::abs(t_drive_sub))
                : 0.0f;

        last_out = has_params ? model.evaluate(params.tires, params.steering, t_in, g_m3_tire_states[wi])
                              : sim::TireOutput{};
        sum_fx += last_out.fx_long_n;
        sum_fy += last_out.fy_lat_n;

        if (closed_loop_long) {
            // Stateful peak-holding racing-ABS + Bosch-style Rear EBD / Select-Low stability:
            //  - Front wheels track Pacejka peak (~12.5-13% slip) for maximum stopping power.
            //  - Rear wheels target tighter slip (<= 9.5%) and couple pressure via Select-Low
            //    (min of RL/RR) so bumps or downshift engine braking never collapse rear lateral
            //    grip or inject left-right braking yaw torque during straight-line stops.
            float t_brk = t_brake_base;
            if (params.brakes.abs_enabled && t_brake_base > 10.0f && v_long > 3.0f) {
                const float front_target = std::max(params.brakes.abs_slip_target, 0.125f);
                const float target_slip = is_front ? front_target : std::min(front_target, 0.095f);
                const float slip_mag = (last_out.slip_ratio < 0.0f) ? -last_out.slip_ratio : 0.0f;
                if (slip_mag > target_slip) {
                    const float over = std::min((slip_mag - target_slip) * 6.0f + 0.25f, 3.0f);
                    g_m3_abs_mod[wi] =
                        std::max(0.15f, g_m3_abs_mod[wi] * std::exp(-34.0f * over * sub_dt));
                } else if (slip_mag < target_slip * 0.92f) {
                    g_m3_abs_mod[wi] = std::min(1.0f, g_m3_abs_mod[wi] + 15.0f * sub_dt);
                }
                const float eff_abs_mod =
                    is_front ? g_m3_abs_mod[wi] : std::min(g_m3_abs_mod[2], g_m3_abs_mod[3]);
                t_brk = t_brake_base * eff_abs_mod;
            } else {
                g_m3_abs_mod[wi] = 1.0f;
            }

            // Coupled wheel-spin ODE with exact Coulomb zero-crossing brake clamp.
            const float total_brk = t_brk + t_hb_base;
            const float om = g_m3_wheel_omega[wi];
            const float om_pre =
                om + ((t_drive_sub - last_out.fx_long_n * radius_m - 0.05f * om) * inv_inertia) *
                         sub_dt;
            const float d_om_brk = (total_brk * inv_inertia) * sub_dt;
            float next_om = 0.0f;
            if (std::abs(om_pre) <= d_om_brk) {
                next_om = 0.0f;
            } else {
                next_om = om_pre - std::copysign(d_om_brk, om_pre);
            }
            if (!std::isfinite(next_om)) {
                next_om = free_om;
            }
            g_m3_wheel_omega[wi] = math::clamp(next_om, -40.0f, max_om);
        }
    }

    const float avg_fx = sum_fx * (1.0f / static_cast<float>(kInternalSteps));
    const float avg_fy = sum_fy * (1.0f / static_cast<float>(kInternalSteps));

    float applied_fy = nat_fy;
    float applied_fx = nat_fx;

    if (mode3_on && std::isfinite(avg_fy) && std::isfinite(avg_fx)) {
        // Smooth C1 Hermite transition above 0.8..2.6 m/s for rock-solid standstill/creep.
        const float u_spd = math::clamp((v_hub - 0.8f) / 1.8f, 0.0f, 1.0f);
        const float w_spd = u_spd * u_spd * (3.0f - 2.0f * u_spd);

        float fy_m3 = avg_fy;
        // Non-notching emergency stability guard (pre-eval cy_cfl handles primary CFL stability).
        const float f_lat_guard = 0.80f * (m_corner_static / dt) * (std::abs(v_lat) + 0.35f);
        if (std::abs(fy_m3) > f_lat_guard) {
            fy_m3 = std::copysign(f_lat_guard, fy_m3);
        }

        float fx_m3 = nat_fx;
        float w_long = w_spd;
        if (closed_loop_long) {
            // Coupled Pacejka/Brush Fx already respects the combined-slip friction circle!
            // Surface-scaled rolling resistance + front over-steer scrub drag when yanking past peak.
            const float u_rr = math::clamp((std::abs(v_long) - 1.0f) / 1.8f, 0.0f, 1.0f);
            const float f_rr = -0.011f * surf.rolling_resist_mult * fz_eff * u_rr *
                               ((v_long >= 0.0f) ? 1.0f : -1.0f);
            float f_scrub_drag = 0.0f;
            if (is_front && v_long > 5.0f) {
                const float abs_a = std::abs(last_out.slip_angle_rad);
                if (abs_a > 0.14f) { // > 8 deg front slip angle: plowing scrub bleeds entry speed
                    f_scrub_drag = -0.28f * std::abs(avg_fy) * std::sin(std::min(abs_a - 0.14f, 0.65f));
                }
            }
            fx_m3 = avg_fx + f_rr + f_scrub_drag;
            if (gear >= 1 && gas > 0.08f && brk < 0.05f && hb < 0.06f) {
                w_long = std::max(w_spd, math::clamp((gas - 0.08f) / 0.18f, 0.0f, 1.0f));
            }
        }

        const float max_f = std::min(2.2f * fz_eff, 28000.0f);
        applied_fy = math::clamp(math::lerp(nat_fy, fy_m3, w_spd), -max_f, max_f);
        applied_fx = math::clamp(math::lerp(nat_fx, fx_m3, w_long), -max_f, max_f);
    }

    // Record live per-wheel substep telemetry for zero-hitch kinematics, FFB, audio & overlay.
    g_m3_tel_scratch.fz_n[wi] = fz_n;
    g_m3_tel_scratch.v_lat_mps[wi] = v_lat;
    g_m3_tel_scratch.v_long_mps[wi] = v_long;
    g_m3_tel_scratch.omega_rad_s[wi] = closed_loop_long ? g_m3_wheel_omega[wi] : nat_omega;
    g_m3_tel_scratch.radius_m[wi] = radius_m;
    g_m3_tel_scratch.nat_fy_n[wi] = nat_fy;
    g_m3_tel_scratch.nat_fx_n[wi] = nat_fx;
    g_m3_tel_scratch.app_fy_n[wi] = applied_fy;
    g_m3_tel_scratch.app_fx_n[wi] = applied_fx;
    g_m3_tel_scratch.mz_sat_nm[wi] = last_out.mz_sat_nm;
    g_m3_tel_scratch.slip_angle_rad[wi] = last_out.slip_angle_rad;
    g_m3_tel_scratch.slip_ratio[wi] = last_out.slip_ratio;
    g_m3_tel_scratch.friction_util[wi] = last_out.friction_util;
    g_m3_tel_scratch.substep_dt = dt;
    g_m3_tel_scratch.sim_cfg_scale = std::isfinite(sim_cfg_scale) ? sim_cfg_scale : 1.0f;
    g_m3_tel_scratch.wheel_mask |= static_cast<std::uint8_t>(1U << wi);
    g_m3_tel_scratch.abs_active =
        (g_m3_abs_mod[0] < 0.96f || g_m3_abs_mod[1] < 0.96f ||
         g_m3_abs_mod[2] < 0.96f || g_m3_abs_mod[3] < 0.96f);
    g_m3_tel_scratch.front_abs_active =
        (g_m3_abs_mod[0] < 0.96f || g_m3_abs_mod[1] < 0.96f);
    ++g_m3_tel_scratch.hit_count;

    // Direct 90-136 Hz physics-substep -> 250 Hz FFB publish right after FR (wi == 1) finishes.
    if (wi == 1U && want_m3_ffb) {
        publish_m3_live_ffb(v_long, v_lat, dt);
    }

    if (wi == 3U || (g_m3_tel_scratch.hit_count & 3ULL) == 0ULL) {
        g_hooks.m3_tel_seqlock.write(g_m3_tel_scratch);
    }

    if (mode3_on && std::isfinite(applied_fy) && std::isfinite(applied_fx)) {
        // Copy full 64-byte per-wheel force block (0x1450A4E7E reads +0x10/+0x20/+0x30).
        alignas(64) float custom_block[16]{};
        std::memcpy(custom_block, local_fxy_block64, sizeof(custom_block));
        custom_block[0] = applied_fy;
        custom_block[1] = applied_fx;
        const float* custom_arg4 =
            (arg4 == local_fxy_block64 + 12) ? (custom_block + 12) : arg4;
        orig(ctx, wheel_idx, custom_block, custom_arg4, patch_vel_vec4, wheel_omega_ptr, dt);
        return;
    }

    orig(ctx, wheel_idx, local_fxy_block64, arg4, patch_vel_vec4, wheel_omega_ptr, dt);
}

[[nodiscard]] inline const vise_host_api_v1* as_host_api(const void* ptr) noexcept {
    return static_cast<const vise_host_api_v1*>(ptr);
}

[[nodiscard]] inline bool host_has_slot(const vise_host_api_v1* host,
                                        std::size_t offset,
                                        std::size_t slot_size) noexcept {
    return host != nullptr && host->size >= offset + slot_size;
}

[[nodiscard]] inline vise_str_view_t make_str_view(const char* text) noexcept {
    if (text == nullptr) {
        return {nullptr, 0U};
    }
    return {text, std::strlen(text)};
}

[[nodiscard]] inline vise_log_level_t to_vise_log_level(LogLevel level) noexcept {
    switch (level) {
    case LogLevel::Trace:
        return VISE_LOG_TRACE;
    case LogLevel::Debug:
        return VISE_LOG_DEBUG;
    case LogLevel::Info:
        return VISE_LOG_INFO;
    case LogLevel::Warn:
        return VISE_LOG_WARN;
    case LogLevel::Error:
        return VISE_LOG_ERROR;
    }
    return VISE_LOG_INFO;
}

[[nodiscard]] inline bool host_has_capability(const vise_host_api_v1* host,
                                              const char* cap_name) noexcept {
    if (!host_has_slot(host,
                       offsetof(vise_host_api_v1, query_capability),
                       sizeof(host->query_capability)) ||
        host->query_capability == nullptr) {
        return false;
    }
    std::int32_t present = 0;
    return host->query_capability(host->ctx, make_str_view(cap_name), &present) == VISE_OK &&
           present != 0;
}

inline void unpack_rgba(std::uint32_t rgba, float& r, float& g, float& b, float& a) noexcept {
    constexpr float kInv255 = 1.0f / 255.0f;
    r = static_cast<float>((rgba >> 24U) & 0xFFU) * kInv255;
    g = static_cast<float>((rgba >> 16U) & 0xFFU) * kInv255;
    b = static_cast<float>((rgba >> 8U) & 0xFFU) * kInv255;
    a = static_cast<float>(rgba & 0xFFU) * kInv255;
}

[[nodiscard]] constexpr std::uint32_t joaat32_lower(const char* s) noexcept {
    std::uint32_t h = 0U;
    if (s == nullptr) {
        return 0U;
    }
    while (*s != '\0') {
        unsigned char c = static_cast<unsigned char>(*s++);
        if (c >= 'A' && c <= 'Z') {
            c = static_cast<unsigned char>(c + ('a' - 'A'));
        }
        h += c;
        h += (h << 10U);
        h ^= (h >> 6U);
    }
    h += (h << 3U);
    h ^= (h >> 11U);
    h += (h << 15U);
    return h;
}

constexpr std::uint32_t kHashCheatPowerIncrease = joaat32_lower("fCheatPowerIncrease");
constexpr std::uint32_t kHashTopSpeedModifierPct = joaat32_lower("fTopSpeedModifierPct");

[[nodiscard]] inline bool is_finite_vec(const ::vise::Vec3& v) noexcept {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

[[nodiscard]] inline math::Quat rage_euler_rad_to_quat(const ::vise::Vec3& rot_rad) noexcept {
    // RAGE rot_order = 2 (Z-X-Y intrinsic): q = Rz(yaw) * Rx(pitch) * Ry(roll)
    // Forward (+Y) maps to (-sin(yaw)*cos(pitch), cos(yaw)*cos(pitch), sin(pitch)).
    const math::Quat qz = math::Quat::from_axis_angle({0.0f, 0.0f, 1.0f}, rot_rad.z);
    const math::Quat qx = math::Quat::from_axis_angle({1.0f, 0.0f, 0.0f}, rot_rad.x);
    const math::Quat qy = math::Quat::from_axis_angle({0.0f, 1.0f, 0.0f}, rot_rad.y);
    return (qz * qx * qy).normalized();
}

struct CWheelTickSample {
    float raw_comp = 0.0f;
    std::uint32_t flags = 0U;
    float offroad = 0.0f;
    std::uint32_t surf = 0U;
    float water = 0.0f;
};

[[nodiscard]] bool try_read_u32_seh(std::uintptr_t addr, std::uint32_t& out) noexcept {
    __try {
        out = *reinterpret_cast<const std::uint32_t*>(addr);
        return true;
    } __except (GetExceptionCode() == EXCEPTION_ACCESS_VIOLATION ? EXCEPTION_EXECUTE_HANDLER
                                                                 : EXCEPTION_CONTINUE_SEARCH) {
        return false;
    }
}

[[nodiscard]] bool try_read_cwheels_seh(const std::uintptr_t cwheels[4],
                                        CWheelTickSample out[4]) noexcept {
    __try {
        for (std::size_t i = 0; i < 4U; ++i) {
            const std::uintptr_t cw = cwheels[i];
            if (cw == 0U) {
                return false;
            }
            out[i].raw_comp = *reinterpret_cast<const float*>(cw + kOffsetCWheelSuspComp);
            out[i].flags = *reinterpret_cast<const std::uint32_t*>(cw + kOffsetCWheelFlags);
            out[i].offroad = *reinterpret_cast<const float*>(cw + kOffsetCWheelOffroad);
            out[i].surf = *reinterpret_cast<const std::uint32_t*>(cw + kOffsetCWheelSurfaceHash);
            out[i].water = *reinterpret_cast<const float*>(cw + kOffsetCWheelWaterDepth);
        }
        return true;
    } __except (GetExceptionCode() == EXCEPTION_ACCESS_VIOLATION ? EXCEPTION_EXECUTE_HANDLER
                                                                 : EXCEPTION_CONTINUE_SEARCH) {
        return false;
    }
}

[[nodiscard]] inline bool is_readable_memory(std::uintptr_t addr, std::size_t bytes) noexcept {
    if (addr == 0U || bytes == 0U) {
        return false;
    }
    if (addr > std::numeric_limits<std::uintptr_t>::max() - bytes) {
        return false;
    }
    constexpr DWORD kReadableMask = PAGE_READONLY | PAGE_READWRITE | PAGE_WRITECOPY |
                                    PAGE_EXECUTE_READ | PAGE_EXECUTE_READWRITE |
                                    PAGE_EXECUTE_WRITECOPY;
    const std::uintptr_t end_addr = addr + bytes;
    std::uintptr_t cur = addr;
    for (int iter = 0; iter < 16 && cur < end_addr; ++iter) {
        MEMORY_BASIC_INFORMATION mbi{};
        if (VirtualQuery(reinterpret_cast<LPCVOID>(cur), &mbi, sizeof(mbi)) != sizeof(mbi)) {
            return false;
        }
        if (mbi.State != MEM_COMMIT || (mbi.Protect & PAGE_GUARD) != 0U ||
            (mbi.Protect & kReadableMask) == 0U || mbi.RegionSize == 0U) {
            return false;
        }
        const std::uintptr_t base_addr = reinterpret_cast<std::uintptr_t>(mbi.BaseAddress);
        if (base_addr > std::numeric_limits<std::uintptr_t>::max() - mbi.RegionSize) {
            return false;
        }
        const std::uintptr_t region_end = base_addr + mbi.RegionSize;
        if (region_end <= cur) {
            return false;
        }
        cur = region_end;
    }
    return cur >= end_addr;
}

void VISE_CALL on_hud_draw_callback(void* user, const vise_draw_api_v1* draw) {
    auto* self = static_cast<ViseGameAdapter*>(user);
    if (self != nullptr && draw != nullptr) {
        self->render_hud(draw);
    }
}

} // namespace

ViseGameAdapter::~ViseGameAdapter() {
    shutdown();
}

bool ViseGameAdapter::verify_pe_timestamp() noexcept {
    const vise_host_api_v1* host = as_host_api(api_);
    if (host_has_slot(host, offsetof(vise_host_api_v1, target_image), sizeof(host->target_image)) &&
        host->target_image != nullptr) {
        vise_target_image_info_v1 img{};
        img.size = sizeof(img);
        if (host->target_image(host->ctx, &img) == VISE_OK && img.base_address != 0ULL) {
            module_base_ = static_cast<std::uintptr_t>(img.base_address);
            module_size_ = img.image_size;
            return img.coff_timestamp == kExpectedPeTimestamp;
        }
    }

    // Fallback: inspect current process main module when VISE target_image is unavailable.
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
    module_size_ = nt->OptionalHeader.SizeOfImage;
    return nt->FileHeader.TimeDateStamp == kExpectedPeTimestamp;
}

bool ViseGameAdapter::verify_rva_signature(const RvaByteCheck& check) const noexcept {
    if (check.rva == 0ULL || check.length == 0U || check.length > check.expected.size()) {
        return false;
    }
    if (module_size_ != 0ULL && (check.rva > module_size_ || module_size_ - check.rva < check.length)) {
        return false;
    }
    const std::uintptr_t addr = resolve_rva(module_base_, check.rva);
    if (!is_readable_memory(addr, check.length)) {
        return false;
    }
    return std::memcmp(reinterpret_cast<const void*>(addr), check.expected.data(), check.length) == 0;
}

void ViseGameAdapter::install_verified_hooks() noexcept {
    const vise_host_api_v1* host = as_host_api(api_);
    caps_ = AdapterCaps::TelemetryRead;
    max_mode_ = PhysicsMode::ShadowTelemetry;

    if (hud_handle_id_ != 0U) {
        caps_ |= AdapterCaps::HudOverlay;
    }

    natives_supported_ = host_has_capability(host, "natives");
    hooks_supported_ =
        host_has_capability(host, "hooks") &&
        host_has_slot(host, offsetof(vise_host_api_v1, register_hook), sizeof(host->register_hook)) &&
        host->register_hook != nullptr;

    if (!pe_verified_) {
        log(LogLevel::Warn,
            "PE TimeDateStamp mismatch or target_image unavailable (expected 1794606036); "
            "holding at read-only ShadowTelemetry.");
        return;
    }

    // Verify PedGetVehicle helper prologue before calling it during ECS resolution.
    RvaByteCheck pgv_check{};
    pgv_check.rva = kRvaPedGetVehicle;
    pgv_check.length = static_cast<std::uint8_t>(kBytesPedGetVehicle.size());
    std::memcpy(pgv_check.expected.data(), kBytesPedGetVehicle.data(), kBytesPedGetVehicle.size());
    ped_get_veh_verified_ = verify_rva_signature(pgv_check);

    if (!hooks_supported_) {
        log(LogLevel::Warn, "VISE 'hooks' capability unavailable; staying in ShadowTelemetry.");
        return;
    }

    auto register_one = [&](std::uint64_t rva,
                            void* detour,
                            void** original_slot,
                            const std::uint8_t* expected,
                            std::size_t expected_len,
                            std::uint32_t& out_id,
                            std::uint32_t& out_gen,
                            const char* label) noexcept -> bool {
        vise_hook_desc_v1 desc{};
        desc.size = sizeof(desc);
        desc.flags = 0U;
        desc.target_rva = rva;
        desc.detour = detour;
        desc.original = original_slot;
        desc.expected = expected;
        desc.expected_len = static_cast<std::uint32_t>(expected_len);
        desc.reserved = 0U;
        vise_handle_t handle{};
        const vise_status_t st = host->register_hook(host->ctx, &desc, &handle);
        if (st == VISE_OK && vise_handle_valid(handle)) {
            out_id = handle.id;
            out_gen = handle.generation;
            return true;
        }
        char buf[160]{};
        std::snprintf(buf,
                      sizeof(buf),
                      "Hook '%s' @ RVA 0x%llX failed: %s",
                      label,
                      static_cast<unsigned long long>(rva),
                      vise_status_name(st));
        log(LogLevel::Warn, buf);
        return false;
    };

    const bool pad_ok = register_one(kRvaIoPadSetLeftStick,
                                     reinterpret_cast<void*>(&detour_set_left_stick),
                                     reinterpret_cast<void**>(&g_hooks.orig_set_left_stick),
                                     kBytesIoPadSetLeftStick.data(),
                                     kBytesIoPadSetLeftStick.size(),
                                     hook_pad_id_,
                                     hook_pad_gen_,
                                     "ioPad::SetLeftStick");

    (void)register_one(kRvaSpeedSteerCurve,
                       reinterpret_cast<void*>(&detour_speed_steer_curve),
                       reinterpret_cast<void**>(&g_hooks.orig_speed_steer_curve),
                       kBytesSpeedSteerCurve.data(),
                       kBytesSpeedSteerCurve.size(),
                       hook_speed_steer_id_,
                       hook_speed_steer_gen_,
                       "speed_steer_curve");

    const bool steer_ok = register_one(kRvaDirectSteerHook,
                                       reinterpret_cast<void*>(&detour_set_steer_angles),
                                       reinterpret_cast<void**>(&g_hooks.orig_set_steer_angles),
                                       kBytesDirectSteer.data(),
                                       kBytesDirectSteer.size(),
                                       hook_steer_id_,
                                       hook_steer_gen_,
                                       "SetSteerAngles");

    const bool gb_ok = register_one(kRvaBaseGearboxHook,
                                    reinterpret_cast<void*>(&detour_base_gearbox),
                                    reinterpret_cast<void**>(&g_hooks.orig_base_gearbox),
                                    kBytesBaseGearbox.data(),
                                    kBytesBaseGearbox.size(),
                                    hook_gearbox_id_,
                                    hook_gearbox_gen_,
                                    "BaseGearbox");

    g_hooks.cabin_wheel_ret_addr.store(
        resolve_rva(module_base_, kRvaCabinWheelRetAddr), std::memory_order_release);
    const bool cabin_ok = register_one(kRvaSetComponentRotation,
                                       reinterpret_cast<void*>(&detour_set_component_rotation),
                                       reinterpret_cast<void**>(&g_hooks.orig_set_comp_rot),
                                       kBytesSetComponentRotation.data(),
                                       kBytesSetComponentRotation.size(),
                                       hook_cabin_id_,
                                       hook_cabin_gen_,
                                       "SetComponentRotation");

    const bool tire_ok = register_one(kRvaApplyWheelTireForce,
                                      reinterpret_cast<void*>(&detour_apply_wheel_tire_force),
                                      reinterpret_cast<void**>(&g_hooks.orig_apply_wheel_tire_force),
                                      kBytesApplyWheelTireForce.data(),
                                      kBytesApplyWheelTireForce.size(),
                                      hook_tire_id_,
                                      hook_tire_gen_,
                                      "ApplyWheelTireForce");

    if (pad_ok || steer_ok) {
        caps_ |= AdapterCaps::ControlOverride;
    }
    if (gb_ok) {
        caps_ |= AdapterCaps::DrivetrainWrite;
    }
    if (cabin_ok) {
        caps_ |= AdapterCaps::CabinWheelSync;
    }
    if (pe_verified_ && natives_supported_) {
        caps_ |= AdapterCaps::HandlingWrite | AdapterCaps::ExternalForceImpulse;
        max_mode_ = PhysicsMode::HandlingPlusAugment;
    }
    if (tire_ok && pe_verified_) {
        caps_ |= AdapterCaps::TireForceReplace;
        max_mode_ = PhysicsMode::TireForceReplace;
    }

    char summary[240]{};
    std::snprintf(
        summary,
        sizeof(summary),
        "M4 hooks installed: pad=%d speed_steer=%d direct_steer=%d gearbox=%d cabin=%d tire=%d ped_veh=%d",
        pad_ok ? 1 : 0,
        (hook_speed_steer_id_ != 0U) ? 1 : 0,
        steer_ok ? 1 : 0,
        gb_ok ? 1 : 0,
        cabin_ok ? 1 : 0,
        tire_ok ? 1 : 0,
        ped_get_veh_verified_ ? 1 : 0);
    log(LogLevel::Info, summary);
}

void ViseGameAdapter::uninstall_verified_hooks() noexcept {
    reset_hook_targets();
    const vise_host_api_v1* host = as_host_api(api_);
    const bool can_unreg =
        host_has_slot(host, offsetof(vise_host_api_v1, unregister_hook), sizeof(host->unregister_hook)) &&
        host->unregister_hook != nullptr;

    auto unreg_one = [&](std::uint32_t& id, std::uint32_t& gen) noexcept {
        if (id != 0U && can_unreg) {
            (void)host->unregister_hook(host->ctx, vise_handle_t{id, gen});
        }
        id = 0U;
        gen = 0U;
    };
    unreg_one(hook_pad_id_, hook_pad_gen_);
    unreg_one(hook_speed_steer_id_, hook_speed_steer_gen_);
    unreg_one(hook_steer_id_, hook_steer_gen_);
    unreg_one(hook_gearbox_id_, hook_gearbox_gen_);
    unreg_one(hook_cabin_id_, hook_cabin_gen_);
    unreg_one(hook_tire_id_, hook_tire_gen_);
}

void ViseGameAdapter::clear_ecs_link(bool deactivate_hooks) noexcept {
    linked_veh_ptr_ = 0U;
    linked_comp32_ = 0U;
    linked_dt_sim_ = 0U;
    linked_gb_ = 0U;
    ecs_refresh_countdown_ = 0U;
    gb_fast_retries_ = 0U;
    gb_diag_logged_ = false;
    for (auto& p : linked_cwheels_) {
        p = 0U;
    }
    g_hooks.player_veh.store(0U, std::memory_order_release);
    g_hooks.player_comp32.store(0U, std::memory_order_release);
    g_hooks.player_cwheel0.store(0U, std::memory_order_release);
    g_hooks.player_gb.store(0U, std::memory_order_release);
    g_hooks.native_engine_rpm.store(0.0f, std::memory_order_relaxed);
    g_hooks.native_top_rpm.store(0.0f, std::memory_order_relaxed);
    g_hooks.native_effective_ratio.store(0.0f, std::memory_order_relaxed);
    g_hooks.synced_effective_ratio.store(0.0f, std::memory_order_relaxed);
    g_hooks.sim_eff_ratio.store(0.0f, std::memory_order_relaxed);
    g_hooks.sim_max_rpm.store(0.0f, std::memory_order_relaxed);
    g_hooks.native_engaged_gear.store(0, std::memory_order_relaxed);
    g_hooks.native_fwd_gears.store(0, std::memory_order_relaxed);
    g_hooks.gb_hook_hits.store(0ULL, std::memory_order_relaxed);
    g_hooks.shift_ign_cut.store(false, std::memory_order_relaxed);
    g_hooks.shift_auto_blip.store(false, std::memory_order_relaxed);
    if (deactivate_hooks) {
        g_hooks.ctrl_active.store(false, std::memory_order_release);
        g_hooks.drivetrain_active.store(false, std::memory_order_release);
        g_hooks.tire_replace_active.store(false, std::memory_order_release);
        g_hooks.crash_impact_jolt.store(0.0f, std::memory_order_relaxed);
    }
}

void ViseGameAdapter::refresh_ecs_vehicle_link() noexcept {
    if (!pe_verified_ || !ped_get_veh_verified_ || module_base_ == 0U) {
        clear_ecs_link(false);
        return;
    }

    // Fast path: when already cleanly linked to the active vehicle, skip VirtualQuery entirely
    // except for a zero-cost SEH check every 15 ticks in case RAGE reallocated DrivetrainSim/gb.
    if (linked_veh_ptr_ != 0U && linked_comp32_ != 0U && linked_cwheels_[0] != 0U &&
        linked_gb_ != 0U) {
        if (ecs_refresh_countdown_ > 0U) {
            --ecs_refresh_countdown_;
            return;
        }
        ecs_refresh_countdown_ = 15U;
        std::uintptr_t cur_sim = 0U;
        std::uintptr_t cur_gb = 0U;
        __try {
            cur_sim = *reinterpret_cast<const std::uintptr_t*>(linked_comp32_ + kOffsetDtSim);
            if (ptr_looks_valid(cur_sim)) {
                cur_gb = *reinterpret_cast<const std::uintptr_t*>(cur_sim + kOffsetSimGearbox);
            }
        } __except (EXCEPTION_EXECUTE_HANDLER) {
            cur_sim = 0U;
            cur_gb = 0U;
        }
        if (cur_sim == linked_dt_sim_ && cur_gb == linked_gb_) {
            return;
        }
        // DrivetrainSim / BaseGearbox pointer changed -> fall through and refresh link!
        linked_dt_sim_ = 0U;
        linked_gb_ = 0U;
    }

    // Throttle VirtualQuery re-validation for EV / partial links (e.g., linked_gb_ == 0):
    // retry quickly (every 8 ticks) for the first 10 attempts right after spawn/reload, then
    // back off to every 60 ticks for true electric vehicles that have no BaseGearbox.
    if (linked_veh_ptr_ != 0U && linked_comp32_ != 0U && linked_cwheels_[0] != 0U &&
        ecs_refresh_countdown_ > 0U) {
        --ecs_refresh_countdown_;
        return;
    }
    if (linked_gb_ == 0U && gb_fast_retries_ < 10U) {
        ++gb_fast_retries_;
        ecs_refresh_countdown_ = 8U;
    } else {
        ecs_refresh_countdown_ = 60U;
    }

    const std::uintptr_t ped_slot = resolve_rva(module_base_, kRvaGLocalPed);
    if (!ped_slot_verified_) {
        if (!is_readable_memory(ped_slot, sizeof(std::uintptr_t))) {
            clear_ecs_link(false);
            return;
        }
        ped_slot_verified_ = true;
    }
    const std::uintptr_t ped = *reinterpret_cast<const std::uintptr_t*>(ped_slot);
    if (!ptr_looks_valid(ped)) {
        cached_ped_ptr_ = 0U;
        clear_ecs_link(false);
        return;
    }
    if (ped != cached_ped_ptr_) {
        if (!is_readable_memory(ped + kOffsetEntityEcsHandle, sizeof(std::uint32_t))) {
            cached_ped_ptr_ = 0U;
            clear_ecs_link(false);
            return;
        }
        cached_ped_ptr_ = ped;
    }
    std::uint32_t ped_ecs_id = 0U;
    if (!try_read_u32_seh(ped + kOffsetEntityEcsHandle, ped_ecs_id) ||
        (ped_ecs_id & kEcsHandleMask) != kEcsPedTag) {
        cached_ped_ptr_ = 0U;
        clear_ecs_link(false);
        return;
    }

    const auto ped_get_veh =
        reinterpret_cast<PedGetVehicleFn>(resolve_rva(module_base_, kRvaPedGetVehicle));
    const std::uintptr_t veh = ped_get_veh(ped_ecs_id);
    if (!ptr_looks_valid(veh)) {
        clear_ecs_link(false);
        return;
    }

    // Double-check if veh is already completely linked after resolving veh pointer.
    if (veh == linked_veh_ptr_ && linked_comp32_ != 0U && linked_cwheels_[0] != 0U &&
        linked_gb_ != 0U) {
        return;
    }

    if (!is_readable_memory(veh + kOffsetEntityEcsHandle, sizeof(std::uint32_t))) {
        clear_ecs_link(false);
        return;
    }

    const std::uint32_t veh_handle =
        *reinterpret_cast<const std::uint32_t*>(veh + kOffsetEntityEcsHandle);
    if ((veh_handle & kEcsHandleMask) != kEcsVehicleTag) {
        clear_ecs_link(false);
        return;
    }
    const std::size_t ent_idx = static_cast<std::size_t>(veh_handle & kEcsInvalidIndexMask);

    const std::uintptr_t stride_addr = resolve_rva(module_base_, kRvaVehCompStride);
    const std::uintptr_t map_addr = resolve_rva(module_base_, kRvaVehCompMap);
    const std::uintptr_t pools_addr = resolve_rva(module_base_, kRvaVehCompPools);
    if (!is_readable_memory(stride_addr, sizeof(std::uint32_t)) ||
        !is_readable_memory(map_addr, sizeof(std::uintptr_t)) ||
        !is_readable_memory(pools_addr, sizeof(std::uintptr_t))) {
        clear_ecs_link(false);
        return;
    }

    const std::size_t stride = *reinterpret_cast<const std::uint32_t*>(stride_addr);
    const std::uintptr_t comp_map = *reinterpret_cast<const std::uintptr_t*>(map_addr);
    const std::uintptr_t comp_pools = *reinterpret_cast<const std::uintptr_t*>(pools_addr);
    if (stride == 0U || stride > 0x400U || kEcsDrivetrainComponentId >= stride ||
        !ptr_looks_valid(comp_map) || !ptr_looks_valid(comp_pools)) {
        clear_ecs_link(false);
        return;
    }

    const std::uintptr_t slot_addr =
        comp_map + (ent_idx * stride + static_cast<std::size_t>(kEcsDrivetrainComponentId)) * 2U;
    if (!is_readable_memory(slot_addr, sizeof(std::uint16_t))) {
        clear_ecs_link(false);
        return;
    }
    const std::uint16_t slot = *reinterpret_cast<const std::uint16_t*>(slot_addr);
    if (slot == 0xFFFFU) {
        clear_ecs_link(false);
        return;
    }

    const std::uintptr_t pool_entry =
        comp_pools + static_cast<std::size_t>(kEcsDrivetrainComponentId) * 16U;
    if (!is_readable_memory(pool_entry, 16U)) {
        clear_ecs_link(false);
        return;
    }
    const std::uintptr_t pool_base = *reinterpret_cast<const std::uintptr_t*>(pool_entry);
    const std::size_t elem_size = *reinterpret_cast<const std::size_t*>(pool_entry + 8U);
    if (!ptr_looks_valid(pool_base) || elem_size <= kOffsetDtSim + 8U || elem_size > 0x10000U) {
        clear_ecs_link(false);
        return;
    }

    const std::uintptr_t comp32 = pool_base + static_cast<std::size_t>(slot) * elem_size;
    if (!ptr_looks_valid(comp32) || !is_readable_memory(comp32, kOffsetDtSim + 8U)) {
        clear_ecs_link(false);
        return;
    }
    const std::uintptr_t owner =
        *reinterpret_cast<const std::uintptr_t*>(comp32 + kOffsetDtOwner) & ~std::uintptr_t{0xFU};
    if (owner != veh) {
        clear_ecs_link(false);
        return;
    }

    std::uintptr_t dt_sim_out = 0U;
    std::uintptr_t gb_out = 0U;
    const std::uintptr_t sim = *reinterpret_cast<const std::uintptr_t*>(comp32 + kOffsetDtSim);
    if (ptr_looks_valid(sim) && is_readable_memory(sim, sizeof(std::uintptr_t)) &&
        *reinterpret_cast<const std::uintptr_t*>(sim) ==
            resolve_rva(module_base_, kRvaDrivetrainSimVtable) &&
        is_readable_memory(sim + kOffsetSimGearbox, sizeof(std::uintptr_t))) {
        dt_sim_out = sim;
        const std::uintptr_t gb_raw =
            *reinterpret_cast<const std::uintptr_t*>(sim + kOffsetSimGearbox);
        if (ptr_looks_valid(gb_raw) && is_readable_memory(gb_raw, kOffsetGbElectricFlag + 1U)) {
            const std::int32_t gears =
                *reinterpret_cast<const std::int32_t*>(gb_raw + kOffsetGbGears);
            const std::int32_t first =
                *reinterpret_cast<const std::int32_t*>(gb_raw + kOffsetGbFirst);
            const std::uint8_t is_elec =
                *reinterpret_cast<const std::uint8_t*>(gb_raw + kOffsetGbElectricFlag);
            if (is_elec != 1U && gears >= 2 && gears <= 16 && first >= 0 && first < gears) {
                gb_out = gb_raw;
            }
        }
    }

    // Preserve valid gb/dt_sim across transient physics-thread updates for the same vehicle.
    if (veh == linked_veh_ptr_ && comp32 == linked_comp32_) {
        if (dt_sim_out == 0U && linked_dt_sim_ != 0U) {
            dt_sim_out = linked_dt_sim_;
        }
        if (gb_out == 0U && linked_gb_ != 0U) {
            gb_out = linked_gb_;
        }
    }

    // Cache validated CWheel* pointers once per ECS refresh (eliminates per-tick VirtualQuery).
    std::uintptr_t cw_ptrs[4]{};
    std::uint32_t diag_num_wheels = 0U;
    std::uintptr_t diag_wheel_arr = 0U;
    if (is_readable_memory(comp32 + kOffsetDtNumWheels, sizeof(std::uint32_t) + sizeof(std::uintptr_t))) {
        const std::uint32_t num_wheels =
            *reinterpret_cast<const std::uint32_t*>(comp32 + kOffsetDtNumWheels);
        const std::uintptr_t wheel_arr =
            *reinterpret_cast<const std::uintptr_t*>(comp32 + kOffsetDtWheelArray);
        diag_num_wheels = num_wheels;
        diag_wheel_arr = wheel_arr;
        if (num_wheels == 4U && ptr_looks_valid(wheel_arr) &&
            is_readable_memory(wheel_arr, 4U * sizeof(std::uintptr_t))) {
            bool all_ok = true;
            for (std::size_t i = 0; i < 4U; ++i) {
                const std::uintptr_t cw = reinterpret_cast<const std::uintptr_t*>(wheel_arr)[i];
                if (!ptr_looks_valid(cw) ||
                    !is_readable_memory(cw, kOffsetCWheelWaterDepth + sizeof(float))) {
                    all_ok = false;
                    break;
                }
                cw_ptrs[i] = cw;
            }
            if (!all_ok) {
                for (auto& p : cw_ptrs) {
                    p = 0U;
                }
            }
        }
    }

    // Preserve validated CWheel* array for same veh/comp32 if a transient read returned 0.
    if (veh == linked_veh_ptr_ && comp32 == linked_comp32_ &&
        cw_ptrs[0] == 0U && linked_cwheels_[0] != 0U) {
        for (std::size_t i = 0; i < 4U; ++i) {
            cw_ptrs[i] = linked_cwheels_[i];
        }
    }

    const bool changed = (veh != linked_veh_ptr_ || comp32 != linked_comp32_ ||
                          cw_ptrs[0] != linked_cwheels_[0] || gb_out != linked_gb_);
    linked_veh_ptr_ = veh;
    linked_comp32_ = comp32;
    linked_dt_sim_ = dt_sim_out;
    linked_gb_ = gb_out;
    for (std::size_t i = 0; i < 4U; ++i) {
        linked_cwheels_[i] = cw_ptrs[i];
    }
    g_hooks.player_veh.store(veh, std::memory_order_release);
    g_hooks.player_comp32.store(comp32, std::memory_order_release);
    g_hooks.player_cwheel0.store(cw_ptrs[0], std::memory_order_release);
    g_hooks.player_gb.store(gb_out, std::memory_order_release);

    if (changed) {
        m3_diag_logged_ = false;
        gb_diag_logged_ = false;
        if (gb_out != 0U) {
            gb_fast_retries_ = 0U;
        }
        char buf[240]{};
        if (cw_ptrs[0] == 0U) {
            std::snprintf(buf,
                          sizeof(buf),
                          "ECS drivetrain linked: veh=0x%llX comp32=0x%llX cw0=0x0 nw=%u arr=0x%llX gb=0x%llX",
                          static_cast<unsigned long long>(veh),
                          static_cast<unsigned long long>(comp32),
                          static_cast<unsigned>(diag_num_wheels),
                          static_cast<unsigned long long>(diag_wheel_arr),
                          static_cast<unsigned long long>(gb_out));
        } else {
            std::snprintf(buf,
                          sizeof(buf),
                          "ECS drivetrain linked: veh=0x%llX comp32=0x%llX cw0=0x%llX gb=0x%llX",
                          static_cast<unsigned long long>(veh),
                          static_cast<unsigned long long>(comp32),
                          static_cast<unsigned long long>(cw_ptrs[0]),
                          static_cast<unsigned long long>(gb_out));
        }
        log(LogLevel::Info, buf);
    }
}

bool ViseGameAdapter::initialize(const void* vise_host_api) noexcept {
    const vise_host_api_v1* host = as_host_api(vise_host_api);
    if (host == nullptr || host->abi_major != VISE_ABI_MAJOR) {
        return false;
    }
    api_ = vise_host_api;
    module_base_ = 0U;
    module_size_ = 0ULL;
    if (pending_spawn_req_id_ != 0U && host != nullptr) {
        (void)::vise::spawn::create_release(::vise::Host(host), pending_spawn_req_id_);
        pending_spawn_req_id_ = 0U;
    }
    pending_spawn_ticks_ = 0U;

    if (handling_override_active_ && host != nullptr) {
        const ::vise::NativeHandle prev_vh{handling_veh_lo_, handling_veh_hi_};
        (void)::vise::vehicle::reset_handling(::vise::Host(host), prev_vh);
        handling_override_active_ = false;
        handling_veh_lo_ = 0ULL;
        handling_veh_hi_ = 0ULL;
    }
    has_prev_wheel_comp_ = false;
    cwheel_live_ = false;
    kerb_crash_state_ = {};
    last_kerb_crash_ = {};
    last_offroad_factor_ = 0.0f;
    last_wet_factor_ = 0.0f;
    last_surface_label_ = nullptr;
    last_aero_downforce_n_ = 0.0f;

    hud_handle_id_ = 0U;
    hud_handle_gen_ = 0U;
    cached_snap_ = VehicleSnapshot{};
    cached_snap_valid_ = false;
    tick_counter_ = 0ULL;
    sim_time_accum_s_ = 0.0;
    last_veh_handle_lo_ = 0ULL;
    last_veh_handle_hi_ = 0ULL;
    last_model_hash64_ = 0ULL;
    last_vehicle_class_ = 0U;
    has_prev_kinematics_ = false;
    cached_ped_ptr_ = 0U;
    ped_slot_verified_ = false;
    passenger_seat_countdown_ = 0U;
    m3_stale_ticks_ = 0U;
    last_m3_tel_ = LiveSubstepTireTelemetry{};
    std::memset(&last_tire_params_, 0, sizeof(last_tire_params_));
    has_last_tire_params_ = false;
    last_m3_substep_count_ = 0ULL;
    last_m3_substep_hz_ = 0.0f;
    last_m3_front_fz_n_ = 0.0f;
    m3_diag_logged_ = false;
    clear_ecs_link(true);
    pending_spawn_req_id_ = 0U;
    pending_spawn_ticks_ = 0U;
    pending_spawn_label_[0] = '\0';
    was_glancing_ = false;
    hud_has_data_.store(false, std::memory_order_release);
    driving_hud_has_data_.store(false, std::memory_order_release);
    hud_show_driving_.store(false, std::memory_order_release);
    mod_menu_open_.store(false, std::memory_order_release);
    toast_visible_.store(false, std::memory_order_release);
    trace_local_.clear();
    trace_seqlock_.write(trace_local_);
    disarmed_veh_lo_ = 0ULL;

    // Publish initialized_ with release ordering BEFORE register_hud so the overlay render thread
    // sees all reset fields cleanly on its very first callback.
    initialized_.store(true, std::memory_order_release);

    if (host_has_capability(host, "overlay_draw") &&
        host_has_slot(host, offsetof(vise_host_api_v1, register_hud), sizeof(host->register_hud)) &&
        host->register_hud != nullptr) {
        vise_handle_t handle{};
        if (host->register_hud(host->ctx, &on_hud_draw_callback, this, &handle) == VISE_OK &&
            vise_handle_valid(handle)) {
            hud_handle_id_ = handle.id;
            hud_handle_gen_ = handle.generation;
        }
    }

    pe_verified_ = verify_pe_timestamp();
    g_hooks.drivetrain_sim_vtable.store(
        pe_verified_ ? resolve_rva(module_base_, kRvaDrivetrainSimVtable) : 0U,
        std::memory_order_release);
    install_verified_hooks();

    char msg[256]{};
    std::snprintf(msg,
                  sizeof(msg),
                  "ViseGameAdapter initialized (ABI %u.%u, pe_verified=%d, hud=%d, natives=%d, hooks=%d, mode=%u).",
                  static_cast<unsigned>(host->abi_major),
                  static_cast<unsigned>(host->abi_minor),
                  pe_verified_ ? 1 : 0,
                  (hud_handle_id_ != 0U) ? 1 : 0,
                  natives_supported_ ? 1 : 0,
                  hooks_supported_ ? 1 : 0,
                  static_cast<unsigned>(max_mode_));
    log(LogLevel::Info, msg);
    return true;
}

void ViseGameAdapter::shutdown() noexcept {
    // Store initialized_ = false with release ordering BEFORE unregister_hud / uninstall_verified_hooks!
    if (!initialized_.exchange(false, std::memory_order_acq_rel)) {
        return;
    }
    set_live_ffb_sink(nullptr, nullptr);
    clear_ecs_link(true);
    uninstall_verified_hooks();
    const vise_host_api_v1* host = as_host_api(api_);
    if (hud_handle_id_ != 0U &&
        host_has_slot(host, offsetof(vise_host_api_v1, unregister_hud), sizeof(host->unregister_hud)) &&
        host->unregister_hud != nullptr) {
        const vise_handle_t handle{hud_handle_id_, hud_handle_gen_};
        (void)host->unregister_hud(host->ctx, handle);
    }

    if (pending_spawn_req_id_ != 0U && host != nullptr) {
        (void)::vise::spawn::create_release(::vise::Host(host), pending_spawn_req_id_);
        pending_spawn_req_id_ = 0U;
    }
    pending_spawn_ticks_ = 0U;

    if (handling_override_active_ && host != nullptr) {
        const ::vise::NativeHandle prev_vh{handling_veh_lo_, handling_veh_hi_};
        (void)::vise::vehicle::reset_handling(::vise::Host(host), prev_vh);
        handling_override_active_ = false;
        handling_veh_lo_ = 0ULL;
        handling_veh_hi_ = 0ULL;
    }
    has_prev_wheel_comp_ = false;
    cwheel_live_ = false;
    kerb_crash_state_ = {};
    last_kerb_crash_ = {};
    last_offroad_factor_ = 0.0f;
    last_wet_factor_ = 0.0f;
    last_surface_label_ = nullptr;
    last_aero_downforce_n_ = 0.0f;
    cached_ped_ptr_ = 0U;
    ped_slot_verified_ = false;
    has_last_tire_params_ = false;
    last_m3_tel_ = LiveSubstepTireTelemetry{};
    m3_stale_ticks_ = 0U;

    hud_handle_id_ = 0U;
    hud_handle_gen_ = 0U;
    hud_has_data_.store(false, std::memory_order_release);
    driving_hud_has_data_.store(false, std::memory_order_release);
    hud_show_driving_.store(false, std::memory_order_release);
    mod_menu_open_.store(false, std::memory_order_release);
    toast_visible_.store(false, std::memory_order_release);
    hud_seqlock_.write(HudDrawList{});
    driving_hud_seqlock_.write(DrivingHudState{});
    mod_menu_seqlock_.write(ModMenuState{});
    toast_seqlock_.write(ToastBannerState{});
    trace_local_.clear();
    trace_seqlock_.write(trace_local_);
    disarmed_veh_lo_ = 0ULL;
    cached_snap_ = VehicleSnapshot{};
    cached_snap_valid_ = false;
    loadout_active_ = false;
    loadout_idx_ = 0U;
    loadout_phase_ = 0U;
    loadout_phase_ticks_ = 0U;
    restock_active_ = false;
    restock_step_ = 0U;
    restock_wait_ticks_ = 0U;
    sniper_jet_active_ = false;
    sniper_jet_phase_ = 0U;
    sniper_jet_ticks_ = 0U;
    airport_tp_active_ = false;
    airport_tp_phase_ = 0U;
    airport_tp_ticks_ = 0U;
    heli_kit_active_ = false;
    heli_kit_phase_ = 0U;
    heli_kit_ticks_ = 0U;
    caps_ = AdapterCaps::None;
    max_mode_ = PhysicsMode::ShadowTelemetry;
    pe_verified_ = false;
    hooks_supported_ = false;
    natives_supported_ = false;
    module_base_ = 0U;
    module_size_ = 0ULL;
    api_ = nullptr;
}

void ViseGameAdapter::begin_tick(double dt_s,
                                 float nominal_mass_kg,
                                 float front_weight_bias) noexcept {
    cached_snap_ = VehicleSnapshot{};
    cached_snap_valid_ = false;

    if (!initialized_.load(std::memory_order_acquire)) {
        hud_show_driving_.store(false, std::memory_order_release);
        return;
    }
    g_hooks.last_tick_us.store(steady_now_us(), std::memory_order_relaxed);

    const float safe_dt =
        (std::isfinite(dt_s) && dt_s > 0.0) ? static_cast<float>(std::min(dt_s, 0.1)) : 0.0f;
    sim_time_accum_s_ += static_cast<double>(safe_dt);
    ++tick_counter_;

    const vise_host_api_v1* host = as_host_api(api_);
    if (host == nullptr) {
        hud_show_driving_.store(false, std::memory_order_release);
        return;
    }

    // Re-check natives availability in case VISE activated natives after plugin init.
    if (!natives_supported_) {
        natives_supported_ = host_has_capability(host, "natives");
    }
    if (!natives_supported_) {
        hud_show_driving_.store(false, std::memory_order_release);
        return;
    }

    const ::vise::game::NativeInvoker inv(host);
    if (!inv.ready()) {
        hud_show_driving_.store(false, std::memory_order_release);
        return;
    }

    if (pending_spawn_req_id_ != 0U) {
        poll_pending_spawn();
    }
    if (loadout_active_) {
        poll_pending_loadout();
    }
    if (restock_active_) {
        poll_pending_restock();
    }
    if (sniper_jet_active_) {
        poll_pending_sniper_jet();
    }
    if (airport_tp_active_) {
        poll_pending_airport_jet();
    }
    if (heli_kit_active_) {
        poll_pending_heli_kit();
    }

    auto teardown_on_exit = [&]() noexcept {
        if (handling_override_active_) {
            (void)::vise::vehicle::reset_handling(
                ::vise::Host(host), ::vise::NativeHandle{handling_veh_lo_, handling_veh_hi_});
            handling_override_active_ = false;
            handling_veh_lo_ = 0ULL;
            handling_veh_hi_ = 0ULL;
        }
        has_prev_kinematics_ = false;
        has_prev_wheel_comp_ = false;
        cwheel_live_ = false;
        cached_is_driver_ = false;
        cached_fpv_active_ = false;
        cached_handbrake_on_ = false;
        last_aero_downforce_n_ = 0.0f;
        kerb_crash_state_ = {};
        last_kerb_crash_ = {};
        last_offroad_factor_ = 0.0f;
        last_wet_factor_ = 0.0f;
        last_surface_label_ = nullptr;
        last_veh_handle_lo_ = 0ULL;
        last_veh_handle_hi_ = 0ULL;
        disarmed_veh_lo_ = 0ULL;
        left_blinker_on_ = false;
        right_blinker_on_ = false;
        last_model_hash64_ = 0ULL;
        last_vehicle_class_ = 0U;
        cached_vehicle_excluded_ = false;
        last_m3_substep_count_ = 0ULL;
        last_m3_substep_hz_ = 0.0f;
        last_m3_front_fz_n_ = 0.0f;
        last_m3_tel_ = LiveSubstepTireTelemetry{};
        m3_stale_ticks_ = 0U;
        passenger_seat_countdown_ = 0U;
        m3_diag_logged_ = false;
        clear_ecs_link(true);
    };

    // Direct 50 ns ECS continuity probe (kRvaGLocalPed -> ped + 0x9C -> PedGetVehicle).
    // Eliminates per-tick and 12-tick burst synchronous VISE invoke_native() hitches.
    bool ecs_probe_ok = false;
    std::uintptr_t probed_veh_ptr = 0U;
    if (pe_verified_ && ped_get_veh_verified_ && module_base_ != 0U) {
        const std::uintptr_t ped_slot = resolve_rva(module_base_, kRvaGLocalPed);
        if (!ped_slot_verified_) {
            ped_slot_verified_ = is_readable_memory(ped_slot, sizeof(std::uintptr_t));
        }
        if (ped_slot_verified_) {
            const std::uintptr_t ped_ptr = *reinterpret_cast<const std::uintptr_t*>(ped_slot);
            if (ptr_looks_valid(ped_ptr)) {
                bool ped_ok = (ped_ptr == cached_ped_ptr_);
                if (!ped_ok) {
                    ped_ok = is_readable_memory(ped_ptr + kOffsetEntityEcsHandle,
                                                sizeof(std::uint32_t));
                    cached_ped_ptr_ = ped_ok ? ped_ptr : 0U;
                }
                if (ped_ok) {
                    std::uint32_t ped_ecs_id = 0U;
                    if (try_read_u32_seh(ped_ptr + kOffsetEntityEcsHandle, ped_ecs_id) &&
                        (ped_ecs_id & kEcsHandleMask) == kEcsPedTag) {
                        const auto ped_get_veh = reinterpret_cast<PedGetVehicleFn>(
                            resolve_rva(module_base_, kRvaPedGetVehicle));
                        const std::uintptr_t vptr = ped_get_veh(ped_ecs_id);
                        probed_veh_ptr = ptr_looks_valid(vptr) ? vptr : 0U;
                        ecs_probe_ok = true;
                    } else {
                        cached_ped_ptr_ = 0U;
                    }
                }
            } else {
                cached_ped_ptr_ = 0U;
                ecs_probe_ok = true;
                probed_veh_ptr = 0U;
            }
        }
    }

    // 0-native instant on-foot / vehicle-exit path.
    if (ecs_probe_ok && probed_veh_ptr == 0U) {
        if (last_veh_handle_lo_ != 0ULL || linked_veh_ptr_ != 0U || cached_is_driver_) {
            teardown_on_exit();
        }
        cached_snap_.tick_id = tick_counter_;
        cached_snap_.sim_time_s = sim_time_accum_s_;
        cached_snap_.in_vehicle = false;
        cached_snap_.is_player_driving = false;
        cached_snap_valid_ = true;
        hud_show_driving_.store(false, std::memory_order_release);
        return;
    }

    // Non-car vehicle (plane, helicopter, boat, jetski, bike, bicycle, train):
    // Keep all wheel/physics/FFB/audio/HUD hooks sleeping!
    if (ecs_probe_ok && probed_veh_ptr != 0U && probed_veh_ptr == linked_veh_ptr_ &&
        cached_vehicle_excluded_) {
        cached_snap_.tick_id = tick_counter_;
        cached_snap_.sim_time_s = sim_time_accum_s_;
        cached_snap_.in_vehicle = false;
        cached_snap_.is_player_driving = false;
        cached_snap_valid_ = true;
        hud_show_driving_.store(false, std::memory_order_release);
        return;
    }

    // Passenger in same vehicle: check seat via native only every 30 ticks.
    if (ecs_probe_ok && probed_veh_ptr != 0U && probed_veh_ptr == linked_veh_ptr_ &&
        !cached_is_driver_ && passenger_seat_countdown_ > 0U) {
        --passenger_seat_countdown_;
        cached_snap_.tick_id = tick_counter_;
        cached_snap_.sim_time_s = sim_time_accum_s_;
        cached_snap_.vehicle_entity_id = static_cast<std::uint32_t>(last_veh_handle_lo_ & 0xFFFFFFFFULL);
        cached_snap_.model_hash = static_cast<std::uint32_t>(last_model_hash64_ & 0xFFFFFFFFULL);
        cached_snap_.in_vehicle = true;
        cached_snap_.is_player_driving = false;
        cached_snap_valid_ = true;
        hud_show_driving_.store(false, std::memory_order_release);
        return;
    }

    // Spin-retry m3_tel_seqlock up to 4 times so transient physics-thread writes never stall.
    LiveSubstepTireTelemetry m3t_read{};
    bool m3t_read_ok = false;
    if (hook_tire_id_ != 0U) {
        for (int attempt = 0; attempt < 4; ++attempt) {
            if (g_hooks.m3_tel_seqlock.try_read(m3t_read)) {
                m3t_read_ok = true;
                break;
            }
        }
    }

    const bool zero_native_driving =
        ecs_probe_ok && probed_veh_ptr != 0U && probed_veh_ptr == linked_veh_ptr_ &&
        !cached_vehicle_excluded_ &&
        cached_is_driver_ && linked_cwheels_[0] != 0U && last_veh_handle_lo_ != 0ULL &&
        hook_tire_id_ != 0U &&
        (last_m3_tel_.has_sim_kinematics || (m3t_read_ok && m3t_read.has_sim_kinematics));

    bool is_driver = cached_is_driver_;
    bool fpv_active = cached_fpv_active_;
    bool handbrake_on = false;
    bool on_all_wheels = true;
    ::vise::NativeHandle vh{last_veh_handle_lo_, last_veh_handle_hi_};
    bool have_direct_kin = false;
    bool m3_is_fresh = false;
    VehicleSnapshot snap{};

    if (zero_native_driving) {
        // ZERO invoke_native() calls on the active driving path!
        if (m3t_read_ok && m3t_read.hit_count > last_m3_substep_count_) {
            last_m3_substep_count_ = m3t_read.hit_count;
            m3_is_fresh = true;
            if (m3t_read.substep_dt > 1e-5f) {
                last_m3_substep_hz_ = 1.0f / m3t_read.substep_dt;
            }
            last_m3_front_fz_n_ = 0.5f * (m3t_read.fz_n[0] + m3t_read.fz_n[1]);
            if (m3t_read.has_sim_kinematics) {
                last_m3_tel_ = m3t_read;
                m3_stale_ticks_ = 0U;
            }
        } else if (!last_m3_tel_.has_sim_kinematics && m3t_read_ok && m3t_read.has_sim_kinematics) {
            last_m3_tel_ = m3t_read;
            m3_stale_ticks_ = 0U;
        } else {
            ++m3_stale_ticks_;
        }

        const std::uint64_t now_us = steady_now_us();
        const std::uint64_t cabin_us = g_hooks.last_cabin_hook_us.load(std::memory_order_relaxed);
        fpv_active = (cabin_us != 0ULL && now_us >= cabin_us && (now_us - cabin_us) <= 250000ULL);
        cached_fpv_active_ = fpv_active;
        handbrake_on = false;
        cached_handbrake_on_ = false;
        have_direct_kin = last_m3_tel_.has_sim_kinematics;
    } else {
        // Entry / vehicle-switch / passenger seat re-check / non-4-wheel fallback path.
        const auto player = ::vise::game::Player::local(inv);
        const auto ped = player.ped();
        if (!ped.valid() || !ped.exists()) {
            teardown_on_exit();
            hud_show_driving_.store(false, std::memory_order_release);
            return;
        }

        const auto veh = player.current_vehicle(false);
        if (!veh.valid() || !veh.exists()) {
            teardown_on_exit();
            cached_snap_.tick_id = tick_counter_;
            cached_snap_.sim_time_s = sim_time_accum_s_;
            cached_snap_.in_vehicle = false;
            cached_snap_.is_player_driving = false;
            cached_snap_valid_ = true;
            hud_show_driving_.store(false, std::memory_order_release);
            return;
        }

        vh = veh.handle();
        const bool same_vehicle = (vh.lo == last_veh_handle_lo_ && vh.hi == last_veh_handle_hi_);
        if (!same_vehicle) {
            if (handling_override_active_) {
                (void)::vise::vehicle::reset_handling(
                    ::vise::Host(host), ::vise::NativeHandle{handling_veh_lo_, handling_veh_hi_});
                handling_override_active_ = false;
                handling_veh_lo_ = 0ULL;
                handling_veh_hi_ = 0ULL;
            }
            has_prev_kinematics_ = false;
            has_prev_wheel_comp_ = false;
            cwheel_live_ = false;
            last_aero_downforce_n_ = 0.0f;
            kerb_crash_state_ = {};
            last_kerb_crash_ = {};
            last_offroad_factor_ = 0.0f;
            last_wet_factor_ = 0.0f;
            last_surface_label_ = nullptr;
            last_m3_substep_count_ = 0ULL;
            last_m3_substep_hz_ = 0.0f;
            last_m3_front_fz_n_ = 0.0f;
            last_m3_tel_ = LiveSubstepTireTelemetry{};
            m3_stale_ticks_ = 0U;
            m3_diag_logged_ = false;
            filtered_accel_local_ = {};
            filtered_omega_local_ = {};
            clear_ecs_link(true);
            last_veh_handle_lo_ = vh.lo;
            last_veh_handle_hi_ = vh.hi;
            cached_vehicle_excluded_ = false;
        }

        if (!same_vehicle || last_model_hash64_ == 0ULL) {
            last_model_hash64_ = veh.model_hash();
            last_vehicle_class_ =
                inv.call<std::uint32_t>(::vise::natives::VEHICLE::GET_VEHICLE_CLASS, vh);
            cached_vehicle_excluded_ =
                inv.call<bool>(::vise::natives::VEHICLE::IS_THIS_MODEL_A_PLANE, last_model_hash64_) ||
                inv.call<bool>(::vise::natives::VEHICLE::IS_THIS_MODEL_A_HELI, last_model_hash64_) ||
                inv.call<bool>(::vise::natives::VEHICLE::IS_THIS_MODEL_A_BOAT, last_model_hash64_) ||
                inv.call<bool>(::vise::natives::VEHICLE::_IS_THIS_MODEL_A_JETSKI, last_model_hash64_) ||
                inv.call<bool>(::vise::natives::VEHICLE::IS_THIS_MODEL_A_BIKE, last_model_hash64_) ||
                inv.call<bool>(::vise::natives::VEHICLE::IS_THIS_MODEL_A_BICYCLE, last_model_hash64_) ||
                inv.call<bool>(::vise::natives::VEHICLE::IS_THIS_MODEL_A_TRAIN, last_model_hash64_);
            if (cached_vehicle_excluded_) {
                char ebuf[128]{};
                std::snprintf(
                    ebuf,
                    sizeof(ebuf),
                    "Bypassing non-car vehicle (model=0x%016llX, class=%u) - gta6-sim sleeping.",
                    static_cast<unsigned long long>(last_model_hash64_),
                    last_vehicle_class_);
                log(LogLevel::Info, ebuf);
            }
        }

        if (cached_vehicle_excluded_) {
            clear_ecs_link(true);
            if (ecs_probe_ok && probed_veh_ptr != 0U) {
                linked_veh_ptr_ = probed_veh_ptr;
            }
            cached_is_driver_ = false;
            cached_snap_.tick_id = tick_counter_;
            cached_snap_.sim_time_s = sim_time_accum_s_;
            cached_snap_.in_vehicle = false;
            cached_snap_.is_player_driving = false;
            cached_snap_valid_ = true;
            hud_show_driving_.store(false, std::memory_order_release);
            return;
        }

        const auto driver = inv.call<::vise::NativeHandle>(
            ::vise::natives::VEHICLE::GET_PED_IN_VEHICLE_SEAT, vh, static_cast<std::int32_t>(-1));
        is_driver = ::vise::game::handles_equal(driver, ped.handle());
        cached_is_driver_ = is_driver;
        if (!is_driver) {
            passenger_seat_countdown_ = 30U;
        } else {
            passenger_seat_countdown_ = 0U;
            // Disarm Jason once on driver entry so binoculars/drive-by weapons never pop up on brake.
            if (disarmed_veh_lo_ != vh.lo) {
                std::uint32_t unarmed = inv.call<std::uint32_t>(
                    ::vise::natives::WEAPON::_GET_DEFAULT_UNARMED_WEAPON_HASH, ped.handle());
                if (unarmed == 0U) {
                    unarmed = 0xA2719263U;
                }
                (void)inv.invoke_void(::vise::natives::WEAPON::SET_CURRENT_PED_WEAPON,
                                      ped.handle(),
                                      unarmed,
                                      true,
                                      static_cast<std::int32_t>(0),
                                      false,
                                      false,
                                      static_cast<std::int32_t>(4));
                // Clear stolen / alarm / crime-response flags once on driver entry so cars
                // never trigger stolen-vehicle alerts or alarms while testing/driving.
                (void)inv.invoke_void(::vise::natives::VEHICLE::SET_VEHICLE_IS_STOLEN, vh, false);
                (void)inv.invoke_void(::vise::natives::VEHICLE::SET_VEHICLE_IS_WANTED, vh, false);
                (void)inv.invoke_void(
                    ::vise::natives::VEHICLE::SET_VEHICLE_HAS_BEEN_OWNED_BY_PLAYER, vh, true);
                (void)inv.invoke_void(
                    ::vise::natives::VEHICLE::SET_VEHICLE_NEEDS_TO_BE_HOTWIRED, vh, false);
                (void)inv.invoke_void(::vise::natives::VEHICLE::_SET_VEHICLE_NEEDS_KEYS, vh, false);
                (void)inv.invoke_void(::vise::natives::VEHICLE::SET_VEHICLE_ALARM, vh, false);
                (void)inv.invoke_void(::vise::natives::VEHICLE::_STOP_VEHICLE_ALARM, vh);
                (void)inv.invoke_void(
                    ::vise::natives::VEHICLE::_SET_VEHICLE_CRIME_RESPONSE_DISABLED, vh, true);
                disarmed_veh_lo_ = vh.lo;
            }
        }

        handbrake_on = inv.call<bool>(::vise::natives::VEHICLE::_IS_VEHICLE_HANDBRAKE_ON, vh);
        fpv_active = inv.call<bool>(
            ::vise::natives::CAMERA::IS_FIRST_PERSON_CAMERA_ACTIVE, false, false, false);
        cached_handbrake_on_ = handbrake_on;
        cached_fpv_active_ = fpv_active;

        if (same_vehicle && m3t_read_ok && m3t_read.hit_count > last_m3_substep_count_ &&
            m3t_read.has_sim_kinematics) {
            last_m3_substep_count_ = m3t_read.hit_count;
            m3_is_fresh = true;
            if (m3t_read.substep_dt > 1e-5f) {
                last_m3_substep_hz_ = 1.0f / m3t_read.substep_dt;
            }
            last_m3_front_fz_n_ = 0.5f * (m3t_read.fz_n[0] + m3t_read.fz_n[1]);
            last_m3_tel_ = m3t_read;
            m3_stale_ticks_ = 0U;
            have_direct_kin = true;
        } else {
            on_all_wheels = cwheel_live_ ? true : veh.is_on_all_wheels();
            const ::vise::Vec3 raw_pos = veh.coords(true);
            const ::vise::Vec3 raw_vel_local = veh.speed_vector(true);
            const ::vise::Vec3 raw_rot_vel =
                inv.call<::vise::Vec3>(::vise::natives::ENTITY::GET_ENTITY_ROTATION_VELOCITY, vh);

            if (is_finite_vec(raw_pos)) {
                snap.world_pos = {raw_pos.x, raw_pos.y, raw_pos.z};
            }
            float qx = 0.0f, qy = 0.0f, qz = 0.0f, qw = 1.0f;
            (void)inv.invoke_void(::vise::natives::ENTITY::GET_ENTITY_QUATERNION, vh, &qx, &qy, &qz, &qw);
            const float q_norm_sq = qx * qx + qy * qy + qz * qz + qw * qw;
            if (std::isfinite(q_norm_sq) && q_norm_sq > 0.5f && q_norm_sq < 1.5f) {
                snap.world_rot = math::Quat{qw, qx, qy, qz}.normalized();
            } else {
                const ::vise::Vec3 raw_rot = veh.rotation_rad(2);
                snap.world_rot =
                    is_finite_vec(raw_rot) ? rage_euler_rad_to_quat(raw_rot) : math::Quat::identity();
            }
            if (is_finite_vec(raw_vel_local)) {
                const math::Vec3 vl{raw_vel_local.x, raw_vel_local.y, raw_vel_local.z};
                snap.linear_vel_world = snap.world_rot.rotate(vl);
            } else {
                const ::vise::Vec3 raw_vel_world = veh.get_velocity(-1);
                if (is_finite_vec(raw_vel_world)) {
                    snap.linear_vel_world = {raw_vel_world.x, raw_vel_world.y, raw_vel_world.z};
                }
            }
            if (is_finite_vec(raw_rot_vel)) {
                const math::Vec3 omega_w{raw_rot_vel.x, raw_rot_vel.y, raw_rot_vel.z};
                const math::Vec3 omega_l = snap.world_rot.conjugate().rotate(omega_w);
                const math::Vec3 clamped_omega{
                    math::clamp(omega_l.x, -15.0f, 15.0f),
                    math::clamp(omega_l.y, -15.0f, 15.0f),
                    math::clamp(omega_l.z, -15.0f, 15.0f),
                };
                constexpr float kOmegaAlpha = 0.5f;
                filtered_omega_local_ =
                    filtered_omega_local_ * (1.0f - kOmegaAlpha) + clamped_omega * kOmegaAlpha;
                snap.angular_vel_local = filtered_omega_local_;
            }
        }
    }

    const std::uint64_t model64 = last_model_hash64_;
    snap.tick_id = tick_counter_;
    snap.sim_time_s = sim_time_accum_s_;
    snap.vehicle_entity_id = static_cast<std::uint32_t>(vh.lo & 0xFFFFFFFFULL);
    snap.model_hash = static_cast<std::uint32_t>(model64 & 0xFFFFFFFFULL);
    snap.in_vehicle = true;
    snap.is_player_driving = is_driver;
    snap.is_first_person = fpv_active;
    snap.handbrake_in = handbrake_on ? 1.0f : 0.0f;

    const bool kinematics_paused = have_direct_kin && (m3_stale_ticks_ >= 6U);
    if (have_direct_kin) {
        snap.world_pos = last_m3_tel_.pos_world;
        snap.world_rot = basis_to_quat(
            last_m3_tel_.right_world, last_m3_tel_.forward_world, last_m3_tel_.up_world);
        if (kinematics_paused) {
            // Game paused / menu open / loading: zero velocities while keeping pose (0 natives!),
            // and reset finite-difference & kerb/crash history so pause/unpause never kicks FFB.
            snap.linear_vel_world = {};
            snap.angular_vel_local = {};
            filtered_omega_local_ = {};
            filtered_accel_local_ = {};
            kerb_crash_state_ = {};
            last_kerb_crash_ = {};
            has_prev_kinematics_ = false;
            g_hooks.crash_impact_jolt.store(0.0f, std::memory_order_relaxed);
        } else {
            snap.linear_vel_world = last_m3_tel_.vel_world;
            const math::Vec3 omega_l = snap.world_rot.conjugate().rotate(last_m3_tel_.omega_world);
            const math::Vec3 clamped_omega{
                math::clamp(omega_l.x, -15.0f, 15.0f),
                math::clamp(omega_l.y, -15.0f, 15.0f),
                math::clamp(omega_l.z, -15.0f, 15.0f),
            };
            constexpr float kOmegaAlpha = 0.55f;
            filtered_omega_local_ =
                filtered_omega_local_ * (1.0f - kOmegaAlpha) + clamped_omega * kOmegaAlpha;
            snap.angular_vel_local = filtered_omega_local_;
        }
    }

    const math::Vec3 v_local = snap.world_rot.conjugate().rotate(snap.linear_vel_world);
    snap.speed_mps = snap.linear_vel_world.length();

    float raw_crash_lat_jolt = 0.0f;
    float raw_crash_fwd_jolt = 0.0f;
    if (kinematics_paused) {
        kerb_crash_state_ = {};
        last_kerb_crash_ = {};
        has_prev_kinematics_ = false;
    } else {
        if (has_prev_kinematics_ && safe_dt > 1e-4f) {
            const math::Vec3 raw_accel_w = (snap.linear_vel_world - prev_vel_world_) / safe_dt;
            const math::Vec3 raw_accel_l = snap.world_rot.conjugate().rotate(raw_accel_w);
            const math::Vec3 clamped_accel_l{
                math::clamp(raw_accel_l.x, -40.0f, 40.0f),
                math::clamp(raw_accel_l.y, -40.0f, 40.0f),
                math::clamp(raw_accel_l.z, -40.0f, 40.0f),
            };
            constexpr float kAlpha = 0.35f;
            filtered_accel_local_ = filtered_accel_local_ * (1.0f - kAlpha) + clamped_accel_l * kAlpha;
            snap.linear_accel_local = filtered_accel_local_;

            // Crash / wall impact shock detection (real collision > 5.2 m/s drop on a non-hitch frame).
            const math::Vec3 dv_loc = v_local - prev_v_local_;
            const float dv_mag = dv_loc.length();
            if (dv_mag > 5.2f && safe_dt < 0.045f) {
                const float shock_mag = math::clamp((dv_mag - 4.2f) / 12.0f, 0.25f, 1.0f);
                const float inv_dv = 1.0f / std::max(dv_mag, 1e-4f);
                raw_crash_lat_jolt = -dv_loc.x * inv_dv * shock_mag;
                raw_crash_fwd_jolt = dv_loc.y * inv_dv * shock_mag;
            }
        }
        prev_vel_world_ = snap.linear_vel_world;
        prev_v_local_ = v_local;
        has_prev_kinematics_ = true;
    }

    // Link ECS drivetrain & read verified 1.0.2.1 CWheel contact/suspension telemetry.
    g_hooks.forward_speed_mps.store(v_local.y, std::memory_order_relaxed);
    if (is_driver) {
        refresh_ecs_vehicle_link();
    } else {
        clear_ecs_link(true);
        if (ecs_probe_ok && probed_veh_ptr != 0U) {
            // Remember passenger vehicle pointer for 30-tick seat-check throttle (hooks remain cleared).
            linked_veh_ptr_ = probed_veh_ptr;
        }
    }

    const float mass_kg = std::max(nominal_mass_kg, 400.0f);
    const float fb = math::clamp(front_weight_bias, 0.25f, 0.75f);
    const float fz_front_stat = 0.5f * mass_kg * kGravity * fb;
    const float fz_rear_stat = 0.5f * mass_kg * kGravity * (1.0f - fb);
    // Longitudinal & lateral weight transfer estimates from filtered local acceleration.
    const float dfz_long = math::clamp(mass_kg * snap.linear_accel_local.y * 0.16f, -0.45f * fz_front_stat, 0.45f * fz_rear_stat);
    const float dfz_lat_f = math::clamp(mass_kg * fb * snap.linear_accel_local.x * 0.22f, -0.70f * fz_front_stat, 0.70f * fz_front_stat);
    const float dfz_lat_r = math::clamp(mass_kg * (1.0f - fb) * snap.linear_accel_local.x * 0.22f, -0.70f * fz_rear_stat, 0.70f * fz_rear_stat);
    const float fz_corner[4] = {
        std::max(100.0f, fz_front_stat - 0.5f * dfz_long - dfz_lat_f),
        std::max(100.0f, fz_front_stat - 0.5f * dfz_long + dfz_lat_f),
        std::max(100.0f, fz_rear_stat + 0.5f * dfz_long - dfz_lat_r),
        std::max(100.0f, fz_rear_stat + 0.5f * dfz_long + dfz_lat_r),
    };

    snap.wheel_count = 4U;
    bool cw_ok = false;
    float max_offroad = 0.0f;
    float offroad_sum = 0.0f;
    float water_sum = 0.0f;
    float wheel_comp[4]{};
    std::uint32_t rep_surface_hash = 0U;
    if (linked_cwheels_[0] != 0U && linked_cwheels_[1] != 0U && linked_cwheels_[2] != 0U &&
        linked_cwheels_[3] != 0U) {
        CWheelTickSample cw_samples[4]{};
        if (try_read_cwheels_seh(linked_cwheels_, cw_samples)) {
            cw_ok = true;
            for (std::size_t i = 0; i < 4U; ++i) {
                const auto& cs = cw_samples[i];
                const bool grounded = (cs.flags & kCWheelFlagGrounded) != 0U;
                const float comp =
                    std::isfinite(cs.raw_comp) ? math::clamp(cs.raw_comp, 0.0f, 0.5f) : 0.0f;
                wheel_comp[i] = comp;
                float comp_vel = 0.0f;
                if (has_prev_wheel_comp_ && safe_dt > 1e-4f) {
                    comp_vel = math::clamp((comp - prev_wheel_comp_[i]) / safe_dt, -6.0f, 6.0f);
                }
                prev_wheel_comp_[i] = comp;

                const float off_c =
                    std::isfinite(cs.offroad) ? math::clamp(cs.offroad, 0.0f, 1.0f) : 0.0f;
                const float wat_c =
                    std::isfinite(cs.water) ? math::clamp(cs.water, 0.0f, 2.0f) : 0.0f;
                max_offroad = std::max(max_offroad, off_c);
                offroad_sum += off_c;
                water_sum += wat_c;
                if (rep_surface_hash == 0U && cs.surf != 0U) {
                    rep_surface_hash = cs.surf;
                }
                const sim::SurfaceProps w_surf = sim::classify_surface(cs.surf, off_c, wat_c, 0.0f);

                snap.wheels[i].grounded = grounded;
                snap.wheels[i].compression = comp;
                snap.wheels[i].compression_vel = comp_vel;
                snap.wheels[i].load_n = grounded ? fz_corner[i] : 0.0f;
                snap.wheels[i].surface_material_id = cs.surf;
                snap.wheels[i].surface_grip_scale = w_surf.grip_scale;
                snap.wheels[i].contact_normal = {0.0f, 0.0f, 1.0f};
            }
            has_prev_wheel_comp_ = true;
        } else {
            // CWheel pointer invalidated (vehicle despawned/reallocated): force immediate ECS re-link.
            for (auto& p : linked_cwheels_) {
                p = 0U;
            }
            ecs_refresh_countdown_ = 0U;
            g_hooks.player_cwheel0.store(0U, std::memory_order_release);
        }
    }
    cwheel_live_ = cw_ok;
    const float offroad_avg = cw_ok ? (0.25f * offroad_sum) : 0.0f;
    const float water_avg = cw_ok ? (0.25f * water_sum) : 0.0f;
    last_offroad_factor_ = cw_ok ? max_offroad : 0.0f;

    // Populate live physics-substep tire telemetry from detour_apply_wheel_tire_force (0x050A4DA0).
    if (is_driver && hook_tire_id_ != 0U) {
        if (!m3_is_fresh && m3t_read_ok && m3t_read.hit_count > last_m3_substep_count_) {
            last_m3_substep_count_ = m3t_read.hit_count;
            m3_is_fresh = true;
            if (m3t_read.substep_dt > 1e-5f) {
                last_m3_substep_hz_ = 1.0f / m3t_read.substep_dt;
            }
            last_m3_front_fz_n_ = 0.5f * (m3t_read.fz_n[0] + m3t_read.fz_n[1]);
            last_m3_tel_ = m3t_read;
            m3_stale_ticks_ = 0U;
        }

        if (last_m3_tel_.hit_count > 0ULL && m3_stale_ticks_ < 6U) {
            const auto& m3t = last_m3_tel_;
            for (std::size_t i = 0; i < 4U; ++i) {
                if (std::isfinite(m3t.radius_m[i]) && m3t.radius_m[i] > 0.12f &&
                    m3t.radius_m[i] < 1.25f) {
                    snap.wheels[i].radius_m = m3t.radius_m[i];
                }
                if ((m3t.wheel_mask & (1U << i)) != 0U) {
                    snap.wheels[i].load_n = m3t.fz_n[i];
                    snap.wheels[i].slip_angle_rad = m3t.slip_angle_rad[i];
                    snap.wheels[i].slip_ratio = m3t.slip_ratio[i];
                    snap.wheels[i].angular_vel_rad_s = m3t.omega_rad_s[i];
                } else {
                    snap.wheels[i].load_n = 0.0f;
                    snap.wheels[i].slip_angle_rad = 0.0f;
                    snap.wheels[i].slip_ratio = 0.0f;
                }
            }
            snap.has_live_tire_sat = true;
            snap.live_mz_left_nm = m3t.mz_sat_nm[0];
            snap.live_mz_right_nm = m3t.mz_sat_nm[1];
            snap.live_front_util = std::max(m3t.friction_util[0], m3t.friction_util[1]);
            snap.live_rear_util = std::max(m3t.friction_util[2], m3t.friction_util[3]);
            snap.live_front_slip_rad =
                (std::abs(m3t.slip_angle_rad[0]) > std::abs(m3t.slip_angle_rad[1]))
                    ? m3t.slip_angle_rad[0]
                    : m3t.slip_angle_rad[1];
            snap.live_rear_slip_rad =
                (std::abs(m3t.slip_angle_rad[2]) > std::abs(m3t.slip_angle_rad[3]))
                    ? m3t.slip_angle_rad[2]
                    : m3t.slip_angle_rad[3];

            if (!m3_diag_logged_ && (m3t.wheel_mask & 0x0FU) == 0x0FU) {
                m3_diag_logged_ = true;
                char m3buf[240]{};
                std::snprintf(
                    m3buf,
                    sizeof(m3buf),
                    "M3LIVE: dt=%.4fs (%.0fHz) scale=%.2f Fz=(%.0f,%.0f,%.0f,%.0f)N R=%.3fm nat0=(%+.0f,%+.0f)N app0=(%+.0f,%+.0f)N",
                    static_cast<double>(m3t.substep_dt),
                    static_cast<double>(last_m3_substep_hz_),
                    static_cast<double>(m3t.sim_cfg_scale),
                    static_cast<double>(m3t.fz_n[0]),
                    static_cast<double>(m3t.fz_n[1]),
                    static_cast<double>(m3t.fz_n[2]),
                    static_cast<double>(m3t.fz_n[3]),
                    static_cast<double>(m3t.radius_m[0]),
                    static_cast<double>(m3t.nat_fy_n[0]),
                    static_cast<double>(m3t.nat_fx_n[0]),
                    static_cast<double>(m3t.app_fy_n[0]),
                    static_cast<double>(m3t.app_fx_n[0]));
                log(LogLevel::Info, m3buf);
            }
        }
    }

    // Unified kerb tug, 22-38 Hz apex curb rumble, bump thump, and directional crash shock.
    if (is_driver && !kinematics_paused) {
        last_kerb_crash_ = sim::evaluate_kerb_and_crash(
            kerb_crash_state_,
            safe_dt,
            snap.speed_mps,
            wheel_comp[0],
            wheel_comp[1],
            wheel_comp[2],
            wheel_comp[3],
            offroad_avg,
            water_avg,
            raw_crash_lat_jolt,
            raw_crash_fwd_jolt);
        g_hooks.crash_impact_jolt.store(last_kerb_crash_.ffb_jolt_norm, std::memory_order_relaxed);
        snap.impact_jolt = last_kerb_crash_.ffb_jolt_norm;
    } else {
        kerb_crash_state_ = {};
        last_kerb_crash_ = {};
        g_hooks.crash_impact_jolt.store(0.0f, std::memory_order_relaxed);
        snap.impact_jolt = 0.0f;
    }

    // Surface classification for HUD badge (nullptr on dry asphalt/concrete) & wet audio spray.
    const float clean_water_avg =
        (cw_ok && water_avg > 0.03f && water_avg < 1.5f) ? water_avg : 0.0f;
    if (cw_ok) {
        const sim::SurfaceProps avg_surf = sim::classify_surface(
            rep_surface_hash, offroad_avg, clean_water_avg, last_kerb_crash_.kerb_activity);
        last_surface_label_ =
            (avg_surf.kind == sim::SurfaceKind::Asphalt ||
             avg_surf.kind == sim::SurfaceKind::Concrete)
                ? nullptr
                : avg_surf.label;
        float wet = (clean_water_avg > 0.03f)
                        ? math::clamp((clean_water_avg - 0.03f) / 0.12f, 0.0f, 1.0f)
                        : 0.0f;
        if (avg_surf.kind == sim::SurfaceKind::WetAsphalt) {
            wet = std::max(wet, 0.35f);
        }
        last_wet_factor_ = (is_driver && snap.speed_mps > 3.0f) ? wet : 0.0f;
    } else {
        last_surface_label_ = nullptr;
        last_wet_factor_ = 0.0f;
    }

    if (!cw_ok) {
        has_prev_wheel_comp_ = false;
        for (std::size_t i = 0; i < 4U; ++i) {
            snap.wheels[i].grounded = on_all_wheels;
            snap.wheels[i].load_n = on_all_wheels ? fz_corner[i] : 0.0f;
            snap.wheels[i].surface_grip_scale = 1.0f;
            snap.wheels[i].contact_normal = {0.0f, 0.0f, 1.0f};
        }
    }

    cached_snap_ = snap;
    cached_snap_valid_ = true;
    hud_show_driving_.store(true, std::memory_order_release);

    if (is_driver) {
        const float live_rpm = g_hooks.native_engine_rpm.load(std::memory_order_relaxed);
        const float live_top = g_hooks.native_top_rpm.load(std::memory_order_relaxed);
        const std::int32_t live_gear = g_hooks.native_engaged_gear.load(std::memory_order_relaxed);
        if (std::isfinite(live_rpm) && live_rpm > 100.0f) {
            cached_snap_.engine_rpm = live_rpm;
        }
        if (std::isfinite(live_top) && live_top > 1500.0f) {
            cached_snap_.engine_redline_rpm = live_top;
        }
        if (live_gear != 0) {
            cached_snap_.current_gear = live_gear;
        }
        if (!gb_diag_logged_ && linked_gb_ != 0U &&
            g_hooks.gb_hook_hits.load(std::memory_order_relaxed) > 0ULL) {
            gb_diag_logged_ = true;
            char gbuf[240]{};
            std::snprintf(
                gbuf,
                sizeof(gbuf),
                "GBDIAG: model=0x%016llX fwd_gears=%d eng=%d cmd=%d nat_rpm=%.0f/%.0f orig_eff=%.2f sync_eff=%.2f",
                static_cast<unsigned long long>(last_model_hash64_),
                static_cast<int>(g_hooks.native_fwd_gears.load(std::memory_order_relaxed)),
                static_cast<int>(live_gear),
                static_cast<int>(g_hooks.target_gear.load(std::memory_order_relaxed)),
                static_cast<double>(live_rpm),
                static_cast<double>(live_top),
                static_cast<double>(g_hooks.native_effective_ratio.load(std::memory_order_relaxed)),
                static_cast<double>(g_hooks.synced_effective_ratio.load(std::memory_order_relaxed)));
            log(LogLevel::Info, gbuf);
        }
    }
}

void ViseGameAdapter::update_driving_hud(const DrivingHudState& state) noexcept {
    driving_hud_seqlock_.write(state);
    driving_hud_has_data_.store(true, std::memory_order_release);
}

void ViseGameAdapter::update_mod_menu_overlay(const ModMenuState& state) noexcept {
    mod_menu_seqlock_.write(state);
    mod_menu_open_.store(state.open, std::memory_order_release);
}

void ViseGameAdapter::update_toast_banner(const char* text) noexcept {
    if (text != nullptr && text[0] != '\0') {
        ToastBannerState tb{};
        config::copy_fixed_str(tb.text, text);
        toast_seqlock_.write(tb);
        toast_visible_.store(true, std::memory_order_release);
    } else {
        toast_visible_.store(false, std::memory_order_release);
    }
}

void ViseGameAdapter::push_input_trace(float throttle,
                                       float brake,
                                       float clutch,
                                       float steer_norm) noexcept {
    const float thr = std::isfinite(throttle) ? math::clamp(throttle, 0.0f, 1.0f) : 0.0f;
    const float brk = std::isfinite(brake) ? math::clamp(brake, 0.0f, 1.0f) : 0.0f;
    const float clu = std::isfinite(clutch) ? math::clamp(clutch, 0.0f, 1.0f) : 0.0f;
    const float str = std::isfinite(steer_norm) ? math::clamp(steer_norm, -1.0f, 1.0f) : 0.0f;

    trace_local_.push(thr, brk, clu, str);
    trace_seqlock_.write(trace_local_);
}

void ViseGameAdapter::clear_input_trace() noexcept {
    trace_local_.clear();
    trace_seqlock_.write(trace_local_);
}

void ViseGameAdapter::set_sequential_mode(bool sequential) noexcept {
    g_hooks.sequential_mode.store(sequential, std::memory_order_relaxed);
}

void ViseGameAdapter::set_steer_lock_scale(float hw_half_range_deg,
                                           float car_max_wheel_deg) noexcept {
    const float hw_half = std::max(hw_half_range_deg, 90.0f);
    const float car_max = std::clamp(car_max_wheel_deg, 90.0f, hw_half);
    g_hooks.steer_lock_scale.store(hw_half / car_max, std::memory_order_relaxed);
}

void ViseGameAdapter::set_gear_lugging_speed(float gear_idle_speed_mps) noexcept {
    const float safe_v =
        std::isfinite(gear_idle_speed_mps) ? std::clamp(gear_idle_speed_mps, 1.0f, 40.0f) : 2.5f;
    g_hooks.gear_idle_speed_mps.store(safe_v, std::memory_order_relaxed);
}

void ViseGameAdapter::set_sim_gear_ratio_sync(float sim_eff_ratio, float sim_max_rpm) noexcept {
    const float safe_eff = (std::isfinite(sim_eff_ratio) && sim_eff_ratio > 0.0f) ? sim_eff_ratio : 0.0f;
    const float safe_max = (std::isfinite(sim_max_rpm) && sim_max_rpm > 1000.0f) ? sim_max_rpm : 0.0f;
    g_hooks.sim_eff_ratio.store(safe_eff, std::memory_order_relaxed);
    g_hooks.sim_max_rpm.store(safe_max, std::memory_order_relaxed);
}

void ViseGameAdapter::set_shift_ignition_cut(bool cut) noexcept {
    g_hooks.shift_ign_cut.store(cut, std::memory_order_relaxed);
}

void ViseGameAdapter::set_live_ffb_sink(LiveFfbSinkFn fn, void* user) noexcept {
    clear_and_drain_live_ffb_sink();
    if (fn != nullptr) {
        g_hooks.live_ffb_user.store(user, std::memory_order_release);
        g_hooks.live_ffb_sink.store(fn, std::memory_order_release);
    }
}

void ViseGameAdapter::set_tire_replace_config(const config::CarConfigPod& car,
                                              bool enabled,
                                              bool use_pacejka,
                                              float tc_slip_limit) noexcept {
    TireHookParams p{};
    std::memset(&p, 0, sizeof(p));
    p.tires = car.tires;
    p.steering = car.steering;
    p.drivetrain = car.drivetrain;
    p.brakes = car.brakes;
    p.aero_cl_a_front = std::isfinite(car.chassis.aero_cl_a_front)
                            ? std::clamp(car.chassis.aero_cl_a_front, 0.0f, 4.0f)
                            : 0.0f;
    p.aero_cl_a_rear = std::isfinite(car.chassis.aero_cl_a_rear)
                           ? std::clamp(car.chassis.aero_cl_a_rear, 0.0f, 4.0f)
                           : 0.0f;
    const float mass_kg = std::max(car.chassis.mass_kg, 400.0f);
    p.mass_kg = mass_kg;
    const float fb = math::clamp(car.chassis.front_weight_bias, 0.25f, 0.75f);
    p.fz_nom_front = 0.5f * mass_kg * kGravity * fb;
    p.fz_nom_rear = 0.5f * mass_kg * kGravity * (1.0f - fb);
    p.tc_slip_limit = std::isfinite(tc_slip_limit) ? std::clamp(tc_slip_limit, 0.0f, 0.50f) : 0.0f;
    p.use_pacejka = use_pacejka;
    p.enabled = enabled && (hook_tire_id_ != 0U) && cached_snap_valid_ &&
                cached_snap_.in_vehicle && cached_snap_.is_player_driving &&
                (linked_cwheels_[0] != 0U);
    if (!has_last_tire_params_ || std::memcmp(&p, &last_tire_params_, sizeof(p)) != 0) {
        std::memcpy(&last_tire_params_, &p, sizeof(p));
        has_last_tire_params_ = true;
        g_hooks.tire_params_seqlock.write(p);
    }
    g_hooks.tire_replace_active.store(p.enabled, std::memory_order_release);
}

float ViseGameAdapter::last_m3_front_slip_ratio() const noexcept {
    if (last_m3_tel_.hit_count == 0ULL || m3_stale_ticks_ >= 6U) {
        return 0.0f;
    }
    const float s0 = std::isfinite(last_m3_tel_.slip_ratio[0]) ? std::abs(last_m3_tel_.slip_ratio[0]) : 0.0f;
    const float s1 = std::isfinite(last_m3_tel_.slip_ratio[1]) ? std::abs(last_m3_tel_.slip_ratio[1]) : 0.0f;
    float peak = std::max(s0, s1);
    if (last_m3_tel_.front_abs_active) {
        // Distinct audible front-tire ABS threshold scrub (below full 1.0 lockup squeal).
        peak = std::max(peak, 0.24f);
    }
    return peak;
}

float ViseGameAdapter::last_m3_rear_slip_ratio() const noexcept {
    if (last_m3_tel_.hit_count == 0ULL || m3_stale_ticks_ >= 6U) {
        return 0.0f;
    }
    const float s2 = std::isfinite(last_m3_tel_.slip_ratio[2]) ? std::abs(last_m3_tel_.slip_ratio[2]) : 0.0f;
    const float s3 = std::isfinite(last_m3_tel_.slip_ratio[3]) ? std::abs(last_m3_tel_.slip_ratio[3]) : 0.0f;
    return std::max(s2, s3);
}

bool ViseGameAdapter::last_m3_abs_active() const noexcept {
    return last_m3_tel_.hit_count > 0ULL && m3_stale_ticks_ < 6U && last_m3_tel_.abs_active;
}

float ViseGameAdapter::native_engine_rpm() const noexcept {
    return g_hooks.native_engine_rpm.load(std::memory_order_relaxed);
}

float ViseGameAdapter::native_top_rpm() const noexcept {
    return g_hooks.native_top_rpm.load(std::memory_order_relaxed);
}

std::int8_t ViseGameAdapter::native_fwd_gear_count() const noexcept {
    return static_cast<std::int8_t>(g_hooks.native_fwd_gears.load(std::memory_order_relaxed));
}

bool ViseGameAdapter::request_spawn_gt3_car() noexcept {
    return request_spawn_vehicle(kModelCometS2Hash64, "Pfister Comet S2 (GT3 RS)");
}

bool ViseGameAdapter::request_spawn_vehicle(std::uint64_t model_hash64,
                                            const char* label) noexcept {
    if (!initialized_.load(std::memory_order_acquire) || pending_spawn_req_id_ != 0U ||
        model_hash64 == 0ULL) {
        return false;
    }
    const vise_host_api_v1* host_raw = as_host_api(api_);
    if (host_raw == nullptr) {
        return false;
    }
    const ::vise::Host host(host_raw);
    const ::vise::game::NativeInvoker inv(host);
    if (!inv.ready()) {
        log(LogLevel::Warn, "Cannot spawn vehicle: VISE natives not ready.");
        return false;
    }

    const auto player = ::vise::game::Player::local(inv);
    const auto ped = player.ped();
    if (!ped.valid() || !ped.exists()) {
        return false;
    }

    const auto cur_veh = player.current_vehicle(false);
    const bool in_veh = cur_veh.valid() && cur_veh.exists();
    const ::vise::game::Entity ref_ent =
        in_veh ? static_cast<::vise::game::Entity>(cur_veh)
               : static_cast<::vise::game::Entity>(ped);

    const ::vise::Vec3 base_pos = ref_ent.coords(true);
    if (!is_finite_vec(base_pos)) {
        return false;
    }
    const float raw_heading = ref_ent.heading_rad();
    const float heading_rad = std::isfinite(raw_heading) ? raw_heading : 0.0f;

    // Place cleanly ahead of the current vehicle/ped so colliders never overlap on spawn.
    const bool is_aircraft =
        inv.call<bool>(::vise::natives::VEHICLE::IS_THIS_MODEL_A_PLANE, model_hash64) ||
        inv.call<bool>(::vise::natives::VEHICLE::IS_THIS_MODEL_A_HELI, model_hash64);
    float spawn_heading = heading_rad;
    ::vise::Vec3 spawn_pos{};
    if (is_aircraft) {
        // Prefer the nearest open road node (aligned down the road!) so jets have a clean takeoff strip.
        const ::vise::Vec3 probe{
            base_pos.x - std::sin(heading_rad) * 18.0f,
            base_pos.y + std::cos(heading_rad) * 18.0f,
            base_pos.z,
        };
        const auto node = ::vise::game::Pathfind(inv).closest_vehicle_node(probe, 1);
        if (node.has_value() && std::isfinite(node->pos.x) && std::isfinite(node->pos.y) &&
            std::isfinite(node->pos.z)) {
            spawn_pos = {node->pos.x, node->pos.y, node->pos.z + 0.5f};
            if (std::isfinite(node->heading_rad)) {
                spawn_heading = node->heading_rad;
            }
            char nmsg[160]{};
            std::snprintf(nmsg,
                          sizeof(nmsg),
                          "Aircraft spawn snapped to road node (%.1f, %.1f, %.1f) hdg=%.2f",
                          spawn_pos.x,
                          spawn_pos.y,
                          spawn_pos.z,
                          spawn_heading);
            log(LogLevel::Info, nmsg);
        } else {
            spawn_pos = {
                base_pos.x - std::sin(heading_rad) * 15.0f,
                base_pos.y + std::cos(heading_rad) * 15.0f,
                base_pos.z + 0.5f,
            };
        }
    } else {
        const float offset_m = in_veh ? 5.6f : 4.2f;
        spawn_pos = {
            base_pos.x - std::sin(heading_rad) * offset_m,
            base_pos.y + std::cos(heading_rad) * offset_m,
            base_pos.z + 0.35f,
        };
    }

    const auto req_opt =
        ::vise::spawn::create_vehicle_tracked(host, model_hash64, spawn_pos, spawn_heading);
    if (!req_opt.has_value() || *req_opt == 0U) {
        log(LogLevel::Warn, "VISE tracked vehicle spawn request was refused.");
        return false;
    }

    pending_spawn_req_id_ = *req_opt;
    pending_spawn_ticks_ = 0U;
    config::copy_fixed_str(pending_spawn_label_,
                           (label != nullptr && label[0] != '\0') ? label : "Vehicle");
    char msg[160]{};
    std::snprintf(msg,
                  sizeof(msg),
                  "Queued %s spawn (0x%016llX)...",
                  pending_spawn_label_,
                  static_cast<unsigned long long>(model_hash64));
    log(LogLevel::Info, msg);
    return true;
}

void ViseGameAdapter::poll_pending_spawn() noexcept {
    if (pending_spawn_req_id_ == 0U) {
        return;
    }
    const vise_host_api_v1* host_raw = as_host_api(api_);
    if (host_raw == nullptr) {
        pending_spawn_req_id_ = 0U;
        return;
    }
    const ::vise::Host host(host_raw);
    const ::vise::game::NativeInvoker inv(host);

    const auto res_opt = ::vise::spawn::create_result(host, pending_spawn_req_id_);
    if (!res_opt.has_value()) {
        (void)::vise::spawn::create_release(host, pending_spawn_req_id_);
        pending_spawn_req_id_ = 0U;
        return;
    }

    const auto status = res_opt->status();
    if (status == ::vise::spawn::TrackedState::pending) {
        if (++pending_spawn_ticks_ > 600U) {
            char msg[128]{};
            std::snprintf(msg, sizeof(msg), "Timed out waiting for %s spawn.", pending_spawn_label_);
            log(LogLevel::Warn, msg);
            (void)::vise::spawn::create_release(host, pending_spawn_req_id_);
            pending_spawn_req_id_ = 0U;
        }
        return;
    }

    if (res_opt->ready()) {
        const ::vise::NativeHandle new_vh = res_opt->entity;
        const ::vise::game::Vehicle new_veh(inv, new_vh);
        (void)new_veh.set_on_ground_properly(true, 0, false);
        (void)new_veh.set_engine_on(true, true, false);
        // Mark spawned vehicle as player-owned, unlocked, non-stolen, alarm-free & crime-free.
        (void)inv.invoke_void(::vise::natives::VEHICLE::SET_VEHICLE_IS_STOLEN, new_vh, false);
        (void)inv.invoke_void(::vise::natives::VEHICLE::SET_VEHICLE_IS_WANTED, new_vh, false);
        (void)inv.invoke_void(
            ::vise::natives::VEHICLE::SET_VEHICLE_HAS_BEEN_OWNED_BY_PLAYER, new_vh, true);
        (void)inv.invoke_void(
            ::vise::natives::VEHICLE::SET_VEHICLE_NEEDS_TO_BE_HOTWIRED, new_vh, false);
        (void)inv.invoke_void(::vise::natives::VEHICLE::_SET_VEHICLE_NEEDS_KEYS, new_vh, false);
        (void)inv.invoke_void(::vise::natives::VEHICLE::SET_VEHICLE_ALARM, new_vh, false);
        (void)inv.invoke_void(::vise::natives::VEHICLE::_STOP_VEHICLE_ALARM, new_vh);
        (void)inv.invoke_void(
            ::vise::natives::VEHICLE::_SET_VEHICLE_CRIME_RESPONSE_DISABLED, new_vh, true);
        (void)inv.invoke_void(
            ::vise::natives::VEHICLE::SET_VEHICLE_DOORS_LOCKED, new_vh, static_cast<std::int32_t>(1));
        char msg[128]{};
        std::snprintf(msg, sizeof(msg), "Spawned %s ahead of player.", pending_spawn_label_);
        log(LogLevel::Info, msg);
    } else {
        char msg[128]{};
        std::snprintf(msg, sizeof(msg), "%s spawn failed.", pending_spawn_label_);
        log(LogLevel::Warn, msg);
    }

    (void)::vise::spawn::create_release(host, pending_spawn_req_id_);
    pending_spawn_req_id_ = 0U;
    pending_spawn_ticks_ = 0U;
}

bool ViseGameAdapter::toggle_driver_door() noexcept {
    if (!initialized_.load(std::memory_order_acquire) || !natives_supported_) {
        return false;
    }
    const vise_host_api_v1* host_raw = as_host_api(api_);
    if (host_raw == nullptr) {
        return false;
    }
    const ::vise::game::NativeInvoker inv(host_raw);
    if (!inv.ready()) {
        return false;
    }
    const auto player = ::vise::game::Player::local(inv);
    const auto veh = player.current_vehicle(false);
    if (!veh.valid() || !veh.exists()) {
        return false;
    }
    const auto vh = veh.handle();
    const float angle_ratio = inv.call<float>(
        ::vise::natives::VEHICLE::GET_VEHICLE_DOOR_ANGLE_RATIO, vh, static_cast<std::int32_t>(0));
    if (std::isfinite(angle_ratio) && angle_ratio > 0.1f) {
        return inv.invoke_void(
            ::vise::natives::VEHICLE::SET_VEHICLE_DOOR_SHUT, vh, static_cast<std::int32_t>(0), false);
    }
    return inv.invoke_void(::vise::natives::VEHICLE::SET_VEHICLE_DOOR_OPEN,
                           vh,
                           static_cast<std::int32_t>(0),
                           false,
                           false);
}

bool ViseGameAdapter::exit_current_vehicle() noexcept {
    if (!initialized_.load(std::memory_order_acquire) || !natives_supported_) {
        return false;
    }
    const vise_host_api_v1* host_raw = as_host_api(api_);
    if (host_raw == nullptr) {
        return false;
    }
    const ::vise::game::NativeInvoker inv(host_raw);
    if (!inv.ready()) {
        return false;
    }
    const auto player = ::vise::game::Player::local(inv);
    const auto ped = player.ped();
    const auto veh = player.current_vehicle(false);
    if (!ped.valid() || !ped.exists() || !veh.valid() || !veh.exists()) {
        return false;
    }
    return inv.invoke_void(::vise::natives::TASK::TASK_LEAVE_ANY_VEHICLE,
                           ped.handle(),
                           static_cast<std::int32_t>(0),
                           static_cast<std::int32_t>(0));
}

bool ViseGameAdapter::toggle_engine_running() noexcept {
    if (!initialized_.load(std::memory_order_acquire) || !natives_supported_) {
        return false;
    }
    const vise_host_api_v1* host_raw = as_host_api(api_);
    if (host_raw == nullptr) {
        return false;
    }
    const ::vise::game::NativeInvoker inv(host_raw);
    if (!inv.ready()) {
        return false;
    }
    const auto player = ::vise::game::Player::local(inv);
    const auto veh = player.current_vehicle(false);
    if (!veh.valid() || !veh.exists()) {
        return false;
    }
    const auto vh = veh.handle();
    const bool is_running = inv.call<bool>(::vise::natives::VEHICLE::GET_IS_VEHICLE_ENGINE_RUNNING, vh);
    return inv.invoke_void(::vise::natives::VEHICLE::SET_VEHICLE_ENGINE_ON, vh, !is_running, true, true);
}

bool ViseGameAdapter::toggle_turn_signal(bool left) noexcept {
    if (!initialized_.load(std::memory_order_acquire) || !natives_supported_) {
        return false;
    }
    const vise_host_api_v1* host_raw = as_host_api(api_);
    if (host_raw == nullptr) {
        return false;
    }
    const ::vise::game::NativeInvoker inv(host_raw);
    if (!inv.ready()) {
        return false;
    }
    const auto player = ::vise::game::Player::local(inv);
    const auto veh = player.current_vehicle(false);
    if (!veh.valid() || !veh.exists()) {
        return false;
    }
    const auto vh = veh.handle();
    if (left) {
        left_blinker_on_ = !left_blinker_on_;
        if (left_blinker_on_ && right_blinker_on_) {
            right_blinker_on_ = false;
            (void)inv.invoke_void(
                ::vise::natives::VEHICLE::SET_VEHICLE_INDICATOR_LIGHTS, vh, static_cast<std::int32_t>(0), false);
        }
        return inv.invoke_void(::vise::natives::VEHICLE::SET_VEHICLE_INDICATOR_LIGHTS,
                               vh,
                               static_cast<std::int32_t>(1),
                               left_blinker_on_);
    }
    right_blinker_on_ = !right_blinker_on_;
    if (right_blinker_on_ && left_blinker_on_) {
        left_blinker_on_ = false;
        (void)inv.invoke_void(
            ::vise::natives::VEHICLE::SET_VEHICLE_INDICATOR_LIGHTS, vh, static_cast<std::int32_t>(1), false);
    }
    return inv.invoke_void(::vise::natives::VEHICLE::SET_VEHICLE_INDICATOR_LIGHTS,
                           vh,
                           static_cast<std::int32_t>(0),
                           right_blinker_on_);
}

bool ViseGameAdapter::set_clock_time(std::int32_t hour, std::int32_t minute) noexcept {
    if (!initialized_.load(std::memory_order_acquire) || !natives_supported_) {
        return false;
    }
    const vise_host_api_v1* host_raw = as_host_api(api_);
    if (host_raw == nullptr) {
        return false;
    }
    const ::vise::game::NativeInvoker inv(host_raw);
    if (!inv.ready()) {
        return false;
    }
    const std::int32_t h = std::clamp(hour, 0, 23);
    const std::int32_t m = std::clamp(minute, 0, 59);
    const bool ok = ::vise::game::Clock(inv).set_time(h, m, 0, true);
    if (ok) {
        char buf[96]{};
        std::snprintf(buf, sizeof(buf), "Set game clock time to %02d:%02d.", h, m);
        log(LogLevel::Info, buf);
    }
    return ok;
}

bool ViseGameAdapter::give_max_wallet_cash(std::int64_t& out_new_balance) noexcept {
    out_new_balance = -1;
    if (!initialized_.load(std::memory_order_acquire) || !natives_supported_) {
        return false;
    }
    const vise_host_api_v1* host_raw = as_host_api(api_);
    if (host_raw == nullptr) {
        return false;
    }
    const ::vise::game::NativeInvoker inv(host_raw);
    if (!inv.ready()) {
        return false;
    }
    const ::vise::Host host(host_raw);
    const auto ped = ::vise::game::Player::local(inv).ped();
    const ::vise::game::Inventory inv_api(inv);
    const std::int32_t inv_id = inv_api.get_inventory_id_from_ped(ped.handle());
    const std::int64_t cur_cash =
        (inv_id != 0 && inv_id != -1) ? inv_api.get_wallet_cash(inv_id) : 0LL;

    constexpr std::int64_t kTargetMaxCash = 999999999LL;
    const std::int64_t delta = (cur_cash < kTargetMaxCash) ? (kTargetMaxCash - cur_cash) : 0LL;
    if (delta <= 0LL) {
        out_new_balance = cur_cash;
        char buf[128]{};
        std::snprintf(buf,
                      sizeof(buf),
                      "Wallet cash already at max: $%lld",
                      static_cast<long long>(cur_cash));
        log(LogLevel::Info, buf);
        return true;
    }
    const auto res = ::vise::economy::add_cash(host, ::vise::economy::pathset_wallet, delta);
    if (!res.has_value() || *res < 0LL) {
        log(LogLevel::Warn, "VISE::_ADD_CASH failed or returned unavailable.");
        return false;
    }
    out_new_balance = *res;
    char buf[128]{};
    std::snprintf(buf,
                  sizeof(buf),
                  "Updated wallet cash: $%lld -> $%lld",
                  static_cast<long long>(cur_cash),
                  static_cast<long long>(*res));
    log(LogLevel::Info, buf);
    return true;
}

namespace {

struct alignas(16) ScrComponentHashArray {
    std::uint64_t reserved0 = 0ULL; // +0x00
    std::uint32_t count = 1U;       // +0x08 (read at 0x04ABDAB0 +0x08)
    std::uint32_t pad0 = 0U;        // +0x0C
    std::uint32_t stride = 8U;      // +0x10 (read at 0x04ABDAB0 +0x10)
    std::uint32_t pad1 = 0U;        // +0x14
    std::uint64_t reserved1[2]{};   // +0x18..+0x27
    std::uint64_t items[4]{};       // +0x28: [ptr + i*stride + 0x28] = u32 componentHash
};

static_assert(offsetof(ScrComponentHashArray, count) == 0x08U,
              "ScrComponentHashArray::count must sit at +0x08");
static_assert(offsetof(ScrComponentHashArray, stride) == 0x10U,
              "ScrComponentHashArray::stride must sit at +0x10");
static_assert(offsetof(ScrComponentHashArray, items) == 0x28U,
              "ScrComponentHashArray::items must sit at +0x28");

struct StealthLoadoutItem {
    const char* name;
    std::uint32_t item_hash;
    std::int32_t count;
    std::int32_t fit;
    std::uint32_t suppressor_hash;
    std::uint32_t ammo_hash;
    std::int32_t ammo_amount;
    bool is_weapon;
};

constexpr StealthLoadoutItem kStealthLoadout[] = {
    // 2 Silenced Pistols (native shortarm cap = 2)
    {"Klose K17 (Silenced)",
     0x5875B5DCU,
     1,
     2,
     0xA789560FU, // weaponmod_pistol_polymer_muzzle_suppressor_01
     0x743D4F54U, // ammo_pistol
     300,
     true},
    {"Duke 1922 (Silenced)",
     0x63701876U,
     1,
     2,
     0x68553697U, // weaponmod_pistol_service_muzzle_suppressor_02
     0x743D4F54U, // ammo_pistol
     300,
     true},
    // 2 Silenced Longarms (native longarm cap = 2)
    {"Vom Feuer VF5 SMG (Silenced)",
     0x9B877501U,
     1,
     2,
     0x935A2D71U, // weaponmod_smg_compact_muzzle_suppressor_03
     0x6C7D23B8U, // ammo_smg
     600,
     true},
    {"Vom Feuer VF-G1 Rifle (Silenced)",
     0xB371B958U,
     1,
     2,
     0xD1B184C9U, // weaponmod_autorifle_special_muzzle_suppressor_02
     0x0D05319FU, // ammo_rifle
     600,
     true},
    // Bombs & Throwables
    {"Sticky Bomb",
     0x25EAE03CU,
     10,
     3,
     0U,
     0xF84B15C2U, // ammo_thrown_bomb
     25,
     true},
    {"Frag Grenade",
     0xC24E18BFU,
     10,
     3,
     0U,
     0x2144350EU, // ammo_thrown_grenade
     25,
     true},
    {"Flash Grenade",
     0x82ACE2D4U,
     10,
     3,
     0U,
     0x9AAA64ACU, // ammo_thrown_flashbang
     10,
     true},
    {"Molotov",
     0x517AB3F0U,
     10,
     3,
     0U,
     0x5633F9D5U, // ammo_molotov
     10,
     true},
    // Zombix (healing pills, max stack 5)
    {"Zombix",
     0x2D06662EU, // consumable_pocket_pills_001
     5,
     3,
     0U,
     0U,
     0,
     false},
};

constexpr std::uint32_t kStealthLoadoutCount =
    static_cast<std::uint32_t>(sizeof(kStealthLoadout) / sizeof(kStealthLoadout[0]));

} // namespace

bool ViseGameAdapter::request_stealth_loadout() noexcept {
    if (!initialized_.load(std::memory_order_acquire) || !natives_supported_) {
        return false;
    }
    loadout_active_ = true;
    loadout_idx_ = 0U;
    loadout_phase_ = 0U;
    loadout_phase_ticks_ = 0U;
    loadout_granted_count_ = 0U;
    loadout_suppressed_count_ = 0U;
    log(LogLevel::Info, "Queued one-time stealth loadout (silenced guns, bombs, Zombix).");
    return true;
}

void ViseGameAdapter::poll_pending_loadout() noexcept {
    if (!loadout_active_) {
        return;
    }
    const vise_host_api_v1* host_raw = as_host_api(api_);
    if (host_raw == nullptr) {
        loadout_active_ = false;
        return;
    }
    const ::vise::Host host(host_raw);
    const ::vise::game::NativeInvoker inv(host);
    if (!inv.ready()) {
        return;
    }
    const auto ped = ::vise::game::Player::local(inv).ped();
    if (!ped.valid() || !ped.exists()) {
        return;
    }
    const ::vise::NativeHandle ped_h = ped.handle();
    const ::vise::game::Weapon weap(inv);
    const ::vise::game::Inventory inv_api(inv);

    if (loadout_idx_ >= kStealthLoadoutCount) {
        const std::int32_t inv_id = inv_api.get_inventory_id_from_ped(ped_h);
        const std::int32_t zombix_qty =
            (inv_id != 0 && inv_id != -1)
                ? inv.call<std::int32_t>(
                      ::vise::natives::INVENTORY::_INVENTORY_GET_ITEM_QUANTITY_WITH_ITEMID,
                      inv_id,
                      static_cast<std::uint32_t>(0x2D06662EU),
                      false)
                : -1;
        char summary[192]{};
        std::snprintf(summary,
                      sizeof(summary),
                      "One-time stealth loadout complete: items=%u/%u suppressed=%u zombix_qty=%d",
                      static_cast<unsigned>(loadout_granted_count_),
                      static_cast<unsigned>(kStealthLoadoutCount),
                      static_cast<unsigned>(loadout_suppressed_count_),
                      static_cast<int>(zombix_qty));
        log(LogLevel::Info, summary);
        update_toast_banner("Loadout Granted: Silenced Guns, Bombs & Zombix");
        loadout_active_ = false;
        return;
    }

    const StealthLoadoutItem& item = kStealthLoadout[loadout_idx_];
    ++loadout_phase_ticks_;

    // Phase 0: Submit VISE::_GIVE_ITEM_TO_PED (or skip if weapon is already carried).
    if (loadout_phase_ == 0U) {
        const bool already_has = item.is_weapon && weap.ped_has(ped_h, item.item_hash);
        if (already_has) {
            ++loadout_granted_count_;
            char msg[160]{};
            std::snprintf(msg,
                          sizeof(msg),
                          "Loadout [%u/%u] %s already owned (0x%08X).",
                          static_cast<unsigned>(loadout_idx_ + 1U),
                          static_cast<unsigned>(kStealthLoadoutCount),
                          item.name,
                          static_cast<unsigned>(item.item_hash));
            log(LogLevel::Info, msg);
            loadout_phase_ = 2U;
            loadout_phase_ticks_ = 0U;
            return;
        }
        auto res =
            ::vise::spawn::give_item_to_ped(host, ped_h, item.item_hash, item.count, item.fit);
        if ((!res.has_value() || !*res) && item.fit != 2) {
            res = ::vise::spawn::give_item_to_ped(host, ped_h, item.item_hash, item.count, 2);
        }
        const bool accepted = res.has_value() && *res;
        if (accepted) {
            ++loadout_granted_count_;
        }
        char msg[160]{};
        std::snprintf(msg,
                      sizeof(msg),
                      "Loadout [%u/%u] give %s (0x%08X x%d) -> accepted=%d",
                      static_cast<unsigned>(loadout_idx_ + 1U),
                      static_cast<unsigned>(kStealthLoadoutCount),
                      item.name,
                      static_cast<unsigned>(item.item_hash),
                      static_cast<int>(item.count),
                      accepted ? 1 : 0);
        log(accepted ? LogLevel::Info : LogLevel::Warn, msg);
        loadout_phase_ = 1U;
        loadout_phase_ticks_ = 0U;
        return;
    }

    // Phase 1: Wait for async give task to land in inventory.
    if (loadout_phase_ == 1U) {
        const bool landed = item.is_weapon ? weap.ped_has(ped_h, item.item_hash) : false;
        if ((landed && loadout_phase_ticks_ >= 6U) || loadout_phase_ticks_ >= 24U) {
            loadout_phase_ = 2U;
            loadout_phase_ticks_ = 0U;
        }
        return;
    }

    // Phase 2: Top off ammo + equip gun so CWeaponObject exists for suppressor attachment.
    if (loadout_phase_ == 2U) {
        if (item.ammo_hash != 0U && item.ammo_amount > 0) {
            const std::uint32_t resolved_ammo =
                item.is_weapon
                    ? inv.call<std::uint32_t>(
                          ::vise::natives::WEAPON::GET_PED_AMMO_TYPE_FROM_WEAPON,
                          ped_h,
                          item.item_hash)
                    : 0U;
            const std::uint32_t ammo_type = (resolved_ammo != 0U) ? resolved_ammo : item.ammo_hash;
            (void)inv.invoke_void(::vise::natives::WEAPON::SET_PED_AMMO_BY_TYPE,
                                  ped_h,
                                  ammo_type,
                                  item.ammo_amount,
                                  static_cast<std::uint32_t>(0U));
        }

        if (item.suppressor_hash != 0U) {
            // Also try giving the suppressor mod item through VISE's inventory give task.
            const auto mod_give =
                ::vise::spawn::give_item_to_ped(host, ped_h, item.suppressor_hash, 1, 2);
            (void)weap.equip(ped_h, item.item_hash, true, 0, false, false, 4);
            char msg[160]{};
            std::snprintf(msg,
                          sizeof(msg),
                          "Loadout [%u/%u] equipping %s for suppressor 0x%08X (mod_give=%d)",
                          static_cast<unsigned>(loadout_idx_ + 1U),
                          static_cast<unsigned>(kStealthLoadoutCount),
                          item.name,
                          static_cast<unsigned>(item.suppressor_hash),
                          (mod_give.has_value() && *mod_give) ? 1 : 0);
            log(LogLevel::Info, msg);
            loadout_phase_ = 3U;
            loadout_phase_ticks_ = 0U;
            return;
        }

        ++loadout_idx_;
        loadout_phase_ = 0U;
        loadout_phase_ticks_ = 0U;
        return;
    }

    // Phase 3: Wait for weapon object to materialize, then mount suppressor via _ADD_WEAPON_OBJECT_COMPONENTS.
    if (loadout_phase_ == 3U) {
        if (loadout_phase_ticks_ < 10U) {
            return;
        }
        auto wobj = inv.call<::vise::NativeHandle>(
            ::vise::natives::WEAPON::GET_WEAPON_OBJECT_FROM_PED, ped_h);
        if (!wobj.valid()) {
            wobj = inv.call<::vise::NativeHandle>(
                ::vise::natives::WEAPON::GET_CURRENT_PED_WEAPON_ENTITY_INDEX,
                ped_h,
                static_cast<std::int32_t>(0));
        }
        if (!wobj.valid() && loadout_phase_ticks_ < 36U) {
            return;
        }
        bool added = false;
        bool verified = false;
        if (wobj.valid()) {
            ScrComponentHashArray arr{};
            arr.count = 1U;
            arr.stride = 8U;
            arr.items[0] = static_cast<std::uint64_t>(item.suppressor_hash);
            added = inv.call<bool>(
                ::vise::natives::WEAPON::_ADD_WEAPON_OBJECT_COMPONENTS,
                wobj,
                &arr);
            verified = inv.call<bool>(
                ::vise::natives::WEAPON::_IS_WEAPON_MOD_ON_WEAPON_OBJECT,
                wobj,
                item.suppressor_hash);
            if (added || verified) {
                ++loadout_suppressed_count_;
            }
            (void)weap.refill_current_ammo(ped_h);
        }
        char msg[192]{};
        std::snprintf(msg,
                      sizeof(msg),
                      "Loadout [%u/%u] %s suppressor 0x%08X -> wobj=%d added=%d mounted=%d",
                      static_cast<unsigned>(loadout_idx_ + 1U),
                      static_cast<unsigned>(kStealthLoadoutCount),
                      item.name,
                      static_cast<unsigned>(item.suppressor_hash),
                      wobj.valid() ? 1 : 0,
                      added ? 1 : 0,
                      verified ? 1 : 0);
        log((added || verified) ? LogLevel::Info : LogLevel::Warn, msg);
        ++loadout_idx_;
        loadout_phase_ = 0U;
        loadout_phase_ticks_ = 0U;
    }
}

bool ViseGameAdapter::request_restock_bombs_zombix() noexcept {
    if (!initialized_.load(std::memory_order_acquire) || !natives_supported_) {
        return false;
    }
    restock_active_ = true;
    restock_step_ = 0U;
    restock_wait_ticks_ = 0U;
    log(LogLevel::Info, "Queued one-time restock for grenades, bombs, and Zombix.");
    return true;
}

namespace {

struct InvItemRecord {
    std::uint8_t pad[0x18];
    std::int64_t quantity;
};
static_assert(offsetof(InvItemRecord, quantity) == 0x18U, "InvItemRecord::quantity must sit at +0x18");

using InvByIdFn = void*(__cdecl*)(void* mgr, std::uint32_t inv_id);
using ItemDefByHashFn = const void*(__cdecl*)(std::uint32_t item_hash, std::uint64_t zero);
using InvForEachFn = void(__cdecl*)(void* inv, const void* def, void* ctx);
using InvItemLookupFn = void*(__cdecl*)(const void* list,
                                        std::uint16_t count,
                                        std::uint32_t item_hash,
                                        std::uint32_t variant);

struct InvItemCollector {
    InvItemLookupFn item_lookup = nullptr;
    std::uint32_t target_hash = 0U;
    InvItemRecord* items[8]{};
    std::uint32_t count = 0U;
};

struct alignas(16) InvCollectCtx {
    InvItemCollector* collector = nullptr;
    std::uint8_t pad[0x48]{};
    void* callback = nullptr;
    void* copy = nullptr;
    void* destroy = nullptr;
    std::uint64_t pad_tail = 0ULL;
};
static_assert(offsetof(InvCollectCtx, callback) == 0x50U && sizeof(InvCollectCtx) == 0x70U,
              "InvCollectCtx must match 0x70-byte rage::function layout");

std::uint32_t __cdecl collect_inv_item_cb(void* payload,
                                          const void* element,
                                          std::uint32_t variant) noexcept {
    if (payload == nullptr || element == nullptr) {
        return 1U;
    }
    InvItemCollector* collector = nullptr;
    std::memcpy(&collector, payload, sizeof(collector));
    if (collector == nullptr || collector->item_lookup == nullptr) {
        return 1U;
    }
    const void* list = nullptr;
    std::uint16_t count = 0U;
    std::memcpy(&list, static_cast<const std::uint8_t*>(element) + 0x08U, sizeof(list));
    std::memcpy(&count, static_cast<const std::uint8_t*>(element) + 0x10U, sizeof(count));
    void* const found = collector->item_lookup(list, count, collector->target_hash, variant);
    if (found != nullptr && collector->count < 8U) {
        auto* const rec = static_cast<InvItemRecord*>(found);
        bool seen = false;
        for (std::uint32_t i = 0U; i < collector->count; ++i) {
            if (collector->items[i] == rec) {
                seen = true;
                break;
            }
        }
        if (!seen) {
            collector->items[collector->count++] = rec;
        }
    }
    return 1U;
}

bool set_inventory_item_quantity_direct(std::uintptr_t base,
                                        std::int32_t inv_id,
                                        std::uint32_t item_hash,
                                        std::int64_t desired_qty,
                                        std::int64_t& out_before,
                                        std::int64_t& out_after) noexcept {
    out_before = -1;
    out_after = -1;
    if (base == 0U || inv_id == 0 || inv_id == -1 || item_hash == 0U || desired_qty < 1) {
        return false;
    }
    // Binary-verified 1.0.2.1 RVAs (checked against game_scarlett_master.exe TimeDateStamp=1794606036).
    constexpr std::uint64_t kRvaInvMgr = 0x0A922BD8ULL;
    constexpr std::uint64_t kRvaInvById = 0x00B44D50ULL;
    constexpr std::uint64_t kRvaItemDefByHash = 0x03339ED0ULL;
    constexpr std::uint64_t kRvaInvForEach = 0x02EB7360ULL;
    constexpr std::uint64_t kRvaInvItemLookup = 0x02EB6CA0ULL;
    constexpr std::uint64_t kRvaCbCopy = 0x008D04C0ULL;
    constexpr std::uint64_t kRvaCbDestroy = 0x00004380ULL;

    static constexpr std::uint8_t kSigItemDef[8] = {0x48, 0x83, 0xEC, 0x28, 0x48, 0x85, 0xD2, 0x75};
    static constexpr std::uint8_t kSigForEach[8] = {0x41, 0x56, 0x56, 0x57, 0x53, 0x48, 0x81, 0xEC};
    static constexpr std::uint8_t kSigLookup[8] = {0x56, 0x57, 0x66, 0x85, 0xD2, 0x74, 0x6D, 0x0F};

    __try {
        if (std::memcmp(reinterpret_cast<const void*>(base + kRvaItemDefByHash), kSigItemDef, 8U) !=
                0 ||
            std::memcmp(reinterpret_cast<const void*>(base + kRvaInvForEach), kSigForEach, 8U) !=
                0 ||
            std::memcmp(reinterpret_cast<const void*>(base + kRvaInvItemLookup), kSigLookup, 8U) !=
                0) {
            return false;
        }
        void* const mgr = *reinterpret_cast<void* const*>(base + kRvaInvMgr);
        if (mgr == nullptr) {
            return false;
        }
        auto inv_by_id = reinterpret_cast<InvByIdFn>(base + kRvaInvById);
        void* const inv = inv_by_id(mgr, static_cast<std::uint32_t>(inv_id));
        if (inv == nullptr) {
            return false;
        }
        auto item_def_fn = reinterpret_cast<ItemDefByHashFn>(base + kRvaItemDefByHash);
        const void* const def = item_def_fn(item_hash, 0ULL);
        if (def == nullptr) {
            return false;
        }
        InvItemCollector collector{};
        collector.item_lookup = reinterpret_cast<InvItemLookupFn>(base + kRvaInvItemLookup);
        collector.target_hash = item_hash;
        InvCollectCtx ctx{};
        ctx.collector = &collector;
        ctx.callback = reinterpret_cast<void*>(&collect_inv_item_cb);
        ctx.copy = reinterpret_cast<void*>(base + kRvaCbCopy);
        ctx.destroy = reinterpret_cast<void*>(base + kRvaCbDestroy);
        auto for_each = reinterpret_cast<InvForEachFn>(base + kRvaInvForEach);
        for_each(inv, def, &ctx);
        if (collector.count == 0U || collector.items[0] == nullptr) {
            return false;
        }
        out_before = collector.items[0]->quantity;
        if (collector.items[0]->quantity < desired_qty) {
            collector.items[0]->quantity = desired_qty;
        }
        out_after = collector.items[0]->quantity;
        return true;
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        return false;
    }
}

} // namespace

void ViseGameAdapter::poll_pending_restock() noexcept {
    if (!restock_active_) {
        return;
    }
    if (restock_wait_ticks_ > 0U) {
        --restock_wait_ticks_;
        return;
    }
    const vise_host_api_v1* host_raw = as_host_api(api_);
    if (host_raw == nullptr) {
        restock_active_ = false;
        return;
    }
    const ::vise::Host host(host_raw);
    const ::vise::game::NativeInvoker inv(host);
    if (!inv.ready()) {
        return;
    }
    const auto ped = ::vise::game::Player::local(inv).ped();
    if (!ped.valid() || !ped.exists()) {
        return;
    }
    const ::vise::NativeHandle ped_h = ped.handle();
    const ::vise::game::Inventory inv_api(inv);
    const std::int32_t inv_id = inv_api.get_inventory_id_from_ped(ped_h);

    struct RestockTarget {
        const char* name;
        std::uint32_t item_hash;
        std::int64_t desired_qty;
    };
    static constexpr RestockTarget kTargets[] = {
        {"Frag Grenades", 0x2144350EU, 25}, // ammo_thrown_grenade
        {"Sticky Bombs", 0xF84B15C2U, 25},  // ammo_thrown_bomb
        {"Flash Grenades", 0x9AAA64ACU, 20}, // ammo_thrown_flashbang
        {"Molotovs", 0x5633F9D5U, 20},      // ammo_molotov
        {"Zombix", 0x2D06662EU, 25},        // consumable_pocket_pills_001
    };

    for (const auto& t : kTargets) {
        std::int64_t before = -1;
        std::int64_t after = -1;
        const bool ok = set_inventory_item_quantity_direct(
            module_base_, inv_id, t.item_hash, t.desired_qty, before, after);
        char msg[160]{};
        std::snprintf(msg,
                      sizeof(msg),
                      "Restock %s (0x%08X): ok=%d %lld -> %lld",
                      t.name,
                      static_cast<unsigned>(t.item_hash),
                      ok ? 1 : 0,
                      static_cast<long long>(before),
                      static_cast<long long>(after));
        log(ok ? LogLevel::Info : LogLevel::Warn, msg);
    }

    // Live native readback to verify game recognizes the new counts!
    const std::int32_t final_z =
        (inv_id != 0 && inv_id != -1)
            ? inv.call<std::int32_t>(
                  ::vise::natives::INVENTORY::_INVENTORY_GET_ITEM_QUANTITY_WITH_ITEMID,
                  inv_id,
                  static_cast<std::uint32_t>(0x2D06662EU),
                  false)
            : -1;
    const std::int32_t final_frag = inv.call<std::int32_t>(
        ::vise::natives::WEAPON::GET_PED_AMMO_BY_TYPE, ped_h, static_cast<std::uint32_t>(0x2144350EU));
    const std::int32_t final_sticky = inv.call<std::int32_t>(
        ::vise::natives::WEAPON::GET_PED_AMMO_BY_TYPE, ped_h, static_cast<std::uint32_t>(0xF84B15C2U));
    const std::int32_t final_flash = inv.call<std::int32_t>(
        ::vise::natives::WEAPON::GET_PED_AMMO_BY_TYPE, ped_h, static_cast<std::uint32_t>(0x9AAA64ACU));
    const std::int32_t final_molly = inv.call<std::int32_t>(
        ::vise::natives::WEAPON::GET_PED_AMMO_BY_TYPE, ped_h, static_cast<std::uint32_t>(0x5633F9D5U));
    char summary[224]{};
    std::snprintf(summary,
                  sizeof(summary),
                  "Restock verified: Frags=%d Stickies=%d Flashes=%d Molotovs=%d Zombix=%d",
                  static_cast<int>(final_frag),
                  static_cast<int>(final_sticky),
                  static_cast<int>(final_flash),
                  static_cast<int>(final_molly),
                  static_cast<int>(final_z));
    log(LogLevel::Info, summary);
    update_toast_banner("Restocked: 25 Frags, 25 Stickies, 25 Zombix!");
    restock_active_ = false;
}

bool ViseGameAdapter::request_sniper_parachute_jet() noexcept {
    if (!initialized_.load(std::memory_order_acquire) || !natives_supported_) {
        return false;
    }
    sniper_jet_active_ = true;
    sniper_jet_phase_ = 0U;
    sniper_jet_ticks_ = 0U;
    log(LogLevel::Info,
        "Queued one-time Silenced Sniper (SMS-01) + Parachute + P-996 LAZER Fighter Jet.");
    return true;
}

void ViseGameAdapter::poll_pending_sniper_jet() noexcept {
    if (!sniper_jet_active_) {
        return;
    }
    const vise_host_api_v1* host_raw = as_host_api(api_);
    if (host_raw == nullptr) {
        sniper_jet_active_ = false;
        return;
    }
    const ::vise::Host host(host_raw);
    const ::vise::game::NativeInvoker inv(host);
    if (!inv.ready()) {
        return;
    }
    const auto ped = ::vise::game::Player::local(inv).ped();
    if (!ped.valid() || !ped.exists()) {
        return;
    }
    const ::vise::NativeHandle ped_h = ped.handle();
    const ::vise::game::Weapon weap(inv);

    constexpr std::uint32_t kSniperHash = 0xC4E9D4EDU;          // Shrewsbury SMS-01
    constexpr std::uint32_t kSniperSuppressorHash = 0x5CAB5062U; // weaponmod_sniper_hunter_muzzle_suppressor_01
    constexpr std::uint32_t kSniperExtMagHash = 0x76E95185U;     // weaponmod_sniper_hunter_mag_extended_01
    constexpr std::uint32_t kAmmoSniperHash = 0x4C98087BU;       // ammo_sniper
    constexpr std::uint32_t kParachuteHash = 0x02874CE7U;        // tool_parachute_backpack
    constexpr std::uint64_t kLazerJetHash64 = 0x6C0088BE0B1440A1ULL; // Hauners P-996 LAZER

    ++sniper_jet_ticks_;

    // Phase 0: Give Shrewsbury SMS-01 tactical sniper + spawn P-996 LAZER jet ahead.
    if (sniper_jet_phase_ == 0U) {
        const auto give_sniper = ::vise::spawn::give_item_to_ped(host, ped_h, kSniperHash, 1, 2);
        const bool jet_queued = request_spawn_vehicle(kLazerJetHash64, "P-996 LAZER Fighter Jet");
        char msg[160]{};
        std::snprintf(msg,
                      sizeof(msg),
                      "Sniper+Jet [1/3] give SMS-01 (0x%08X) -> ok=%d, jet_queued=%d",
                      static_cast<unsigned>(kSniperHash),
                      (give_sniper.has_value() && *give_sniper) ? 1 : 0,
                      jet_queued ? 1 : 0);
        log(LogLevel::Info, msg);
        sniper_jet_phase_ = 1U;
        sniper_jet_ticks_ = 0U;
        return;
    }

    // Phase 1: Wait for SMS-01 to land, give Parachute + sniper ammo + equip sniper.
    if (sniper_jet_phase_ == 1U) {
        const bool landed = weap.ped_has(ped_h, kSniperHash);
        if ((!landed || sniper_jet_ticks_ < 6U) && sniper_jet_ticks_ < 24U) {
            return;
        }
        const auto give_chute = ::vise::spawn::give_item_to_ped(host, ped_h, kParachuteHash, 1, 3);
        const auto give_sup =
            ::vise::spawn::give_item_to_ped(host, ped_h, kSniperSuppressorHash, 1, 2);
        const std::uint32_t resolved_ammo = inv.call<std::uint32_t>(
            ::vise::natives::WEAPON::GET_PED_AMMO_TYPE_FROM_WEAPON, ped_h, kSniperHash);
        const std::uint32_t ammo_hash = (resolved_ammo != 0U) ? resolved_ammo : kAmmoSniperHash;
        (void)inv.invoke_void(::vise::natives::WEAPON::SET_PED_AMMO_BY_TYPE,
                              ped_h,
                              ammo_hash,
                              static_cast<std::int32_t>(250),
                              static_cast<std::uint32_t>(0U));
        (void)weap.equip(ped_h, kSniperHash, true, 0, false, false, 4);
        char msg[192]{};
        std::snprintf(msg,
                      sizeof(msg),
                      "Sniper+Jet [2/3] parachute(0x%08X)=%d sup_give=%d ammo=0x%08X equipping SMS-01",
                      static_cast<unsigned>(kParachuteHash),
                      (give_chute.has_value() && *give_chute) ? 1 : 0,
                      (give_sup.has_value() && *give_sup) ? 1 : 0,
                      static_cast<unsigned>(ammo_hash));
        log(LogLevel::Info, msg);
        sniper_jet_phase_ = 2U;
        sniper_jet_ticks_ = 0U;
        return;
    }

    // Phase 2: Mount suppressor + extended mag onto live SMS-01 CWeaponObject and verify.
    if (sniper_jet_phase_ == 2U) {
        if (sniper_jet_ticks_ < 12U) {
            return;
        }
        auto wobj = inv.call<::vise::NativeHandle>(
            ::vise::natives::WEAPON::GET_WEAPON_OBJECT_FROM_PED, ped_h);
        if (!wobj.valid()) {
            wobj = inv.call<::vise::NativeHandle>(
                ::vise::natives::WEAPON::GET_CURRENT_PED_WEAPON_ENTITY_INDEX,
                ped_h,
                static_cast<std::int32_t>(0));
        }
        if (!wobj.valid() && sniper_jet_ticks_ < 36U) {
            return;
        }
        bool added = false;
        bool sup_mounted = false;
        if (wobj.valid()) {
            ScrComponentHashArray arr{};
            arr.count = 2U;
            arr.stride = 8U;
            arr.items[0] = static_cast<std::uint64_t>(kSniperSuppressorHash);
            arr.items[1] = static_cast<std::uint64_t>(kSniperExtMagHash);
            added = inv.call<bool>(
                ::vise::natives::WEAPON::_ADD_WEAPON_OBJECT_COMPONENTS, wobj, &arr);
            sup_mounted = inv.call<bool>(
                ::vise::natives::WEAPON::_IS_WEAPON_MOD_ON_WEAPON_OBJECT,
                wobj,
                kSniperSuppressorHash);
            (void)weap.refill_current_ammo(ped_h);
        }
        char msg[192]{};
        std::snprintf(msg,
                      sizeof(msg),
                      "Sniper+Jet [3/3] SMS-01 suppressor 0x%08X -> wobj=%d added=%d mounted=%d",
                      static_cast<unsigned>(kSniperSuppressorHash),
                      wobj.valid() ? 1 : 0,
                      added ? 1 : 0,
                      sup_mounted ? 1 : 0);
        log((added || sup_mounted) ? LogLevel::Info : LogLevel::Warn, msg);
        update_toast_banner("Granted: Silenced SMS-01 Sniper, Parachute & P-996 LAZER!");
        sniper_jet_active_ = false;
    }
}

bool ViseGameAdapter::request_airport_jet() noexcept {
    if (!initialized_.load(std::memory_order_acquire) || !natives_supported_) {
        return false;
    }
    airport_tp_active_ = true;
    airport_tp_phase_ = 0U;
    airport_tp_ticks_ = 0U;
    airport_tp_ground_z_ = 9.5f;
    log(LogLevel::Info, "Queued VCIA Airport Runway teleport + P-996 LAZER jet spawn.");
    return true;
}

void ViseGameAdapter::poll_pending_airport_jet() noexcept {
    if (!airport_tp_active_) {
        return;
    }
    const vise_host_api_v1* host_raw = as_host_api(api_);
    if (host_raw == nullptr) {
        airport_tp_active_ = false;
        return;
    }
    const ::vise::Host host(host_raw);
    const ::vise::game::NativeInvoker inv(host);
    if (!inv.ready()) {
        return;
    }
    const auto player = ::vise::game::Player::local(inv);
    const auto ped = player.ped();
    if (!ped.valid() || !ped.exists()) {
        return;
    }

    // Verified GTA VI 1.0.2.1 Vice City International Airport (VCIA) east-west main runway.
    constexpr float kRunwayX = -2453.1f;
    constexpr float kRunwayY = -738.3f;
    constexpr float kRunwayHeadingRad = 1.5707963f; // Facing West straight down the main strip
    constexpr std::uint64_t kLazerJetHash64 = 0x6C0088BE0B1440A1ULL;

    const ::vise::game::Streaming streaming(inv);
    const ::vise::game::World world(inv);
    ++airport_tp_ticks_;

    // Phase 0: Freeze player safely above runway & stream VCIA collision in.
    if (airport_tp_phase_ == 0U) {
        (void)streaming.request_collision_at_coord({kRunwayX, kRunwayY, 10.0f});
        (void)ped.freeze_entity_position(true);
        (void)ped.teleport({kRunwayX, kRunwayY, 22.0f}, kRunwayHeadingRad);
        airport_tp_phase_ = 1U;
        airport_tp_ticks_ = 0U;
        return;
    }

    // Phase 1: Wait for tarmac collision & exact ground Z, then drop player on the runway.
    if (airport_tp_phase_ == 1U) {
        (void)streaming.request_collision_at_coord({kRunwayX, kRunwayY, 10.0f});
        const auto gz = world.get_ground_z({kRunwayX, kRunwayY, 60.0f});
        if (gz.has_value() && std::isfinite(*gz) && *gz > -5.0f && airport_tp_ticks_ >= 15U) {
            airport_tp_ground_z_ = *gz;
        } else if (airport_tp_ticks_ < 120U) {
            return;
        }
        (void)ped.teleport({kRunwayX, kRunwayY, airport_tp_ground_z_ + 1.0f}, kRunwayHeadingRad);
        (void)ped.freeze_entity_position(false);
        char msg[160]{};
        std::snprintf(msg,
                      sizeof(msg),
                      "Teleported player to VCIA Runway (%.1f, %.1f, %.2f) after %u ticks.",
                      kRunwayX,
                      kRunwayY,
                      airport_tp_ground_z_,
                      static_cast<unsigned>(airport_tp_ticks_));
        log(LogLevel::Info, msg);
        airport_tp_phase_ = 2U;
        airport_tp_ticks_ = 0U;
        return;
    }

    // Phase 2: Spawn P-996 LAZER Fighter Jet lined up straight down the runway right ahead!
    if (airport_tp_phase_ == 2U) {
        if (airport_tp_ticks_ < 8U) {
            return;
        }
        const ::vise::Vec3 jet_pos{kRunwayX - 13.0f, kRunwayY, airport_tp_ground_z_ + 0.8f};
        const auto req_opt = ::vise::spawn::create_vehicle_tracked(
            host, kLazerJetHash64, jet_pos, kRunwayHeadingRad);
        if (req_opt.has_value() && *req_opt != 0U) {
            pending_spawn_req_id_ = *req_opt;
            pending_spawn_ticks_ = 0U;
            config::copy_fixed_str(pending_spawn_label_, "P-996 LAZER Fighter Jet");
            log(LogLevel::Info, "Queued P-996 LAZER Fighter Jet directly on VCIA Runway.");
        } else {
            log(LogLevel::Warn, "VCIA Runway jet spawn request was refused.");
        }
        (void)::vise::spawn::give_item_to_ped(
            host, ped.handle(), static_cast<std::uint32_t>(0x02874CE7U), 1, 3);
        update_toast_banner("Welcome to VCIA Runway — P-996 LAZER Ready!");
        airport_tp_active_ = false;
    }
}

bool ViseGameAdapter::request_heli_kit() noexcept {
    if (!initialized_.load(std::memory_order_acquire) || !natives_supported_) {
        return false;
    }
    heli_kit_active_ = true;
    heli_kit_phase_ = 0U;
    heli_kit_ticks_ = 0U;
    log(LogLevel::Info,
        "Queued one-time Buckingham Volatus heli + Parachute + Snap Gun + Meds care package.");
    return true;
}

void ViseGameAdapter::poll_pending_heli_kit() noexcept {
    if (!heli_kit_active_) {
        return;
    }
    const vise_host_api_v1* host_raw = as_host_api(api_);
    if (host_raw == nullptr) {
        heli_kit_active_ = false;
        return;
    }
    const ::vise::Host host(host_raw);
    const ::vise::game::NativeInvoker inv(host);
    if (!inv.ready()) {
        return;
    }
    const auto ped = ::vise::game::Player::local(inv).ped();
    if (!ped.valid() || !ped.exists()) {
        return;
    }
    const ::vise::NativeHandle ped_h = ped.handle();

    constexpr std::uint64_t kVolatusHeliHash64 = 0xD1AC77F0E14DBC67ULL; // Buckingham Volatus
    constexpr std::uint32_t kParachuteHash = 0x02874CE7U;               // tool_parachute_backpack
    constexpr std::uint32_t kSnapGunHash = 0xEE916660U;                 // tool_snap_gun
    constexpr std::uint32_t kTraumaKitHash = 0x5D2BDB2EU;               // consumable_pocket_trauma_kit_001
    constexpr std::uint32_t kFirstAidHash = 0xD2801C3FU;                // consumable_pocket_first_aid_kit_001
    constexpr std::uint32_t kZombixHash = 0x2D06662EU;                  // consumable_pocket_pills_001
    constexpr std::uint32_t kAdrenalineHash = 0x11B52F05U;              // consumable_pocket_bullshark_001

    ++heli_kit_ticks_;

    if (heli_kit_phase_ == 0U) {
        const bool heli_ok = request_spawn_vehicle(kVolatusHeliHash64, "Buckingham Volatus");
        const auto r_chute = ::vise::spawn::give_item_to_ped(host, ped_h, kParachuteHash, 1, 3);
        const auto r_snap = ::vise::spawn::give_item_to_ped(host, ped_h, kSnapGunHash, 1, 3);
        const auto r_trauma = ::vise::spawn::give_item_to_ped(host, ped_h, kTraumaKitHash, 5, 3);
        const auto r_aid = ::vise::spawn::give_item_to_ped(host, ped_h, kFirstAidHash, 5, 3);
        const auto r_zombix = ::vise::spawn::give_item_to_ped(host, ped_h, kZombixHash, 5, 3);
        const auto r_adren = ::vise::spawn::give_item_to_ped(host, ped_h, kAdrenalineHash, 3, 3);
        char msg[224]{};
        std::snprintf(msg,
                      sizeof(msg),
                      "HeliKit [1/2] volatus=%d chute=%d snap_gun=%d trauma=%d first_aid=%d zombix=%d adren=%d",
                      heli_ok ? 1 : 0,
                      (r_chute.has_value() && *r_chute) ? 1 : 0,
                      (r_snap.has_value() && *r_snap) ? 1 : 0,
                      (r_trauma.has_value() && *r_trauma) ? 1 : 0,
                      (r_aid.has_value() && *r_aid) ? 1 : 0,
                      (r_zombix.has_value() && *r_zombix) ? 1 : 0,
                      (r_adren.has_value() && *r_adren) ? 1 : 0);
        log(LogLevel::Info, msg);
        heli_kit_phase_ = 1U;
        heli_kit_ticks_ = 0U;
        return;
    }

    if (heli_kit_phase_ == 1U) {
        if (heli_kit_ticks_ < 15U) {
            return;
        }
        const ::vise::game::Inventory inv_api(inv);
        const std::int32_t inv_id = inv_api.get_inventory_id_from_ped(ped_h);
        struct MedTarget {
            const char* name;
            std::uint32_t hash;
            std::int64_t qty;
        };
        static constexpr MedTarget kMeds[] = {
            {"Trauma Kit", kTraumaKitHash, 10},
            {"First Aid Kit", kFirstAidHash, 10},
            {"Zombix", kZombixHash, 25},
            {"Adrenaline", kAdrenalineHash, 5},
        };
        for (const auto& m : kMeds) {
            std::int64_t before = -1;
            std::int64_t after = -1;
            const bool ok = set_inventory_item_quantity_direct(
                module_base_, inv_id, m.hash, m.qty, before, after);
            char mbuf[160]{};
            std::snprintf(mbuf,
                          sizeof(mbuf),
                          "HeliKit [2/2] %s (0x%08X): ok=%d %lld -> %lld",
                          m.name,
                          static_cast<unsigned>(m.hash),
                          ok ? 1 : 0,
                          static_cast<long long>(before),
                          static_cast<long long>(after));
            log(ok ? LogLevel::Info : LogLevel::Warn, mbuf);
        }
        update_toast_banner("Spawned Volatus Heli + Parachute + Snap Gun + Meds!");
        heli_kit_active_ = false;
    }
}

bool ViseGameAdapter::give_snap_gun_once() noexcept {
    if (!initialized_.load(std::memory_order_acquire) || !natives_supported_) {
        return false;
    }
    const vise_host_api_v1* host_raw = as_host_api(api_);
    if (host_raw == nullptr) {
        return false;
    }
    const ::vise::Host host(host_raw);
    const ::vise::game::NativeInvoker inv(host);
    if (!inv.ready()) {
        return false;
    }
    const auto ped = ::vise::game::Player::local(inv).ped();
    if (!ped.valid() || !ped.exists()) {
        return false;
    }
    const ::vise::NativeHandle ped_h = ped.handle();
    constexpr std::uint32_t kSnapGunHash = 0xEE916660U; // tool_snap_gun
    const auto res_swap =
        ::vise::spawn::give_item_to_ped(host, ped_h, kSnapGunHash, 1, ::vise::spawn::ItemGiveFit::swap_remove);
    const auto res_store =
        ::vise::spawn::give_item_to_ped(host, ped_h, kSnapGunHash, 1, ::vise::spawn::ItemGiveFit::store);
    const ::vise::game::Inventory inv_api(inv);
    const std::int32_t inv_id = inv_api.get_inventory_id_from_ped(ped_h);
    const std::int32_t qty =
        (inv_id != 0 && inv_id != -1)
            ? inv.call<std::int32_t>(
                  ::vise::natives::INVENTORY::_INVENTORY_GET_ITEM_QUANTITY_WITH_ITEMID,
                  inv_id,
                  kSnapGunHash,
                  false)
            : -1;
    char msg[160]{};
    std::snprintf(msg,
                  sizeof(msg),
                  "Snap Gun (0x%08X): swap=%d store=%d inv_qty=%d",
                  static_cast<unsigned>(kSnapGunHash),
                  (res_swap.has_value() && *res_swap) ? 1 : 0,
                  (res_store.has_value() && *res_store) ? 1 : 0,
                  static_cast<int>(qty));
    log(LogLevel::Info, msg);
    return (res_swap.has_value() && *res_swap) || (res_store.has_value() && *res_store);
}

bool ViseGameAdapter::force_third_person_once() noexcept {
    if (!initialized_.load(std::memory_order_acquire) || !natives_supported_) {
        return false;
    }
    const vise_host_api_v1* host_raw = as_host_api(api_);
    if (host_raw == nullptr) {
        return false;
    }
    const ::vise::game::NativeInvoker inv(host_raw);
    if (!inv.ready()) {
        return false;
    }
    const bool before = inv.call<bool>(
        ::vise::natives::CAMERA::IS_FIRST_PERSON_CAMERA_ACTIVE, false, false, false);
    (void)inv.invoke_void(::vise::natives::CAMERA::_SET_VIEW_MODE_FIRST_PERSON, false);
    char msg[128]{};
    std::snprintf(msg,
                  sizeof(msg),
                  "One-shot third_person executed (was_fpv=%d -> cleared native FP latch).",
                  before ? 1 : 0);
    log(LogLevel::Info, msg);
    return true;
}

bool ViseGameAdapter::is_model_in_cdimage(std::uint64_t model_hash64) const noexcept {
    if (model_hash64 == 0ULL || !initialized_.load(std::memory_order_acquire) || !natives_supported_) {
        return false;
    }
    const vise_host_api_v1* host_raw = as_host_api(api_);
    if (host_raw == nullptr) {
        return false;
    }
    const ::vise::game::NativeInvoker inv(host_raw);
    if (!inv.ready()) {
        return false;
    }
    return inv.call<bool>(::vise::natives::STREAMING::IS_MODEL_IN_CDIMAGE, model_hash64);
}

void ViseGameAdapter::set_wheel_aux_controls(bool horn,
                                             bool lights,
                                             bool radio,
                                             bool cam_view,
                                             float handbrake_norm,
                                             bool radio_stick_active,
                                             float radio_stick_x,
                                             float radio_stick_y) noexcept {
    g_hooks.pad_horn.store(horn, std::memory_order_relaxed);
    g_hooks.pad_lights.store(lights, std::memory_order_relaxed);
    g_hooks.pad_radio.store(radio, std::memory_order_relaxed);
    g_hooks.pad_cam_view.store(cam_view, std::memory_order_relaxed);
    g_hooks.aux_handbrake_norm.store(math::clamp(handbrake_norm, 0.0f, 1.0f),
                                     std::memory_order_relaxed);
    g_hooks.pad_radio_stick.store(radio_stick_active, std::memory_order_relaxed);
    g_hooks.pad_radio_rx.store(radio_stick_x, std::memory_order_relaxed);
    g_hooks.pad_radio_ry.store(radio_stick_y, std::memory_order_relaxed);
}

bool ViseGameAdapter::poll_snapshot(VehicleSnapshot& out) noexcept {
    if (!initialized_.load(std::memory_order_acquire) || !has_cap(caps_, AdapterCaps::TelemetryRead) || !cached_snap_valid_) {
        out = VehicleSnapshot{};
        return false;
    }
    out = cached_snap_;
    return true;
}

bool ViseGameAdapter::submit_physics(const PhysicsCommand& cmd) noexcept {
    last_aero_downforce_n_ = 0.0f;
    if (!initialized_.load(std::memory_order_acquire)) {
        return false;
    }
    if (!has_cap(caps_, AdapterCaps::ExternalForceImpulse) &&
        !has_cap(caps_, AdapterCaps::TireForceReplace)) {
        return false;
    }
    // Mode 3 runs 100% inside the 90-136 Hz physics substep (zero 25 Hz script-thread force pulses);
    // compute virtual aero downforce here for the F11 overlay DF: telemetry readout.
    if (cmd.mode == PhysicsMode::TireForceReplace) {
        if (cached_snap_valid_ && cached_snap_.in_vehicle && cached_snap_.is_player_driving &&
            has_last_tire_params_) {
            const math::Vec3 v_loc =
                cached_snap_.world_rot.normalized().conjugate().rotate(cached_snap_.linear_vel_world);
            const float v_fwd_pos = std::max(v_loc.y, 0.0f);
            const float v_sq = v_fwd_pos * v_fwd_pos;
            const float cl_tot =
                last_tire_params_.aero_cl_a_front + last_tire_params_.aero_cl_a_rear;
            last_aero_downforce_n_ = std::clamp(0.5f * 1.225f * v_sq * cl_tot, 0.0f, 18000.0f);
        }
        return true;
    }

    // Mode 2 applies extra vertical aero downforce via script native.
    const bool want_aero = (cmd.mode == PhysicsMode::HandlingPlusAugment);
    if (!want_aero || !natives_supported_ || !cached_snap_valid_ || !cached_snap_.in_vehicle ||
        !cached_snap_.is_player_driving || cached_snap_.speed_mps < 5.0f) {
        return true;
    }

    int grounded_wheels = 0;
    for (std::size_t i = 0; i < 4U; ++i) {
        if (cached_snap_.wheels[i].grounded) {
            ++grounded_wheels;
        }
    }
    if (grounded_wheels < 2) {
        return true;
    }

    const vise_host_api_v1* host_raw = as_host_api(api_);
    if (host_raw == nullptr || (last_veh_handle_lo_ == 0ULL && last_veh_handle_hi_ == 0ULL)) {
        return false;
    }

    // Extract local aero downforce (-Z) and apply 100% downforce (plus 25% aero drag in Mode 2;
    // in Mode 3 external_force_world.x/.y contains tire forces already injected per-wheel).
    const math::Quat q = cached_snap_.world_rot.normalized();
    const math::Vec3 f_loc = q.conjugate().rotate(cmd.external_force_world);
    const float downforce_z =
        std::isfinite(f_loc.z) ? math::clamp(f_loc.z, -18000.0f, 0.0f) : 0.0f;
    const bool apply_drag = (cmd.mode == PhysicsMode::HandlingPlusAugment);
    const float drag_x =
        (apply_drag && std::isfinite(f_loc.x)) ? math::clamp(f_loc.x * 0.25f, -4000.0f, 4000.0f) : 0.0f;
    const float drag_y =
        (apply_drag && std::isfinite(f_loc.y)) ? math::clamp(f_loc.y * 0.25f, -6000.0f, 6000.0f) : 0.0f;
    last_aero_downforce_n_ = -downforce_z;

    if (std::abs(downforce_z) < 25.0f && std::abs(drag_y) < 25.0f) {
        return true;
    }

    const math::Vec3 f_world = q.rotate({drag_x, drag_y, downforce_z});
    ::vise::NativeCall nc{};
    const ::vise::NativeHandle vh{last_veh_handle_lo_, last_veh_handle_hi_};
    if (!nc.push_handle(vh) ||
        !nc.push_i32(0) || // forceType = 0 (Internal Force, Newtons)
        !nc.push_vec3(::vise::Vec3{f_world.x, f_world.y, f_world.z}) ||
        !nc.push_u64(0ULL) || // verified 1.0.2.1 skipped pad cell (+0x28)
        !nc.push_bool(false) || // isDirectionRel = false (world-space)
        !nc.push_bool(false) || // isForceRel = false (direct Newtons, no mass multiply)
        !nc.push_bool(false)) { // highForce = false
        return false;
    }
    const ::vise::Host host(host_raw);
    return host.invoke_native(::vise::natives::ENTITY::APPLY_FORCE_TO_ENTITY_CENTER_OF_MASS, nc) ==
           VISE_OK;
}

bool ViseGameAdapter::submit_drivetrain(const DrivetrainCommand& cmd) noexcept {
    if (!initialized_.load(std::memory_order_acquire) || !has_cap(caps_, AdapterCaps::DrivetrainWrite)) {
        g_hooks.drivetrain_active.store(false, std::memory_order_release);
        return false;
    }
    // Publish ratio, max_rpm, clutch, and shift cut/blip in lockstep with target_gear so
    // detour_base_gearbox never sees a 1-tick torn pair of new gear + previous gear's ratio.
    const float safe_eff =
        (std::isfinite(cmd.effective_gear_ratio) && cmd.effective_gear_ratio > 0.0f)
            ? cmd.effective_gear_ratio
            : 0.0f;
    const float safe_max =
        (std::isfinite(cmd.max_rpm) && cmd.max_rpm > 1000.0f) ? cmd.max_rpm : 0.0f;
    g_hooks.sim_eff_ratio.store(safe_eff, std::memory_order_relaxed);
    g_hooks.sim_max_rpm.store(safe_max, std::memory_order_relaxed);
    g_hooks.shift_ign_cut.store(cmd.ignition_cut, std::memory_order_relaxed);
    g_hooks.shift_auto_blip.store(cmd.auto_blip, std::memory_order_relaxed);
    g_hooks.clutch_engagement.store(
        std::isfinite(cmd.clutch_engagement) ? math::clamp(cmd.clutch_engagement, 0.0f, 1.0f) : 1.0f,
        std::memory_order_relaxed);
    if (cmd.override_gear) {
        g_hooks.target_gear.store(cmd.target_gear, std::memory_order_release);
    }
    const bool active = cached_snap_valid_ && cached_snap_.in_vehicle &&
                        cached_snap_.is_player_driving &&
                        (g_hooks.player_gb.load(std::memory_order_acquire) != 0U);
    g_hooks.drivetrain_active.store(active, std::memory_order_release);
    return active;
}

bool ViseGameAdapter::submit_controls(const ControlOverride& cmd) noexcept {
    if (!initialized_.load(std::memory_order_acquire) || !has_cap(caps_, AdapterCaps::ControlOverride)) {
        g_hooks.ctrl_active.store(false, std::memory_order_release);
        return false;
    }
    const vise_host_api_v1* host = as_host_api(api_);
    bool menu_open = false;
    if (host_has_slot(host, offsetof(vise_host_api_v1, is_menu_open), sizeof(host->is_menu_open)) &&
        host->is_menu_open != nullptr) {
        std::int32_t open_flag = 0;
        if (host->is_menu_open(host->ctx, &open_flag) == VISE_OK && open_flag != 0) {
            menu_open = true;
        }
    }

    const bool active = cmd.enabled && !menu_open && cached_snap_valid_ &&
                        cached_snap_.in_vehicle && cached_snap_.is_player_driving;
    if (!active) {
        g_hooks.ctrl_active.store(false, std::memory_order_release);
        if (was_glancing_ && natives_supported_ && host != nullptr) {
            const ::vise::game::NativeInvoker inv(host);
            if (inv.ready()) {
                (void)inv.invoke_void(
                    ::vise::natives::CAMERA::_CAM_SET_GAMEPLAY_RELATIVE_HEADING_AND_PITCH,
                    0.0f,
                    0.0f,
                    1.0f);
            }
        }
        was_glancing_ = false;
        return true;
    }

    const float raw_steer = std::isfinite(cmd.steer_norm) ? cmd.steer_norm : 0.0f;
    const float scaled_steer =
        math::clamp(raw_steer * g_hooks.steer_lock_scale.load(std::memory_order_relaxed), -1.0f, 1.0f);
    g_hooks.steer_norm.store(scaled_steer, std::memory_order_relaxed);
    g_hooks.throttle_norm.store(
        std::isfinite(cmd.throttle_norm) ? math::clamp(cmd.throttle_norm, 0.0f, 1.0f) : 0.0f,
        std::memory_order_relaxed);
    g_hooks.brake_norm.store(
        std::isfinite(cmd.brake_norm) ? math::clamp(cmd.brake_norm, 0.0f, 1.0f) : 0.0f,
        std::memory_order_relaxed);
    g_hooks.handbrake_norm.store(
        std::isfinite(cmd.handbrake_norm) ? math::clamp(cmd.handbrake_norm, 0.0f, 1.0f) : 0.0f,
        std::memory_order_relaxed);
    // CameraController emits cabin_wheel_angle_rad with + = LEFT; 0x03D00CA0 expects + = RIGHT.
    const float cabin_right_rad =
        std::isfinite(cmd.cabin_wheel_angle_rad) ? -cmd.cabin_wheel_angle_rad : 0.0f;
    g_hooks.cabin_wheel_right_rad.store(cabin_right_rad, std::memory_order_relaxed);
    g_hooks.ctrl_active.store(true, std::memory_order_release);

    // Apply D-pad glance left/right/rear via verified 1.0.2.1 relative heading/pitch native (radians).
    // Pause glance while holding B (Radio Wheel) so D-Pad cleanly aims the Radio Wheel cursor!
    if (natives_supported_ && host != nullptr) {
        const bool radio_wheel_held = g_hooks.pad_radio.load(std::memory_order_relaxed);
        const float look_yaw =
            std::isfinite(cmd.look_yaw_offset_rad) ? cmd.look_yaw_offset_rad : 0.0f;
        const float look_pitch =
            std::isfinite(cmd.look_pitch_offset_rad) ? cmd.look_pitch_offset_rad : 0.0f;
        const bool glancing_now =
            !radio_wheel_held && (std::abs(look_yaw) > 0.005f || std::abs(look_pitch) > 0.005f);
        if (glancing_now || was_glancing_) {
            const ::vise::game::NativeInvoker inv(host);
            if (inv.ready()) {
                (void)inv.invoke_void(
                    ::vise::natives::CAMERA::_CAM_SET_GAMEPLAY_RELATIVE_HEADING_AND_PITCH,
                    glancing_now ? look_yaw : 0.0f,
                    glancing_now ? look_pitch : 0.0f,
                    1.0f);
            }
            was_glancing_ = glancing_now;
        }
    }
    return true;
}

bool ViseGameAdapter::apply_handling_override(const HandlingOverride& cmd) noexcept {
    if (!initialized_.load(std::memory_order_acquire) || !has_cap(caps_, AdapterCaps::HandlingWrite) || !natives_supported_) {
        return false;
    }
    const vise_host_api_v1* host_raw = as_host_api(api_);
    if (host_raw == nullptr) {
        return false;
    }
    const ::vise::Host host(host_raw);

    if (!cmd.enabled || !cached_snap_valid_ || !cached_snap_.in_vehicle ||
        (last_veh_handle_lo_ == 0ULL && last_veh_handle_hi_ == 0ULL)) {
        if (handling_override_active_) {
            (void)::vise::vehicle::reset_handling(
                host, ::vise::NativeHandle{handling_veh_lo_, handling_veh_hi_});
            handling_override_active_ = false;
            handling_veh_lo_ = 0ULL;
            handling_veh_hi_ = 0ULL;
            log(LogLevel::Info, "Mode 2 handling override restored to vehicle defaults.");
        }
        return true;
    }

    const ::vise::NativeHandle vh{last_veh_handle_lo_, last_veh_handle_hi_};
    if (handling_override_active_ &&
        (handling_veh_lo_ != vh.lo || handling_veh_hi_ != vh.hi)) {
        (void)::vise::vehicle::reset_handling(
            host, ::vise::NativeHandle{handling_veh_lo_, handling_veh_hi_});
        handling_override_active_ = false;
    }

    // Instance-scoped VISE handling tuning (power/top-speed only in Mode 2; never drop ride
    // height into GTA VI's bump stops).
    bool any_ok = false;
    if (cmd.grip_scale > 1.01f) {
        const float power_mult = math::clamp(cmd.grip_scale, 1.0f, 1.35f);
        any_ok |=
            ::vise::vehicle::set_handling_f32(host, vh, kHashCheatPowerIncrease, power_mult)
                .value_or(false);
        const float top_pct = math::clamp((power_mult - 1.0f) * 35.0f, 0.0f, 20.0f);
        any_ok |=
            ::vise::vehicle::set_handling_f32(host, vh, kHashTopSpeedModifierPct, top_pct)
                .value_or(false);
    }

    if (any_ok) {
        handling_override_active_ = true;
        handling_veh_lo_ = vh.lo;
        handling_veh_hi_ = vh.hi;
        char msg[160]{};
        std::snprintf(msg,
                      sizeof(msg),
                      "Mode 2 HandlingPlusAugment active (veh=0x%llX, scale=%.2f).",
                      static_cast<unsigned long long>(vh.lo),
                      static_cast<double>(cmd.grip_scale));
        log(LogLevel::Info, msg);
    }
    return any_ok;
}

void ViseGameAdapter::submit_hud(const HudDrawList& list) noexcept {
    if (!initialized_.load(std::memory_order_acquire) || !has_cap(caps_, AdapterCaps::HudOverlay)) {
        return;
    }
    hud_seqlock_.write(list);
    hud_has_data_.store(list.count > 0U, std::memory_order_release);
}

void ViseGameAdapter::render_hud(const void* vise_draw_api) noexcept {
    if (!initialized_.load(std::memory_order_acquire)) {
        return;
    }
    const auto* draw = static_cast<const vise_draw_api_v1*>(vise_draw_api);
    if (draw == nullptr || draw->size < offsetof(vise_draw_api_v1, measure_text) + sizeof(void*)) {
        return;
    }

    const bool show_mod_menu = mod_menu_open_.load(std::memory_order_acquire);
    const bool show_driving = hud_show_driving_.load(std::memory_order_acquire);

    bool use_legacy_dev_hud = false;
    if (show_driving && driving_hud_has_data_.load(std::memory_order_acquire)) {
        DrivingHudState dh{};
        if (driving_hud_seqlock_.try_read(dh)) {
            if (dh.show_dev_strip) {
                use_legacy_dev_hud = true;
            } else {
                draw_driving_hud(draw, dh);
            }
        }
    }

    if (show_driving && use_legacy_dev_hud && hud_has_data_.load(std::memory_order_acquire)) {
        HudDrawList list{};
        if (hud_seqlock_.try_read(list) && list.count > 0U) {
            const float vw = (draw->viewport_width > 1.0f) ? draw->viewport_width : 1920.0f;
            const float vh = (draw->viewport_height > 1.0f) ? draw->viewport_height : 1080.0f;
            const std::size_t cmd_count =
                std::min<std::size_t>(list.count, HudDrawList::kMaxCommands);

            for (std::size_t i = 0; i < cmd_count; ++i) {
                const HudCmd& cmd = list.cmds[i];
                float r = 1.0f;
                float g = 1.0f;
                float b = 1.0f;
                float a = 1.0f;
                unpack_rgba(cmd.color_rgba, r, g, b, a);

                switch (cmd.kind) {
                case HudCmdKind::Rect:
                    if (draw->draw_rect != nullptr) {
                        draw->draw_rect(draw->ctx,
                                        cmd.x * vw,
                                        cmd.y * vh,
                                        cmd.w_or_x2 * vw,
                                        cmd.h_or_y2 * vh,
                                        r,
                                        g,
                                        b,
                                        a,
                                        0.0f);
                    }
                    break;
                case HudCmdKind::Line:
                    if (draw->draw_line != nullptr) {
                        draw->draw_line(draw->ctx,
                                        cmd.x * vw,
                                        cmd.y * vh,
                                        cmd.w_or_x2 * vw,
                                        cmd.h_or_y2 * vh,
                                        r,
                                        g,
                                        b,
                                        a,
                                        (cmd.param1 > 0.0f) ? cmd.param1 : 1.0f);
                    }
                    break;
                case HudCmdKind::Text:
                    if (draw->draw_text != nullptr && cmd.text[0] != '\0') {
                        draw->draw_text(draw->ctx,
                                        cmd.x * vw,
                                        cmd.y * vh,
                                        make_str_view(cmd.text),
                                        (cmd.param1 > 0.0f) ? cmd.param1 : 1.0f,
                                        r,
                                        g,
                                        b,
                                        a,
                                        VISE_TEXT_ALIGN_LEFT);
                    }
                    break;
                case HudCmdKind::Arc:
                    if (draw->draw_line != nullptr && cmd.w_or_x2 > 0.0f) {
                        constexpr int kSegments = 16;
                        const float cx = cmd.x * vw;
                        const float cy = cmd.y * vh;
                        const float radius_px = cmd.w_or_x2 * vh;
                        const float start_rad = cmd.param1;
                        const float end_rad = cmd.param2;
                        const float thickness = (cmd.h_or_y2 > 0.0f) ? cmd.h_or_y2 : 1.5f;
                        const float step = (end_rad - start_rad) / static_cast<float>(kSegments);
                        float prev_x = cx + radius_px * std::cos(start_rad);
                        float prev_y = cy + radius_px * std::sin(start_rad);
                        for (int s = 1; s <= kSegments; ++s) {
                            const float ang = start_rad + step * static_cast<float>(s);
                            const float next_x = cx + radius_px * std::cos(ang);
                            const float next_y = cy + radius_px * std::sin(ang);
                            draw->draw_line(
                                draw->ctx, prev_x, prev_y, next_x, next_y, r, g, b, a, thickness);
                            prev_x = next_x;
                            prev_y = next_y;
                        }
                    }
                    break;
                }
            }
        }
    }

    if (show_driving) {
        InputChartState trace{};
        if (trace_seqlock_.try_read(trace) && trace.count >= 2U) {
            draw_input_trace_chart(draw, trace, 0.78f, 0.72f, 1.0f);
        }
    }

    if (show_mod_menu) {
        ModMenuState mm{};
        if (mod_menu_seqlock_.try_read(mm) && mm.open) {
            draw_mod_menu(draw, mm);
        }
    } else if (toast_visible_.load(std::memory_order_acquire)) {
        ToastBannerState tb{};
        if (toast_seqlock_.try_read(tb) && tb.text[0] != '\0') {
            draw_toast_banner(draw, tb.text);
        }
    }
}

void ViseGameAdapter::log(LogLevel level, const char* msg) noexcept {
    if (msg == nullptr) {
        return;
    }
    const vise_host_api_v1* host = as_host_api(api_);
    if (host_has_slot(host, offsetof(vise_host_api_v1, log), sizeof(host->log)) &&
        host->log != nullptr) {
        host->log(host->ctx, to_vise_log_level(level), make_str_view(msg));
    }
}

} // namespace gta6sim::adapter::vise
