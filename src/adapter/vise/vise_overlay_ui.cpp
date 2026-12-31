#include "adapter/vise/vise_overlay_ui.hpp"

#include <vise.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "math/vec3.hpp"

namespace gta6sim::adapter::vise {

namespace {

struct Rgba {
    float r;
    float g;
    float b;
    float a;
};

// Cohesive Motorsport Frosted-Glass Palette
constexpr Rgba kColBgTop{0.055f, 0.082f, 0.129f, 0.94f};       // #0E1521
constexpr Rgba kColBgBottom{0.039f, 0.055f, 0.086f, 0.95f};    // #0A0E16
constexpr Rgba kColCardInset{0.055f, 0.082f, 0.133f, 0.92f};   // #0E1522
constexpr Rgba kColBorder{0.153f, 0.224f, 0.322f, 0.85f};      // #273952
constexpr Rgba kColDivider{0.125f, 0.184f, 0.267f, 0.85f};     // #202F44
constexpr Rgba kColCyan{0.220f, 0.741f, 0.973f, 1.0f};         // #38BDF8
constexpr Rgba kColBlueDeep{0.008f, 0.518f, 0.780f, 1.0f};     // #0284C7
constexpr Rgba kColTabBarBg{0.047f, 0.071f, 0.114f, 0.96f};    // #0C121D
constexpr Rgba kColTabActive{0.078f, 0.192f, 0.298f, 0.96f};   // #14314C
constexpr Rgba kColRowZebra{1.0f, 1.0f, 1.0f, 0.025f};
constexpr Rgba kColRowSelBg{0.075f, 0.196f, 0.306f, 0.90f};    // #13324E
constexpr Rgba kColRowSelOut{0.220f, 0.741f, 0.973f, 0.45f};
constexpr Rgba kColPillIdle{0.075f, 0.110f, 0.169f, 0.95f};    // #131C2B
constexpr Rgba kColPillSel{0.047f, 0.133f, 0.212f, 0.98f};     // #0C2236
constexpr Rgba kColTextPrimary{0.973f, 0.980f, 0.988f, 1.0f};  // #F8FAFC
constexpr Rgba kColTextSecondary{0.796f, 0.835f, 0.882f, 1.0f}; // #CBD5E1
constexpr Rgba kColTextMuted{0.510f, 0.584f, 0.678f, 1.0f};    // #8295AD
constexpr Rgba kColValGold{0.992f, 0.878f, 0.278f, 1.0f};      // #FDE047
constexpr Rgba kColValCyan{0.490f, 0.827f, 0.988f, 1.0f};      // #7DD3FC
constexpr Rgba kColGreen{0.133f, 0.773f, 0.369f, 1.0f};        // #22C55E
constexpr Rgba kColRed{0.937f, 0.267f, 0.267f, 1.0f};          // #EF4444
constexpr Rgba kColBlue{0.376f, 0.647f, 0.980f, 1.0f};         // #60A5FA
constexpr Rgba kColAmber{0.961f, 0.620f, 0.043f, 1.0f};        // #F59E0B
constexpr Rgba kColBarTrack{0.095f, 0.133f, 0.196f, 0.92f};    // #182232

[[nodiscard]] inline float sanitize(float v) noexcept {
    return std::isfinite(v) ? v : 0.0f;
}

[[nodiscard]] inline vise_str_view_t make_view(const char* s) noexcept {
    if (s == nullptr) {
        return vise_str_view_t{nullptr, 0U};
    }
    return vise_str_view_t{s, std::strlen(s)};
}

[[nodiscard]] inline bool draw_api_valid(const vise_draw_api_v1* draw) noexcept {
    return draw != nullptr &&
           draw->size >= offsetof(vise_draw_api_v1, measure_text) + sizeof(void*);
}

[[nodiscard]] inline bool has_text_px(const vise_draw_api_v1* draw) noexcept {
    return draw != nullptr &&
           draw->size >= offsetof(vise_draw_api_v1, measure_text_px) + sizeof(void*) &&
           draw->draw_text_px != nullptr && draw->measure_text_px != nullptr;
}

[[nodiscard]] inline bool has_gradient(const vise_draw_api_v1* draw) noexcept {
    return draw != nullptr &&
           draw->size >= offsetof(vise_draw_api_v1, draw_rect_gradient) + sizeof(void*) &&
           draw->draw_rect_gradient != nullptr;
}

inline void ui_rect(const vise_draw_api_v1* draw,
                    float x,
                    float y,
                    float w,
                    float h,
                    Rgba col,
                    float rounding = 0.0f) noexcept {
    if (draw->draw_rect != nullptr && w > 0.0f && h > 0.0f) {
        draw->draw_rect(draw->ctx, x, y, w, h, col.r, col.g, col.b, col.a, rounding);
    }
}

inline void ui_rect_outline(const vise_draw_api_v1* draw,
                            float x,
                            float y,
                            float w,
                            float h,
                            Rgba col,
                            float rounding = 0.0f,
                            float thickness = 1.0f) noexcept {
    if (draw->draw_rect_outline != nullptr && w > 0.0f && h > 0.0f) {
        draw->draw_rect_outline(
            draw->ctx, x, y, w, h, col.r, col.g, col.b, col.a, rounding, thickness);
    }
}

inline void ui_line(const vise_draw_api_v1* draw,
                    float x1,
                    float y1,
                    float x2,
                    float y2,
                    Rgba col,
                    float thickness = 1.0f) noexcept {
    if (draw->draw_line != nullptr) {
        draw->draw_line(draw->ctx, x1, y1, x2, y2, col.r, col.g, col.b, col.a, thickness);
    }
}

inline void ui_text(const vise_draw_api_v1* draw,
                    float x,
                    float y,
                    const char* text,
                    float size_px,
                    std::int32_t weight,
                    Rgba col,
                    std::int32_t align = VISE_TEXT_ALIGN_LEFT) noexcept {
    if (text == nullptr || text[0] == '\0') {
        return;
    }
    const vise_str_view_t sv = make_view(text);
    if (has_text_px(draw)) {
        draw->draw_text_px(
            draw->ctx, x, y, sv, size_px, weight, col.r, col.g, col.b, col.a, align);
    } else if (draw->draw_text != nullptr) {
        const float scale = math::clamp(size_px / 15.0f, 0.55f, 3.0f);
        draw->draw_text(draw->ctx, x, y, sv, scale, col.r, col.g, col.b, col.a, align);
    }
}

inline void ui_measure_text(const vise_draw_api_v1* draw,
                            const char* text,
                            float size_px,
                            std::int32_t weight,
                            float& out_w,
                            float& out_h) noexcept {
    out_w = 0.0f;
    out_h = size_px;
    if (text == nullptr || text[0] == '\0') {
        return;
    }
    const vise_str_view_t sv = make_view(text);
    if (has_text_px(draw)) {
        draw->measure_text_px(draw->ctx, sv, size_px, weight, &out_w, &out_h);
    } else if (draw->measure_text != nullptr) {
        const float scale = math::clamp(size_px / 15.0f, 0.55f, 3.0f);
        draw->measure_text(draw->ctx, sv, scale, &out_w, &out_h);
    } else {
        out_w = static_cast<float>(sv.len) * size_px * 0.54f;
        out_h = size_px;
    }
}

void ui_panel_shell(const vise_draw_api_v1* draw,
                    float x,
                    float y,
                    float w,
                    float h,
                    float rounding = 9.0f) noexcept {
    // Base rounded obsidian frosted glass
    ui_rect(draw, x, y, w, h, kColBgBottom, rounding);

    // Subtle vertical frosted sheen across interior when ABI 1.10 gradient is available
    if (has_gradient(draw)) {
        draw->draw_rect_gradient(draw->ctx,
                                 x + 1.0f,
                                 y + 3.0f,
                                 std::max(0.0f, w - 2.0f),
                                 std::max(0.0f, h - 4.0f),
                                 kColBgTop.r,
                                 kColBgTop.g,
                                 kColBgTop.b,
                                 0.55f,
                                 kColBgBottom.r,
                                 kColBgBottom.g,
                                 kColBgBottom.b,
                                 0.15f,
                                 VISE_GRADIENT_VERTICAL);
        // Racing-cyan top highlight bar with subtle horizontal shimmer
        draw->draw_rect_gradient(draw->ctx,
                                 x + 2.0f,
                                 y,
                                 std::max(0.0f, w - 4.0f),
                                 3.5f,
                                 kColBlueDeep.r,
                                 kColBlueDeep.g,
                                 kColBlueDeep.b,
                                 1.0f,
                                 kColCyan.r,
                                 kColCyan.g,
                                 kColCyan.b,
                                 1.0f,
                                 VISE_GRADIENT_HORIZONTAL);
    } else {
        ui_rect(draw, x, y, w, 3.5f, kColCyan, 2.0f);
    }

    ui_rect_outline(draw, x, y, w, h, kColBorder, rounding, 1.2f);
}

void ui_badge_pill(const vise_draw_api_v1* draw,
                   float x,
                   float y,
                   float w,
                   float h,
                   const char* label,
                   Rgba bg,
                   Rgba fg,
                   bool with_dot = false,
                   Rgba dot_col = kColGreen) noexcept {
    ui_rect(draw, x, y, w, h, bg, 5.0f);
    if (with_dot) {
        ui_rect(draw, x + 7.0f, y + 0.5f * (h - 6.0f), 6.0f, 6.0f, dot_col, 3.0f);
        ui_text(draw,
                x + 17.0f,
                y + 3.0f,
                label,
                11.5f,
                VISE_TEXT_WEIGHT_SEMIBOLD,
                fg,
                VISE_TEXT_ALIGN_LEFT);
    } else {
        ui_text(draw,
                x + 0.5f * w,
                y + 3.0f,
                label,
                11.5f,
                VISE_TEXT_WEIGHT_SEMIBOLD,
                fg,
                VISE_TEXT_ALIGN_CENTER);
    }
}

void draw_compact_meter(const vise_draw_api_v1* draw,
                        float x,
                        float y,
                        float label_w,
                        float bar_w,
                        float bar_h,
                        const char* label,
                        const char* val_text,
                        float val_01,
                        Rgba fill_col) noexcept {
    ui_text(draw,
            x,
            y,
            label,
            12.0f,
            VISE_TEXT_WEIGHT_SEMIBOLD,
            kColTextSecondary,
            VISE_TEXT_ALIGN_LEFT);

    const float bx = x + label_w;
    ui_rect(draw, bx, y + 2.0f, bar_w, bar_h, Rgba{0.086f, 0.125f, 0.196f, 0.95f}, 3.0f);
    const float clamped = math::clamp(sanitize(val_01), 0.0f, 1.0f);
    if (clamped > 0.005f) {
        ui_rect(draw, bx, y + 2.0f, bar_w * clamped, bar_h, fill_col, 3.0f);
    }

    if (val_text != nullptr && val_text[0] != '\0') {
        ui_text(draw,
                bx + bar_w + 8.0f,
                y,
                val_text,
                12.0f,
                VISE_TEXT_WEIGHT_REGULAR,
                kColTextPrimary,
                VISE_TEXT_ALIGN_LEFT);
    }
}

void draw_compact_centered_meter(const vise_draw_api_v1* draw,
                                 float x,
                                 float y,
                                 float label_w,
                                 float bar_w,
                                 float bar_h,
                                 const char* label,
                                 const char* val_text,
                                 float val_neg1_1,
                                 Rgba fill_col) noexcept {
    ui_text(draw,
            x,
            y,
            label,
            12.0f,
            VISE_TEXT_WEIGHT_SEMIBOLD,
            kColTextSecondary,
            VISE_TEXT_ALIGN_LEFT);

    const float bx = x + label_w;
    const float cx = bx + 0.5f * bar_w;
    ui_rect(draw, bx, y + 2.0f, bar_w, bar_h, Rgba{0.086f, 0.125f, 0.196f, 0.95f}, 3.0f);

    const float clamped = math::clamp(sanitize(val_neg1_1), -1.0f, 1.0f);
    const float span = std::abs(clamped) * (0.5f * bar_w);
    if (span > 0.5f) {
        const float fx = (clamped >= 0.0f) ? cx : (cx - span);
        ui_rect(draw, fx, y + 2.0f, span, bar_h, fill_col, 2.0f);
    }
    ui_line(draw,
            cx,
            y,
            cx,
            y + bar_h + 4.0f,
            Rgba{0.58f, 0.65f, 0.75f, 0.85f},
            1.4f);

    if (val_text != nullptr && val_text[0] != '\0') {
        ui_text(draw,
                bx + bar_w + 8.0f,
                y,
                val_text,
                12.0f,
                VISE_TEXT_WEIGHT_REGULAR,
                kColTextPrimary,
                VISE_TEXT_ALIGN_LEFT);
    }
}

struct MenuRowItem {
    const char* label = "";
    char value[48]{};
    float bar_ratio = -1.0f; // >= 0 renders a sleek 2px micro-bar inside the value pill
    const char* desc1 = "";
    const char* desc2 = "";
};

void build_mod_menu_rows(const ModMenuState& st,
                         std::uint8_t tab,
                         MenuRowItem rows[10],
                         std::int32_t& out_count) noexcept {
    out_count = 0;

    if (tab == ModMenuState::kTabCarSetup) {
        out_count = ModMenuState::kCarSetupRowCount;

        // 0: Brake Bias (Front %)
        const float bb = math::clamp(sanitize(st.brake_bias_pct), 30.0f, 85.0f);
        rows[0].label = "Brake Bias (Front %)";
        std::snprintf(rows[0].value, sizeof(rows[0].value), "%.1f%%", static_cast<double>(bb));
        rows[0].bar_ratio = math::clamp((bb - 40.0f) / 35.0f, 0.0f, 1.0f);
        rows[0].desc1 = "Shifts brake balance Front vs. Rear (saved per car with [S]).";
        rows[0].desc2 = "Higher = more stable under braking; Lower = sharper turn-in & trail-braking.";

        // 1: ABS
        rows[1].label = "ABS";
        if (st.abs_mode == 1U) {
            std::snprintf(rows[1].value, sizeof(rows[1].value), "ON");
        } else if (st.abs_mode == 2U) {
            std::snprintf(rows[1].value, sizeof(rows[1].value), "OFF");
        } else {
            std::snprintf(rows[1].value, sizeof(rows[1].value), "Car Default");
        }
        rows[1].desc1 = "Anti-lock braking modulation per wheel (saved per car with [S]).";
        rows[1].desc2 = "Car Default uses real car spec; ON prevents lockups; OFF gives raw threshold braking.";

        // 2: Traction Control
        rows[2].label = "Traction Control";
        const int tc = static_cast<int>(math::clamp(static_cast<float>(st.tc_level), 0.0f, 5.0f));
        if (tc <= 0) {
            std::snprintf(rows[2].value, sizeof(rows[2].value), "OFF");
        } else {
            std::snprintf(rows[2].value, sizeof(rows[2].value), "TC %d", tc);
        }
        rows[2].bar_ratio = static_cast<float>(tc) / 5.0f;
        rows[2].desc1 = "Limits rear wheelspin on corner exit from OFF to TC 5 (saved per car).";
        rows[2].desc2 = "Higher TC catches power oversteer earlier; also adjustable live on red wheel dial.";

        // 3: Diff Power Lock
        const float lsd = math::clamp(sanitize(st.lsd_power_lock_pct), 0.0f, 100.0f);
        rows[3].label = "Diff Power Lock";
        std::snprintf(rows[3].value, sizeof(rows[3].value), "%.0f%%", static_cast<double>(lsd));
        rows[3].bar_ratio = lsd * 0.01f;
        rows[3].desc1 = "Salisbury limited-slip differential locking under throttle (saved per car).";
        rows[3].desc2 = "Higher = stronger twin-wheel exit drive & drift lock; Lower = freer rotation.";

        // 4: Handling Balance
        const float bal = math::clamp(sanitize(st.rear_grip_balance_delta), -0.25f, 0.25f);
        rows[4].label = "Handling Balance";
        if (std::abs(bal) < 0.004f) {
            std::snprintf(rows[4].value, sizeof(rows[4].value), "Neutral");
        } else if (bal < 0.0f) {
            const int pct = static_cast<int>(std::lround(-bal * 100.0f));
            std::snprintf(rows[4].value, sizeof(rows[4].value), "+%d%% Oversteer", pct);
        } else {
            const int pct = static_cast<int>(std::lround(bal * 100.0f));
            std::snprintf(rows[4].value, sizeof(rows[4].value), "+%d%% Understeer", pct);
        }
        rows[4].desc1 = "Live front/rear anti-roll bar & tire grip balance shift (saved per car).";
        rows[4].desc2 = "Oversteer loosens the rear for rotation; Understeer plants the rear for stability.";

        // 5: Car FFB Scale (Per-Car Gain Trim)
        const float ffb_sc = math::clamp(sanitize(st.car_ffb_scale), 0.40f, 1.60f);
        rows[5].label = "Car FFB Scale";
        std::snprintf(rows[5].value,
                      sizeof(rows[5].value),
                      "%.0f%%",
                      static_cast<double>(ffb_sc * 100.0f));
        rows[5].bar_ratio = math::clamp((ffb_sc - 0.40f) / 1.20f, 0.0f, 1.0f);
        rows[5].desc1 = "Per-car Force Feedback strength multiplier (40%-160%, saved per car).";
        rows[5].desc2 = "Trim heavy high-downforce cars (like GT3 RS) without changing global wheel gain.";

        // 6: Transmission
        rows[6].label = "Transmission";
        std::snprintf(
            rows[6].value, sizeof(rows[6].value), "%s", st.sequential_mode ? "SEQ" : "AUTO");
        rows[6].desc1 = "Switch between paddle Sequential (SEQ) and smart Automatic (AUTO) DCT gearbox.";
        rows[6].desc2 = "In AUTO, paddles still select R / N / 1 at a stop and override gears anytime.";

        // 7: Physics & Tire Model
        rows[7].label = "Physics & Tire Model";
        if (st.physics_mode == 2U) {
            std::snprintf(rows[7].value,
                          sizeof(rows[7].value),
                          "%s",
                          st.use_pacejka ? "M3 Pacejka" : "M3 Brush");
        } else if (st.physics_mode == 1U) {
            std::snprintf(rows[7].value, sizeof(rows[7].value), "M2 Handling");
        } else {
            std::snprintf(rows[7].value, sizeof(rows[7].value), "M1 Shadow");
        }
        rows[7].desc1 = "M3 Pacejka (recommended) replaces native tire forces live at physics substep rate.";
        rows[7].desc2 = "M3 Brush uses analytic brush tires; M2 adds aero only; M1 runs shadow telemetry.";
        return;
    }

    if (tab == ModMenuState::kTabWheelFfb) {
        out_count = ModMenuState::kWheelFfbRowCount;

        // 0: FFB Strength
        const float gain = math::clamp(sanitize(st.ffb_master_gain), 0.0f, 2.0f);
        rows[0].label = "FFB Strength";
        std::snprintf(
            rows[0].value, sizeof(rows[0].value), "%.0f%%", static_cast<double>(gain * 100.0f));
        rows[0].bar_ratio = math::clamp(gain / 1.5f, 0.0f, 1.0f);
        rows[0].desc1 = "Global Force Feedback gain across all cars. Press [A] after a few turns for Auto-FFB.";
        rows[0].desc2 = "Watch FFB OUT below - lower slightly if it flashes CLIP in fast corners.";

        // 1: FFB Damping
        const float damp = math::clamp(sanitize(st.ffb_damping), 0.0f, 1.0f);
        rows[1].label = "FFB Damping";
        std::snprintf(
            rows[1].value, sizeof(rows[1].value), "%.0f%%", static_cast<double>(damp * 100.0f));
        rows[1].bar_ratio = damp;
        rows[1].desc1 = "Velocity-based steering resistance to calm high-speed straight-line oscillation.";
        rows[1].desc2 = "Too low can feel twitchy on Logitech gears; too high slows quick counter-steering.";

        // 2: FFB Smoothing (LPF)
        const float lpf = math::clamp(sanitize(st.ffb_lpf_cutoff_hz), 5.0f, 80.0f);
        rows[2].label = "FFB Smoothing (LPF)";
        std::snprintf(rows[2].value, sizeof(rows[2].value), "%.0f Hz", static_cast<double>(lpf));
        rows[2].bar_ratio = math::clamp((lpf - 5.0f) / 75.0f, 0.0f, 1.0f);
        rows[2].desc1 = "2nd-order low-pass filter cutoff (Hz) smoothing road & physics micro-chatter.";
        rows[2].desc2 = "Lower Hz = silkier wheel feel; Higher Hz = sharper curb & surface detail.";

        // 3: FFB Min Force
        const float minf = math::clamp(sanitize(st.ffb_min_force), 0.0f, 0.30f);
        rows[3].label = "FFB Min Force";
        std::snprintf(
            rows[3].value, sizeof(rows[3].value), "%.0f%%", static_cast<double>(minf * 100.0f));
        rows[3].bar_ratio = math::clamp(minf / 0.25f, 0.0f, 1.0f);
        rows[3].desc1 = "Boosts tiny torques near center to cancel gear/belt wheel deadzones.";
        rows[3].desc2 = "Keep at 0%-4% on G923 to prevent center buzz; raise slightly if center feels hollow.";

        // 4: G923 Center Feel (Linearity)
        const float cg = math::clamp(sanitize(st.center_gamma), 0.50f, 1.50f);
        rows[4].label = "G923 Center Feel (Linearity)";
        const char* cg_tag = (cg < 0.96f) ? "Tight" : ((cg > 1.04f) ? "Soft" : "Linear");
        std::snprintf(rows[4].value,
                      sizeof(rows[4].value),
                      "%.2f (%s)",
                      static_cast<double>(cg),
                      cg_tag);
        rows[4].bar_ratio = math::clamp((cg - 0.50f) / 1.00f, 0.0f, 1.0f);
        rows[4].desc1 = "Nonlinear torque curve near center (1.00 = pure linear, <1.00 = tighter center).";
        rows[4].desc2 = "Lowering toward 0.85 adds crisp turn-in weight without clipping peak cornering.";

        // 5: Max Wheel Angle
        const float lock_deg = sanitize(st.wheel_lock_deg);
        rows[5].label = "Max Wheel Angle";
        if (lock_deg < 180.0f) {
            std::snprintf(rows[5].value, sizeof(rows[5].value), "AUTO");
        } else {
            const float clamped_lock = math::clamp(lock_deg, 180.0f, 1080.0f);
            std::snprintf(rows[5].value,
                          sizeof(rows[5].value),
                          "%.0f deg",
                          static_cast<double>(clamped_lock));
            rows[5].bar_ratio = math::clamp((clamped_lock - 360.0f) / 540.0f, 0.0f, 1.0f);
        }
        rows[5].desc1 = "Lock-to-lock steering range (AUTO uses each car's real steering rack, e.g. 540 deg).";
        rows[5].desc2 = "Keep G HUB / wheel driver at 900 deg; virtual soft-lock walls enforce this limit.";

        // 6: Soft-Lock Stiffness
        const float sl = math::clamp(sanitize(st.ffb_soft_lock), 0.0f, 1.0f);
        rows[6].label = "Soft-Lock Stiffness";
        std::snprintf(
            rows[6].value, sizeof(rows[6].value), "%.0f%%", static_cast<double>(sl * 100.0f));
        rows[6].bar_ratio = sl;
        rows[6].desc1 = "Firmness of the virtual end-stop wall when turning past Max Wheel Angle.";
        rows[6].desc2 = "Higher = sharper hard bump stop; 0% disables the virtual steering lock wall.";

        // 7: Wheel RPM Shift LEDs
        rows[7].label = "Wheel RPM Shift LEDs";
        std::snprintf(
            rows[7].value, sizeof(rows[7].value), "%s", st.rpm_leds_enabled ? "ON" : "OFF");
        rows[7].desc1 = "Drives native Logitech shift LEDs via DirectInput Escape (G HUB compatible).";
        rows[7].desc2 = "Sweeps from 45% to 96% redline synced 1:1 with live Mode 3 engine RPM.";

        // 8: FFB Polarity
        rows[8].label = "FFB Polarity";
        std::snprintf(
            rows[8].value, sizeof(rows[8].value), "%s", st.invert_ffb ? "INVERTED" : "NORMAL");
        rows[8].desc1 = "Flips steering torque direction if wheel pulls into turns instead of self-centering.";
        rows[8].desc2 = "Press [T] for a brief right-turn test pulse to confirm your wheel's polarity.";
        return;
    }

    // Tab 2: Pedals & Audio (7 rows)
    out_count = ModMenuState::kPedalsAudioRowCount;

    // 0: Brake Max Cutoff
    const float bmax = math::clamp(sanitize(st.brake_max_cutoff), 0.20f, 1.0f);
    rows[0].label = "Brake Max Cutoff";
    std::snprintf(
        rows[0].value, sizeof(rows[0].value), "%.0f%%", static_cast<double>(bmax * 100.0f));
    rows[0].bar_ratio = bmax;
    rows[0].desc1 = "Pedal travel % that registers as 100% brake pressure (watch red BRAKE bar below).";
    rows[0].desc2 = "Lower to 70%-85% for Logitech G920/G923 stiff rubber brake stop comfort.";

    // 1: Brake Force Curve
    const float bgamma = math::clamp(sanitize(st.brake_force_factor), 0.50f, 4.00f);
    rows[1].label = "Brake Force Curve";
    std::snprintf(rows[1].value, sizeof(rows[1].value), "%.2f", static_cast<double>(bgamma));
    rows[1].bar_ratio = math::clamp((bgamma - 0.50f) / 3.50f, 0.0f, 1.0f);
    rows[1].desc1 = "Progressive brake pedal gamma (1.00 = linear, 1.80 = iRacing rubber-stop curve).";
    rows[1].desc2 = "Higher values give finer trail-braking modulation in the first half of pedal travel.";

    // 2: Brake Deadzone
    const float bdz = math::clamp(sanitize(st.brake_deadzone), 0.0f, 0.25f);
    rows[2].label = "Brake Deadzone";
    std::snprintf(
        rows[2].value, sizeof(rows[2].value), "%.1f%%", static_cast<double>(bdz * 100.0f));
    rows[2].bar_ratio = math::clamp(bdz / 0.15f, 0.0f, 1.0f);
    rows[2].desc1 = "Ignores tiny brake pedal input at rest so resting your foot won't drag brakes.";
    rows[2].desc2 = "Keep around 1%-2% unless your pedal potentiometer jitters when released.";

    // 3: Throttle Max Cutoff
    const float tmax = math::clamp(sanitize(st.throttle_max_cutoff), 0.50f, 1.0f);
    rows[3].label = "Throttle Max Cutoff";
    std::snprintf(
        rows[3].value, sizeof(rows[3].value), "%.0f%%", static_cast<double>(tmax * 100.0f));
    rows[3].bar_ratio = tmax;
    rows[3].desc1 = "Accelerator travel % that hits 100% full throttle.";
    rows[3].desc2 = "98% guarantees clean full-throttle output even if your sensor wears slightly.";

    // 4: Clutch Max Cutoff
    const float cmax = math::clamp(sanitize(st.clutch_max_cutoff), 0.50f, 1.0f);
    rows[4].label = "Clutch Max Cutoff";
    std::snprintf(
        rows[4].value, sizeof(rows[4].value), "%.0f%%", static_cast<double>(cmax * 100.0f));
    rows[4].bar_ratio = cmax;
    rows[4].desc1 = "Clutch pedal travel % that fully disengages the clutch.";
    rows[4].desc2 = "Lower slightly if your clutch doesn't quite reach 100% on the blue bar below.";

    // 5: Tire Scrub Audio
    const float taud = math::clamp(sanitize(st.tire_audio_volume), 0.0f, 1.5f);
    rows[5].label = "Tire Scrub Audio";
    std::snprintf(
        rows[5].value, sizeof(rows[5].value), "%.0f%%", static_cast<double>(taud * 100.0f));
    rows[5].bar_ratio = math::clamp(taud, 0.0f, 1.0f);
    rows[5].desc1 = "Volume of in-cockpit tire understeer scrub, oversteer howl, gravel, wet & kerb DSP.";
    rows[5].desc2 = "Pairs with GTA VI's native synced engine sound (0% mutes custom tire/surface DSP).";

    // 6: Speed Units
    rows[6].label = "Speed Units";
    std::snprintf(rows[6].value, sizeof(rows[6].value), "%s", st.use_mph ? "MPH" : "KM/H");
    rows[6].desc1 = "Switches the bottom-right telemetry HUD speedometer between MPH and KM/H.";
    rows[6].desc2 = "Press [S] to save your preferred speed unit alongside wheel & per-car setups.";
}

} // namespace

// =============================================================================
// 0. Compact, High-Polish Bottom-Right Driving Telemetry Cluster
// =============================================================================
namespace {

struct BottomRightLayout {
    float sc = 1.0f;
    float hud_x = 0.0f;
    float hud_y = 0.0f;
    float hud_w = 244.0f;
    float hud_h = 114.0f;
    float chart_x = 0.0f;
    float chart_y = 0.0f;
    float chart_w = 224.0f;
    float chart_h = 114.0f;
};

[[nodiscard]] BottomRightLayout compute_bottom_right_layout(const ::vise_draw_api_v1* draw) noexcept {
    const float vw = (draw->viewport_width > 1.0f) ? draw->viewport_width : 1920.0f;
    const float vh = (draw->viewport_height > 1.0f) ? draw->viewport_height : 1080.0f;
    const float sc = math::clamp(vh / 1080.0f, 0.78f, 1.45f);

    BottomRightLayout l{};
    l.sc = sc;
    l.hud_w = 244.0f * sc;
    l.hud_h = 114.0f * sc;
    l.chart_w = 224.0f * sc;
    l.chart_h = l.hud_h;
    const float margin = 18.0f * sc;
    const float gap = 8.0f * sc;
    l.hud_x = std::max(12.0f, vw - margin - l.hud_w);
    l.hud_y = std::max(12.0f, vh - margin - l.hud_h);
    l.chart_x = std::max(12.0f, l.hud_x - gap - l.chart_w);
    l.chart_y = l.hud_y;
    return l;
}

void format_comma_int(int value, char* buf, std::size_t buf_sz) noexcept {
    const int v = std::max(0, value);
    if (v >= 1000) {
        std::snprintf(buf, buf_sz, "%d,%03d", v / 1000, v % 1000);
    } else {
        std::snprintf(buf, buf_sz, "%d", v);
    }
}

[[nodiscard]] Rgba surface_badge_bg(const char* label) noexcept {
    if (label == nullptr || label[0] == '\0') {
        return kColPillIdle;
    }
    if (label[0] == 'W') { // WET
        return Rgba{0.055f, 0.255f, 0.420f, 0.92f};
    }
    if (label[0] == 'K') { // KERB
        return Rgba{0.420f, 0.140f, 0.120f, 0.92f};
    }
    if (label[0] == 'G') { // GRASS / GRAVEL
        return Rgba{0.110f, 0.290f, 0.160f, 0.92f};
    }
    return Rgba{0.340f, 0.220f, 0.095f, 0.92f}; // DIRT / SAND
}

} // namespace

void draw_driving_hud(const ::vise_draw_api_v1* draw, const DrivingHudState& st) noexcept {
    if (!draw_api_valid(draw)) {
        return;
    }

    const BottomRightLayout lay = compute_bottom_right_layout(draw);
    const float sc = lay.sc;
    const float x0 = lay.hud_x;
    const float y0 = lay.hud_y;
    const float w = lay.hud_w;
    const float h = lay.hud_h;
    const float pad = 10.0f * sc;
    const float inner_w = w - 2.0f * pad;

    // Frosted dark obsidian glass card with crisp racing cyan top accent
    ui_panel_shell(draw, x0, y0, w, h, 8.0f * sc);

    const float rpm = math::clamp(sanitize(st.engine_rpm), 0.0f, 30000.0f);
    const float redline = math::clamp(sanitize(st.redline_rpm), 2000.0f, 30000.0f);
    const float max_rpm = math::clamp(sanitize(st.max_rpm), redline, 30000.0f);
    const float rpm_ratio = math::clamp(rpm / max_rpm, 0.0f, 1.0f);
    const float red_ratio = math::clamp(redline / max_rpm, 0.50f, 1.0f);
    const bool at_redline = (rpm >= redline * 0.985f);
    const bool near_shift = (rpm >= redline * 0.88f);

    // -------------------------------------------------------------------------
    // Row 1: 5 Precision Shift-Light LEDs across the top
    // -------------------------------------------------------------------------
    constexpr int kLeds = 5;
    const float led_y = y0 + 7.5f * sc;
    const float led_h = 4.5f * sc;
    const float led_gap = 4.0f * sc;
    const float led_w = (inner_w - led_gap * static_cast<float>(kLeds - 1)) /
                        static_cast<float>(kLeds);
    for (int i = 0; i < kLeds; ++i) {
        const float thresh = red_ratio * (0.74f + 0.062f * static_cast<float>(i));
        const bool lit = (rpm_ratio >= thresh);
        Rgba col = Rgba{0.105f, 0.145f, 0.215f, 0.85f};
        if (at_redline) {
            col = kColRed;
        } else if (lit) {
            col = (i < 2) ? kColGreen : ((i < 4) ? kColAmber : kColRed);
        }
        ui_rect(draw,
                x0 + pad + static_cast<float>(i) * (led_w + led_gap),
                led_y,
                led_w,
                led_h,
                col,
                2.2f * sc);
    }

    // -------------------------------------------------------------------------
    // Row 2: Left Hero Gear Tile + Right Speed, RPM & Clean Micro-Pills
    // -------------------------------------------------------------------------
    const float hero_y = y0 + 16.5f * sc;
    const float tile_w = 50.0f * sc;
    const float tile_h = 56.0f * sc;
    const float tile_x = x0 + pad;

    const Rgba tile_bg =
        st.overrev_rejected ? Rgba{0.28f, 0.06f, 0.07f, 0.94f} : Rgba{0.028f, 0.042f, 0.070f, 0.92f};
    const Rgba tile_rim = st.overrev_rejected
                              ? kColRed
                              : (at_redline ? kColAmber
                                            : Rgba{0.220f, 0.741f, 0.973f, 0.38f});
    ui_rect(draw, tile_x, hero_y, tile_w, tile_h, tile_bg, 6.0f * sc);
    ui_rect_outline(draw, tile_x, hero_y, tile_w, tile_h, tile_rim, 6.0f * sc, 1.0f);

    char gear_buf[8]{};
    if (st.gear < 0) {
        std::snprintf(gear_buf, sizeof(gear_buf), "R");
    } else if (st.gear == 0) {
        std::snprintf(gear_buf, sizeof(gear_buf), "N");
    } else {
        std::snprintf(gear_buf, sizeof(gear_buf), "%d", static_cast<int>(st.gear));
    }
    const Rgba gear_col =
        st.overrev_rejected ? kColRed : (near_shift ? kColAmber : kColTextPrimary);
    ui_text(draw,
            tile_x + 0.5f * tile_w,
            hero_y + 5.5f * sc,
            gear_buf,
            30.0f * sc,
            VISE_TEXT_WEIGHT_BOLD,
            gear_col,
            VISE_TEXT_ALIGN_CENTER);
    ui_text(draw,
            tile_x + 0.5f * tile_w,
            hero_y + 42.5f * sc,
            "GEAR",
            8.2f * sc,
            VISE_TEXT_WEIGHT_SEMIBOLD,
            kColTextMuted,
            VISE_TEXT_ALIGN_CENTER);

    // Right column beside Gear Tile
    const float rx = tile_x + tile_w + 10.0f * sc;
    const float r_right = x0 + w - pad;

    // Top-left of right column: SEQ / AUTO badge
    const float tx_w = (st.sequential_mode ? 34.0f : 40.0f) * sc;
    const float tx_h = 15.0f * sc;
    ui_rect(draw,
            rx,
            hero_y + 2.0f * sc,
            tx_w,
            tx_h,
            st.sequential_mode ? Rgba{0.114f, 0.306f, 0.847f, 0.90f} : kColPillIdle,
            3.5f * sc);
    ui_text(draw,
            rx + 0.5f * tx_w,
            hero_y + 3.5f * sc,
            st.sequential_mode ? "SEQ" : "AUTO",
            9.2f * sc,
            VISE_TEXT_WEIGHT_BOLD,
            kColTextPrimary,
            VISE_TEXT_ALIGN_CENTER);

    // Top-right: Big crisp Speed + unit suffix
    const float speed_mps = std::max(0.0f, sanitize(st.speed_mps));
    const float speed_disp = math::clamp(
        st.use_mph ? (speed_mps * 2.2369363f) : (speed_mps * 3.6f), 0.0f, 999.0f);
    char spd_num[16]{};
    std::snprintf(spd_num, sizeof(spd_num), "%d", static_cast<int>(std::lround(speed_disp)));
    const char* unit_str = st.use_mph ? "MPH" : "KM/H";
    float unit_w = 0.0f;
    float unit_h = 0.0f;
    ui_measure_text(draw, unit_str, 9.5f * sc, VISE_TEXT_WEIGHT_SEMIBOLD, unit_w, unit_h);
    ui_text(draw,
            r_right,
            hero_y + 11.5f * sc,
            unit_str,
            9.5f * sc,
            VISE_TEXT_WEIGHT_SEMIBOLD,
            kColTextMuted,
            VISE_TEXT_ALIGN_RIGHT);
    ui_text(draw,
            r_right - unit_w - 4.0f * sc,
            hero_y - 2.0f * sc,
            spd_num,
            25.0f * sc,
            VISE_TEXT_WEIGHT_BOLD,
            kColTextPrimary,
            VISE_TEXT_ALIGN_RIGHT);

    // Middle line: Clean RPM readout (right) + optional non-asphalt surface pill (left)
    const float mid_y = hero_y + 24.5f * sc;
    if (st.surface_label[0] != '\0') {
        float sw = 0.0f;
        float sh = 0.0f;
        ui_measure_text(draw, st.surface_label, 8.8f * sc, VISE_TEXT_WEIGHT_BOLD, sw, sh);
        const float spw = math::clamp(sw + 10.0f * sc, 36.0f * sc, 72.0f * sc);
        ui_rect(draw, rx, mid_y, spw, 14.0f * sc, surface_badge_bg(st.surface_label), 3.5f * sc);
        ui_text(draw,
                rx + 0.5f * spw,
                mid_y + 1.5f * sc,
                st.surface_label,
                8.8f * sc,
                VISE_TEXT_WEIGHT_BOLD,
                kColTextPrimary,
                VISE_TEXT_ALIGN_CENTER);
    }

    char rpm_num[20]{};
    format_comma_int(static_cast<int>(std::lround(rpm)), rpm_num, sizeof(rpm_num));
    char rpm_str[28]{};
    std::snprintf(rpm_str, sizeof(rpm_str), "%s RPM", rpm_num);
    ui_text(draw,
            r_right,
            mid_y + 0.5f * sc,
            rpm_str,
            11.2f * sc,
            VISE_TEXT_WEIGHT_SEMIBOLD,
            at_redline ? kColRed : kColTextSecondary,
            VISE_TEXT_ALIGN_RIGHT);

    // Micro-pill strip: BB%, optional TC, optional ABS, optional OVERREV
    const float pill_y = hero_y + 42.0f * sc;
    const float pill_h = 14.0f * sc;
    float px = rx;

    char bb_buf[20]{};
    const float bb_pct = math::clamp(sanitize(st.brake_bias_front) * 100.0f, 35.0f, 85.0f);
    std::snprintf(bb_buf, sizeof(bb_buf), "BB %.0f%%", static_cast<double>(bb_pct));
    const float bb_w = 46.0f * sc;
    ui_rect(draw, px, pill_y, bb_w, pill_h, kColPillIdle, 3.5f * sc);
    ui_text(draw,
            px + 0.5f * bb_w,
            pill_y + 1.5f * sc,
            bb_buf,
            8.8f * sc,
            VISE_TEXT_WEIGHT_SEMIBOLD,
            kColValCyan,
            VISE_TEXT_ALIGN_CENTER);
    px += bb_w + 4.0f * sc;

    if (st.tc_level > 0) {
        char tc_buf[12]{};
        std::snprintf(tc_buf, sizeof(tc_buf), "TC %d", static_cast<int>(st.tc_level));
        const float tc_w = 32.0f * sc;
        ui_rect(draw, px, pill_y, tc_w, pill_h, Rgba{0.07f, 0.25f, 0.24f, 0.90f}, 3.5f * sc);
        ui_text(draw,
                px + 0.5f * tc_w,
                pill_y + 1.5f * sc,
                tc_buf,
                8.8f * sc,
                VISE_TEXT_WEIGHT_BOLD,
                kColGreen,
                VISE_TEXT_ALIGN_CENTER);
        px += tc_w + 4.0f * sc;
    }

    if (st.abs_active) {
        const float abs_w = 30.0f * sc;
        ui_rect(draw, px, pill_y, abs_w, pill_h, kColAmber, 3.5f * sc);
        ui_text(draw,
                px + 0.5f * abs_w,
                pill_y + 1.5f * sc,
                "ABS",
                8.8f * sc,
                VISE_TEXT_WEIGHT_BOLD,
                Rgba{0.05f, 0.06f, 0.09f, 1.0f},
                VISE_TEXT_ALIGN_CENTER);
        px += abs_w + 4.0f * sc;
    }

    if (st.overrev_rejected && (px + 44.0f * sc <= r_right + 2.0f * sc)) {
        const float ov_w = 46.0f * sc;
        ui_rect(draw, px, pill_y, ov_w, pill_h, kColRed, 3.5f * sc);
        ui_text(draw,
                px + 0.5f * ov_w,
                pill_y + 1.5f * sc,
                "OVR",
                8.8f * sc,
                VISE_TEXT_WEIGHT_BOLD,
                kColTextPrimary,
                VISE_TEXT_ALIGN_CENTER);
    }

    // -------------------------------------------------------------------------
    // Row 3: Precision RPM Bar with Redline Tick
    // -------------------------------------------------------------------------
    const float bar_y = y0 + 79.0f * sc;
    const float bar_h = 6.0f * sc;
    ui_rect(draw, x0 + pad, bar_y, inner_w, bar_h, kColBarTrack, 3.0f * sc);
    const float fill_w = inner_w * rpm_ratio;
    if (fill_w > 1.0f) {
        const Rgba rpm_col = at_redline ? kColRed : (near_shift ? kColAmber : kColCyan);
        ui_rect(draw, x0 + pad, bar_y, fill_w, bar_h, rpm_col, 3.0f * sc);
    }
    const float red_x = x0 + pad + inner_w * red_ratio;
    ui_line(draw, red_x, bar_y - 1.5f * sc, red_x, bar_y + bar_h + 1.5f * sc,
            Rgba{0.96f, 0.98f, 1.0f, 0.85f}, 1.5f);

    // -------------------------------------------------------------------------
    // Row 4: Sleek Split Steering + FFB Hairline Meters
    // -------------------------------------------------------------------------
    const float bot_y = y0 + 93.0f * sc;
    const float half_w = 0.5f * (inner_w - 10.0f * sc);
    const float lbl_w = 24.0f * sc;
    const float meter_h = 4.5f * sc;
    const float meter_y = bot_y + 4.0f * sc;

    // Left half: Steering indicator
    ui_text(draw, x0 + pad, bot_y, "STR", 8.8f * sc, VISE_TEXT_WEIGHT_SEMIBOLD, kColTextMuted);
    const float sx = x0 + pad + lbl_w;
    const float sw = std::max(24.0f, half_w - lbl_w);
    const float scx = sx + 0.5f * sw;
    ui_rect(draw, sx, meter_y, sw, meter_h, kColBarTrack, 2.2f * sc);
    const float str_n = math::clamp(sanitize(st.steer_norm), -1.0f, 1.0f);
    const float str_span = std::abs(str_n) * (0.5f * sw);
    if (str_span > 0.5f) {
        const float fx = (str_n >= 0.0f) ? scx : (scx - str_span);
        ui_rect(draw, fx, meter_y, str_span, meter_h, Rgba{0.220f, 0.741f, 0.973f, 0.75f}, 1.5f * sc);
    }
    ui_line(draw, scx, meter_y - 2.0f * sc, scx, meter_y + meter_h + 2.0f * sc,
            Rgba{0.62f, 0.70f, 0.80f, 0.75f}, 1.0f);
    const float needle_x = scx + str_n * (0.5f * sw - 1.5f * sc);
    ui_rect(draw, needle_x - 1.5f * sc, meter_y - 1.5f * sc, 3.0f * sc, meter_h + 3.0f * sc,
            kColTextPrimary, 1.0f);

    // Right half: FFB load bar
    const float fx0 = x0 + pad + half_w + 10.0f * sc;
    ui_text(draw,
            fx0,
            bot_y,
            "FFB",
            8.8f * sc,
            VISE_TEXT_WEIGHT_SEMIBOLD,
            st.ffb_clipping ? kColRed : kColTextMuted);
    const float fbx = fx0 + lbl_w;
    const float fbw = std::max(24.0f, half_w - lbl_w);
    ui_rect(draw, fbx, meter_y, fbw, meter_h, kColBarTrack, 2.2f * sc);
    const float ffb_n = math::clamp(sanitize(st.ffb_load_norm), 0.0f, 1.0f);
    const float ffb_fill = fbw * ffb_n;
    if (ffb_fill > 0.5f) {
        const Rgba fcol =
            st.ffb_clipping ? kColRed : ((ffb_n >= 0.80f) ? kColAmber : kColCyan);
        ui_rect(draw, fbx, meter_y, ffb_fill, meter_h, fcol, 2.2f * sc);
    }
}

// =============================================================================
// 1. Unified 4-Tab Mod Menu (F10)
// =============================================================================
void draw_mod_menu(const ::vise_draw_api_v1* draw, const ModMenuState& state) noexcept {
    if (!draw_api_valid(draw) || !state.open) {
        return;
    }

    const std::uint8_t tab =
        (state.active_tab < ModMenuState::kTabCount) ? state.active_tab : ModMenuState::kTabCarSetup;
    const bool is_spawner_tab = (tab == ModMenuState::kTabCarSpawner);

    MenuRowItem rows[10]{};
    std::int32_t row_count = 0;
    if (!is_spawner_tab) {
        build_mod_menu_rows(state, tab, rows, row_count);
    }

    const std::int32_t sel_row =
        (row_count > 0) ? std::clamp(state.selected_row, 0, row_count - 1) : -1;

    const std::uint8_t cat_count = std::clamp<std::uint8_t>(
        state.spawner_category_count, 1U, ModMenuState::kMaxSpawnerCategories);
    const std::uint8_t active_cat =
        (state.spawner_active_category < cat_count) ? state.spawner_active_category : 0U;
    const std::uint8_t entry_count =
        std::min<std::uint8_t>(state.spawner_entry_count, ModMenuState::kMaxSpawnerEntries);
    const std::int32_t sel_entry = (entry_count > 0U)
                                       ? std::clamp<std::int32_t>(
                                             state.spawner_selected_entry,
                                             0,
                                             static_cast<std::int32_t>(entry_count) - 1)
                                       : -1;

    const bool show_live_wheel = (tab == ModMenuState::kTabWheelFfb);
    const bool show_live_pedals = (tab == ModMenuState::kTabPedalsAudio);
    const bool has_status = (state.status_banner[0] != '\0');

    constexpr float kPx = 28.0f;
    constexpr float kPy = 28.0f;
    constexpr float kPw = 620.0f;
    constexpr float kPad = 18.0f;
    constexpr float kHeaderH = 54.0f;
    constexpr float kTabBarH = 34.0f;
    constexpr float kRowH = 26.0f;
    constexpr float kRowPitch = 28.0f;
    constexpr float kCatBarH = 30.0f;
    constexpr float kSpawnRowH = 28.0f;
    constexpr float kSpawnRowPitch = 30.0f;
    const float live_h = show_live_wheel ? 66.0f : (show_live_pedals ? 86.0f : 0.0f);
    constexpr float kDescBoxH = 44.0f;
    const float status_h = has_status ? 32.0f : 0.0f;
    constexpr float kFooterH = 34.0f;

    const float spawner_list_h =
        (entry_count > 0U) ? (static_cast<float>(entry_count) * kSpawnRowPitch) : 44.0f;
    const float body_h =
        is_spawner_tab
            ? (kCatBarH + 12.0f + spawner_list_h)
            : (static_cast<float>(row_count) * kRowPitch + (live_h > 0.0f ? (live_h + 10.0f) : 0.0f));

    const float ph = 14.0f + kHeaderH + 10.0f + kTabBarH + 12.0f + body_h +
                     (kDescBoxH + 10.0f) +
                     (status_h > 0.0f ? (status_h + 6.0f) : 0.0f) + kFooterH;

    // Frosted dark glass shell
    ui_panel_shell(draw, kPx, kPy, kPw, ph, 10.0f);

    const float x = kPx + kPad;
    const float inner_w = kPw - 2.0f * kPad;
    float y = kPy + 14.0f;

    // -------------------------------------------------------------------------
    // Header Band: Title, Car Name & Clean Status Pills (ZERO Debug Clutter)
    // -------------------------------------------------------------------------
    ui_text(draw, x, y, "APEX VI", 17.5f, VISE_TEXT_WEIGHT_BOLD, kColTextPrimary);
    ui_text(draw, x + 78.0f, y + 3.0f, "MOD MENU", 12.5f, VISE_TEXT_WEIGHT_SEMIBOLD, kColCyan);

    const char* subtitle = "On Foot";
    if (state.in_vehicle) {
        subtitle = (state.car_name[0] != '\0') ? state.car_name : "Active Vehicle";
    }
    ui_text(draw, x, y + 25.0f, subtitle, 12.5f, VISE_TEXT_WEIGHT_REGULAR, kColTextSecondary);

    // Top-right clean hardware & transmission pills
    float badge_right = kPx + kPw - kPad;
    const float badge_y = y + 2.0f;
    constexpr float kBadgeH = 21.0f;

    // Transmission pill
    const float tx_w = state.sequential_mode ? 44.0f : 52.0f;
    badge_right -= tx_w;
    ui_badge_pill(draw,
                  badge_right,
                  badge_y,
                  tx_w,
                  kBadgeH,
                  state.sequential_mode ? "SEQ" : "AUTO",
                  state.sequential_mode ? Rgba{0.114f, 0.306f, 0.847f, 0.90f} : kColPillIdle,
                  kColTextPrimary);

    // Wheel RPM LEDs pill (only when connected)
    if (state.rpm_leds_connected) {
        constexpr float kLedW = 48.0f;
        badge_right -= (kLedW + 6.0f);
        ui_badge_pill(draw,
                      badge_right,
                      badge_y,
                      kLedW,
                      kBadgeH,
                      "LEDS",
                      Rgba{0.055f, 0.227f, 0.329f, 0.92f},
                      kColValCyan);
    }

    // Wheel connected status pill
    const float wh_w = state.wheel_connected ? 86.0f : 90.0f;
    badge_right -= (wh_w + 6.0f);
    ui_badge_pill(draw,
                  badge_right,
                  badge_y,
                  wh_w,
                  kBadgeH,
                  state.wheel_connected ? "WHEEL OK" : "NO WHEEL",
                  state.wheel_connected ? Rgba{0.055f, 0.220f, 0.145f, 0.92f}
                                        : Rgba{0.270f, 0.165f, 0.045f, 0.92f},
                  state.wheel_connected ? Rgba{0.525f, 0.937f, 0.675f, 1.0f} : kColAmber,
                  true,
                  state.wheel_connected ? kColGreen : kColAmber);

    y += kHeaderH;

    // -------------------------------------------------------------------------
    // 4 Sleek Pill Tabs: [Q] CAR SETUP | WHEEL & FFB | PEDALS & AUDIO | CAR SPAWNER [E]
    // -------------------------------------------------------------------------
    y += 4.0f;
    ui_rect(draw, x, y, inner_w, kTabBarH, kColTabBarBg, 7.0f);
    ui_rect_outline(draw, x, y, inner_w, kTabBarH, kColDivider, 7.0f, 1.0f);

    constexpr float kKeyHintW = 32.0f;
    ui_text(draw,
            x + 16.0f,
            y + 9.0f,
            "[Q]",
            11.2f,
            VISE_TEXT_WEIGHT_SEMIBOLD,
            kColTextMuted,
            VISE_TEXT_ALIGN_CENTER);
    ui_text(draw,
            x + inner_w - 16.0f,
            y + 9.0f,
            "[E]",
            11.2f,
            VISE_TEXT_WEIGHT_SEMIBOLD,
            kColTextMuted,
            VISE_TEXT_ALIGN_CENTER);

    const float tabs_x = x + kKeyHintW;
    const float tabs_w = inner_w - 2.0f * kKeyHintW;
    constexpr float kTabGap = 4.0f;
    const float tab_w =
        (tabs_w - static_cast<float>(ModMenuState::kTabCount - 1U) * kTabGap) /
        static_cast<float>(ModMenuState::kTabCount);
    static constexpr const char* kTabLabels[ModMenuState::kTabCount] = {
        "CAR SETUP",
        "WHEEL & FFB",
        "PEDALS & AUDIO",
        "CAR SPAWNER",
    };

    for (std::uint8_t t = 0U; t < ModMenuState::kTabCount; ++t) {
        const float tx = tabs_x + static_cast<float>(t) * (tab_w + kTabGap);
        const bool active = (t == tab);
        if (active) {
            ui_rect(draw, tx, y + 3.0f, tab_w, kTabBarH - 6.0f, kColTabActive, 5.0f);
            ui_rect(draw, tx + 8.0f, y + kTabBarH - 4.0f, tab_w - 16.0f, 2.5f, kColCyan, 1.0f);
        }
        ui_text(draw,
                tx + 0.5f * tab_w,
                y + 9.5f,
                kTabLabels[t],
                11.6f,
                active ? VISE_TEXT_WEIGHT_BOLD : VISE_TEXT_WEIGHT_SEMIBOLD,
                active ? kColTextPrimary : kColTextMuted,
                VISE_TEXT_ALIGN_CENTER);
    }

    y += kTabBarH + 14.0f;

    if (is_spawner_tab) {
        // ---------------------------------------------------------------------
        // Tab 3: Categorized Car Spawner (Category Pills + Numbered Vehicle List)
        // ---------------------------------------------------------------------
        ui_rect(draw, x, y, inner_w, kCatBarH, kColCardInset, 6.0f);
        ui_rect_outline(draw, x, y, inner_w, kCatBarH, kColDivider, 6.0f, 1.0f);

        static constexpr const char* kDefaultCatNames[ModMenuState::kMaxSpawnerCategories] = {
            "SUPER",
            "SPORTS",
            "MUSCLE",
            "CLASSICS",
            "RALLY/SUV",
        };

        constexpr float kCatPad = 4.0f;
        constexpr float kCatGap = 4.0f;
        const float cat_w =
            (inner_w - 2.0f * kCatPad - kCatGap * static_cast<float>(cat_count - 1U)) /
            static_cast<float>(cat_count);

        for (std::uint8_t c = 0U; c < cat_count; ++c) {
            const float cx = x + kCatPad + static_cast<float>(c) * (cat_w + kCatGap);
            const bool active = (c == active_cat);
            if (active) {
                ui_rect(draw, cx, y + 3.0f, cat_w, kCatBarH - 6.0f, kColTabActive, 4.0f);
                ui_rect(draw, cx + 8.0f, y + kCatBarH - 4.0f, cat_w - 16.0f, 2.0f, kColValGold, 1.0f);
            }
            const char* cname = (state.spawner_category_names[c][0] != '\0')
                                    ? state.spawner_category_names[c]
                                    : kDefaultCatNames[c];
            ui_text(draw,
                    cx + 0.5f * cat_w,
                    y + 7.5f,
                    cname,
                    11.5f,
                    active ? VISE_TEXT_WEIGHT_BOLD : VISE_TEXT_WEIGHT_SEMIBOLD,
                    active ? kColTextPrimary : kColTextMuted,
                    VISE_TEXT_ALIGN_CENTER);
        }

        y += kCatBarH + 12.0f;

        if (entry_count == 0U) {
            ui_text(draw,
                    kPx + 0.5f * kPw,
                    y + 10.0f,
                    "No vehicles in this category",
                    13.0f,
                    VISE_TEXT_WEIGHT_REGULAR,
                    kColTextMuted,
                    VISE_TEXT_ALIGN_CENTER);
            y += 44.0f;
        } else {
            for (std::uint8_t i = 0U; i < entry_count; ++i) {
                const bool sel = (static_cast<std::int32_t>(i) == sel_entry);
                if (sel) {
                    ui_rect(draw, x - 4.0f, y, inner_w + 8.0f, kSpawnRowH, kColRowSelBg, 6.0f);
                    ui_rect_outline(
                        draw, x - 4.0f, y, inner_w + 8.0f, kSpawnRowH, kColRowSelOut, 6.0f, 1.0f);
                    ui_rect(draw, x - 4.0f, y + 4.0f, 3.0f, kSpawnRowH - 8.0f, kColCyan, 1.5f);
                } else if ((i & 1U) != 0U) {
                    ui_rect(draw, x - 4.0f, y, inner_w + 8.0f, kSpawnRowH, kColRowZebra, 4.0f);
                }

                // Sleek number badge [1]..[9], [0]
                char idx_buf[8]{};
                const unsigned disp_num = (i < 9U) ? static_cast<unsigned>(i + 1U) : 0U;
                std::snprintf(idx_buf, sizeof(idx_buf), "%u", disp_num);
                ui_rect(draw,
                        x + 6.0f,
                        y + 3.5f,
                        22.0f,
                        21.0f,
                        sel ? Rgba{0.114f, 0.306f, 0.545f, 0.95f} : kColPillIdle,
                        4.0f);
                ui_text(draw,
                        x + 17.0f,
                        y + 7.0f,
                        idx_buf,
                        12.0f,
                        VISE_TEXT_WEIGHT_BOLD,
                        sel ? kColTextPrimary : kColTextMuted,
                        VISE_TEXT_ALIGN_CENTER);

                // Car Name
                const char* car_label = (state.spawner_entries[i].name[0] != '\0')
                                            ? state.spawner_entries[i].name
                                            : "Unnamed Vehicle";
                ui_text(draw,
                        x + 38.0f,
                        y + 6.0f,
                        car_label,
                        13.5f,
                        sel ? VISE_TEXT_WEIGHT_BOLD : VISE_TEXT_WEIGHT_REGULAR,
                        sel ? kColTextPrimary : kColTextSecondary,
                        VISE_TEXT_ALIGN_LEFT);

                // Layout / Power Spec Pill on Right
                if (state.spawner_entries[i].spec[0] != '\0') {
                    float spec_w = 0.0f;
                    float spec_h = 0.0f;
                    ui_measure_text(draw,
                                    state.spawner_entries[i].spec,
                                    11.6f,
                                    VISE_TEXT_WEIGHT_SEMIBOLD,
                                    spec_w,
                                    spec_h);
                    const float pill_w = math::clamp(spec_w + 18.0f, 96.0f, 232.0f);
                    const float pill_x = x + inner_w - pill_w;
                    ui_rect(draw,
                            pill_x,
                            y + 3.5f,
                            pill_w,
                            21.0f,
                            sel ? kColPillSel : kColPillIdle,
                            5.0f);
                    ui_text(draw,
                            pill_x + pill_w - 9.0f,
                            y + 7.0f,
                            state.spawner_entries[i].spec,
                            11.6f,
                            VISE_TEXT_WEIGHT_SEMIBOLD,
                            sel ? kColValGold : kColValCyan,
                            VISE_TEXT_ALIGN_RIGHT);
                }

                y += kSpawnRowPitch;
            }
        }
    } else {
        // ---------------------------------------------------------------------
        // Tabs 0-2: Generous Tuning Row List (26px row height, value pills)
        // ---------------------------------------------------------------------
        constexpr float kValPillW = 166.0f;
        constexpr float kValPillH = 21.0f;

        for (std::int32_t i = 0; i < row_count; ++i) {
            const bool sel = (i == sel_row);
            if (sel) {
                ui_rect(draw, x - 4.0f, y, inner_w + 8.0f, kRowH, kColRowSelBg, 6.0f);
                ui_rect_outline(draw, x - 4.0f, y, inner_w + 8.0f, kRowH, kColRowSelOut, 6.0f, 1.0f);
                ui_rect(draw, x - 4.0f, y + 4.0f, 3.0f, kRowH - 8.0f, kColCyan, 1.5f);
            } else if ((i & 1) != 0) {
                ui_rect(draw, x - 4.0f, y, inner_w + 8.0f, kRowH, kColRowZebra, 4.0f);
            }

            // Row label
            ui_text(draw,
                    x + 10.0f,
                    y + 5.0f,
                    rows[i].label,
                    13.5f,
                    sel ? VISE_TEXT_WEIGHT_SEMIBOLD : VISE_TEXT_WEIGHT_REGULAR,
                    sel ? kColTextPrimary : kColTextSecondary,
                    VISE_TEXT_ALIGN_LEFT);

            // Right-aligned value pill
            const float pill_x = x + inner_w - kValPillW;
            const float pill_y = y + 0.5f * (kRowH - kValPillH);
            ui_rect(draw, pill_x, pill_y, kValPillW, kValPillH, sel ? kColPillSel : kColPillIdle, 5.0f);

            if (rows[i].bar_ratio >= 0.0f) {
                const float fill_w = (kValPillW - 8.0f) * math::clamp(rows[i].bar_ratio, 0.0f, 1.0f);
                if (fill_w > 1.0f) {
                    ui_rect(draw,
                            pill_x + 4.0f,
                            pill_y + kValPillH - 2.5f,
                            fill_w,
                            2.0f,
                            sel ? kColValGold : Rgba{0.220f, 0.741f, 0.973f, 0.65f},
                            1.0f);
                }
            }

            if (sel) {
                ui_text(draw,
                        pill_x + 8.0f,
                        pill_y + 3.0f,
                        "<",
                        12.5f,
                        VISE_TEXT_WEIGHT_BOLD,
                        kColCyan,
                        VISE_TEXT_ALIGN_LEFT);
                ui_text(draw,
                        pill_x + kValPillW - 8.0f,
                        pill_y + 3.0f,
                        ">",
                        12.5f,
                        VISE_TEXT_WEIGHT_BOLD,
                        kColCyan,
                        VISE_TEXT_ALIGN_RIGHT);
                ui_text(draw,
                        pill_x + 0.5f * kValPillW,
                        pill_y + 3.0f,
                        rows[i].value,
                        12.8f,
                        VISE_TEXT_WEIGHT_BOLD,
                        kColValGold,
                        VISE_TEXT_ALIGN_CENTER);
            } else {
                ui_text(draw,
                        pill_x + kValPillW - 10.0f,
                        pill_y + 3.0f,
                        rows[i].value,
                        12.5f,
                        VISE_TEXT_WEIGHT_SEMIBOLD,
                        kColValCyan,
                        VISE_TEXT_ALIGN_RIGHT);
            }

            y += kRowPitch;
        }

        // ---------------------------------------------------------------------
        // Live Compact Bar Visualizer (ONLY on Tab 1: Wheel & Tab 2: Pedals)
        // ---------------------------------------------------------------------
        if (show_live_wheel) {
            y += 8.0f;
            ui_rect(draw, x, y, inner_w, live_h, kColCardInset, 7.0f);
            ui_rect_outline(draw, x, y, inner_w, live_h, kColDivider, 7.0f, 1.0f);

            const float mx = x + 12.0f;
            const float label_w = 72.0f;
            const float val_col_w = 78.0f;
            const float bar_w = std::max(60.0f, inner_w - 24.0f - label_w - val_col_w);
            const float half_lock = (sanitize(state.wheel_lock_deg) >= 180.0f)
                                        ? (0.5f * sanitize(state.wheel_lock_deg))
                                        : 270.0f;
            const float steer_deg = sanitize(state.steer_deg);

            char steer_txt[32]{};
            std::snprintf(steer_txt, sizeof(steer_txt), "%+6.1f deg", static_cast<double>(steer_deg));
            draw_compact_centered_meter(draw,
                                        mx,
                                        y + 12.0f,
                                        label_w,
                                        bar_w,
                                        11.0f,
                                        "STEER",
                                        steer_txt,
                                        steer_deg / std::max(half_lock, 45.0f),
                                        kColCyan);

            const float ffb_out = math::clamp(sanitize(state.ffb_torque_sent), -1.0f, 1.0f);
            char ffb_txt[32]{};
            std::snprintf(ffb_txt,
                          sizeof(ffb_txt),
                          "%+4.0f%%%s",
                          static_cast<double>(ffb_out * 100.0f),
                          state.ffb_clipping ? " CLIP" : "");
            draw_compact_centered_meter(draw,
                                        mx,
                                        y + 39.0f,
                                        label_w,
                                        bar_w,
                                        11.0f,
                                        "FFB OUT",
                                        ffb_txt,
                                        ffb_out,
                                        state.ffb_clipping ? kColRed : kColAmber);
            y += live_h;
        } else if (show_live_pedals) {
            y += 8.0f;
            ui_rect(draw, x, y, inner_w, live_h, kColCardInset, 7.0f);
            ui_rect_outline(draw, x, y, inner_w, live_h, kColDivider, 7.0f, 1.0f);

            const float mx = x + 12.0f;
            const float label_w = 78.0f;
            const float val_col_w = 52.0f;
            const float bar_w = std::max(60.0f, inner_w - 24.0f - label_w - val_col_w);

            const float thr = math::clamp(sanitize(state.throttle_norm), 0.0f, 1.0f);
            const float brk = math::clamp(sanitize(state.brake_norm), 0.0f, 1.0f);
            const float clu = math::clamp(sanitize(state.clutch_norm), 0.0f, 1.0f);

            char pct_buf[16]{};
            std::snprintf(pct_buf, sizeof(pct_buf), "%3.0f%%", static_cast<double>(thr * 100.0f));
            draw_compact_meter(
                draw, mx, y + 11.0f, label_w, bar_w, 10.0f, "THROTTLE", pct_buf, thr, kColGreen);

            std::snprintf(pct_buf, sizeof(pct_buf), "%3.0f%%", static_cast<double>(brk * 100.0f));
            draw_compact_meter(
                draw, mx, y + 36.0f, label_w, bar_w, 10.0f, "BRAKE", pct_buf, brk, kColRed);

            std::snprintf(pct_buf, sizeof(pct_buf), "%3.0f%%", static_cast<double>(clu * 100.0f));
            draw_compact_meter(
                draw, mx, y + 61.0f, label_w, bar_w, 10.0f, "CLUTCH", pct_buf, clu, kColBlue);
            y += live_h;
        }
    }

    // -------------------------------------------------------------------------
    // Contextual Hovered Setting Explanation Box
    // -------------------------------------------------------------------------
    const char* desc1 = "";
    const char* desc2 = "";
    if (is_spawner_tab) {
        desc1 = "Select any class with [Left/Right] and press [Enter] or [1-9] to spawn.";
        desc2 = "Loads each car's dedicated Pacejka tire, aero, gearbox & saved per-car setup.";
    } else if (sel_row >= 0 && sel_row < row_count) {
        desc1 = rows[sel_row].desc1;
        desc2 = rows[sel_row].desc2;
    }
    y += 8.0f;
    ui_rect(draw, x, y, inner_w, kDescBoxH, kColCardInset, 6.0f);
    ui_rect_outline(draw, x, y, inner_w, kDescBoxH, kColDivider, 6.0f, 1.0f);
    ui_rect(draw, x, y + 6.0f, 3.0f, kDescBoxH - 12.0f, kColCyan, 1.5f);
    if (desc1 != nullptr && desc1[0] != '\0') {
        ui_text(draw,
                x + 12.0f,
                y + 7.5f,
                desc1,
                11.6f,
                VISE_TEXT_WEIGHT_SEMIBOLD,
                kColTextPrimary,
                VISE_TEXT_ALIGN_LEFT);
    }
    if (desc2 != nullptr && desc2[0] != '\0') {
        ui_text(draw,
                x + 12.0f,
                y + 24.0f,
                desc2,
                11.1f,
                VISE_TEXT_WEIGHT_REGULAR,
                kColTextSecondary,
                VISE_TEXT_ALIGN_LEFT);
    }
    y += kDescBoxH + 2.0f;

    // -------------------------------------------------------------------------
    // Optional Confirmation / Status Banner
    // -------------------------------------------------------------------------
    if (has_status) {
        y += 8.0f;
        ui_rect(draw, x, y, inner_w, 26.0f, Rgba{0.075f, 0.175f, 0.255f, 0.92f}, 5.0f);
        ui_rect(draw, x, y + 3.0f, 3.0f, 20.0f, kColValGold, 1.5f);
        ui_text(draw,
                x + 12.0f,
                y + 5.5f,
                state.status_banner,
                12.5f,
                VISE_TEXT_WEIGHT_SEMIBOLD,
                kColValGold,
                VISE_TEXT_ALIGN_LEFT);
        y += 30.0f;
    }

    // -------------------------------------------------------------------------
    // Super Clean 1-Line Context-Aware Footer
    // -------------------------------------------------------------------------
    const float footer_y = kPy + ph - kFooterH + 4.0f;
    ui_line(draw, x, footer_y, x + inner_w, footer_y, kColDivider, 1.0f);
    ui_text(draw,
            kPx + 0.5f * kPw,
            footer_y + 9.0f,
            is_spawner_tab
                ? "[Q/E] Tab   [Left/Right] Category   [Up/Down] Car   [Enter/1-9] Spawn   [F10/Esc] Close"
                : "[Q/E] Tab   [Up/Down] Select   [Left/Right] Adjust   [A] Auto-FFB   [S] Save   [F10] Close",
            11.2f,
            VISE_TEXT_WEIGHT_REGULAR,
            kColTextMuted,
            VISE_TEXT_ALIGN_CENTER);
}

// =============================================================================
// 2. Polished Compact iRacing-Style Scrolling Input Trace Chart (+ Live C/B/T)
// =============================================================================
void draw_input_trace_chart(const ::vise_draw_api_v1* draw,
                            const InputChartState& chart,
                            float /*hud_anchor_x*/,
                            float /*hud_anchor_y*/,
                            float /*hud_scale*/) noexcept {
    if (!draw_api_valid(draw) || chart.count < 2U) {
        return;
    }

    const BottomRightLayout lay = compute_bottom_right_layout(draw);
    const float sc = lay.sc;
    const float gx = lay.chart_x;
    const float gy = lay.chart_y;
    const float gw = lay.chart_w;
    const float gh = lay.chart_h;

    // Matching frosted dark obsidian glass card (exact same height & finish as Driving HUD)
    ui_panel_shell(draw, gx, gy, gw, gh, 8.0f * sc);

    const float pad_l = 9.0f * sc;
    const float pad_r = 9.0f * sc;
    const float pad_t = 21.0f * sc;
    const float pad_b = 8.0f * sc;

    // Crisp micro-legend along the top
    struct LegendEntry {
        const char* tag;
        Rgba col;
    };
    static constexpr LegendEntry kLegend[4] = {
        {"THR", kColGreen},
        {"BRK", kColRed},
        {"CLU", kColBlue},
        {"STR", kColCyan},
    };
    float lx = gx + pad_l;
    for (const auto& item : kLegend) {
        ui_rect(draw, lx, gy + 8.5f * sc, 5.0f * sc, 5.0f * sc, item.col, 2.5f * sc);
        ui_text(draw,
                lx + 7.5f * sc,
                gy + 5.5f * sc,
                item.tag,
                9.2f * sc,
                VISE_TEXT_WEIGHT_SEMIBOLD,
                item.col,
                VISE_TEXT_ALIGN_LEFT);
        lx += 37.0f * sc;
    }

    // Reserve right strip for 3 sleek iRacing live vertical pedal bars (CLU / BRK / THR)
    const float vbar_w = 5.5f * sc;
    const float vbar_gap = 3.5f * sc;
    const float vbars_total = 3.0f * vbar_w + 2.0f * vbar_gap + 7.0f * sc;

    const float plot_x = gx + pad_l;
    const float plot_y = gy + pad_t;
    const float plot_w = std::max(40.0f, gw - pad_l - pad_r - vbars_total);
    const float plot_h = std::max(24.0f, gh - pad_t - pad_b);

    // Subtle recessed plot backdrop
    ui_rect(draw, plot_x, plot_y, plot_w, plot_h, Rgba{0.025f, 0.036f, 0.058f, 0.78f}, 4.0f * sc);

    // Horizontal 0% / 25% / 50% / 75% / 100% gridlines
    for (int g = 0; g <= 4; ++g) {
        const float ly = plot_y + plot_h * (static_cast<float>(g) * 0.25f);
        const float ga = (g == 2) ? 0.26f : ((g == 0 || g == 4) ? 0.20f : 0.12f);
        ui_line(draw, plot_x, ly, plot_x + plot_w, ly, Rgba{0.62f, 0.72f, 0.85f, ga}, 1.0f);
    }

    // Scrolling traces
    const std::uint16_t cap = InputChartState::kCapacity;
    const std::uint16_t n = std::min(chart.count, cap);
    const std::uint16_t head = static_cast<std::uint16_t>(chart.head % cap);
    const std::uint16_t oldest = static_cast<std::uint16_t>((head + cap - n) % cap);
    const float dx = plot_w / static_cast<float>(cap - 1U);
    const float x_start = plot_x + static_cast<float>(cap - n) * dx;

    auto sample_at = [&](std::uint16_t idx) noexcept -> const InputChartSample& {
        return chart.samples[(oldest + idx) % cap];
    };
    auto y_01 = [&](float v) noexcept -> float {
        return plot_y + (1.0f - math::clamp(sanitize(v), 0.0f, 1.0f)) * plot_h;
    };
    auto y_steer = [&](float s) noexcept -> float {
        return plot_y + (0.5f - 0.46f * math::clamp(sanitize(s), -1.0f, 1.0f)) * plot_h;
    };

    for (std::uint16_t i = 1U; i < n; ++i) {
        const InputChartSample& s0 = sample_at(static_cast<std::uint16_t>(i - 1U));
        const InputChartSample& s1 = sample_at(i);
        const float x0 = x_start + static_cast<float>(i - 1U) * dx;
        const float x1 = x_start + static_cast<float>(i) * dx;

        // Steering trace (translucent racing cyan, centered at 50%)
        ui_line(draw,
                x0,
                y_steer(s0.steer_norm),
                x1,
                y_steer(s1.steer_norm),
                Rgba{0.220f, 0.741f, 0.973f, 0.52f},
                1.3f);

        // Clutch trace (sky blue, drawn when active)
        if (sanitize(s0.clutch) > 0.01f || sanitize(s1.clutch) > 0.01f) {
            ui_line(draw,
                    x0,
                    y_01(s0.clutch),
                    x1,
                    y_01(s1.clutch),
                    Rgba{0.376f, 0.647f, 0.980f, 0.88f},
                    1.6f);
        }

        // Throttle trace (iRacing green)
        ui_line(draw,
                x0,
                y_01(s0.throttle),
                x1,
                y_01(s1.throttle),
                Rgba{0.133f, 0.820f, 0.420f, 0.96f},
                2.0f);

        // Brake trace (iRacing red, on top for crisp trail-braking visibility)
        ui_line(draw,
                x0,
                y_01(s0.brake),
                x1,
                y_01(s1.brake),
                Rgba{0.960f, 0.250f, 0.250f, 0.98f},
                2.2f);
    }

    // Live iRacing vertical bars on right edge (CLU blue | BRK red | THR green)
    const InputChartSample& latest = sample_at(static_cast<std::uint16_t>(n - 1U));
    const float vals[3] = {
        math::clamp(sanitize(latest.clutch), 0.0f, 1.0f),
        math::clamp(sanitize(latest.brake), 0.0f, 1.0f),
        math::clamp(sanitize(latest.throttle), 0.0f, 1.0f),
    };
    const Rgba cols[3] = {kColBlue, kColRed, kColGreen};
    float vx = plot_x + plot_w + 7.0f * sc;
    for (int b = 0; b < 3; ++b) {
        ui_rect(draw, vx, plot_y, vbar_w, plot_h, kColBarTrack, 2.5f * sc);
        const float fh = plot_h * vals[b];
        if (fh > 1.0f) {
            ui_rect(draw, vx, plot_y + plot_h - fh, vbar_w, fh, cols[b], 2.5f * sc);
        }
        vx += vbar_w + vbar_gap;
    }
}

// =============================================================================
// 4. Sleek Top-Center Toast Notification Pill
// =============================================================================
void draw_toast_banner(const ::vise_draw_api_v1* draw, const char* text) noexcept {
    if (!draw_api_valid(draw) || text == nullptr || text[0] == '\0') {
        return;
    }

    const float vw = (draw->viewport_width > 1.0f) ? draw->viewport_width : 1920.0f;
    float text_w = 0.0f;
    float text_h = 0.0f;
    ui_measure_text(draw, text, 13.8f, VISE_TEXT_WEIGHT_SEMIBOLD, text_w, text_h);

    const float max_w = std::max(240.0f, std::min(640.0f, vw - 48.0f));
    const float tw = math::clamp(text_w + 48.0f, 220.0f, max_w);
    constexpr float kTh = 34.0f;
    const float tx = 0.5f * (vw - tw);
    constexpr float kTy = 20.0f;

    ui_rect(draw, tx, kTy, tw, kTh, Rgba{0.043f, 0.059f, 0.090f, 0.92f}, 8.0f);
    ui_rect(draw, tx + 2.0f, kTy + 5.0f, 3.0f, kTh - 10.0f, kColCyan, 1.5f);
    ui_rect_outline(draw, tx, kTy, tw, kTh, Rgba{0.220f, 0.741f, 0.973f, 0.72f}, 8.0f, 1.2f);

    ui_text(draw,
            0.5f * vw + 2.0f,
            kTy + 9.0f,
            text,
            13.8f,
            VISE_TEXT_WEIGHT_SEMIBOLD,
            kColTextPrimary,
            VISE_TEXT_ALIGN_CENTER);
}

} // namespace gta6sim::adapter::vise
