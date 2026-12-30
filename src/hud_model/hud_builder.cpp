#include "hud_model/hud_builder.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>

#include "math/vec3.hpp"

namespace gta6sim::hud {

namespace {

[[nodiscard]] inline float sanitize(float v) noexcept {
    return std::isfinite(v) ? v : 0.0f;
}

[[nodiscard]] inline std::uint32_t with_alpha(std::uint32_t rgb24, float alpha_01) noexcept {
    const float a = math::clamp(sanitize(alpha_01), 0.0f, 1.0f);
    const std::uint32_t a_byte = static_cast<std::uint32_t>(std::lround(a * 255.0f)) & 0xFFU;
    return (rgb24 << 8U) | a_byte;
}

[[nodiscard]] adapter::HudCmd make_rect(float x,
                                        float y,
                                        float w,
                                        float h,
                                        std::uint32_t rgba) noexcept {
    adapter::HudCmd cmd{};
    cmd.kind = adapter::HudCmdKind::Rect;
    cmd.x = x;
    cmd.y = y;
    cmd.w_or_x2 = w;
    cmd.h_or_y2 = h;
    cmd.color_rgba = rgba;
    return cmd;
}

[[nodiscard]] adapter::HudCmd make_line(float x1,
                                        float y1,
                                        float x2,
                                        float y2,
                                        float thickness,
                                        std::uint32_t rgba) noexcept {
    adapter::HudCmd cmd{};
    cmd.kind = adapter::HudCmdKind::Line;
    cmd.x = x1;
    cmd.y = y1;
    cmd.w_or_x2 = x2;
    cmd.h_or_y2 = y2;
    cmd.param1 = thickness;
    cmd.color_rgba = rgba;
    return cmd;
}

void push_outline(adapter::HudDrawList& out,
                  float x,
                  float y,
                  float w,
                  float h,
                  float thickness,
                  std::uint32_t rgba) noexcept {
    out.push(make_line(x, y, x + w, y, thickness, rgba));
    out.push(make_line(x, y + h, x + w, y + h, thickness, rgba));
    out.push(make_line(x, y, x, y + h, thickness, rgba));
    out.push(make_line(x + w, y, x + w, y + h, thickness, rgba));
}

void format_rpm_commas(int rpm_int, char* dst, std::size_t dst_size) noexcept {
    const int clamped = std::max(0, rpm_int);
    if (clamped >= 1000) {
        std::snprintf(dst, dst_size, "%d,%03d RPM", clamped / 1000, clamped % 1000);
    } else {
        std::snprintf(dst, dst_size, "%d RPM", clamped);
    }
}

[[nodiscard]] std::uint32_t surface_badge_rgb(const char* label) noexcept {
    if (label == nullptr || label[0] == '\0') {
        return 0x1E293BU;
    }
    const char c0 = label[0];
    if (c0 == 'W' || c0 == 'w') {
        return 0x0369A1U; // WET - deep sky blue
    }
    if (c0 == 'G' || c0 == 'g') {
        return 0x166534U; // GRASS / GRAVEL - deep green
    }
    if (c0 == 'K' || c0 == 'k') {
        return 0x9A3412U; // KERB - burnt orange
    }
    return 0x92400EU; // DIRT / OFFROAD - warm amber-brown
}

} // namespace

void HudBuilder::build(const HudConfig& cfg,
                       const HudInput& in,
                       adapter::HudDrawList& out) noexcept {
    out.clear();

    const float sc = math::clamp(sanitize(cfg.scale), 0.4f, 2.5f);
    const float alpha = math::clamp(sanitize(cfg.sdr_alpha), 0.1f, 1.0f);
    const float card_alpha = math::clamp(alpha * 1.02f, 0.1f, 0.92f);

    const float panel_w = 0.200f * sc;
    const float panel_h = (cfg.show_dev_strip ? 0.236f : 0.186f) * sc;
    const float ax = math::clamp(sanitize(cfg.anchor_x), 0.0f, std::max(0.0f, 1.0f - panel_w));
    const float ay = math::clamp(sanitize(cfg.anchor_y), 0.0f, std::max(0.0f, 1.0f - panel_h));
    const float pad_x = 0.009f * sc;
    const float content_w = panel_w - 2.0f * pad_x;

    // -------------------------------------------------------------------------
    // 1. Frosted Dark Glass Card + Racing-Cyan Top Accent + Subtle Border
    // -------------------------------------------------------------------------
    out.push(make_rect(ax, ay, panel_w, panel_h, with_alpha(0x0B0F17U, card_alpha)));
    push_outline(out, ax, ay, panel_w, panel_h, 1.0f * sc, with_alpha(0x2A3B52U, alpha * 0.85f));
    out.push(make_rect(ax, ay, panel_w, 0.0028f * sc, with_alpha(0x38BDF8U, alpha)));

    // -------------------------------------------------------------------------
    // 2. RPM & Shift-State Calculations
    // -------------------------------------------------------------------------
    const float rpm = math::clamp(sanitize(in.telemetry.engine_rpm), 0.0f, 30000.0f);
    const float redline = math::clamp(sanitize(in.redline_rpm), 2000.0f, 30000.0f);
    const float max_rpm = math::clamp(sanitize(in.max_rpm), redline, 30000.0f);
    const float rpm_ratio = math::clamp(rpm / max_rpm, 0.0f, 1.0f);
    const float redline_ratio = math::clamp(redline / max_rpm, 0.5f, 1.0f);
    const bool near_redline = (rpm >= redline * 0.94f);
    const bool at_redline = (rpm >= redline);
    const bool overrev = in.telemetry.overrev_rejected;

    const bool any_abs = in.telemetry.abs_active[0] || in.telemetry.abs_active[1] ||
                         in.telemetry.abs_active[2] || in.telemetry.abs_active[3];

    // -------------------------------------------------------------------------
    // 3. Hero Gear Box (Left Inset Card)
    // -------------------------------------------------------------------------
    const float gear_x = ax + pad_x;
    const float gear_y = ay + 0.011f * sc;
    const float gear_w = 0.049f * sc;
    const float gear_h = 0.072f * sc;

    const std::uint32_t gear_bg_rgb =
        overrev ? 0x450A0AU : (near_redline ? 0x3B2106U : 0x111827U);
    const std::uint32_t gear_border_rgb =
        overrev ? 0xEF4444U : (near_redline ? 0xF59E0BU : 0x334155U);

    out.push(make_rect(gear_x, gear_y, gear_w, gear_h, with_alpha(gear_bg_rgb, alpha * 0.96f)));
    push_outline(out, gear_x, gear_y, gear_w, gear_h, 1.0f * sc, with_alpha(gear_border_rgb, alpha));

    out.push(adapter::HudCmd::make_text(gear_x + 0.011f * sc,
                                        gear_y + 0.005f * sc,
                                        with_alpha(0x64748BU, alpha),
                                        "GEAR",
                                        0.60f * sc));

    char gear_buf[8]{};
    const std::int8_t g = in.telemetry.gear;
    if (g < 0) {
        std::snprintf(gear_buf, sizeof(gear_buf), "R");
    } else if (g == 0) {
        std::snprintf(gear_buf, sizeof(gear_buf), "N");
    } else {
        std::snprintf(gear_buf, sizeof(gear_buf), "%d", static_cast<int>(g));
    }

    std::uint32_t gear_txt_rgb = 0xF8FAFCU;
    if (overrev) {
        gear_txt_rgb = 0xFCA5A5U;
    } else if (near_redline) {
        gear_txt_rgb = 0xFBBF24U;
    } else if (g == 0) {
        gear_txt_rgb = 0x38BDF8U;
    } else if (g < 0) {
        gear_txt_rgb = 0xFB923CU;
    }
    out.push(adapter::HudCmd::make_text(gear_x + 0.014f * sc,
                                        gear_y + 0.019f * sc,
                                        with_alpha(gear_txt_rgb, alpha),
                                        gear_buf,
                                        2.35f * sc));

    // -------------------------------------------------------------------------
    // 4. Hero Speed, RPM, Transmission Pill & Compact Status Pills (Right)
    // -------------------------------------------------------------------------
    const float right_x = gear_x + gear_w + 0.008f * sc;
    const float right_edge = ax + panel_w - pad_x;

    // Hero Speed readout
    const float speed_mps = std::max(0.0f, sanitize(in.telemetry.speed_mps));
    const float speed_disp = math::clamp(
        cfg.use_mph ? (speed_mps * 2.2369363f) : (speed_mps * 3.6f), 0.0f, 999.0f);
    const int speed_int = static_cast<int>(std::lround(speed_disp));
    char speed_num_buf[16]{};
    std::snprintf(speed_num_buf, sizeof(speed_num_buf), "%d", speed_int);
    out.push(adapter::HudCmd::make_text(right_x,
                                        gear_y + 0.001f * sc,
                                        with_alpha(0xF8FAFCU, alpha),
                                        speed_num_buf,
                                        1.80f * sc));

    const float digit_advance =
        (speed_int >= 100) ? (0.044f * sc) : ((speed_int >= 10) ? (0.030f * sc) : (0.017f * sc));
    out.push(adapter::HudCmd::make_text(right_x + digit_advance,
                                        gear_y + 0.015f * sc,
                                        with_alpha(0x94A3B8U, alpha),
                                        cfg.use_mph ? "MPH" : "KM/H",
                                        0.76f * sc));

    // Compact SEQ / AUTO pill badge (top-right corner)
    const bool is_seq = (in.transmission_mode == sim::TransmissionMode::Sequential);
    const float tx_w = (is_seq ? 0.028f : 0.035f) * sc;
    const float tx_h = 0.019f * sc;
    const float tx_x = right_edge - tx_w;
    const float tx_y = gear_y + 0.002f * sc;
    out.push(make_rect(tx_x,
                       tx_y,
                       tx_w,
                       tx_h,
                       with_alpha(is_seq ? 0x1D4ED8U : 0x1E293BU, alpha)));
    out.push(adapter::HudCmd::make_text(tx_x + 0.0045f * sc,
                                        tx_y + 0.003f * sc,
                                        with_alpha(0xF8FAFCU, alpha),
                                        is_seq ? "SEQ" : "AUTO",
                                        0.72f * sc));

    // Clean RPM readout (Row 2)
    char rpm_buf[32]{};
    format_rpm_commas(static_cast<int>(std::lround(rpm)), rpm_buf, sizeof(rpm_buf));
    const std::uint32_t rpm_txt_rgb =
        at_redline ? 0xEF4444U : (near_redline ? 0xFBBF24U : 0xCBD5E1U);
    out.push(adapter::HudCmd::make_text(right_x,
                                        gear_y + 0.036f * sc,
                                        with_alpha(rpm_txt_rgb, alpha),
                                        rpm_buf,
                                        0.86f * sc));

    // Optional surface badge (ONLY shown when NOT dry asphalt!)
    if (in.surface_label != nullptr && in.surface_label[0] != '\0') {
        const float surf_w = 0.038f * sc;
        const float surf_h = 0.017f * sc;
        const float surf_x = right_edge - surf_w;
        const float surf_y = gear_y + 0.034f * sc;
        out.push(make_rect(
            surf_x, surf_y, surf_w, surf_h, with_alpha(surface_badge_rgb(in.surface_label), alpha)));
        out.push(adapter::HudCmd::make_text(surf_x + 0.004f * sc,
                                            surf_y + 0.002f * sc,
                                            with_alpha(0xF8FAFCU, alpha),
                                            in.surface_label,
                                            0.68f * sc));
    }

    // Compact racing status pills row (Row 3: BB %, optional TC, optional ABS, optional OVERREV)
    const float pill_y = gear_y + 0.055f * sc;
    const float pill_h = 0.017f * sc;
    float pill_cursor = right_x;

    // Brake Bias pill
    const float bb_pct = math::clamp(sanitize(in.brake_bias_front), 0.30f, 0.85f) * 100.0f;
    char bb_buf[16]{};
    std::snprintf(bb_buf, sizeof(bb_buf), "BB %d%%", static_cast<int>(std::lround(bb_pct)));
    const float bb_w = 0.042f * sc;
    out.push(make_rect(pill_cursor, pill_y, bb_w, pill_h, with_alpha(0x162032U, alpha)));
    out.push(adapter::HudCmd::make_text(pill_cursor + 0.004f * sc,
                                        pill_y + 0.002f * sc,
                                        with_alpha(0x94A3B8U, alpha),
                                        bb_buf,
                                        0.68f * sc));
    pill_cursor += bb_w + 0.004f * sc;

    // TC level pill (only when TC > 0)
    if (in.tc_level > 0) {
        char tc_buf[12]{};
        std::snprintf(tc_buf, sizeof(tc_buf), "TC %d", static_cast<int>(std::min<std::int8_t>(in.tc_level, 9)));
        const float tc_w = 0.029f * sc;
        out.push(make_rect(pill_cursor, pill_y, tc_w, pill_h, with_alpha(0x0E3A54U, alpha)));
        out.push(adapter::HudCmd::make_text(pill_cursor + 0.004f * sc,
                                            pill_y + 0.002f * sc,
                                            with_alpha(0x7DD3FCU, alpha),
                                            tc_buf,
                                            0.68f * sc));
        pill_cursor += tc_w + 0.004f * sc;
    }

    // Active ABS highlight pill
    if (any_abs) {
        const float abs_w = 0.028f * sc;
        out.push(make_rect(pill_cursor, pill_y, abs_w, pill_h, with_alpha(0xD97706U, alpha)));
        out.push(adapter::HudCmd::make_text(pill_cursor + 0.004f * sc,
                                            pill_y + 0.002f * sc,
                                            with_alpha(0xFFFFFFU, alpha),
                                            "ABS",
                                            0.68f * sc));
        pill_cursor += abs_w + 0.004f * sc;
    }

    // Over-rev rejection alert pill
    if (overrev) {
        const float ov_w = 0.052f * sc;
        const float ov_x = std::min(pill_cursor, right_edge - ov_w);
        out.push(make_rect(ov_x, pill_y, ov_w, pill_h, with_alpha(0xDC2626U, alpha)));
        out.push(adapter::HudCmd::make_text(ov_x + 0.004f * sc,
                                            pill_y + 0.002f * sc,
                                            with_alpha(0xFFFFFFU, alpha),
                                            "OVERREV",
                                            0.68f * sc));
    }

    // -------------------------------------------------------------------------
    // 5. Full-Width 5 Shift-Light LEDs + Precision RPM Strip
    // -------------------------------------------------------------------------
    const float bar_x = ax + pad_x;
    const float bar_w = content_w;

    constexpr int kShiftLights = 5;
    const float led_gap = 0.0035f * sc;
    const float led_w = (bar_w - led_gap * static_cast<float>(kShiftLights - 1)) /
                        static_cast<float>(kShiftLights);
    const float led_y = ay + 0.090f * sc;
    const float led_h = 0.0075f * sc;
    for (int i = 0; i < kShiftLights; ++i) {
        const float thresh = redline_ratio * (0.76f + 0.06f * static_cast<float>(i));
        const bool lit = (rpm_ratio >= thresh);
        std::uint32_t led_rgb = 0x1E293BU;
        if (lit) {
            led_rgb = (i < 2) ? 0x22C55EU : ((i < 4) ? 0xF59E0BU : 0xEF4444U);
        }
        out.push(make_rect(bar_x + static_cast<float>(i) * (led_w + led_gap),
                           led_y,
                           led_w,
                           led_h,
                           with_alpha(led_rgb, alpha)));
    }

    const float rpm_bar_y = ay + 0.101f * sc;
    const float rpm_bar_h = 0.012f * sc;
    out.push(make_rect(bar_x, rpm_bar_y, bar_w, rpm_bar_h, with_alpha(0x162032U, alpha)));
    const std::uint32_t rpm_fill_rgb =
        at_redline ? 0xEF4444U : ((rpm_ratio >= 0.85f * redline_ratio) ? 0xF59E0BU : 0x38BDF8U);
    if (rpm_ratio > 0.003f) {
        out.push(make_rect(
            bar_x, rpm_bar_y, bar_w * rpm_ratio, rpm_bar_h, with_alpha(rpm_fill_rgb, alpha)));
    }
    const float redline_tick_x = bar_x + bar_w * redline_ratio;
    out.push(make_line(redline_tick_x,
                       rpm_bar_y - 0.001f * sc,
                       redline_tick_x,
                       rpm_bar_y + rpm_bar_h + 0.001f * sc,
                       1.5f * sc,
                       with_alpha(0xEF4444U, alpha * 0.90f)));

    // -------------------------------------------------------------------------
    // 6. Sleek Compact 3-Column Pedal Summary (Complements Adjacent iRacing Chart)
    // -------------------------------------------------------------------------
    const float throttle = math::clamp(sanitize(in.wheel.throttle_norm), 0.0f, 1.0f);
    const float brake = math::clamp(sanitize(in.wheel.brake_norm), 0.0f, 1.0f);
    const float clutch = math::clamp(sanitize(in.wheel.clutch_norm), 0.0f, 1.0f);

    const float p_gap = 0.006f * sc;
    const float col_w = (bar_w - 2.0f * p_gap) / 3.0f;
    const float p_txt_y = ay + 0.119f * sc;
    const float p_bar_y = ay + 0.133f * sc;
    const float p_bar_h = 0.007f * sc;

    auto draw_mini_pedal = [&](int idx,
                               const char* tag,
                               float val,
                               std::uint32_t txt_rgb,
                               std::uint32_t fill_rgb) noexcept {
        const float cx = bar_x + static_cast<float>(idx) * (col_w + p_gap);
        char p_buf[16]{};
        std::snprintf(p_buf, sizeof(p_buf), "%s %d", tag, static_cast<int>(std::lround(val * 100.0f)));
        out.push(adapter::HudCmd::make_text(cx, p_txt_y, with_alpha(txt_rgb, alpha), p_buf, 0.66f * sc));
        out.push(make_rect(cx, p_bar_y, col_w, p_bar_h, with_alpha(0x162032U, alpha)));
        if (val > 0.005f) {
            out.push(make_rect(cx, p_bar_y, col_w * val, p_bar_h, with_alpha(fill_rgb, alpha)));
        }
    };

    draw_mini_pedal(0, "CLU", clutch, 0x93C5FDU, 0x60A5FAU);
    draw_mini_pedal(1, "BRK", brake, any_abs ? 0xFBBF24U : 0xFCA5A5U, any_abs ? 0xFBBF24U : 0xEF4444U);
    draw_mini_pedal(2, "THR", throttle, 0x86EFACU, 0x22C55EU);

    // -------------------------------------------------------------------------
    // 7. Compact Center-Zero Steering Bar
    // -------------------------------------------------------------------------
    const float steer_y = ay + 0.147f * sc;
    const float steer_h = 0.0085f * sc;
    out.push(make_rect(bar_x, steer_y, bar_w, steer_h, with_alpha(0x162032U, alpha)));

    const float center_x = bar_x + 0.5f * bar_w;
    const float max_lock = std::max(sanitize(in.max_wheel_angle_deg), 45.0f);
    const float steer_norm = math::clamp(sanitize(in.wheel.steer_angle_deg) / max_lock, -1.0f, 1.0f);
    const float steer_span = std::abs(steer_norm) * (0.5f * bar_w);
    if (steer_span > 0.0005f * sc) {
        const float fill_x = (steer_norm >= 0.0f) ? center_x : (center_x - steer_span);
        out.push(make_rect(fill_x, steer_y, steer_span, steer_h, with_alpha(0x0284C7U, alpha * 0.85f)));
    }
    out.push(make_line(center_x,
                       steer_y - 0.002f * sc,
                       center_x,
                       steer_y + steer_h + 0.002f * sc,
                       1.3f * sc,
                       with_alpha(0x64748BU, alpha)));
    const float needle_w = 0.0045f * sc;
    const float needle_x =
        center_x + steer_norm * (0.5f * bar_w - 0.5f * needle_w) - 0.5f * needle_w;
    out.push(make_rect(needle_x, steer_y - 0.001f * sc, needle_w, steer_h + 0.002f * sc,
                       with_alpha(0xF8FAFCU, alpha)));

    // -------------------------------------------------------------------------
    // 8. Sleek Thin FFB Load Bar (Red ONLY When Clipping)
    // -------------------------------------------------------------------------
    const float ffb_y = ay + 0.163f * sc;
    const float ffb_h = 0.011f * sc;
    const float ffb_label_w = 0.025f * sc;
    const float ffb_bar_x = bar_x + ffb_label_w;
    const float ffb_bar_w = std::max(0.02f * sc, bar_w - ffb_label_w);

    const float ffb_mag = in.ffb_enabled
                              ? math::clamp(std::abs(sanitize(in.ffb.final_torque_norm)), 0.0f, 1.0f)
                              : 0.0f;
    const bool ffb_clip =
        in.ffb_enabled && (in.ffb.is_clipping || in.ffb.clip_ratio_ema > 0.15f);

    std::uint32_t ffb_rgb = 0x22C55EU; // calm green under load
    if (!in.ffb_enabled) {
        ffb_rgb = 0x475569U;
    } else if (ffb_clip || ffb_mag >= 0.96f) {
        ffb_rgb = 0xEF4444U; // red ONLY on clipping
    } else if (ffb_mag >= 0.78f) {
        ffb_rgb = 0xF59E0BU; // warm amber near peak
    }

    out.push(adapter::HudCmd::make_text(
        bar_x, ffb_y - 0.001f * sc, with_alpha(0x94A3B8U, alpha), "FFB", 0.66f * sc));
    out.push(make_rect(ffb_bar_x, ffb_y, ffb_bar_w, ffb_h, with_alpha(0x162032U, alpha)));
    if (ffb_mag > 0.005f) {
        out.push(make_rect(ffb_bar_x, ffb_y, ffb_bar_w * ffb_mag, ffb_h, with_alpha(ffb_rgb, alpha)));
    }
    if (ffb_clip) {
        out.push(adapter::HudCmd::make_text(ffb_bar_x + ffb_bar_w - 0.028f * sc,
                                            ffb_y - 0.001f * sc,
                                            with_alpha(0xFFFFFFU, alpha),
                                            "CLIP",
                                            0.66f * sc));
    }

    // -------------------------------------------------------------------------
    // 9. Optional Developer Telemetry Strip (Hidden by Default: Home Toggle)
    // -------------------------------------------------------------------------
    if (cfg.show_dev_strip) {
        const float dev_y = ay + 0.184f * sc;
        out.push(make_rect(bar_x, dev_y, bar_w, 0.044f * sc, with_alpha(0x080C12U, alpha)));

        const char* mode_label = "SHADOW";
        if (in.physics_mode == adapter::PhysicsMode::HandlingPlusAugment) {
            mode_label = "AUGMENT";
        } else if (in.physics_mode == adapter::PhysicsMode::TireForceReplace) {
            mode_label = "REPLACE";
        }

        float peak_slip_deg = 0.0f;
        for (float sa : in.telemetry.slip_angle_rad) {
            peak_slip_deg = std::max(peak_slip_deg, std::abs(math::rad_to_deg(sanitize(sa))));
        }

        char dev_line1[64]{};
        std::snprintf(dev_line1,
                      sizeof(dev_line1),
                      "%s | SA %.1fdeg",
                      mode_label,
                      static_cast<double>(peak_slip_deg));
        out.push(adapter::HudCmd::make_text(bar_x + 0.004f * sc,
                                            dev_y + 0.005f * sc,
                                            with_alpha(0x38BDF8U, alpha),
                                            dev_line1,
                                            0.70f * sc));

        char dev_line2[64]{};
        std::snprintf(dev_line2,
                      sizeof(dev_line2),
                      "Fz %.0f/%.0f/%.0f/%.0f",
                      static_cast<double>(std::max(0.0f, sanitize(in.telemetry.fz_n[0]))),
                      static_cast<double>(std::max(0.0f, sanitize(in.telemetry.fz_n[1]))),
                      static_cast<double>(std::max(0.0f, sanitize(in.telemetry.fz_n[2]))),
                      static_cast<double>(std::max(0.0f, sanitize(in.telemetry.fz_n[3]))));
        out.push(adapter::HudCmd::make_text(bar_x + 0.004f * sc,
                                            dev_y + 0.023f * sc,
                                            with_alpha(0xCBD5E1U, alpha),
                                            dev_line2,
                                            0.68f * sc));
    }
}

} // namespace gta6sim::hud
