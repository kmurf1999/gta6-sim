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

} // namespace

void HudBuilder::build(const HudConfig& cfg,
                       const HudInput& in,
                       adapter::HudDrawList& out) noexcept {
    out.clear();

    const float sc = math::clamp(sanitize(cfg.scale), 0.4f, 2.5f);
    const float alpha = math::clamp(sanitize(cfg.sdr_alpha), 0.1f, 1.0f);

    const float panel_w = 0.20f * sc;
    const float panel_h = (cfg.show_dev_strip ? 0.25f : 0.20f) * sc;
    const float ax = math::clamp(sanitize(cfg.anchor_x), 0.0f, std::max(0.0f, 1.0f - panel_w));
    const float ay = math::clamp(sanitize(cfg.anchor_y), 0.0f, std::max(0.0f, 1.0f - panel_h));
    const float pad = 0.008f * sc;

    // 1. Panel background & subtle top accent border.
    out.push(make_rect(ax, ay, panel_w, panel_h, with_alpha(0x10141CU, alpha * 0.92f)));
    out.push(make_rect(ax, ay, panel_w, 0.003f * sc, with_alpha(0x38BDF8U, alpha)));

    // 2. Gear indicator text ("R", "N", "1".."8").
    char gear_buf[16]{};
    const std::int8_t g = in.telemetry.gear;
    if (g < 0) {
        std::snprintf(gear_buf, sizeof(gear_buf), "R");
    } else if (g == 0) {
        std::snprintf(gear_buf, sizeof(gear_buf), "N");
    } else {
        std::snprintf(gear_buf, sizeof(gear_buf), "%d", static_cast<int>(g));
    }
    const std::uint32_t gear_color =
        in.telemetry.overrev_rejected ? with_alpha(0xEF4444U, alpha) : with_alpha(0xF8FAFCU, alpha);
    out.push(adapter::HudCmd::make_text(
        ax + pad, ay + 0.014f * sc, gear_color, gear_buf, 1.8f * sc));

    // 3. Transmission mode badge ("SEQ" / "AUTO").
    const bool is_seq = (in.transmission_mode == sim::TransmissionMode::Sequential);
    const float badge_w = 0.045f * sc;
    const float badge_h = 0.022f * sc;
    const float badge_x = ax + 0.042f * sc;
    const float badge_y = ay + 0.012f * sc;
    out.push(make_rect(badge_x,
                       badge_y,
                       badge_w,
                       badge_h,
                       with_alpha(is_seq ? 0x1D4ED8U : 0x334155U, alpha)));
    out.push(adapter::HudCmd::make_text(badge_x + 0.005f * sc,
                                        badge_y + 0.004f * sc,
                                        with_alpha(0xF8FAFCU, alpha),
                                        is_seq ? "SEQ" : "AUTO",
                                        0.85f * sc));

    // 4. Over-rev flash banner when shift down rejected.
    if (in.telemetry.overrev_rejected) {
        out.push(make_rect(ax + 0.095f * sc,
                           ay + 0.012f * sc,
                           0.075f * sc,
                           0.022f * sc,
                           with_alpha(0xDC2626U, alpha)));
        out.push(adapter::HudCmd::make_text(ax + 0.100f * sc,
                                            ay + 0.016f * sc,
                                            with_alpha(0xFFFFFFU, alpha),
                                            "OVERREV",
                                            0.80f * sc));
    }

    // 5. Speed & RPM numeric readouts.
    const float speed_mps = std::max(0.0f, sanitize(in.telemetry.speed_mps));
    const float speed_disp = math::clamp(
        cfg.use_mph ? (speed_mps * 2.2369363f) : (speed_mps * 3.6f), 0.0f, 999.0f);
    char speed_buf[32]{};
    std::snprintf(speed_buf,
                  sizeof(speed_buf),
                  "%d %s",
                  static_cast<int>(std::lround(speed_disp)),
                  cfg.use_mph ? "MPH" : "KM/H");
    out.push(adapter::HudCmd::make_text(
        ax + panel_w - 0.082f * sc, ay + 0.042f * sc, with_alpha(0xF8FAFCU, alpha), speed_buf, 1.15f * sc));

    const float rpm = math::clamp(sanitize(in.telemetry.engine_rpm), 0.0f, 30000.0f);
    const float redline = math::clamp(sanitize(in.redline_rpm), 2000.0f, 30000.0f);
    const float max_rpm = math::clamp(sanitize(in.max_rpm), redline, 30000.0f);
    const float rpm_ratio = math::clamp(rpm / max_rpm, 0.0f, 1.0f);
    const float redline_ratio = math::clamp(redline / max_rpm, 0.5f, 1.0f);

    char rpm_buf[32]{};
    std::snprintf(rpm_buf, sizeof(rpm_buf), "%d RPM", static_cast<int>(std::lround(rpm)));
    out.push(adapter::HudCmd::make_text(
        ax + pad, ay + 0.044f * sc, with_alpha(0xCBD5E1U, alpha), rpm_buf, 0.85f * sc));

    // 6. RPM bar + 5 shift-light LEDs.
    const float bar_x = ax + pad;
    const float bar_w = panel_w - 2.0f * pad;
    const float rpm_bar_y = ay + 0.068f * sc;
    const float rpm_bar_h = 0.016f * sc;
    out.push(make_rect(bar_x, rpm_bar_y, bar_w, rpm_bar_h, with_alpha(0x1E293BU, alpha)));
    const std::uint32_t rpm_rgb = (rpm >= redline)
                                      ? 0xEF4444U
                                      : ((rpm_ratio >= 0.85f * redline_ratio) ? 0xF59E0BU : 0x38BDF8U);
    out.push(make_rect(bar_x, rpm_bar_y, bar_w * rpm_ratio, rpm_bar_h, with_alpha(rpm_rgb, alpha)));

    // 5 shift lights evenly spaced above/along the RPM strip.
    constexpr int kShiftLights = 5;
    const float led_gap = 0.004f * sc;
    const float led_w = (bar_w - led_gap * static_cast<float>(kShiftLights - 1)) /
                        static_cast<float>(kShiftLights);
    const float led_y = ay + 0.088f * sc;
    const float led_h = 0.008f * sc;
    for (int i = 0; i < kShiftLights; ++i) {
        const float thresh = redline_ratio * (0.76f + 0.06f * static_cast<float>(i));
        const bool lit = (rpm_ratio >= thresh);
        std::uint32_t led_rgb = 0x334155U;
        if (lit) {
            led_rgb = (i < 2) ? 0x22C55EU : ((i < 4) ? 0xF59E0BU : 0xEF4444U);
        }
        out.push(make_rect(bar_x + static_cast<float>(i) * (led_w + led_gap),
                           led_y,
                           led_w,
                           led_h,
                           with_alpha(led_rgb, alpha)));
    }

    // 7. Pedal bars (Throttle, Brake with ABS highlight, Clutch).
    const float pedal_y0 = ay + 0.104f * sc;
    const float pedal_h = 0.011f * sc;
    const float pedal_step = 0.015f * sc;
    const float throttle = math::clamp(sanitize(in.wheel.throttle_norm), 0.0f, 1.0f);
    const float brake = math::clamp(sanitize(in.wheel.brake_norm), 0.0f, 1.0f);
    const float clutch = math::clamp(sanitize(in.wheel.clutch_norm), 0.0f, 1.0f);

    const bool any_abs = in.telemetry.abs_active[0] || in.telemetry.abs_active[1] ||
                         in.telemetry.abs_active[2] || in.telemetry.abs_active[3];

    // Throttle
    out.push(make_rect(bar_x, pedal_y0, bar_w, pedal_h, with_alpha(0x1E293BU, alpha)));
    out.push(make_rect(bar_x, pedal_y0, bar_w * throttle, pedal_h, with_alpha(0x22C55EU, alpha)));

    // Brake (+ ABS highlight)
    const float brake_y = pedal_y0 + pedal_step;
    out.push(make_rect(bar_x,
                       brake_y,
                       bar_w,
                       pedal_h,
                       with_alpha(any_abs ? 0x78350FU : 0x1E293BU, alpha)));
    out.push(make_rect(bar_x,
                       brake_y,
                       bar_w * brake,
                       pedal_h,
                       with_alpha(any_abs ? 0xFBBF24U : 0xEF4444U, alpha)));
    if (any_abs) {
        out.push(adapter::HudCmd::make_text(bar_x + bar_w - 0.032f * sc,
                                            brake_y,
                                            with_alpha(0xFFFFFFU, alpha),
                                            "ABS",
                                            0.75f * sc));
    }

    // Clutch
    const float clutch_y = pedal_y0 + 2.0f * pedal_step;
    out.push(make_rect(bar_x, clutch_y, bar_w, pedal_h, with_alpha(0x1E293BU, alpha)));
    out.push(make_rect(bar_x, clutch_y, bar_w * clutch, pedal_h, with_alpha(0x60A5FAU, alpha)));

    // 8. Steering wheel position tick + center marker.
    const float steer_y = ay + 0.152f * sc;
    const float steer_h = 0.010f * sc;
    out.push(make_rect(bar_x, steer_y, bar_w, steer_h, with_alpha(0x1E293BU, alpha)));
    const float center_x = bar_x + 0.5f * bar_w;
    out.push(make_line(center_x,
                       steer_y - 0.002f * sc,
                       center_x,
                       steer_y + steer_h + 0.002f * sc,
                       1.5f * sc,
                       with_alpha(0x94A3B8U, alpha)));

    const float max_lock = std::max(sanitize(in.max_wheel_angle_deg), 45.0f);
    const float steer_ratio_norm =
        math::clamp(sanitize(in.wheel.steer_angle_deg) / max_lock, -1.0f, 1.0f);
    const float tick_w = 0.008f * sc;
    const float tick_x = center_x + steer_ratio_norm * (0.5f * bar_w - 0.5f * tick_w) - 0.5f * tick_w;
    out.push(make_rect(tick_x, steer_y, tick_w, steer_h, with_alpha(0xF8FAFCU, alpha)));

    // 9. FFB clip meter bar (green -> amber -> red escalation).
    const float ffb_y = ay + 0.170f * sc;
    const float ffb_h = 0.012f * sc;
    const float ffb_mag = in.ffb_enabled
                              ? math::clamp(std::abs(sanitize(in.ffb.final_torque_norm)), 0.0f, 1.0f)
                              : 0.0f;
    const bool ffb_clip =
        in.ffb_enabled && (in.ffb.is_clipping || in.ffb.clip_ratio_ema > 0.15f);
    std::uint32_t ffb_rgb = 0x22C55EU; // green
    if (!in.ffb_enabled) {
        ffb_rgb = 0x475569U;
    } else if (ffb_clip || ffb_mag >= 0.95f) {
        ffb_rgb = 0xEF4444U; // red
    } else if (ffb_mag >= 0.75f) {
        ffb_rgb = 0xF59E0BU; // amber
    }

    out.push(make_rect(bar_x, ffb_y, bar_w, ffb_h, with_alpha(0x1E293BU, alpha)));
    out.push(make_rect(bar_x, ffb_y, bar_w * ffb_mag, ffb_h, with_alpha(ffb_rgb, alpha)));
    if (ffb_clip) {
        out.push(adapter::HudCmd::make_text(bar_x + bar_w - 0.036f * sc,
                                            ffb_y,
                                            with_alpha(0xFFFFFFU, alpha),
                                            "CLIP",
                                            0.75f * sc));
    }

    // 10. Optional developer telemetry strip.
    if (cfg.show_dev_strip) {
        const float dev_y = ay + 0.194f * sc;
        out.push(make_rect(bar_x, dev_y, bar_w, 0.048f * sc, with_alpha(0x0B0F17U, alpha)));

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
        out.push(adapter::HudCmd::make_text(
            bar_x + 0.004f * sc, dev_y + 0.006f * sc, with_alpha(0x38BDF8U, alpha), dev_line1, 0.72f * sc));

        char dev_line2[64]{};
        std::snprintf(dev_line2,
                      sizeof(dev_line2),
                      "Fz %.0f/%.0f/%.0f/%.0f",
                      static_cast<double>(std::max(0.0f, sanitize(in.telemetry.fz_n[0]))),
                      static_cast<double>(std::max(0.0f, sanitize(in.telemetry.fz_n[1]))),
                      static_cast<double>(std::max(0.0f, sanitize(in.telemetry.fz_n[2]))),
                      static_cast<double>(std::max(0.0f, sanitize(in.telemetry.fz_n[3]))));
        out.push(adapter::HudCmd::make_text(
            bar_x + 0.004f * sc, dev_y + 0.025f * sc, with_alpha(0xCBD5E1U, alpha), dev_line2, 0.70f * sc));
    }
}

} // namespace gta6sim::hud
