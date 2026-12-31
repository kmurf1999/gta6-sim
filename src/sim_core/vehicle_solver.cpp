#include "sim_core/vehicle_solver.hpp"

#include <algorithm>
#include <cmath>

#include "math/vec3.hpp"

namespace gta6sim::sim {

namespace {

constexpr float kWheelInertiaFront = 1.15f;
constexpr float kWheelInertiaRear = 1.30f;

[[nodiscard]] std::array<float, 4> compute_wheel_steer_angles(const config::CarConfigPod& cfg,
                                                              float steer_norm) noexcept {
    // Input convention: +1 = full RIGHT, -1 = full LEFT.
    // RAGE wheel convention: +delta around +Z steers LEFT.
    const float delta_nom =
        -math::clamp(steer_norm, -1.0f, 1.0f) * math::deg_to_rad(cfg.steering.max_road_wheel_deg);
    if (std::abs(delta_nom) <= 1e-5f) {
        return {0.0f, 0.0f, 0.0f, 0.0f};
    }

    const float wheelbase = std::max(cfg.chassis.wheelbase_m, 0.5f);
    const float half_track = 0.5f * cfg.chassis.track_front_m;
    const float ack_blend = math::clamp(cfg.steering.ackermann, 0.0f, 1.0f);
    const float sign_d = (delta_nom >= 0.0f) ? 1.0f : -1.0f;
    const float tan_abs = std::max(std::tan(std::abs(delta_nom)), 1e-6f);
    const float turn_radius = wheelbase / tan_abs;

    const float d_inner =
        sign_d * std::atan2(wheelbase, std::max(turn_radius - half_track, 0.25f * wheelbase));
    const float d_outer = sign_d * std::atan2(wheelbase, turn_radius + half_track);

    const float ack_fl = (sign_d > 0.0f) ? d_inner : d_outer;
    const float ack_fr = (sign_d > 0.0f) ? d_outer : d_inner;

    return {
        math::lerp(delta_nom, ack_fl, ack_blend),
        math::lerp(delta_nom, ack_fr, ack_blend),
        0.0f,
        0.0f,
    };
}

} // namespace

void VehicleSolver::reset(const config::CarConfigPod& cfg,
                          float initial_speed_mps,
                          std::int8_t initial_gear) noexcept {
    tire_states_.fill(TireState{});
    last_slip_ratio_.fill(0.0f);
    prev_lat_accel_mps2_ = 0.0f;
    prev_front_comp_vel_.fill(0.0f);
    accumulator_s_ = 0.0f;
    last_result_ = SolverStepResult{};

    gearbox_.reset(initial_gear);

    const float rf = std::max(cfg.tires.radius_front_m, 0.1f);
    const float rr = std::max(cfg.tires.radius_rear_m, 0.1f);
    const float omega_f = initial_speed_mps / rf;
    const float omega_r = initial_speed_mps / rr;

    drivetrain_.reset(cfg.drivetrain.idle_rpm, omega_r);
    auto& dt_state = drivetrain_.mutable_state();
    dt_state.wheel_omega = {omega_f, omega_f, omega_r, omega_r};

    const float ratio = GearboxFsm::ratio_for_gear(cfg.drivetrain, initial_gear);
    if (std::abs(ratio) > 1e-4f && std::abs(initial_speed_mps) > 0.2f) {
        constexpr float kRadSToRpm = 60.0f / (2.0f * math::kPi);
        const float sync_rpm =
            std::abs(omega_r * ratio * cfg.drivetrain.final_drive) * kRadSToRpm;
        dt_state.engine_rpm =
            math::clamp(sync_rpm, cfg.drivetrain.idle_rpm, cfg.drivetrain.redline_rpm);
    }
}

SolverStepResult VehicleSolver::step(const config::CarConfigPod& cfg,
                                     const adapter::VehicleSnapshot& snap,
                                     const input::WheelInputSnapshot& input,
                                     float dt_s,
                                     adapter::PhysicsMode mode,
                                     const DriverControlAux& aux) noexcept {
    if (std::isfinite(dt_s) && dt_s > 0.0f) {
        constexpr float kMaxAccum = kFixedDt * static_cast<float>(kMaxSubsteps);
        accumulator_s_ = std::min(accumulator_s_ + dt_s, kMaxAccum);
    }

    std::uint32_t executed = 0;
    while (accumulator_s_ + 1e-7f >= kFixedDt && executed < kMaxSubsteps) {
        last_result_ = step_fixed(cfg, snap, input, mode, aux);
        accumulator_s_ = std::max(0.0f, accumulator_s_ - kFixedDt);
        ++executed;
    }

    SolverStepResult out = last_result_;
    out.substeps_executed = executed;
    return out;
}

SolverStepResult VehicleSolver::step_fixed(const config::CarConfigPod& cfg,
                                           const adapter::VehicleSnapshot& snap,
                                           const input::WheelInputSnapshot& input,
                                           adapter::PhysicsMode mode,
                                           const DriverControlAux& aux) noexcept {
    const float wheelbase = std::max(cfg.chassis.wheelbase_m, 0.5f);
    const float b_rear = wheelbase * cfg.chassis.front_weight_bias;
    const float a_front = wheelbase * (1.0f - cfg.chassis.front_weight_bias);
    const float tf_half = 0.5f * cfg.chassis.track_front_m;
    const float tr_half = 0.5f * cfg.chassis.track_rear_m;
    const auto live_rad = [](float snap_r, float fallback_r) noexcept {
        return (std::isfinite(snap_r) && snap_r > 0.12f && snap_r < 1.25f)
                   ? snap_r
                   : std::max(fallback_r, 0.1f);
    };
    const float r_fl = live_rad(snap.wheels[0].radius_m, cfg.tires.radius_front_m);
    const float r_fr = live_rad(snap.wheels[1].radius_m, cfg.tires.radius_front_m);
    const float r_rl = live_rad(snap.wheels[2].radius_m, cfg.tires.radius_rear_m);
    const float r_rr = live_rad(snap.wheels[3].radius_m, cfg.tires.radius_rear_m);
    const float rf = 0.5f * (r_fl + r_fr);
    const float rr = 0.5f * (r_rl + r_rr);

    const std::array<float, 4> wheel_x{-tf_half, tf_half, -tr_half, tr_half};
    const std::array<float, 4> wheel_y{a_front, a_front, -b_rear, -b_rear};
    const std::array<float, 4> wheel_r{r_fl, r_fr, r_rl, r_rr};
    const std::array<float, 4> wheel_inertia{
        kWheelInertiaFront, kWheelInertiaFront, kWheelInertiaRear, kWheelInertiaRear};
    const std::array<float, 4> c_alpha{
        cfg.tires.cornering_stiffness_front_n_rad,
        cfg.tires.cornering_stiffness_front_n_rad,
        cfg.tires.cornering_stiffness_rear_n_rad,
        cfg.tires.cornering_stiffness_rear_n_rad,
    };

    const float fz_nom_front =
        0.5f * cfg.chassis.mass_kg * kGravity * cfg.chassis.front_weight_bias;
    const float fz_nom_rear =
        0.5f * cfg.chassis.mass_kg * kGravity * (1.0f - cfg.chassis.front_weight_bias);
    const std::array<float, 4> fz_nom{fz_nom_front, fz_nom_front, fz_nom_rear, fz_nom_rear};

    // 1. Chassis local velocity & angular velocity (RAGE: +X right, +Y forward, +Z up).
    const math::Quat world_rot = snap.world_rot.normalized();
    const math::Quat q_inv = world_rot.conjugate();
    const math::Vec3 v_local = q_inv.rotate(snap.linear_vel_world);
    const math::Vec3 omega_local = snap.angular_vel_local;
    const float v_forward = v_local.y;
    const float speed_mps = v_local.length();

    // 2. Steering geometry with Ackermann blend.
    const std::array<float, 4> steer_angles = compute_wheel_steer_angles(cfg, input.steer_norm);

    // 3. Normal loads with dynamic ARB lateral load-transfer redistribution.
    std::array<float, 4> fz{};
    for (std::size_t i = 0; i < 4; ++i) {
        fz[i] = snap.wheels[i].grounded ? std::max(0.0f, snap.wheels[i].load_n) : 0.0f;
    }

    float delta_fz_arb_f = 0.0f;
    if (snap.wheels[0].grounded && snap.wheels[1].grounded && cfg.chassis.track_front_m > 0.2f) {
        const float d_comp_f = snap.wheels[1].compression - snap.wheels[0].compression;
        const float raw_dfz = cfg.suspension.arb_front_nm_rad * d_comp_f /
                              (cfg.chassis.track_front_m * cfg.chassis.track_front_m);
        delta_fz_arb_f = math::clamp(raw_dfz, -fz[1], fz[0]);
        fz[0] -= delta_fz_arb_f;
        fz[1] += delta_fz_arb_f;
    }

    float delta_fz_arb_r = 0.0f;
    if (snap.wheels[2].grounded && snap.wheels[3].grounded && cfg.chassis.track_rear_m > 0.2f) {
        const float d_comp_r = snap.wheels[3].compression - snap.wheels[2].compression;
        const float raw_dfz = cfg.suspension.arb_rear_nm_rad * d_comp_r /
                              (cfg.chassis.track_rear_m * cfg.chassis.track_rear_m);
        delta_fz_arb_r = math::clamp(raw_dfz, -fz[3], fz[2]);
        fz[2] -= delta_fz_arb_r;
        fz[3] += delta_fz_arb_r;
    }

    // ARB roll-resisting torque on chassis (+Y roll = right side down, so -delta_fz * track resists roll).
    const math::Vec3 tau_arb_local{
        0.0f,
        -(delta_fz_arb_f * cfg.chassis.track_front_m + delta_fz_arb_r * cfg.chassis.track_rear_m),
        0.0f,
    };

    // 4. Gearbox FSM & Drivetrain step.
    const float throttle_in = math::clamp(input.throttle_norm, 0.0f, 1.0f);
    const float brake_in = math::clamp(input.brake_norm, 0.0f, 1.0f);
    const float clutch_in = math::clamp(input.clutch_norm, 0.0f, 1.0f);
    const float handbrake_in =
        math::clamp(std::max(aux.handbrake_norm, snap.handbrake_in), 0.0f, 1.0f);

    const auto& dt_state_ro = drivetrain_.state();
    float driven_omega = 0.5f * (dt_state_ro.wheel_omega[2] + dt_state_ro.wheel_omega[3]);
    float driven_radius = rr;
    float driven_inertia = kWheelInertiaRear;
    if (cfg.drivetrain.layout == config::DriveLayout::FWD) {
        driven_omega = 0.5f * (dt_state_ro.wheel_omega[0] + dt_state_ro.wheel_omega[1]);
        driven_radius = rf;
        driven_inertia = kWheelInertiaFront;
    } else if (cfg.drivetrain.layout == config::DriveLayout::AWD) {
        const float f_avg = 0.5f * (dt_state_ro.wheel_omega[0] + dt_state_ro.wheel_omega[1]);
        const float r_avg = 0.5f * (dt_state_ro.wheel_omega[2] + dt_state_ro.wheel_omega[3]);
        const float split = math::clamp(cfg.drivetrain.awd_front_split, 0.0f, 1.0f);
        driven_omega = math::lerp(r_avg, f_avg, split);
        driven_radius = math::lerp(rr, rf, split);
        driven_inertia = math::lerp(kWheelInertiaRear, kWheelInertiaFront, split);
    }

    float gb_driven_omega = driven_omega;
    bool has_grounded_live_omega = false;
    if (mode == adapter::PhysicsMode::TireForceReplace && snap.has_live_tire_sat) {
        auto axle_grounded_omega = [&](std::size_t a, std::size_t b, bool& ok) noexcept -> float {
            const bool ga = snap.wheels[a].load_n > 15.0f && std::isfinite(snap.wheels[a].angular_vel_rad_s);
            const bool gb = snap.wheels[b].load_n > 15.0f && std::isfinite(snap.wheels[b].angular_vel_rad_s);
            if (ga && gb) {
                ok = true;
                return 0.5f * (snap.wheels[a].angular_vel_rad_s + snap.wheels[b].angular_vel_rad_s);
            }
            if (ga) {
                ok = true;
                return snap.wheels[a].angular_vel_rad_s;
            }
            if (gb) {
                ok = true;
                return snap.wheels[b].angular_vel_rad_s;
            }
            ok = false;
            return 0.0f;
        };

        float live_omega = 0.0f;
        if (cfg.drivetrain.layout == config::DriveLayout::FWD) {
            live_omega = axle_grounded_omega(0, 1, has_grounded_live_omega);
        } else if (cfg.drivetrain.layout == config::DriveLayout::AWD) {
            bool f_ok = false;
            bool r_ok = false;
            const float f_avg = axle_grounded_omega(0, 1, f_ok);
            const float r_avg = axle_grounded_omega(2, 3, r_ok);
            const float split = math::clamp(cfg.drivetrain.awd_front_split, 0.0f, 1.0f);
            if (f_ok && r_ok) {
                live_omega = math::lerp(r_avg, f_avg, split);
                has_grounded_live_omega = true;
            } else if (r_ok) {
                live_omega = r_avg;
                has_grounded_live_omega = true;
            } else if (f_ok) {
                live_omega = f_avg;
                has_grounded_live_omega = true;
            }
        } else {
            live_omega = axle_grounded_omega(2, 3, has_grounded_live_omega);
        }

        if (has_grounded_live_omega &&
            (std::abs(live_omega) > 0.1f || std::abs(v_forward) < 0.5f)) {
            gb_driven_omega = live_omega;
        } else {
            gb_driven_omega = std::abs(v_forward) / std::max(driven_radius, 0.1f);
        }
    }

    float gb_shift_omega = gb_driven_omega;
    float gb_engine_rpm = dt_state_ro.engine_rpm;
    if (mode == adapter::PhysicsMode::TireForceReplace && snap.has_live_tire_sat) {
        const float road_omega = std::abs(v_forward) / std::max(driven_radius, 0.1f);
        // Anchor shift-decision wheel omega near road speed (+15% wheelspin tolerance) so launch
        // wheelspin never causes premature AUTO upshifts or false over-rev downshift rejections.
        gb_shift_omega = std::min(std::abs(gb_driven_omega), road_omega * 1.15f + 2.5f);
        const std::int8_t cur_g = gearbox_.state().current_gear;
        if (cur_g >= 1) {
            const float cur_ratio = std::abs(GearboxFsm::ratio_for_gear(cfg.drivetrain, cur_g));
            if (cur_ratio > 1e-5f) {
                constexpr float kRadSToRpm = 60.0f / (2.0f * math::kPi);
                const float live_rpm = std::max(
                    cfg.drivetrain.idle_rpm,
                    gb_shift_omega * cur_ratio * cfg.drivetrain.final_drive * kRadSToRpm);
                gb_engine_rpm = std::min(live_rpm, cfg.drivetrain.max_rpm);
            }
        }
    }

    GearboxInput gb_in{};
    gb_in.mode = aux.transmission_mode;
    gb_in.shift_up_req = aux.shift_up;
    gb_in.shift_down_req = aux.shift_down;
    gb_in.throttle = throttle_in;
    gb_in.brake = brake_in;
    gb_in.clutch = clutch_in;
    gb_in.vehicle_speed_mps = v_forward;
    gb_in.lat_accel_mps2 = prev_lat_accel_mps2_;
    gb_in.engine_rpm = gb_engine_rpm;
    gb_in.driveline_wheel_omega_rad_s = gb_shift_omega;
    gb_in.driven_wheel_radius_m = driven_radius;

    const GearboxOutput gb_out = gearbox_.step(cfg.drivetrain, gb_in, kFixedDt);

    DrivetrainInput dt_in{};
    dt_in.throttle = (gb_out.throttle_override >= 0.0f) ? gb_out.throttle_override : throttle_in;
    dt_in.brake = brake_in;
    dt_in.handbrake = handbrake_in;
    dt_in.clutch = clutch_in;
    dt_in.effective_gear_ratio = gb_out.effective_ratio;
    dt_in.ignition_cut = gb_out.ignition_cut;
    dt_in.clutch_engagement = gb_out.clutch_engagement;
    dt_in.wheel_slip_ratio = last_slip_ratio_;
    dt_in.vehicle_speed_mps = v_forward;
    dt_in.wheel_inertia_kgm2 = driven_inertia;

    const DrivetrainOutput dt_out =
        drivetrain_.step(cfg.drivetrain, cfg.brakes, dt_in, kFixedDt);

    // 5. Per-wheel tire evaluation & spin integration.
    const ITireModel& tire_model = (cfg.tires.model == config::TireModelKind::Pacejka)
                                       ? static_cast<const ITireModel&>(pacejka_model_)
                                       : static_cast<const ITireModel&>(brush_model_);

    math::Vec3 total_tire_force_local{};
    math::Vec3 total_tire_torque_local{};
    std::array<math::Vec3, adapter::kMaxWheels> wheel_forces_local{};
    std::array<TireOutput, 4> tire_outputs{};

    auto& dt_state = drivetrain_.mutable_state();
    for (std::size_t i = 0; i < 4; ++i) {
        const auto& w = snap.wheels[i];
        const float spring_k =
            (i < 2) ? cfg.suspension.spring_front_n_m : cfg.suspension.spring_rear_n_m;
        const float static_comp = fz_nom[i] / std::max(spring_k, 100.0f);
        const math::Vec3 r_hub{wheel_x[i], wheel_y[i], -cfg.chassis.cg_height_m + wheel_r[i]};
        const math::Vec3 r_contact =
            (w.grounded && w.contact_point.length_sq() > 1e-6f)
                ? q_inv.rotate(w.contact_point - snap.world_pos)
                : math::Vec3{wheel_x[i],
                             wheel_y[i],
                             -(cfg.chassis.cg_height_m + static_comp - w.compression)};
        const math::Vec3 v_hub = v_local + math::Vec3::cross(omega_local, r_hub);

        const float delta = steer_angles[i];
        const float cos_d = std::cos(delta);
        const float sin_d = std::sin(delta);
        const math::Vec3 fwd_w{-sin_d, cos_d, 0.0f};
        const math::Vec3 right_w{cos_d, sin_d, 0.0f};

        const float t_drive = dt_out.wheel_drive_torque_nm[i];
        const float t_brake_mag = dt_out.wheel_brake_torque_nm[i];

        TireInput t_in{};
        t_in.vx_mps = math::Vec3::dot(v_hub, fwd_w);
        t_in.vy_mps = math::Vec3::dot(v_hub, right_w);
        t_in.omega_rad_s = dt_state.wheel_omega[i];
        t_in.fz_n = fz[i];
        t_in.radius_m = wheel_r[i];
        t_in.fz_nominal_n = fz_nom[i];
        t_in.cornering_stiffness_n_rad = c_alpha[i];
        t_in.long_stiffness_n = cfg.tires.long_stiffness_n;
        t_in.surface_grip_scale = w.surface_grip_scale;
        t_in.wheel_inertia_kgm2 = wheel_inertia[i];
        t_in.brake_hold_torque_nm =
            (std::abs(dt_state.wheel_omega[i]) < 0.25f &&
             t_brake_mag > std::abs(t_drive) + 1.0f)
                ? std::max(0.0f, t_brake_mag - std::abs(t_drive))
                : 0.0f;
        t_in.dt_s = kFixedDt;

        const TireOutput t_out =
            tire_model.evaluate(cfg.tires, cfg.steering, t_in, tire_states_[i]);
        tire_outputs[i] = t_out;
        last_slip_ratio_[i] = t_out.slip_ratio;

        const math::Vec3 f_local = right_w * t_out.fy_lat_n + fwd_w * t_out.fx_long_n;
        wheel_forces_local[i] = f_local;
        total_tire_force_local += f_local;
        total_tire_torque_local += math::Vec3::cross(r_contact, f_local);

        // Wheel spin integration with clean zero-crossing brake clamp.
        const float inv_iw = 1.0f / wheel_inertia[i];

        const float omega_pre =
            dt_state.wheel_omega[i] + ((t_drive - t_out.fx_long_n * wheel_r[i]) * inv_iw) * kFixedDt;
        const float d_omega_brake = (t_brake_mag * inv_iw) * kFixedDt;
        if (std::abs(omega_pre) <= d_omega_brake) {
            dt_state.wheel_omega[i] = 0.0f;
        } else {
            dt_state.wheel_omega[i] = omega_pre - std::copysign(d_omega_brake, omega_pre);
        }
    }

    // 6. Aerodynamic drag and front/rear downforce at axle offsets.
    const math::Vec3 f_drag_local =
        (speed_mps > 1e-3f)
            ? (-v_local * (0.5f * kAirDensity * cfg.chassis.aero_cd_a * speed_mps))
            : math::Vec3{};

    const float v_fwd_pos = std::max(v_forward, 0.0f);
    const float q_fwd = 0.5f * kAirDensity * v_fwd_pos * v_fwd_pos;
    const float fz_aero_f = q_fwd * cfg.chassis.aero_cl_a_front;
    const float fz_aero_r = q_fwd * cfg.chassis.aero_cl_a_rear;

    const math::Vec3 f_aero_local =
        f_drag_local + math::Vec3{0.0f, 0.0f, -(fz_aero_f + fz_aero_r)};
    const math::Vec3 tau_aero_local{
        b_rear * fz_aero_r - a_front * fz_aero_f,
        0.0f,
        0.0f,
    };

    const float inv_mass = 1.0f / std::max(cfg.chassis.mass_kg, 100.0f);
    const float lat_accel_mps2 = (total_tire_force_local.x + f_aero_local.x) * inv_mass;
    const float long_accel_mps2 = (total_tire_force_local.y + f_aero_local.y) * inv_mass;
    prev_lat_accel_mps2_ = lat_accel_mps2;

    // 7. Assemble PhysicsCommand respecting PhysicsMode.
    SolverStepResult res{};
    res.physics_cmd.mode = mode;

    if (mode == adapter::PhysicsMode::HandlingPlusAugment) {
        res.physics_cmd.external_force_world = world_rot.rotate(f_aero_local);
        res.physics_cmd.external_torque_local = tau_aero_local;
        res.physics_cmd.suppress_native_tire_forces = false;
    } else if (mode == adapter::PhysicsMode::TireForceReplace) {
        res.physics_cmd.external_force_world =
            world_rot.rotate(total_tire_force_local + f_aero_local);
        res.physics_cmd.external_torque_local =
            total_tire_torque_local + tau_aero_local + tau_arb_local;
        res.physics_cmd.wheel_force_local = wheel_forces_local;
        for (std::size_t i = 0; i < 4; ++i) {
            res.physics_cmd.wheel_drive_torque_nm[i] = dt_out.wheel_drive_torque_nm[i];
            res.physics_cmd.wheel_brake_torque_nm[i] = dt_out.wheel_brake_torque_nm[i];
        }
        res.physics_cmd.suppress_native_tire_forces = true;
    }

    // 8. DrivetrainCommand (lockstep gear + ratio + clutch + shift cut/blip).
    const float post_gear_ratio = std::abs(GearboxFsm::ratio_for_gear(cfg.drivetrain, gb_out.gear));
    const float eff_clutch_eng =
        math::clamp(gb_out.clutch_engagement * (1.0f - clutch_in), 0.0f, 1.0f);
    res.drivetrain_cmd.override_rpm = true;
    res.drivetrain_cmd.target_rpm = dt_out.engine_rpm;
    res.drivetrain_cmd.override_gear = true;
    res.drivetrain_cmd.target_gear = gb_out.gear;
    res.drivetrain_cmd.engine_torque_nm = dt_out.engine_torque_nm;
    res.drivetrain_cmd.clutch_engagement = eff_clutch_eng;
    res.drivetrain_cmd.effective_gear_ratio =
        (gb_out.gear >= 1 && post_gear_ratio > 1e-5f)
            ? (post_gear_ratio * std::max(cfg.drivetrain.final_drive, 1.0f))
            : 0.0f;
    res.drivetrain_cmd.max_rpm = cfg.drivetrain.max_rpm;
    res.drivetrain_cmd.ignition_cut = gb_out.ignition_cut;
    res.drivetrain_cmd.auto_blip = gb_out.auto_blip;

    // 9. SatTelemetry (for Milestone 2 160 Hz FFB Seqlock).
    // Signed differential front compression-velocity jolt (FL - FR):
    // symmetric bumps produce 0 steering pull; left vs. right kerbs kick opposite directions.
    const float comp_vel_fl =
        std::isfinite(snap.wheels[0].compression_vel) ? snap.wheels[0].compression_vel : 0.0f;
    const float comp_vel_fr =
        std::isfinite(snap.wheels[1].compression_vel) ? snap.wheels[1].compression_vel : 0.0f;
    const float delta_fl = comp_vel_fl - prev_front_comp_vel_[0];
    const float delta_fr = comp_vel_fr - prev_front_comp_vel_[1];
    prev_front_comp_vel_[0] = comp_vel_fl;
    prev_front_comp_vel_[1] = comp_vel_fr;
    const float sub_curb = math::clamp((delta_fl - delta_fr) * 0.5f, -1.0f, 1.0f);
    const float snap_jolt = std::isfinite(snap.impact_jolt) ? math::clamp(snap.impact_jolt, -1.0f, 1.0f) : 0.0f;
    const float curb_jolt =
        (std::abs(snap_jolt) > std::abs(sub_curb)) ? snap_jolt : sub_curb;

    if (mode == adapter::PhysicsMode::TireForceReplace && snap.has_live_tire_sat) {
        res.sat.mz_left_nm = snap.live_mz_left_nm;
        res.sat.mz_right_nm = snap.live_mz_right_nm;
        res.sat.rack_torque_nm = snap.live_mz_left_nm + snap.live_mz_right_nm;
        res.sat.front_friction_util = snap.live_front_util;
        res.sat.front_slip_angle_peak_rad = snap.live_front_slip_rad;
        res.sat.rear_friction_util = snap.live_rear_util;
        res.sat.rear_slip_angle_peak_rad = snap.live_rear_slip_rad;
    } else {
        res.sat.mz_left_nm = tire_outputs[0].mz_sat_nm;
        res.sat.mz_right_nm = tire_outputs[1].mz_sat_nm;
        res.sat.rack_torque_nm = tire_outputs[0].mz_sat_nm + tire_outputs[1].mz_sat_nm;
        res.sat.front_friction_util =
            std::max(tire_outputs[0].friction_util, tire_outputs[1].friction_util);
        res.sat.front_slip_angle_peak_rad =
            (std::abs(tire_outputs[0].slip_angle_rad) > std::abs(tire_outputs[1].slip_angle_rad))
                ? tire_outputs[0].slip_angle_rad
                : tire_outputs[1].slip_angle_rad;
        res.sat.rear_friction_util =
            std::max(tire_outputs[2].friction_util, tire_outputs[3].friction_util);
        res.sat.rear_slip_angle_peak_rad =
            (std::abs(tire_outputs[2].slip_angle_rad) > std::abs(tire_outputs[3].slip_angle_rad))
                ? tire_outputs[2].slip_angle_rad
                : tire_outputs[3].slip_angle_rad;
    }
    res.sat.speed_mps = speed_mps;
    res.sat.curb_jolt = curb_jolt;
    res.sat.steered_omega_rad_s = 0.5f * (dt_state.wheel_omega[0] + dt_state.wheel_omega[1]);

    // 10. SolverTelemetry.
    for (std::size_t i = 0; i < 4; ++i) {
        res.telemetry.fz_n[i] = fz[i];
        res.telemetry.fx_n[i] = tire_outputs[i].fx_long_n;
        res.telemetry.fy_n[i] = tire_outputs[i].fy_lat_n;
        res.telemetry.mz_nm[i] = tire_outputs[i].mz_sat_nm;
        res.telemetry.slip_angle_rad[i] = tire_outputs[i].slip_angle_rad;
        res.telemetry.slip_ratio[i] = tire_outputs[i].slip_ratio;
        res.telemetry.wheel_omega_rad_s[i] = dt_state.wheel_omega[i];
        res.telemetry.abs_active[i] = dt_out.abs_active[i];
    }
    res.telemetry.lat_accel_mps2 = lat_accel_mps2;
    res.telemetry.long_accel_mps2 = long_accel_mps2;
    res.telemetry.yaw_rate_rad_s = omega_local.z;
    res.telemetry.speed_mps = speed_mps;
    res.telemetry.gear = gb_out.gear;
    float display_rpm = dt_out.engine_rpm;
    if (mode == adapter::PhysicsMode::TireForceReplace && snap.has_live_tire_sat &&
        gb_out.gear >= 1 && post_gear_ratio > 1e-5f && eff_clutch_eng >= 0.25f) {
        constexpr float kRadSToRpm = 60.0f / (2.0f * math::kPi);
        const float kin_rpm =
            std::max(gb_driven_omega, 0.0f) * post_gear_ratio * cfg.drivetrain.final_drive * kRadSToRpm;
        const float launch_rpm =
            (gb_out.gear == 1)
                ? (cfg.drivetrain.idle_rpm +
                   throttle_in * 0.42f * (cfg.drivetrain.redline_rpm - cfg.drivetrain.idle_rpm))
                : cfg.drivetrain.idle_rpm;
        const float blip_rpm =
            gb_out.auto_blip
                ? (kin_rpm + 0.10f * (cfg.drivetrain.redline_rpm - cfg.drivetrain.idle_rpm))
                : kin_rpm;
        display_rpm = math::clamp(
            std::max(std::max(kin_rpm, blip_rpm), launch_rpm),
            cfg.drivetrain.idle_rpm,
            cfg.drivetrain.max_rpm);
    }
    res.telemetry.engine_rpm = display_rpm;
    res.telemetry.overrev_rejected = gb_out.overrev_rejected;
    res.telemetry.ignition_cut = gb_out.ignition_cut;
    res.telemetry.auto_blip = gb_out.auto_blip;
    res.substeps_executed = 1;
    last_result_ = res;

    return res;
}

} // namespace gta6sim::sim
