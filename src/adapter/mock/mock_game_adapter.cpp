#include "adapter/mock/mock_game_adapter.hpp"

#include <algorithm>
#include <cmath>

namespace gta6sim::adapter {

namespace {

constexpr float kGravity = 9.80665f;

} // namespace

GroundProfile GroundProfile::flat(float grip) noexcept {
    GroundProfile g{};
    g.kind = GroundKind::Flat;
    g.surface_grip_scale = grip;
    return g;
}

GroundProfile GroundProfile::slope_rad(float pitch_rad, float grip) noexcept {
    GroundProfile g{};
    g.kind = GroundKind::Slope;
    g.pitch_rad = pitch_rad;
    g.surface_grip_scale = grip;
    return g;
}

GroundProfile GroundProfile::slope_grade(float grade_ratio, float grip) noexcept {
    return slope_rad(std::atan(grade_ratio), grip);
}

GroundProfile GroundProfile::kerb(float y_start,
                                  float y_end,
                                  float height_m,
                                  float ramp_m,
                                  float grip) noexcept {
    GroundProfile g{};
    g.kind = GroundKind::Kerb;
    g.kerb_y_start = y_start;
    g.kerb_y_end = y_end;
    g.kerb_height_m = height_m;
    g.kerb_ramp_m = ramp_m;
    g.surface_grip_scale = grip;
    return g;
}

void GroundProfile::sample(float /*x*/,
                           float y,
                           float& out_z,
                           math::Vec3& out_normal) const noexcept {
    switch (kind) {
    case GroundKind::Flat:
        out_z = 0.0f;
        out_normal = {0.0f, 0.0f, 1.0f};
        return;

    case GroundKind::Slope: {
        const float sin_p = std::sin(pitch_rad);
        const float cos_p = std::cos(pitch_rad);
        const float tan_p = (std::abs(cos_p) > 1e-4f) ? (sin_p / cos_p) : 0.0f;
        out_z = y * tan_p;
        out_normal = math::Vec3{0.0f, -sin_p, cos_p}.normalized();
        return;
    }

    case GroundKind::Kerb: {
        if (y <= kerb_y_start || y >= kerb_y_end || kerb_y_end <= kerb_y_start) {
            out_z = 0.0f;
            out_normal = {0.0f, 0.0f, 1.0f};
            return;
        }
        const float span = kerb_y_end - kerb_y_start;
        const float ramp = std::clamp(kerb_ramp_m, 0.0f, 0.45f * span);
        if (ramp > 1e-4f && y < kerb_y_start + ramp) {
            const float t = (y - kerb_y_start) / ramp;
            out_z = kerb_height_m * t * t * (3.0f - 2.0f * t);
            const float slope = (kerb_height_m / ramp) * 6.0f * t * (1.0f - t);
            out_normal = math::Vec3{0.0f, -slope, 1.0f}.normalized();
            return;
        }
        if (ramp > 1e-4f && y > kerb_y_end - ramp) {
            const float t = (kerb_y_end - y) / ramp;
            out_z = kerb_height_m * t * t * (3.0f - 2.0f * t);
            const float slope = -(kerb_height_m / ramp) * 6.0f * t * (1.0f - t);
            out_normal = math::Vec3{0.0f, -slope, 1.0f}.normalized();
            return;
        }
        out_z = kerb_height_m;
        out_normal = {0.0f, 0.0f, 1.0f};
        return;
    }
    }
}

MockGameAdapter::MockGameAdapter(const config::CarConfigPod& cfg) noexcept : cfg_(cfg) {
    reset_on_ground(0.0f, GroundProfile::flat());
}

void MockGameAdapter::reset(const math::Vec3& initial_pos,
                            const math::Quat& initial_rot,
                            const math::Vec3& initial_vel_world,
                            const GroundProfile& ground) noexcept {
    ground_ = ground;
    physics_cmd_ = PhysicsCommand{};
    drivetrain_cmd_ = DrivetrainCommand{};
    control_override_ = ControlOverride{};
    handling_override_ = HandlingOverride{};
    last_hud_.clear();
    prev_comp_.fill(0.0f);
    prev_grounded_.fill(false);

    snapshot_ = VehicleSnapshot{};
    snapshot_.in_vehicle = true;
    snapshot_.is_player_driving = true;
    snapshot_.model_hash = cfg_.meta.model_hash;
    snapshot_.world_pos = initial_pos;
    snapshot_.world_rot = initial_rot.normalized();
    snapshot_.linear_vel_world = initial_vel_world;
    snapshot_.speed_mps = initial_vel_world.length();
    snapshot_.engine_rpm = cfg_.drivetrain.idle_rpm;
    snapshot_.current_gear = 1;
    snapshot_.wheel_count = 4;

    refresh_contacts(1.0f / 480.0f, false);
    for (std::size_t i = 0; i < 4; ++i) {
        prev_comp_[i] = snapshot_.wheels[i].compression;
        prev_grounded_[i] = snapshot_.wheels[i].grounded;
        snapshot_.wheels[i].compression_vel = 0.0f;
    }
}

void MockGameAdapter::reset_on_ground(float initial_forward_speed_mps,
                                      const GroundProfile& ground) noexcept {
    const float pitch = (ground.kind == GroundKind::Slope) ? ground.pitch_rad : 0.0f;
    const math::Quat rot = math::Quat::from_axis_angle({1.0f, 0.0f, 0.0f}, pitch);
    const float cos_p = std::max(std::cos(pitch), 0.2f);

    float z0 = 0.0f;
    math::Vec3 n0{};
    ground.sample(0.0f, 0.0f, z0, n0);

    const math::Vec3 pos{0.0f, 0.0f, z0 + cfg_.chassis.cg_height_m / cos_p};
    const math::Vec3 vel = rot.rotate({0.0f, initial_forward_speed_mps, 0.0f});
    reset(pos, rot, vel, ground);
}

AdapterCaps MockGameAdapter::capabilities() const noexcept {
    return AdapterCaps::TelemetryRead | AdapterCaps::DrivetrainWrite |
           AdapterCaps::ControlOverride | AdapterCaps::HandlingWrite |
           AdapterCaps::TireForceReplace | AdapterCaps::ExternalForceImpulse;
}

bool MockGameAdapter::poll_snapshot(VehicleSnapshot& out) noexcept {
    out = snapshot_;
    return true;
}

bool MockGameAdapter::submit_physics(const PhysicsCommand& cmd) noexcept {
    physics_cmd_ = cmd;
    return true;
}

bool MockGameAdapter::submit_drivetrain(const DrivetrainCommand& cmd) noexcept {
    drivetrain_cmd_ = cmd;
    return true;
}

bool MockGameAdapter::submit_controls(const ControlOverride& cmd) noexcept {
    control_override_ = cmd;
    return true;
}

bool MockGameAdapter::apply_handling_override(const HandlingOverride& cmd) noexcept {
    handling_override_ = cmd;
    return true;
}

void MockGameAdapter::submit_hud(const HudDrawList& list) noexcept {
    last_hud_ = list;
}

void MockGameAdapter::log(LogLevel /*level*/, const char* /*msg*/) noexcept {}

void MockGameAdapter::refresh_contacts(float dt_s, bool update_comp_vel) noexcept {
    const float wheelbase = std::max(cfg_.chassis.wheelbase_m, 0.5f);
    const float b_rear = wheelbase * cfg_.chassis.front_weight_bias;
    const float a_front = wheelbase * (1.0f - cfg_.chassis.front_weight_bias);
    const float tf_half = 0.5f * cfg_.chassis.track_front_m;
    const float tr_half = 0.5f * cfg_.chassis.track_rear_m;

    const std::array<float, 4> wheel_x{-tf_half, tf_half, -tr_half, tr_half};
    const std::array<float, 4> wheel_y{a_front, a_front, -b_rear, -b_rear};

    const float pitch = (ground_.kind == GroundKind::Slope) ? ground_.pitch_rad : 0.0f;
    const float cos_slope = std::max(std::cos(pitch), 0.2f);
    const float static_load_f =
        0.5f * cfg_.chassis.mass_kg * kGravity * cfg_.chassis.front_weight_bias * cos_slope;
    const float static_load_r =
        0.5f * cfg_.chassis.mass_kg * kGravity * (1.0f - cfg_.chassis.front_weight_bias) * cos_slope;

    const float rest_h_f =
        cfg_.chassis.cg_height_m + static_load_f / std::max(cfg_.suspension.spring_front_n_m, 100.0f);
    const float rest_h_r =
        cfg_.chassis.cg_height_m + static_load_r / std::max(cfg_.suspension.spring_rear_n_m, 100.0f);

    const float safe_dt = std::max(dt_s, 1e-5f);

    for (std::size_t i = 0; i < 4; ++i) {
        const math::Vec3 p_local{wheel_x[i], wheel_y[i], 0.0f};
        const math::Vec3 p_world = snapshot_.world_pos + snapshot_.world_rot.rotate(p_local);

        float z_g = 0.0f;
        math::Vec3 n_g{0.0f, 0.0f, 1.0f};
        ground_.sample(p_world.x, p_world.y, z_g, n_g);

        // Compute vertical ground penetration directly (avoids discontinuous n_g.z scaling spikes).
        const float h_above_ground = p_world.z - z_g;
        const float rest_h = (i < 2) ? rest_h_f : rest_h_r;
        const float comp = rest_h - h_above_ground;

        auto& w = snapshot_.wheels[i];
        w.surface_grip_scale = ground_.surface_grip_scale;
        w.contact_point = {p_world.x, p_world.y, z_g};
        w.contact_normal = n_g;

        if (comp <= 0.0f) {
            w.grounded = false;
            w.compression = 0.0f;
            w.compression_vel = 0.0f;
            w.load_n = 0.0f;
            prev_comp_[i] = 0.0f;
            prev_grounded_[i] = false;
            continue;
        }

        w.grounded = true;
        w.compression = comp;

        float comp_vel = 0.0f;
        if (update_comp_vel) {
            if (prev_grounded_[i]) {
                comp_vel = (comp - prev_comp_[i]) / safe_dt;
            } else {
                const math::Vec3 v_corner =
                    snapshot_.linear_vel_world +
                    snapshot_.world_rot.rotate(
                        math::Vec3::cross(snapshot_.angular_vel_local, p_local));
                comp_vel = -math::Vec3::dot(v_corner, n_g);
            }
            comp_vel = std::clamp(comp_vel, -15.0f, 15.0f);
        }
        w.compression_vel = comp_vel;
        prev_comp_[i] = comp;
        prev_grounded_[i] = true;

        const float spring_k =
            (i < 2) ? cfg_.suspension.spring_front_n_m : cfg_.suspension.spring_rear_n_m;
        const float damp_bump = (i < 2) ? cfg_.suspension.damper_bump_front_ns_m
                                        : cfg_.suspension.damper_bump_rear_ns_m;
        const float damp_reb = (i < 2) ? cfg_.suspension.damper_rebound_front_ns_m
                                       : cfg_.suspension.damper_rebound_rear_ns_m;
        const float travel =
            (i < 2) ? cfg_.suspension.travel_front_m : cfg_.suspension.travel_rear_m;

        const float f_spring = spring_k * comp;
        constexpr float kDamperKneeMps = 0.35f;
        constexpr float kDamperBlowoffRatio = 0.25f;
        const float abs_vel = std::abs(comp_vel);
        const float eff_vel =
            (abs_vel <= kDamperKneeMps)
                ? comp_vel
                : std::copysign(
                      kDamperKneeMps + kDamperBlowoffRatio * (abs_vel - kDamperKneeMps), comp_vel);
        const float c_damp = (comp_vel >= 0.0f) ? damp_bump : damp_reb;
        const float f_damp = c_damp * eff_vel;
        float f_bumpstop = 0.0f;
        if (comp > travel) {
            const float over = comp - travel;
            f_bumpstop = 4.0f * spring_k * over + 500000.0f * over * over;
        }

        w.load_n = std::max(0.0f, f_spring + f_damp + f_bumpstop);
    }
}

void MockGameAdapter::advance(float dt_s) noexcept {
    if (!std::isfinite(dt_s) || dt_s <= 0.0f) {
        return;
    }

    const float wheelbase = std::max(cfg_.chassis.wheelbase_m, 0.5f);
    const float b_rear = wheelbase * cfg_.chassis.front_weight_bias;
    const float a_front = wheelbase * (1.0f - cfg_.chassis.front_weight_bias);
    const float tf_half = 0.5f * cfg_.chassis.track_front_m;
    const float tr_half = 0.5f * cfg_.chassis.track_rear_m;
    const std::array<float, 4> wheel_x{-tf_half, tf_half, -tr_half, tr_half};
    const std::array<float, 4> wheel_y{a_front, a_front, -b_rear, -b_rear};

    // 1. Suspension forces from current contact state.
    const math::Quat q_inv = snapshot_.world_rot.conjugate();
    math::Vec3 net_force_world{0.0f, 0.0f, -cfg_.chassis.mass_kg * kGravity};
    math::Vec3 net_torque_local{};

    for (std::size_t i = 0; i < 4; ++i) {
        const auto& w = snapshot_.wheels[i];
        if (!w.grounded || w.load_n <= 0.0f) {
            continue;
        }
        const math::Vec3 f_susp_world = w.contact_normal * w.load_n;
        net_force_world += f_susp_world;

        const math::Vec3 p_local{wheel_x[i], wheel_y[i], 0.0f};
        const math::Vec3 f_susp_local = q_inv.rotate(f_susp_world);
        net_torque_local += math::Vec3::cross(p_local, f_susp_local);
    }

    // 2. Apply submitted PhysicsCommand (external_force_world already includes tire+aero
    // when emitted by VehicleSolver; fall back to wheel_force_local if external is zero).
    const bool has_external = (physics_cmd_.external_force_world.length_sq() > 1e-12f) ||
                              (physics_cmd_.external_torque_local.length_sq() > 1e-12f);
    if (has_external) {
        net_force_world += physics_cmd_.external_force_world;
        net_torque_local += physics_cmd_.external_torque_local;
    } else if (physics_cmd_.mode == PhysicsMode::TireForceReplace) {
        math::Vec3 sum_f_local{};
        for (std::size_t i = 0; i < 4; ++i) {
            const math::Vec3& fw = physics_cmd_.wheel_force_local[i];
            sum_f_local += fw;
            const auto& w = snapshot_.wheels[i];
            const float fz_nom =
                0.5f * cfg_.chassis.mass_kg * kGravity *
                ((i < 2) ? cfg_.chassis.front_weight_bias : (1.0f - cfg_.chassis.front_weight_bias));
            const float static_comp =
                fz_nom /
                std::max((i < 2) ? cfg_.suspension.spring_front_n_m : cfg_.suspension.spring_rear_n_m,
                         100.0f);
            const math::Vec3 r_contact =
                (w.grounded && w.contact_point.length_sq() > 1e-6f)
                    ? q_inv.rotate(w.contact_point - snapshot_.world_pos)
                    : math::Vec3{wheel_x[i],
                                 wheel_y[i],
                                 -(cfg_.chassis.cg_height_m + static_comp - w.compression)};
            net_torque_local += math::Vec3::cross(r_contact, fw);
        }
        net_force_world += snapshot_.world_rot.rotate(sum_f_local);
    }

    // 3. Linear 3-DOF semi-implicit Euler integration.
    const float inv_mass = 1.0f / std::max(cfg_.chassis.mass_kg, 100.0f);
    const math::Vec3 accel_world = net_force_world * inv_mass;
    snapshot_.linear_vel_world += accel_world * dt_s;
    snapshot_.world_pos += snapshot_.linear_vel_world * dt_s;
    snapshot_.linear_accel_local = q_inv.rotate(accel_world);
    snapshot_.speed_mps = snapshot_.linear_vel_world.length();

    // 4. Angular 3-DOF Euler rigid-body integration (diagonal inertia).
    const float ix = std::max(cfg_.chassis.inertia_pitch_kgm2, 50.0f);
    const float iy = std::max(cfg_.chassis.inertia_roll_kgm2, 50.0f);
    const float iz = std::max(cfg_.chassis.inertia_yaw_kgm2, 50.0f);
    const math::Vec3& w = snapshot_.angular_vel_local;

    const math::Vec3 dw{
        (net_torque_local.x - (iz - iy) * w.y * w.z) / ix,
        (net_torque_local.y - (ix - iz) * w.z * w.x) / iy,
        (net_torque_local.z - (iy - ix) * w.x * w.y) / iz,
    };
    snapshot_.angular_vel_local += dw * dt_s;

    // 5. Quaternion derivative integration & renormalization.
    const math::Quat& q = snapshot_.world_rot;
    const math::Quat omega_q{0.0f,
                             snapshot_.angular_vel_local.x,
                             snapshot_.angular_vel_local.y,
                             snapshot_.angular_vel_local.z};
    const math::Quat dq = q * omega_q;
    snapshot_.world_rot = math::Quat{
        q.w + 0.5f * dq.w * dt_s,
        q.x + 0.5f * dq.x * dt_s,
        q.y + 0.5f * dq.y * dt_s,
        q.z + 0.5f * dq.z * dt_s,
    }.normalized();

    // 6. Update drivetrain telemetry & contacts for next tick.
    if (drivetrain_cmd_.override_rpm) {
        snapshot_.engine_rpm = drivetrain_cmd_.target_rpm;
    }
    if (drivetrain_cmd_.override_gear) {
        snapshot_.current_gear = drivetrain_cmd_.target_gear;
    }

    snapshot_.tick_id += 1;
    snapshot_.sim_time_s += static_cast<double>(dt_s);
    refresh_contacts(dt_s, true);
}

} // namespace gta6sim::adapter
