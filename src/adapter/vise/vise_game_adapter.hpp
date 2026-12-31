#pragma once

#include <atomic>
#include <cstdint>
#include <type_traits>

#include "adapter/game_adapter.hpp"
#include "adapter/vise/vise_offsets_1021.hpp"
#include "adapter/vise/vise_overlay_ui.hpp"
#include "config/car_config.hpp"
#include "math/seqlock.hpp"
#include "sim_core/surface_and_kerb.hpp"

namespace gta6sim::adapter::vise {

// Explicit 16-byte aligned RAGE scrThread (0x03DE2550) marshaling slots.
struct alignas(16) ScrVector3 {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    float pad = 0.0f;

    [[nodiscard]] static constexpr ScrVector3 from_vec3(const math::Vec3& v) noexcept {
        return {v.x, v.y, v.z, 0.0f};
    }

    [[nodiscard]] constexpr math::Vec3 to_vec3() const noexcept { return {x, y, z}; }
};

struct alignas(16) ScrGuid {
    std::uint64_t low = 0;
    std::uint64_t high = 0;
};

static_assert(sizeof(ScrVector3) == 16 && alignof(ScrVector3) == 16,
              "ScrVector3 must match 16-byte RAGE scrThread slot");
static_assert(sizeof(ScrGuid) == 16 && alignof(ScrGuid) == 16,
              "ScrGuid must match 16-byte RAGE scrThread slot");

using LiveFfbSinkFn = void (*)(void* user,
                               float mz_left_nm,
                               float mz_right_nm,
                               float curb_jolt,
                               float speed_mps,
                               bool active) noexcept;

struct TireHookParams {
    config::TiresConfig tires{};
    config::SteeringConfig steering{};
    config::DrivetrainConfig drivetrain{};
    config::BrakesConfig brakes{};
    float aero_cl_a_front = 0.12f;
    float aero_cl_a_rear = 0.22f;
    float mass_kg = 1450.0f;
    float fz_nom_front = 3000.0f;
    float fz_nom_rear = 4000.0f;
    float tc_slip_limit = 0.0f;
    bool use_pacejka = true;
    bool enabled = false;
};

static_assert(std::is_trivially_copyable_v<TireHookParams>,
              "TireHookParams must be trivially copyable for Seqlock handoff");

struct LiveSubstepTireTelemetry {
    std::array<float, 4> fz_n{};
    std::array<float, 4> v_lat_mps{};
    std::array<float, 4> v_long_mps{};
    std::array<float, 4> omega_rad_s{};
    std::array<float, 4> radius_m{};
    std::array<float, 4> nat_fy_n{};
    std::array<float, 4> nat_fx_n{};
    std::array<float, 4> app_fy_n{};
    std::array<float, 4> app_fx_n{};
    std::array<float, 4> mz_sat_nm{};
    std::array<float, 4> slip_angle_rad{};
    std::array<float, 4> slip_ratio{};
    std::array<float, 4> friction_util{};
    // Direct SimState (+0x200..+0x250) rigid-body kinematics captured on physics thread.
    bool has_sim_kinematics = false;
    math::Vec3 vel_world{};
    math::Vec3 omega_world{};
    math::Vec3 right_world{1.0f, 0.0f, 0.0f};
    math::Vec3 forward_world{0.0f, 1.0f, 0.0f};
    math::Vec3 up_world{0.0f, 0.0f, 1.0f};
    math::Vec3 pos_world{};
    float substep_dt = 0.0f;
    float sim_cfg_scale = 1.0f;
    std::uint64_t hit_count = 0;
    std::uint8_t wheel_mask = 0;
    bool abs_active = false;
};

static_assert(std::is_trivially_copyable_v<LiveSubstepTireTelemetry>,
              "LiveSubstepTireTelemetry must be trivially copyable for Seqlock handoff");

class ViseGameAdapter final : public IGameAdapter {
public:
    ViseGameAdapter() noexcept = default;
    ~ViseGameAdapter() override;

    ViseGameAdapter(const ViseGameAdapter&) = delete;
    ViseGameAdapter& operator=(const ViseGameAdapter&) = delete;

    /**
     * Binds to VISE C11 host table (const vise_host_api_v1*), validates target PE
     * TimeDateStamp == 1794606036 (preferring VISE target_image), registers the
     * overlay HUD callback when available, and byte-verifies candidate RVAs with
     * graceful degradation (Mode 3 -> 2 -> 1).
     */
    bool initialize(const void* vise_host_api) noexcept;
    void shutdown() noexcept;

    /**
     * Samples live GTA VI 1.0.2.1 player/vehicle state once per script tick via
     * VISE invoke_native and caches it for subsequent poll_snapshot() calls.
     */
    void begin_tick(double dt_s, float nominal_mass_kg, float front_weight_bias) noexcept;

    void update_driving_hud(const DrivingHudState& state) noexcept;
    void update_mod_menu_overlay(const ModMenuState& state) noexcept;
    void update_car_spawner_overlay(const CarSpawnerMenuState& state) noexcept;
    void update_toast_banner(const char* text) noexcept;
    void push_input_trace(float throttle, float brake, float clutch, float steer_norm) noexcept;
    void clear_input_trace() noexcept;
    void set_sequential_mode(bool sequential) noexcept;
    void set_steer_lock_scale(float hw_half_range_deg, float car_max_wheel_deg) noexcept;
    void set_gear_lugging_speed(float gear_idle_speed_mps) noexcept;
    void set_sim_gear_ratio_sync(float sim_eff_ratio, float sim_max_rpm) noexcept;
    void set_shift_ignition_cut(bool cut) noexcept;
    void set_live_ffb_sink(LiveFfbSinkFn fn, void* user) noexcept;
    void set_tire_replace_config(const config::CarConfigPod& car,
                                 bool enabled,
                                 bool use_pacejka,
                                 float tc_slip_limit = 0.0f) noexcept;

    /**
     * Queues a non-blocking VISE tracked spawn of any verified 1.0.2.1 vehicle
     * cleanly ahead of the player (engine on, grounded, does not warp player inside).
     */
    bool request_spawn_vehicle(std::uint64_t model_hash64, const char* label) noexcept;
    bool request_spawn_gt3_car() noexcept;
    bool toggle_driver_door() noexcept;
    bool exit_current_vehicle() noexcept;
    bool toggle_engine_running() noexcept;
    bool toggle_turn_signal(bool left) noexcept;
    [[nodiscard]] bool left_blinker_on() const noexcept { return left_blinker_on_; }
    [[nodiscard]] bool right_blinker_on() const noexcept { return right_blinker_on_; }
    bool set_clock_time(std::int32_t hour, std::int32_t minute) noexcept;
    bool give_max_wallet_cash(std::int64_t& out_new_balance) noexcept;
    bool request_stealth_loadout() noexcept;
    bool request_restock_bombs_zombix() noexcept;
    bool request_sniper_parachute_jet() noexcept;
    bool request_airport_jet() noexcept;
    [[nodiscard]] bool is_model_in_cdimage(std::uint64_t model_hash64) const noexcept;
    void set_auto_car_fpv(bool enabled) noexcept { auto_car_fpv_ = enabled; }
    bool toggle_camera_view_mode(bool& out_now_fpv) noexcept;
    void set_wheel_aux_controls(bool horn,
                                bool lights,
                                bool radio,
                                bool cam_view,
                                float handbrake_norm,
                                bool radio_stick_active = false,
                                float radio_stick_x = 0.0f,
                                float radio_stick_y = 0.0f) noexcept;

    [[nodiscard]] bool is_initialized() const noexcept {
        return initialized_.load(std::memory_order_acquire);
    }
    [[nodiscard]] bool pe_verified() const noexcept { return pe_verified_; }
    [[nodiscard]] bool hooks_supported() const noexcept { return hooks_supported_; }
    [[nodiscard]] bool natives_supported() const noexcept { return natives_supported_; }
    [[nodiscard]] bool hook_pad_live() const noexcept { return hook_pad_id_ != 0U; }
    [[nodiscard]] bool hook_steer_live() const noexcept { return hook_steer_id_ != 0U; }
    [[nodiscard]] bool hook_gearbox_live() const noexcept { return hook_gearbox_id_ != 0U; }
    [[nodiscard]] bool hook_cabin_live() const noexcept { return hook_cabin_id_ != 0U; }
    [[nodiscard]] bool hook_tire_live() const noexcept { return hook_tire_id_ != 0U; }
    [[nodiscard]] bool ecs_linked() const noexcept { return linked_comp32_ != 0U; }
    [[nodiscard]] bool cwheel_live() const noexcept { return cwheel_live_; }
    [[nodiscard]] float last_aero_downforce_n() const noexcept { return last_aero_downforce_n_; }
    [[nodiscard]] float last_offroad_factor() const noexcept { return last_offroad_factor_; }
    [[nodiscard]] float last_wet_factor() const noexcept { return last_wet_factor_; }
    [[nodiscard]] float last_kerb_thump() const noexcept { return last_kerb_crash_.audio_kerb_thump; }
    [[nodiscard]] float last_crash_thud() const noexcept { return last_kerb_crash_.audio_crash_thud; }
    [[nodiscard]] const char* last_surface_label() const noexcept { return last_surface_label_; }
    [[nodiscard]] float last_m3_front_slip_ratio() const noexcept;
    [[nodiscard]] float last_m3_rear_slip_ratio() const noexcept;
    [[nodiscard]] bool last_m3_abs_active() const noexcept;
    [[nodiscard]] float last_m3_substep_hz() const noexcept { return last_m3_substep_hz_; }
    [[nodiscard]] float last_m3_front_fz_n() const noexcept { return last_m3_front_fz_n_; }
    [[nodiscard]] float native_engine_rpm() const noexcept;
    [[nodiscard]] float native_top_rpm() const noexcept;
    [[nodiscard]] std::int8_t native_fwd_gear_count() const noexcept;
    [[nodiscard]] std::uintptr_t module_base() const noexcept { return module_base_; }
    [[nodiscard]] PhysicsMode max_supported_mode() const noexcept { return max_mode_; }
    [[nodiscard]] std::uint64_t last_model_hash64() const noexcept { return last_model_hash64_; }
    [[nodiscard]] std::uint32_t last_vehicle_class() const noexcept { return last_vehicle_class_; }
    [[nodiscard]] const VehicleSnapshot& last_snapshot() const noexcept { return cached_snap_; }

    // Invoked on VISE's overlay render thread via registered vise_hud_fn.
    void render_hud(const void* vise_draw_api) noexcept;

    // IGameAdapter
    [[nodiscard]] AdapterCaps capabilities() const noexcept override { return caps_; }
    bool poll_snapshot(VehicleSnapshot& out) noexcept override;
    bool submit_physics(const PhysicsCommand& cmd) noexcept override;
    bool submit_drivetrain(const DrivetrainCommand& cmd) noexcept override;
    bool submit_controls(const ControlOverride& cmd) noexcept override;
    bool apply_handling_override(const HandlingOverride& cmd) noexcept override;
    void submit_hud(const HudDrawList& list) noexcept override;
    void log(LogLevel level, const char* msg) noexcept override;

private:
    bool verify_pe_timestamp() noexcept;
    bool verify_rva_signature(const RvaByteCheck& check) const noexcept;
    void install_verified_hooks() noexcept;
    void uninstall_verified_hooks() noexcept;
    void clear_ecs_link(bool deactivate_hooks = false) noexcept;
    void refresh_ecs_vehicle_link() noexcept;
    void poll_pending_spawn() noexcept;
    void poll_pending_loadout() noexcept;
    void poll_pending_restock() noexcept;
    void poll_pending_sniper_jet() noexcept;
    void poll_pending_airport_jet() noexcept;

    const void* api_ = nullptr;
    std::uintptr_t module_base_ = 0;
    std::uint64_t module_size_ = 0;
    std::uint32_t hud_handle_id_ = 0;
    std::uint32_t hud_handle_gen_ = 0;
    std::uint32_t hook_pad_id_ = 0;
    std::uint32_t hook_pad_gen_ = 0;
    std::uint32_t hook_speed_steer_id_ = 0;
    std::uint32_t hook_speed_steer_gen_ = 0;
    std::uint32_t hook_steer_id_ = 0;
    std::uint32_t hook_steer_gen_ = 0;
    std::uint32_t hook_gearbox_id_ = 0;
    std::uint32_t hook_gearbox_gen_ = 0;
    std::uint32_t hook_cabin_id_ = 0;
    std::uint32_t hook_cabin_gen_ = 0;
    std::uint32_t hook_tire_id_ = 0;
    std::uint32_t hook_tire_gen_ = 0;
    std::uintptr_t linked_veh_ptr_ = 0;
    std::uintptr_t linked_comp32_ = 0;
    std::uintptr_t linked_dt_sim_ = 0;
    std::uintptr_t linked_gb_ = 0;
    std::uintptr_t linked_cwheels_[4]{};
    std::uintptr_t cached_ped_ptr_ = 0;
    bool ped_slot_verified_ = false;
    std::uint32_t ecs_refresh_countdown_ = 0;
    std::uint32_t passenger_seat_countdown_ = 0;
    std::uint32_t m3_stale_ticks_ = 0;
    bool cached_is_driver_ = false;
    bool cached_fpv_active_ = false;
    bool cached_handbrake_on_ = false;
    LiveSubstepTireTelemetry last_m3_tel_{};
    TireHookParams last_tire_params_{};
    bool has_last_tire_params_ = false;
    std::uint64_t last_m3_substep_count_ = 0;
    float last_m3_substep_hz_ = 0.0f;
    float last_m3_front_fz_n_ = 0.0f;
    bool m3_diag_logged_ = false;
    std::atomic<bool> initialized_{false};
    bool pe_verified_ = false;
    bool hooks_supported_ = false;
    bool natives_supported_ = false;
    bool ped_get_veh_verified_ = false;
    AdapterCaps caps_ = AdapterCaps::None;
    PhysicsMode max_mode_ = PhysicsMode::ShadowTelemetry;

    // Script-tick cached snapshot & finite-difference telemetry history.
    VehicleSnapshot cached_snap_{};
    bool cached_snap_valid_ = false;
    std::uint64_t tick_counter_ = 0;
    double sim_time_accum_s_ = 0.0;
    std::uint64_t last_veh_handle_lo_ = 0;
    std::uint64_t last_veh_handle_hi_ = 0;
    std::uint64_t last_model_hash64_ = 0;
    std::uint32_t last_vehicle_class_ = 0;
    bool cached_vehicle_excluded_ = false;
    bool auto_car_fpv_ = true;
    bool manual_cam_override_ = false;
    bool manual_cam_fpv_ = false;
    std::uint32_t excluded_cam_guard_ticks_ = 0U;
    std::uint32_t on_foot_cam_guard_ticks_ = 0U;
    bool has_prev_kinematics_ = false;
    math::Vec3 prev_vel_world_{};
    math::Vec3 prev_v_local_{};
    math::Vec3 filtered_accel_local_{};
    math::Vec3 filtered_omega_local_{};
    float prev_wheel_comp_[kMaxWheels]{};
    bool has_prev_wheel_comp_ = false;
    bool cwheel_live_ = false;
    sim::KerbCrashState kerb_crash_state_{};
    sim::KerbCrashOutput last_kerb_crash_{};
    float last_offroad_factor_ = 0.0f;
    float last_wet_factor_ = 0.0f;
    const char* last_surface_label_ = nullptr;
    float last_aero_downforce_n_ = 0.0f;

    // Mode 2 (HandlingPlusAugment) instance-scoped override tracking for clean restore on exit.
    bool handling_override_active_ = false;
    std::uint64_t handling_veh_lo_ = 0ULL;
    std::uint64_t handling_veh_hi_ = 0ULL;

    // Pending tracked vehicle spawn state (F5 multi-car spawner).
    std::uint32_t pending_spawn_req_id_ = 0U;
    std::uint32_t pending_spawn_ticks_ = 0U;
    char pending_spawn_label_[64]{};
    bool was_glancing_ = false;

    // One-shot async stealth loadout state machine (triggered only via gta6_sim_oneshot.txt).
    bool loadout_active_ = false;
    std::uint32_t loadout_idx_ = 0U;
    std::uint8_t loadout_phase_ = 0U;
    std::uint32_t loadout_phase_ticks_ = 0U;
    std::uint32_t loadout_granted_count_ = 0U;
    std::uint32_t loadout_suppressed_count_ = 0U;

    // One-shot bombs & Zombix restock state machine.
    bool restock_active_ = false;
    std::uint32_t restock_step_ = 0U;
    std::uint32_t restock_wait_ticks_ = 0U;

    // One-shot silenced sniper + parachute + fighter jet state machine.
    bool sniper_jet_active_ = false;
    std::uint8_t sniper_jet_phase_ = 0U;
    std::uint32_t sniper_jet_ticks_ = 0U;

    // One-shot VCIA airport runway teleport + P-996 LAZER jet spawn state machine.
    bool airport_tp_active_ = false;
    std::uint8_t airport_tp_phase_ = 0U;
    std::uint32_t airport_tp_ticks_ = 0U;
    float airport_tp_ground_z_ = 9.5f;

    struct ToastBannerState {
        char text[96]{};
    };
    static_assert(std::is_trivially_copyable_v<ToastBannerState>,
                  "ToastBannerState must be trivially copyable for overlay handoff");

    // Lock-free tick -> overlay render thread handoff (strict single-writer Seqlocks).
    math::Seqlock<HudDrawList> hud_seqlock_{};
    math::Seqlock<DrivingHudState> driving_hud_seqlock_{};
    math::Seqlock<ModMenuState> mod_menu_seqlock_{};
    math::Seqlock<CarSpawnerMenuState> car_spawner_seqlock_{};
    math::Seqlock<ToastBannerState> toast_seqlock_{};
    math::Seqlock<InputChartState> trace_seqlock_{};
    InputChartState trace_local_{};
    std::atomic<bool> hud_has_data_{false};
    std::atomic<bool> driving_hud_has_data_{false};
    std::atomic<bool> hud_show_driving_{false};
    std::atomic<bool> mod_menu_open_{false};
    std::atomic<bool> car_spawner_open_{false};
    std::atomic<bool> toast_visible_{false};
    std::uint64_t disarmed_veh_lo_ = 0ULL;
    bool left_blinker_on_ = false;
    bool right_blinker_on_ = false;
};

} // namespace gta6sim::adapter::vise
