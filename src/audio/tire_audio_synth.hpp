#pragma once

#include <atomic>
#include <cstdint>
#include <thread>

#include "math/seqlock.hpp"

namespace gta6sim::audio {

struct TireAudioInput {
    bool active = false;
    float master_volume = 0.55f; // [0, 1] tire-scrub volume
    float speed_mps = 0.0f;
    float front_util = 0.0f;     // [0, 1.5+] front tire friction utilization (understeer cue)
    float rear_util = 0.0f;      // [0, 1.5+] rear tire friction utilization (oversteer cue)
    float front_slip_rad = 0.0f; // |front peak slip angle| (rad)
    float rear_slip_rad = 0.0f;  // |rear peak slip angle| (rad)
    float offroad = 0.0f;          // [0, 1] off-road gravel/grass factor
    float impact_thump = 0.0f;     // [0, 1] brief crash chassis boom
    float wet_factor = 0.0f;       // [0, 1] wet spray / hydroplane hiss
    float kerb_thump = 0.0f;       // [0, 1] distinct curb-rumble & bump thud
    float front_slip_ratio = 0.0f; // ABS / front lockup scrub cue
    float rear_slip_ratio = 0.0f;  // rear wheelspin / power-oversteer cue
};

static_assert(std::is_trivially_copyable_v<TireAudioInput>,
              "TireAudioInput must be trivially copyable for lock-free audio handoff");

/**
 * Lightweight zero-dependency Windows real-time procedural tire & surface DSP synthesizer
 * (44.1 kHz stereo), complementing GTA VI's native engine audio:
 *  - Warm broadband asphalt rubber load (organic non-periodic micro-modulation)
 *  - In-cockpit progressive front understeer / lockup scrub:
 *      * Low-mid rubber groan & contact-patch body (~195-440 Hz stereo resonant carcass)
 *      * Damped mid-band tread scrub texture (~540-990 Hz pink-weighted noise)
 *      * Cabin acoustic low-pass roll-off (~1.15-1.40 kHz) + organic stochastic tread-flex
 *  - Rear oversteer / wheelspin rich resonant tire howl (~520-880 Hz + subtle 2nd harmonic)
 *  - Off-road gravel/dirt crunch, wet water-spray hiss, distinct kerb thump (~85-130 Hz),
 *    and deep crash impact chassis boom (~55-95 Hz).
 */
class TireAudioSynth {
public:
    TireAudioSynth() noexcept = default;
    ~TireAudioSynth();

    TireAudioSynth(const TireAudioSynth&) = delete;
    TireAudioSynth& operator=(const TireAudioSynth&) = delete;

    bool initialize() noexcept;
    void shutdown() noexcept;
    void update(const TireAudioInput& in) noexcept;

    [[nodiscard]] bool is_running() const noexcept {
        return running_.load(std::memory_order_acquire);
    }

private:
    void audio_thread_loop() noexcept;

    math::Seqlock<TireAudioInput> input_seqlock_{};
    std::atomic<bool> running_{false};
    std::thread thread_{};
};

} // namespace gta6sim::audio
