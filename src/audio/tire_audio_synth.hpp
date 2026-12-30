#pragma once

#include <atomic>
#include <cstdint>
#include <filesystem>
#include <thread>
#include <vector>

#include "math/seqlock.hpp"

namespace gta6sim::audio {

struct TireAudioInput {
    bool active = false;
    float master_volume = 0.55f; // [0, 1] tire-scrub volume
    float engine_volume = 0.45f; // [0, 1] Porsche 911 GT3 RS flat-6 engine audio layer
    float speed_mps = 0.0f;
    float front_util = 0.0f;     // [0, 1.5+] front tire friction utilization (understeer cue)
    float rear_util = 0.0f;      // [0, 1.5+] rear tire friction utilization (oversteer cue)
    float front_slip_rad = 0.0f; // |front peak slip angle| (rad)
    float rear_slip_rad = 0.0f;  // |rear peak slip angle| (rad)
    float offroad = 0.0f;          // [0, 1] off-road gravel/grass factor
    float impact_thump = 0.0f;     // [0, 1] brief crash chassis boom
    float engine_rpm = 1050.0f;    // live engine RPM
    float redline_rpm = 9000.0f;   // car redline RPM
    float throttle = 0.0f;         // [0, 1] accelerator pedal demand
    bool ignition_cut = false;     // upshift bark / cut
    bool auto_blip = false;        // downshift throttle blip
    float wet_factor = 0.0f;       // [0, 1] wet spray / hydroplane hiss
    float kerb_thump = 0.0f;       // [0, 1] distinct curb-rumble & bump thud
    float front_slip_ratio = 0.0f; // ABS / front lockup scrub cue
    float rear_slip_ratio = 0.0f;  // rear wheelspin / power-oversteer cue
};

static_assert(std::is_trivially_copyable_v<TireAudioInput>,
              "TireAudioInput must be trivially copyable for lock-free audio handoff");

/**
 * Lightweight zero-dependency Windows real-time procedural audio synthesizer (44.1 kHz stereo):
 *  1. Distinct multi-layer sim-racing tire & surface cues:
 *     - Warm broadband asphalt rubber load (organic non-periodic micro-modulation)
 *     - In-cockpit progressive front understeer / lockup scrub:
 *         * Low-mid rubber groan & contact-patch body (~195-440 Hz stereo resonant carcass)
 *         * Damped mid-band tread scrub texture (~540-990 Hz pink-weighted noise)
 *         * Cabin acoustic low-pass roll-off (~1.15-1.40 kHz) + organic stochastic tread-flex
 *     - Rear oversteer / wheelspin rich resonant tire howl (~520-880 Hz + subtle 2nd harmonic)
 *     - Off-road gravel/dirt crunch, wet water-spray hiss, distinct kerb thump (~85-130 Hz)
 *       and deep crash impact chassis boom (~55-95 Hz).
 *  2. Physically modeled / multi-RPM WAV-bank Porsche 911 GT3 RS engine audio layer
 *     (completely zero-CPU bypassed when engine_volume == 0.0f).
 */
class TireAudioSynth {
public:
    TireAudioSynth() noexcept = default;
    ~TireAudioSynth();

    TireAudioSynth(const TireAudioSynth&) = delete;
    TireAudioSynth& operator=(const TireAudioSynth&) = delete;

    bool initialize() noexcept;
    bool initialize(const std::filesystem::path& audio_bank_dir) noexcept;
    void shutdown() noexcept;
    void update(const TireAudioInput& in) noexcept;

    [[nodiscard]] bool is_running() const noexcept {
        return running_.load(std::memory_order_acquire);
    }

    [[nodiscard]] bool has_wav_bank() const noexcept {
        return wav_bank_loaded_.load(std::memory_order_acquire);
    }

private:
    struct WavLoop {
        std::vector<float> samples{};
        std::uint32_t sample_rate = 44100U;
    };

    void load_wav_bank(const std::filesystem::path& audio_bank_dir) noexcept;
    void audio_thread_loop() noexcept;

    math::Seqlock<TireAudioInput> input_seqlock_{};
    std::vector<WavLoop> engine_loops_{};
    std::atomic<bool> wav_bank_loaded_{false};
    std::atomic<bool> running_{false};
    std::thread thread_{};
};

} // namespace gta6sim::audio
