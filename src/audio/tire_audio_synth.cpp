#include "audio/tire_audio_synth.hpp"

#ifndef _WIN32
#error "tire_audio_synth.cpp is Windows-only."
#endif

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <mmsystem.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>

#include "math/vec3.hpp"

namespace gta6sim::audio {

namespace {

constexpr std::uint32_t kSampleRate = 44100U;
constexpr float kSampleRateF = 44100.0f;
constexpr float kTwoPi = 2.0f * math::kPi;
constexpr std::uint32_t kChannels = 2U;
constexpr std::uint32_t kBufferFrames = 512U; // ~11.6 ms per buffer
constexpr std::uint32_t kNumBuffers = 4U;

struct XorShift32 {
    std::uint32_t state = 0xA341316CU;

    [[nodiscard]] inline float next_white() noexcept {
        std::uint32_t x = state;
        x ^= x << 13U;
        x ^= x >> 17U;
        x ^= x << 5U;
        state = x;
        return static_cast<float>(static_cast<std::int32_t>(x)) * (1.0f / 2147483648.0f);
    }

    [[nodiscard]] inline float next_01() noexcept {
        return 0.5f * (next_white() + 1.0f);
    }
};

// Paul Kellet 3-stage pink noise filter (warm rubber/asphalt spectrum).
struct PinkNoise {
    float b0 = 0.0f;
    float b1 = 0.0f;
    float b2 = 0.0f;

    [[nodiscard]] inline float process(float white) noexcept {
        b0 = 0.99765f * b0 + white * 0.0990460f;
        b1 = 0.96300f * b1 + white * 0.2965164f;
        b2 = 0.57000f * b2 + white * 1.0526913f;
        return (b0 + b1 + b2 + white * 0.1848f) * 0.22f;
    }
};

// 2-pole low-pass smoothed stochastic modulator (organic non-periodic tread-flex motion).
struct OrganicMod {
    float s1 = 0.0f;
    float s2 = 0.0f;

    [[nodiscard]] inline float process(float white, float coeff_a, float norm_gain) noexcept {
        s1 += coeff_a * (white - s1);
        s2 += coeff_a * (s1 - s2);
        return math::clamp(s2 * norm_gain, -1.0f, 1.0f);
    }
};

// Chamberlin State-Variable Filter (clean real-time lowpass, bandpass & highpass).
struct SvFilter {
    float low = 0.0f;
    float band = 0.0f;

    inline void process_all(float input,
                            float freq_hz,
                            float q,
                            float& out_lp,
                            float& out_bp,
                            float& out_hp) noexcept {
        const float safe_in = std::isfinite(input) ? input : 0.0f;
        const float fc = math::clamp(freq_hz, 35.0f, 8500.0f);
        const float f = std::min(2.0f * std::sin(math::kPi * fc / kSampleRateF), 0.85f);
        const float damp = 1.0f / std::max(q, 0.5f);
        low += f * band;
        const float high = safe_in - low - damp * band;
        band += f * high;
        if (!std::isfinite(low) || !std::isfinite(band)) {
            low = 0.0f;
            band = 0.0f;
            out_lp = 0.0f;
            out_bp = 0.0f;
            out_hp = 0.0f;
            return;
        }
        out_lp = low;
        out_bp = band;
        out_hp = high;
    }

    inline void process(float input, float freq_hz, float q, float& out_lp, float& out_bp) noexcept {
        float dummy_hp = 0.0f;
        process_all(input, freq_hz, q, out_lp, out_bp, dummy_hp);
    }
};

[[nodiscard]] inline float finite_or(float v, float fallback = 0.0f) noexcept {
    return std::isfinite(v) ? v : fallback;
}

[[nodiscard]] inline float smoothstep(float edge0, float edge1, float x) noexcept {
    const float t = math::clamp((x - edge0) / std::max(edge1 - edge0, 1e-4f), 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

[[nodiscard]] inline float fast_tanh(float x) noexcept {
    const float safe = std::isfinite(x) ? x : 0.0f;
    const float clamped = math::clamp(safe, -4.0f, 4.0f);
    const float x2 = clamped * clamped;
    return clamped * (27.0f + x2) / (27.0f + 9.0f * x2);
}

[[nodiscard]] inline float flush_denormal(float v, float eps = 1e-5f) noexcept {
    return (std::abs(v) < eps) ? 0.0f : v;
}

[[nodiscard]] inline std::uint16_t read_u16_le(const std::uint8_t* p) noexcept {
    return static_cast<std::uint16_t>(p[0]) | (static_cast<std::uint16_t>(p[1]) << 8U);
}

[[nodiscard]] inline std::uint32_t read_u32_le(const std::uint8_t* p) noexcept {
    return static_cast<std::uint32_t>(p[0]) |
           (static_cast<std::uint32_t>(p[1]) << 8U) |
           (static_cast<std::uint32_t>(p[2]) << 16U) |
           (static_cast<std::uint32_t>(p[3]) << 24U);
}

// Zero-dependency RIFF/WAVE PCM loader (16-bit mono/stereo -> normalized float mono loop).
bool load_wav_pcm_mono(const std::filesystem::path& path,
                       std::vector<float>& out_samples,
                       std::uint32_t& out_sr) noexcept {
    try {
        out_samples.clear();
        out_sr = kSampleRate;

        std::ifstream ifs(path, std::ios::binary | std::ios::ate);
        if (!ifs.is_open()) {
            return false;
        }
        const std::streamoff sz_off = ifs.tellg();
        if (sz_off < 44 || sz_off > 32 * 1024 * 1024) {
            return false;
        }
        const std::size_t sz = static_cast<std::size_t>(sz_off);
        std::vector<std::uint8_t> raw(sz);
        ifs.seekg(0, std::ios::beg);
        if (!ifs.read(reinterpret_cast<char*>(raw.data()), static_cast<std::streamsize>(sz))) {
            return false;
        }

        if (std::memcmp(raw.data(), "RIFF", 4) != 0 ||
            std::memcmp(raw.data() + 8, "WAVE", 4) != 0) {
            return false;
        }

        std::uint16_t audio_fmt = 0U;
        std::uint16_t num_ch = 0U;
        std::uint32_t sample_rate = 0U;
        std::uint16_t bits_per_sample = 0U;
        const std::uint8_t* data_ptr = nullptr;
        std::uint32_t data_bytes = 0U;

        std::size_t pos = 12U;
        while (pos + 8U <= sz) {
            const std::uint8_t* hdr = raw.data() + pos;
            const std::uint32_t chunk_sz = read_u32_le(hdr + 4U);
            pos += 8U;
            if (pos + chunk_sz > sz) {
                break;
            }
            if (std::memcmp(hdr, "fmt ", 4) == 0 && chunk_sz >= 16U) {
                audio_fmt = read_u16_le(raw.data() + pos);
                num_ch = read_u16_le(raw.data() + pos + 2U);
                sample_rate = read_u32_le(raw.data() + pos + 4U);
                bits_per_sample = read_u16_le(raw.data() + pos + 14U);
            } else if (std::memcmp(hdr, "data", 4) == 0) {
                data_ptr = raw.data() + pos;
                data_bytes = chunk_sz;
            }
            pos += chunk_sz + (chunk_sz & 1U);
        }

        if (audio_fmt != 1U || (num_ch != 1U && num_ch != 2U) || bits_per_sample != 16U ||
            sample_rate < 8000U || sample_rate > 192000U || data_ptr == nullptr ||
            data_bytes < 64U) {
            return false;
        }

        const std::size_t frame_bytes = static_cast<std::size_t>(num_ch) * 2U;
        const std::size_t frames = static_cast<std::size_t>(data_bytes) / frame_bytes;
        if (frames < 64U) {
            return false;
        }

        out_samples.resize(frames);
        constexpr float kScale = 1.0f / 32768.0f;
        for (std::size_t i = 0; i < frames; ++i) {
            const std::uint8_t* fp = data_ptr + i * frame_bytes;
            const std::int16_t s0 = static_cast<std::int16_t>(read_u16_le(fp));
            if (num_ch == 1U) {
                out_samples[i] = static_cast<float>(s0) * kScale;
            } else {
                const std::int16_t s1 = static_cast<std::int16_t>(read_u16_le(fp + 2U));
                out_samples[i] = 0.5f * (static_cast<float>(s0) + static_cast<float>(s1)) * kScale;
            }
        }
        out_sr = sample_rate;
        return true;
    } catch (...) {
        out_samples.clear();
        out_sr = kSampleRate;
        return false;
    }
}

[[nodiscard]] inline float sample_loop_linear(const std::vector<float>& buf,
                                              double phase) noexcept {
    const std::size_t n = buf.size();
    if (n == 0U) {
        return 0.0f;
    }
    const std::size_t i0 = static_cast<std::size_t>(phase) % n;
    const std::size_t i1 = (i0 + 1U < n) ? (i0 + 1U) : 0U;
    const float frac = static_cast<float>(phase - std::floor(phase));
    return buf[i0] + frac * (buf[i1] - buf[i0]);
}

} // namespace

TireAudioSynth::~TireAudioSynth() {
    shutdown();
}

void TireAudioSynth::load_wav_bank(const std::filesystem::path& audio_bank_dir) noexcept {
    try {
        engine_loops_.clear();
        wav_bank_loaded_.store(false, std::memory_order_release);
        if (audio_bank_dir.empty()) {
            return;
        }

        static constexpr const char* kLoopNames[6] = {
            "loop_0.wav",
            "loop_1_0.wav",
            "loop_2_0.wav",
            "loop_3_0.wav",
            "loop_4_0.wav",
            "loop_5_0.wav",
        };

        std::error_code ec;
        const std::filesystem::path eng_dir = audio_bank_dir / "engine";
        if (!std::filesystem::is_directory(eng_dir, ec)) {
            return;
        }

        std::vector<WavLoop> loaded;
        loaded.reserve(6U);
        for (const char* name : kLoopNames) {
            WavLoop loop{};
            if (load_wav_pcm_mono(eng_dir / name, loop.samples, loop.sample_rate)) {
                loaded.push_back(std::move(loop));
            }
        }

        if (loaded.size() >= 2U) {
            engine_loops_ = std::move(loaded);
            wav_bank_loaded_.store(true, std::memory_order_release);
        }
    } catch (...) {
        engine_loops_.clear();
        wav_bank_loaded_.store(false, std::memory_order_release);
    }
}

bool TireAudioSynth::initialize() noexcept {
    return initialize(std::filesystem::path{});
}

bool TireAudioSynth::initialize(const std::filesystem::path& audio_bank_dir) noexcept {
    if (running_.load(std::memory_order_acquire)) {
        return true;
    }
    try {
        if (thread_.joinable()) {
            thread_.join();
        }
        load_wav_bank(audio_bank_dir);
        running_.store(true, std::memory_order_release);
        thread_ = std::thread(&TireAudioSynth::audio_thread_loop, this);
        return true;
    } catch (...) {
        running_.store(false, std::memory_order_release);
        return false;
    }
}

void TireAudioSynth::shutdown() noexcept {
    running_.store(false, std::memory_order_release);
    try {
        if (thread_.joinable()) {
            thread_.join();
        }
    } catch (...) {
    }
    engine_loops_.clear();
    wav_bank_loaded_.store(false, std::memory_order_release);
}

void TireAudioSynth::update(const TireAudioInput& in) noexcept {
    input_seqlock_.write(in);
}

void TireAudioSynth::audio_thread_loop() noexcept {
    WAVEFORMATEX wfx{};
    wfx.wFormatTag = WAVE_FORMAT_PCM;
    wfx.nChannels = static_cast<WORD>(kChannels);
    wfx.nSamplesPerSec = kSampleRate;
    wfx.wBitsPerSample = 16;
    wfx.nBlockAlign = static_cast<WORD>(wfx.nChannels * (wfx.wBitsPerSample / 8));
    wfx.nAvgBytesPerSec = wfx.nSamplesPerSec * wfx.nBlockAlign;

    HANDLE evt = CreateEventW(nullptr, FALSE, FALSE, nullptr);
    if (evt == nullptr) {
        running_.store(false, std::memory_order_release);
        return;
    }

    HWAVEOUT hwo = nullptr;
    const MMRESULT open_res = waveOutOpen(&hwo,
                                          WAVE_MAPPER,
                                          &wfx,
                                          reinterpret_cast<DWORD_PTR>(evt),
                                          0,
                                          CALLBACK_EVENT);
    if (open_res != MMSYSERR_NOERROR || hwo == nullptr) {
        CloseHandle(evt);
        running_.store(false, std::memory_order_release);
        return;
    }

    std::array<std::array<std::int16_t, kBufferFrames * kChannels>, kNumBuffers> pcm_bufs{};
    std::array<WAVEHDR, kNumBuffers> headers{};
    for (std::uint32_t i = 0; i < kNumBuffers; ++i) {
        headers[i].lpData = reinterpret_cast<LPSTR>(pcm_bufs[i].data());
        headers[i].dwBufferLength = static_cast<DWORD>(pcm_bufs[i].size() * sizeof(std::int16_t));
        headers[i].dwFlags = 0;
        (void)waveOutPrepareHeader(hwo, &headers[i], sizeof(WAVEHDR));
        headers[i].dwFlags |= WHDR_DONE;
    }

    XorShift32 rng{};
    PinkNoise pink_l{};
    PinkNoise pink_r{};

    // Multi-layer tire & surface DSP filters:
    //  - rubber_broad_l/r   : warm broadband asphalt rubber load
    //  - under_body_l/r     : front understeer low-mid rubber groan & contact-patch body (~195-440 Hz)
    //  - under_scrub_l/r    : front understeer damped mid-band tread scrub texture (~540-990 Hz)
    //  - under_cabin_lp_l/r : front cabin acoustic low-pass roll-off (~1.15-1.40 kHz Butterworth)
    //  - oversteer_f1/f2    : rich resonant rear tire howl (~520-880 Hz + 2nd harmonic)
    //  - over_cabin_lp      : gentle high-cut safety LP (~2.6 kHz) above rear 2nd harmonic
    //  - offroad_lp + gravel_grain_bp : loose gravel bed + stochastic pebble crunch
    //  - wet_spray_l/r      : stereo broadband wheel-arch water spray hiss
    //  - kerb_rattle_bp     : tight suspension/curb rattle transient
    //  - crash_crunch_bp    : chassis impact crunch transient
    SvFilter rubber_broad_l{};
    SvFilter rubber_broad_r{};
    SvFilter under_body_l{};
    SvFilter under_body_r{};
    SvFilter under_scrub_l{};
    SvFilter under_scrub_r{};
    SvFilter under_cabin_lp_l{};
    SvFilter under_cabin_lp_r{};
    SvFilter oversteer_f1{};
    SvFilter oversteer_f2{};
    SvFilter over_cabin_lp{};
    SvFilter offroad_lp{};
    SvFilter gravel_grain_bp{};
    SvFilter wet_spray_l{};
    SvFilter wet_spray_r{};
    SvFilter kerb_rattle_bp{};
    SvFilter crash_crunch_bp{};

    // Organic non-periodic stochastic modulators (replaces artificial sine LFO chatter).
    OrganicMod tread_mod_rng{};
    OrganicMod front_flex_c{};
    OrganicMod front_flex_l{};
    OrganicMod front_flex_r{};
    OrganicMod rear_pan_rng{};

    // Engine warmth / chest-bass exhaust cabinet & overrun crackle filters.
    SvFilter eng_sub_lp{};
    SvFilter eng_exhaust_lp{};
    SvFilter eng_body_bp{};
    SvFilter eng_pop_bp{};

    const bool use_wav_bank = wav_bank_loaded_.load(std::memory_order_acquire) &&
                              engine_loops_.size() >= 2U;
    std::array<double, 6> loop_phases{};

    // Smooth continuous envelopes.
    float env_rubber = 0.0f;
    float env_front = 0.0f;
    float env_front_plow = 0.0f;
    float env_rear = 0.0f;
    float env_offroad = 0.0f;
    float env_wet = 0.0f;
    float env_eng = 0.0f;

    // Oscillator & modulation phases.
    float smooth_rpm = 1050.0f;
    float smooth_thr = 0.0f;
    float crank_phase = 0.0f;
    float over_howl_phase = 0.0f;
    float pop_env = 0.0f;
    float rev_cut_phase = 0.0f;

    // Gravel stochastic pebble crunch state.
    float gravel_grain_env = 0.0f;
    float gravel_grain_fc = 2100.0f;
    float gravel_grain_pan = 0.0f;

    // Edge-triggered kerb thump state (85-130 Hz damped suspension knock + rattle).
    float prev_kerb_in = 0.0f;
    float kerb_knock_env = 0.0f;
    float kerb_knock_phase = 0.0f;
    float kerb_knock_freq = 105.0f;
    float kerb_rattle_env = 0.0f;
    std::uint32_t kerb_tooth_cooldown = 0U;

    // Edge-triggered crash impact thud state (55-95 Hz deep chassis boom + crunch).
    float prev_crash_in = 0.0f;
    float crash_boom_env = 0.0f;
    float crash_boom_phase = 0.0f;
    float crash_boom_freq = 72.0f;
    float crash_crunch_env = 0.0f;
    std::uint32_t crash_cooldown = 0U;

    TireAudioInput cur{};

    constexpr float kEnvAttack = 0.0024f;
    constexpr float kEnvRelease = 0.00058f;
    constexpr float kFrontAttack = 0.00085f;  // ~27 ms liquid onset for progressive front scrub
    constexpr float kFrontRelease = 0.00042f; // ~54 ms natural release when unwinding steering
    constexpr float kExitMuteRate = 0.0075f;  // fast ~12 ms fade-out on vehicle exit (zero bleed)

    while (running_.load(std::memory_order_acquire)) {
        bool queued_any = false;
        (void)input_seqlock_.try_read(cur);

        const float safe_master_vol = finite_or(cur.master_volume, 0.0f);
        const float safe_eng_vol = finite_or(cur.engine_volume, 0.0f);
        const float safe_speed = finite_or(cur.speed_mps, 0.0f);
        const float safe_front_util = std::max(0.0f, finite_or(cur.front_util, 0.0f));
        const float safe_rear_util = std::max(0.0f, finite_or(cur.rear_util, 0.0f));
        const float safe_front_slip = std::abs(finite_or(cur.front_slip_rad, 0.0f));
        const float safe_rear_slip = std::abs(finite_or(cur.rear_slip_rad, 0.0f));
        const float safe_front_sr = std::abs(finite_or(cur.front_slip_ratio, 0.0f));
        const float safe_rear_sr = std::abs(finite_or(cur.rear_slip_ratio, 0.0f));
        const float safe_offroad = math::clamp(finite_or(cur.offroad, 0.0f), 0.0f, 1.0f);
        const float safe_wet = math::clamp(finite_or(cur.wet_factor, 0.0f), 0.0f, 1.0f);
        const float safe_kerb_in = math::clamp(finite_or(cur.kerb_thump, 0.0f), 0.0f, 1.0f);
        const float safe_crash_in = math::clamp(finite_or(cur.impact_thump, 0.0f), 0.0f, 1.0f);
        const float safe_throttle = math::clamp(finite_or(cur.throttle, 0.0f), 0.0f, 1.0f);

        const float tire_vol = cur.active ? math::clamp(safe_master_vol, 0.0f, 1.0f) : 0.0f;
        const float eng_vol = cur.active ? math::clamp(safe_eng_vol, 0.0f, 1.0f) : 0.0f;
        const float spd = cur.active ? std::max(0.0f, safe_speed) : 0.0f;
        const float spd_gate = smoothstep(2.5f, 9.5f, spd);
        const float spd_norm = math::clamp(spd / 55.0f, 0.0f, 1.0f);

        // --- Edge-triggered percussive kerb thump & crash boom (strictly moving cars only) ---
        if (cur.active && tire_vol > 0.001f && spd > 2.5f) {
            if (safe_kerb_in > 0.07f && safe_kerb_in > prev_kerb_in + 0.05f) {
                kerb_knock_env = std::max(kerb_knock_env, safe_kerb_in);
                kerb_rattle_env = std::max(kerb_rattle_env, safe_kerb_in * 0.80f);
                kerb_knock_freq = math::clamp(
                    85.0f + 45.0f * (0.45f * spd_norm + 0.55f * safe_kerb_in), 85.0f, 130.0f);
                const float tooth_hz = math::lerp(24.0f, 36.0f, spd_norm);
                kerb_tooth_cooldown = static_cast<std::uint32_t>(kSampleRateF / tooth_hz);
            }

            const bool crash_rising =
                (safe_crash_in > 0.10f) &&
                ((safe_crash_in > prev_crash_in + 0.07f && crash_cooldown == 0U) ||
                 (safe_crash_in > prev_crash_in + 0.22f));
            if (crash_rising) {
                crash_boom_env = std::max(crash_boom_env, safe_crash_in);
                crash_crunch_env = std::max(crash_crunch_env, safe_crash_in);
                // Heavier collisions boom deeper (~55 Hz), lighter taps punch around ~90 Hz.
                crash_boom_freq = math::clamp(95.0f - 40.0f * safe_crash_in, 55.0f, 95.0f);
                crash_cooldown = static_cast<std::uint32_t>(0.065f * kSampleRateF);
            }
        }
        prev_kerb_in = (cur.active && spd > 2.5f) ? safe_kerb_in : 0.0f;
        prev_crash_in = (cur.active && spd > 2.5f) ? safe_crash_in : 0.0f;

        // --- Continuous tire & surface targets ---
        const float wet_squeal_damp = 1.0f - 0.30f * safe_wet;
        const float max_util = std::max(safe_front_util, safe_rear_util);
        const float target_rubber =
            tire_vol * spd_gate * smoothstep(0.42f, 0.96f, max_util) * wet_squeal_damp;

        // Progressive front understeer & ABS/lockup cue:
        //  - Stage 1 (target_front): subtle warm contact-patch scrub starting around 0.48-0.65 util
        //  - Stage 2 (target_front_plow): heavy rubbery groan & damped tread grit into full plow (0.68-1.05+)
        const float f_util_early = smoothstep(0.48f, 0.96f, safe_front_util);
        const float f_slip_early = smoothstep(0.035f, 0.16f, safe_front_slip);
        const float f_lock = smoothstep(0.08f, 0.34f, safe_front_sr);
        const float f_scrub_raw =
            std::max(0.65f * f_util_early + 0.35f * f_slip_early, f_lock * 0.85f);
        const float target_front =
            tire_vol * spd_gate * math::clamp(f_scrub_raw, 0.0f, 1.10f) * wet_squeal_damp;

        const float f_util_plow = smoothstep(0.68f, 1.05f, safe_front_util);
        const float f_slip_plow = smoothstep(0.080f, 0.24f, safe_front_slip);
        const float f_plow_raw =
            std::max(0.55f * f_util_plow + 0.45f * f_slip_plow, f_lock * 0.95f);
        const float target_front_plow =
            tire_vol * spd_gate * math::clamp(f_plow_raw, 0.0f, 1.10f) * wet_squeal_damp;

        // Rear oversteer + rear wheelspin cue (preserved classic skid/howl character).
        const float r_slip = smoothstep(0.055f, 0.24f, safe_rear_slip);
        const float r_util = smoothstep(0.62f, 1.08f, safe_rear_util);
        const float r_spin = smoothstep(0.08f, 0.38f, safe_rear_sr);
        const float r_intensity = std::max(r_util * 0.90f, std::max(r_slip, r_spin * 0.96f));
        const float target_rear =
            tire_vol * spd_gate * math::clamp(r_intensity, 0.0f, 1.20f) *
            (1.0f - 0.20f * safe_wet);

        // Gravel/dirt crunch texture when offroad > 0.05 and speed > 3 m/s.
        const float target_offroad =
            (safe_offroad > 0.05f && spd > 3.0f)
                ? (tire_vol * smoothstep(3.0f, 10.0f, spd) * smoothstep(0.05f, 0.55f, safe_offroad))
                : 0.0f;

        // Wet water-spray broadband hiss only in real standing water while moving (> 6.5 m/s).
        const float target_wet =
            (safe_wet > 0.12f && spd > 6.5f)
                ? (tire_vol * smoothstep(6.5f, 18.0f, spd) * smoothstep(0.12f, 0.55f, safe_wet))
                : 0.0f;

        const float target_rpm =
            std::isfinite(cur.engine_rpm) ? math::clamp(cur.engine_rpm, 850.0f, 9600.0f) : 1050.0f;
        const float redline =
            std::isfinite(cur.redline_rpm) ? math::clamp(cur.redline_rpm, 5500.0f, 9600.0f) : 9000.0f;
        const float target_thr = cur.auto_blip ? 0.72f : safe_throttle;
        const float target_eng = eng_vol * (cur.active ? 1.0f : 0.0f);

        // Distinct in-cockpit frequency bands:
        //  - Base asphalt load       : ~145-285 Hz warm broadband scrub
        //  - Front understeer/lockup : ~195-440 Hz rubber groan body + ~540-990 Hz damped tread scrub
        //                              rolled off above ~1.15-1.40 kHz for cabin acoustic realism
        //  - Rear oversteer/wheelspin: ~520-880 Hz rich resonant howl + subtle 2nd harmonic
        const float rubber_fc = 145.0f + 140.0f * spd_norm;
        const float front_body_fc = math::clamp(
            195.0f + 125.0f * spd_norm + 95.0f * f_plow_raw + 25.0f * f_lock, 195.0f, 440.0f);
        const float front_body_q = 1.35f + 0.75f * f_plow_raw;
        const float front_scrub_fc = math::clamp(
            540.0f + 220.0f * spd_norm + 170.0f * f_plow_raw + 60.0f * f_lock, 540.0f, 990.0f);
        const float front_scrub_q = 1.25f + 0.35f * f_plow_raw;
        const float front_cabin_lp_fc = math::clamp(
            1150.0f + 180.0f * spd_norm + 80.0f * f_plow_raw, 1150.0f, 1410.0f);

        // Precompute stochastic modulator filter coeffs once per 512-frame buffer.
        const float tread_mod_a =
            math::clamp(kTwoPi * (10.0f + 10.0f * spd_norm) / kSampleRateF, 0.0005f, 0.04f);
        const float tread_mod_norm = 1.40f / std::sqrt(tread_mod_a);

        const float front_flex_hz = 14.0f + 10.0f * spd_norm + 6.0f * f_plow_raw;
        const float front_flex_a = math::clamp(kTwoPi * front_flex_hz / kSampleRateF, 0.0005f, 0.04f);
        const float front_flex_norm = 1.40f / std::sqrt(front_flex_a);

        constexpr float kRearPanA = kTwoPi * 9.0f / kSampleRateF;
        const float rear_pan_norm = 1.40f / std::sqrt(kRearPanA);

        const float r_peak = std::max(r_slip, r_spin);
        const float over_f1 =
            math::clamp(520.0f + 190.0f * spd_norm + 170.0f * r_peak, 520.0f, 880.0f);
        const float over_f2 = over_f1 * 2.0f;

        const float offroad_fc = 190.0f + 110.0f * spd_norm;
        const float wet_fc = 2200.0f + 2600.0f * spd_norm;
        const float pebble_prob =
            (0.0007f + 0.0032f * spd_norm) * math::clamp(safe_offroad * 1.4f, 0.0f, 1.0f);

        for (std::uint32_t b = 0; b < kNumBuffers; ++b) {
            if ((headers[b].dwFlags & WHDR_DONE) == 0) {
                continue;
            }
            auto& out = pcm_bufs[b];
            const float rel_rate = cur.active ? kEnvRelease : kExitMuteRate;
            const float front_rel_rate = cur.active ? kFrontRelease : kExitMuteRate;
            for (std::uint32_t s = 0; s < kBufferFrames; ++s) {
                env_rubber += ((target_rubber > env_rubber) ? kEnvAttack : rel_rate) *
                              (target_rubber - env_rubber);
                env_front += ((target_front > env_front) ? kFrontAttack : front_rel_rate) *
                             (target_front - env_front);
                env_front_plow +=
                    ((target_front_plow > env_front_plow) ? kFrontAttack : front_rel_rate) *
                    (target_front_plow - env_front_plow);
                env_rear += ((target_rear > env_rear) ? kEnvAttack : rel_rate) *
                            (target_rear - env_rear);
                env_offroad += ((target_offroad > env_offroad) ? kEnvAttack : rel_rate) *
                               (target_offroad - env_offroad);
                env_wet += ((target_wet > env_wet) ? kEnvAttack : rel_rate) *
                           (target_wet - env_wet);

                if (!cur.active) {
                    env_rubber = flush_denormal(env_rubber, 5e-4f);
                    env_front = flush_denormal(env_front, 5e-4f);
                    env_front_plow = flush_denormal(env_front_plow, 5e-4f);
                    env_rear = flush_denormal(env_rear, 5e-4f);
                    env_offroad = flush_denormal(env_offroad, 5e-4f);
                    env_wet = flush_denormal(env_wet, 5e-4f);
                    gravel_grain_env = flush_denormal(gravel_grain_env * 0.990f, 5e-4f);
                    kerb_knock_env = flush_denormal(kerb_knock_env * 0.990f, 5e-4f);
                    kerb_rattle_env = flush_denormal(kerb_rattle_env * 0.990f, 5e-4f);
                    crash_boom_env = flush_denormal(crash_boom_env * 0.990f, 5e-4f);
                    crash_crunch_env = flush_denormal(crash_crunch_env * 0.990f, 5e-4f);
                }

                if (target_eng <= 0.0f && env_eng <= 0.0015f) {
                    env_eng = 0.0f;
                } else {
                    env_eng += ((target_eng > env_eng) ? 0.0015f : 0.0012f) * (target_eng - env_eng);
                }

                // --- Noise sources ---
                const float w_l = rng.next_white();
                const float w_r = rng.next_white();
                const float w_mono = 0.5f * (w_l + w_r);
                const float p_l = pink_l.process(w_l);
                const float p_r = pink_r.process(w_r);
                const float p_mono = 0.5f * (p_l + p_r);

                // --- 1. Base Warm Asphalt Rubber Load (organic modulation, zero LFO flutter) ---
                float dummy_lp = 0.0f;
                float rubber_l = 0.0f;
                float rubber_r = 0.0f;
                if (env_rubber > 0.0005f) {
                    const float tread_mod =
                        1.0f + 0.08f * tread_mod_rng.process(w_mono, tread_mod_a, tread_mod_norm);
                    float rb_lp_l = 0.0f;
                    float rb_bp_l = 0.0f;
                    float rb_lp_r = 0.0f;
                    float rb_bp_r = 0.0f;
                    rubber_broad_l.process(p_l, rubber_fc, 1.05f, rb_lp_l, rb_bp_l);
                    rubber_broad_r.process(p_r, rubber_fc * 1.04f, 1.05f, rb_lp_r, rb_bp_r);
                    rubber_l = (rb_bp_l * 0.70f + rb_lp_l * 0.40f) * env_rubber * tread_mod * 0.30f;
                    rubber_r = (rb_bp_r * 0.70f + rb_lp_r * 0.40f) * env_rubber * tread_mod * 0.30f;
                }

                // --- 2. In-Cockpit Front Understeer & Progressive Tire Scrub ---
                // Warm low-mid rubber groan/body (195-440 Hz) + damped mid-band tread scrub (540-990 Hz)
                // with organic stochastic tread-flex modulation and ~1.15-1.40 kHz cabin LP roll-off.
                float front_l = 0.0f;
                float front_r = 0.0f;
                if (env_front > 0.0005f || env_front_plow > 0.0005f) {
                    // Gently cross-fed stereo pink noise (zero raw white noise) for wide front-cabin feel.
                    const float fsrc_l = 0.78f * p_l + 0.22f * p_r;
                    const float fsrc_r = 0.78f * p_r + 0.22f * p_l;

                    // Band 1: Low-mid resonant rubber groan & contact-patch body (~195-440 Hz).
                    float b_lp_l = 0.0f;
                    float b_bp_l = 0.0f;
                    float b_lp_r = 0.0f;
                    float b_bp_r = 0.0f;
                    under_body_l.process(fsrc_l, front_body_fc * 0.96f, front_body_q, b_lp_l, b_bp_l);
                    under_body_r.process(fsrc_r, front_body_fc * 1.04f, front_body_q, b_lp_r, b_bp_r);
                    const float body_l = b_bp_l * 0.72f + b_lp_l * 0.42f;
                    const float body_r = b_bp_r * 0.72f + b_lp_r * 0.42f;

                    // Band 2: Damped mid-band tread scrub texture (~540-990 Hz).
                    float sc_bp_l = 0.0f;
                    float sc_bp_r = 0.0f;
                    under_scrub_l.process(
                        fsrc_l, front_scrub_fc * 0.97f, front_scrub_q, dummy_lp, sc_bp_l);
                    under_scrub_r.process(
                        fsrc_r, front_scrub_fc * 1.03f, front_scrub_q, dummy_lp, sc_bp_r);

                    // Progressive plow ratio [0, 1] shifts timbre from subtle scrub into heavy plow.
                    const float plow_ratio =
                        math::clamp(env_front_plow / std::max(env_front, 0.04f), 0.0f, 1.0f);

                    // Organic stochastic tread-flex micro-modulation (non-periodic, zero buzz).
                    const float fm_c = front_flex_c.process(w_mono, front_flex_a, front_flex_norm);
                    const float fm_l = front_flex_l.process(w_l, front_flex_a, front_flex_norm);
                    const float fm_r = front_flex_r.process(w_r, front_flex_a, front_flex_norm);
                    const float flex_depth = 0.08f + 0.14f * plow_ratio + 0.07f * f_lock;
                    const float flex_l =
                        math::clamp(1.0f + flex_depth * (0.65f * fm_c + 0.35f * fm_l), 0.72f, 1.28f);
                    const float flex_r =
                        math::clamp(1.0f + flex_depth * (0.65f * fm_c + 0.35f * fm_r), 0.72f, 1.28f);

                    const float body_gain = 0.62f + 0.48f * plow_ratio;
                    const float scrub_gain = 0.34f + 0.32f * plow_ratio;
                    const float sat_l =
                        fast_tanh((body_l * body_gain + sc_bp_l * scrub_gain) * flex_l * 1.15f);
                    const float sat_r =
                        fast_tanh((body_r * body_gain + sc_bp_r * scrub_gain) * flex_r * 1.15f);

                    // Post-saturation 2-pole Butterworth cabin acoustic LP (~1.15-1.40 kHz).
                    float cab_lp_l = 0.0f;
                    float cab_lp_r = 0.0f;
                    float cab_bp_dummy = 0.0f;
                    under_cabin_lp_l.process(sat_l, front_cabin_lp_fc, 0.707f, cab_lp_l, cab_bp_dummy);
                    under_cabin_lp_r.process(sat_r, front_cabin_lp_fc, 0.707f, cab_lp_r, cab_bp_dummy);

                    // Smooth 4-wheel slide blend keeps front + rear cohesive without muddiness.
                    const float four_wheel_trim = 1.0f / (1.0f + 0.18f * env_front * env_rear);
                    const float front_env_gain =
                        std::max(env_front, env_front_plow) * 0.44f * four_wheel_trim;
                    front_l = cab_lp_l * front_env_gain;
                    front_r = cab_lp_r * front_env_gain;
                }

                // --- 3. Rear Oversteer & Wheelspin Howl (520-880 Hz + subtle 2nd harmonic) ---
                float rear_l = 0.0f;
                float rear_r = 0.0f;
                if (env_rear > 0.0005f) {
                    const float howl_inst_hz = over_f1 * (1.0f + 0.015f * p_mono);
                    over_howl_phase += howl_inst_hz * (kTwoPi / kSampleRateF);
                    if (over_howl_phase > kTwoPi) {
                        over_howl_phase -= kTwoPi;
                    }
                    const float howl_tone =
                        0.11f * std::sin(over_howl_phase) +
                        0.045f * std::sin(2.0f * over_howl_phase + 0.4f);

                    float o_bp1 = 0.0f;
                    float o_bp2 = 0.0f;
                    oversteer_f1.process(p_mono, over_f1, 4.0f, dummy_lp, o_bp1);
                    oversteer_f2.process(p_mono, over_f2, 3.4f, dummy_lp, o_bp2);
                    const float rear_sat =
                        fast_tanh((o_bp1 * 0.78f + o_bp2 * 0.24f + howl_tone) * 1.35f);
                    // Gentle 2.6 kHz safety LP shaves upper saturation fizz without dulling the howl.
                    float rear_lp = 0.0f;
                    float rear_bp_dummy = 0.0f;
                    over_cabin_lp.process(rear_sat, 2600.0f, 0.707f, rear_lp, rear_bp_dummy);

                    const float four_wheel_trim = 1.0f / (1.0f + 0.14f * env_front * env_rear);
                    const float rear_core = rear_lp * env_rear * 0.34f * four_wheel_trim;
                    const float rear_pan =
                        0.07f * rear_pan_rng.process(w_l - w_r, kRearPanA, rear_pan_norm);
                    rear_l = rear_core * (1.0f + rear_pan);
                    rear_r = rear_core * (1.0f - rear_pan);
                }

                // --- 4. Gravel / Dirt Crunch Texture ---
                float off_l = 0.0f;
                float off_r = 0.0f;
                if (env_offroad > 0.0005f || gravel_grain_env > 0.0005f) {
                    float off_lp = 0.0f;
                    float off_bp = 0.0f;
                    offroad_lp.process(p_mono, offroad_fc, 0.95f, off_lp, off_bp);
                    const float bed = (off_lp * 0.75f + off_bp * 0.35f) * env_offroad * 0.34f;

                    if (env_offroad > 0.005f && rng.next_01() < pebble_prob) {
                        gravel_grain_env =
                            std::max(gravel_grain_env, (0.45f + 0.55f * rng.next_01()) * env_offroad);
                        gravel_grain_fc = 1450.0f + 1950.0f * rng.next_01();
                        gravel_grain_pan = rng.next_white() * 0.45f;
                    }
                    gravel_grain_env = flush_denormal(gravel_grain_env * 0.9920f);
                    float grain_bp = 0.0f;
                    gravel_grain_bp.process(w_mono * gravel_grain_env,
                                            gravel_grain_fc,
                                            2.5f,
                                            dummy_lp,
                                            grain_bp);
                    const float grain = grain_bp * 0.55f;
                    off_l = bed + grain * (1.0f - gravel_grain_pan);
                    off_r = bed + grain * (1.0f + gravel_grain_pan);
                }

                // --- 5. Wet Water-Spray Broadband Hiss ---
                float wet_l = 0.0f;
                float wet_r = 0.0f;
                if (env_wet > 0.0005f) {
                    float wl_lp = 0.0f;
                    float wl_bp = 0.0f;
                    float wl_hp = 0.0f;
                    float wr_lp = 0.0f;
                    float wr_bp = 0.0f;
                    float wr_hp = 0.0f;
                    wet_spray_l.process_all(
                        0.65f * w_l + 0.35f * p_l, wet_fc, 0.75f, wl_lp, wl_bp, wl_hp);
                    wet_spray_r.process_all(
                        0.65f * w_r + 0.35f * p_r, wet_fc * 1.04f, 0.75f, wr_lp, wr_bp, wr_hp);
                    const float wet_gain = env_wet * (0.28f + 0.12f * spd_norm);
                    wet_l = (0.62f * wl_bp + 0.38f * wl_hp) * wet_gain;
                    wet_r = (0.62f * wr_bp + 0.38f * wr_hp) * wet_gain;
                }

                // --- 6. Distinct Kerb Thump (85-130 Hz damped suspension knock + rumble rattle) ---
                if (kerb_tooth_cooldown > 0U) {
                    --kerb_tooth_cooldown;
                } else if (cur.active && tire_vol > 0.001f && safe_kerb_in > 0.22f && spd > 4.0f) {
                    // Rhythmic serrated curb-tooth knock while riding painted apex curbs.
                    kerb_knock_env = std::max(kerb_knock_env, 0.72f * safe_kerb_in);
                    kerb_rattle_env = std::max(kerb_rattle_env, 0.60f * safe_kerb_in);
                    kerb_knock_freq = math::clamp(
                        85.0f + 45.0f * (0.50f * spd_norm + 0.50f * safe_kerb_in), 85.0f, 130.0f);
                    const float tooth_hz = math::lerp(24.0f, 36.0f, spd_norm);
                    kerb_tooth_cooldown = static_cast<std::uint32_t>(kSampleRateF / tooth_hz);
                }

                float kerb_voice = 0.0f;
                if (kerb_knock_env > 0.0005f || kerb_rattle_env > 0.0005f) {
                    const float inst_kfreq = kerb_knock_freq * (0.82f + 0.18f * kerb_knock_env);
                    kerb_knock_phase += inst_kfreq * (kTwoPi / kSampleRateF);
                    if (kerb_knock_phase > kTwoPi) {
                        kerb_knock_phase -= kTwoPi;
                    }
                    float rattle_bp = 0.0f;
                    kerb_rattle_bp.process(
                        p_mono * kerb_rattle_env, 290.0f + 110.0f * spd_norm, 1.8f, dummy_lp, rattle_bp);
                    kerb_voice =
                        tire_vol *
                        (std::sin(kerb_knock_phase) * kerb_knock_env * 0.52f + rattle_bp * 0.30f);
                    kerb_knock_env = flush_denormal(kerb_knock_env * 0.9972f);
                    kerb_rattle_env = flush_denormal(kerb_rattle_env * 0.9983f);
                }

                // --- 7. Distinct Crash Impact Thud (55-95 Hz deep chassis boom + crunch) ---
                if (crash_cooldown > 0U) {
                    --crash_cooldown;
                }

                float crash_voice = 0.0f;
                if (crash_boom_env > 0.0005f || crash_crunch_env > 0.0005f) {
                    const float inst_cfreq =
                        std::max(45.0f, crash_boom_freq * (0.72f + 0.28f * crash_boom_env));
                    crash_boom_phase += inst_cfreq * (kTwoPi / kSampleRateF);
                    if (crash_boom_phase > kTwoPi) {
                        crash_boom_phase -= kTwoPi;
                    }
                    float crunch_bp = 0.0f;
                    crash_crunch_bp.process(
                        p_mono * crash_crunch_env, 360.0f, 1.35f, dummy_lp, crunch_bp);
                    crash_voice =
                        tire_vol *
                        fast_tanh(std::sin(crash_boom_phase) * crash_boom_env * 0.95f +
                                  crunch_bp * 0.44f) *
                        0.72f;
                    crash_boom_env = flush_denormal(crash_boom_env * 0.99915f);
                    crash_crunch_env = flush_denormal(crash_crunch_env * 0.9980f);
                }

                // --- 8. Engine Audio Layer (completely zero-CPU bypassed when engine_volume == 0) ---
                float eng_l = 0.0f;
                float eng_r = 0.0f;
                if (env_eng > 0.001f) {
                    smooth_rpm += 0.0014f * (target_rpm - smooth_rpm);
                    smooth_thr += 0.0020f * (target_thr - smooth_thr);

                    const float rpm_norm =
                        math::clamp((smooth_rpm - 950.0f) / (redline - 950.0f), 0.0f, 1.05f);
                    const float f_crank = smooth_rpm / 60.0f;
                    crank_phase += f_crank * (kTwoPi / kSampleRateF);
                    if (crank_phase > kTwoPi) {
                        crank_phase -= kTwoPi;
                    }

                    // Deep boxer sub-bass chest punch (1.0x + 1.5x + 3.0x crank = 50..240 Hz).
                    const float sub_pulse =
                        0.45f * std::sin(1.0f * crank_phase) +
                        0.55f * std::sin(1.5f * crank_phase + 0.3f) +
                        0.40f * std::sin(3.0f * crank_phase + 0.7f);

                    float eng_core = 0.0f;
                    if (use_wav_bank) {
                        static constexpr float kAnchorRpm[6] = {
                            1413.0f, 2384.0f, 3586.0f, 4793.0f, 6682.0f, 7113.0f};
                        const std::size_t n_loops = std::min<std::size_t>(engine_loops_.size(), 6U);
                        std::size_t lo = 0U;
                        std::size_t hi = 0U;
                        float t = 0.0f;
                        if (smooth_rpm <= kAnchorRpm[0]) {
                            lo = 0U;
                            hi = 0U;
                        } else if (smooth_rpm >= kAnchorRpm[n_loops - 1U]) {
                            lo = n_loops - 1U;
                            hi = n_loops - 1U;
                        } else {
                            for (std::size_t idx = 0U; idx + 1U < n_loops; ++idx) {
                                if (smooth_rpm >= kAnchorRpm[idx] &&
                                    smooth_rpm <= kAnchorRpm[idx + 1U]) {
                                    lo = idx;
                                    hi = idx + 1U;
                                    const float span =
                                        std::max(kAnchorRpm[hi] - kAnchorRpm[lo], 100.0f);
                                    t = math::clamp((smooth_rpm - kAnchorRpm[lo]) / span, 0.0f, 1.0f);
                                    break;
                                }
                            }
                        }

                        const float g_lo = (hi != lo) ? std::cos(t * (0.5f * math::kPi)) : 1.0f;
                        const float g_hi = (hi != lo) ? std::sin(t * (0.5f * math::kPi)) : 0.0f;

                        float wav_mix = 0.0f;
                        for (std::size_t idx = 0U; idx < n_loops; ++idx) {
                            if (idx != lo && idx != hi) {
                                continue;
                            }
                            const auto& lp = engine_loops_[idx];
                            const double sr_ratio =
                                static_cast<double>(lp.sample_rate) /
                                static_cast<double>(kSampleRate);
                            const double pitch = std::clamp(
                                static_cast<double>(smooth_rpm / kAnchorRpm[idx]), 0.62, 1.38);
                            loop_phases[idx] += pitch * sr_ratio;
                            const double len_d = static_cast<double>(lp.samples.size());
                            while (loop_phases[idx] >= len_d) {
                                loop_phases[idx] -= len_d;
                            }
                            const float smp = sample_loop_linear(lp.samples, loop_phases[idx]);
                            wav_mix += ((idx == lo) ? g_lo : g_hi) * smp;
                        }

                        eng_core = wav_mix * (0.78f + 0.52f * smooth_thr);
                    } else {
                        const float h2 = std::sin(6.0f * crank_phase + 0.8f);
                        const float h3 = std::sin(9.0f * crank_phase + 1.2f);
                        const float load = 0.30f + 0.70f * smooth_thr;
                        eng_core = sub_pulse * 0.90f +
                                   0.34f * load * h2 +
                                   0.18f * smoothstep(0.55f, 1.0f, rpm_norm) * load * h3 +
                                   p_mono * (0.12f + 0.20f * smooth_thr);
                    }

                    const float driven = fast_tanh(eng_core * (1.0f + 0.35f * smooth_thr));
                    float sub_lp = 0.0f;
                    eng_sub_lp.process(driven, 130.0f + 50.0f * rpm_norm, 0.75f, sub_lp, dummy_lp);

                    const float ex_fc = 850.0f + 2200.0f * rpm_norm + 2600.0f * smooth_thr;
                    float ex_lp = 0.0f;
                    float ex_bp = 0.0f;
                    eng_exhaust_lp.process(driven, ex_fc, 0.80f, ex_lp, ex_bp);

                    float body_bp = 0.0f;
                    eng_body_bp.process(
                        driven, 220.0f + 350.0f * rpm_norm, 1.2f, dummy_lp, body_bp);

                    pop_env *= 0.9960f;
                    if (smooth_thr < 0.06f && smooth_rpm > 3500.0f && spd > 5.0f) {
                        if (rng.next_01() < 0.00030f * (1.0f + rpm_norm)) {
                            pop_env = 0.70f + 0.30f * rng.next_01();
                        }
                    }
                    float pop_bp = 0.0f;
                    eng_pop_bp.process(
                        p_mono * pop_env, 175.0f + 130.0f * rng.next_01(), 1.8f, dummy_lp, pop_bp);

                    float cut_gate = 1.0f;
                    if (cur.ignition_cut || smooth_rpm >= redline * 0.995f) {
                        rev_cut_phase += 26.0f * (kTwoPi / kSampleRateF);
                        if (rev_cut_phase > kTwoPi) {
                            rev_cut_phase -= kTwoPi;
                        }
                        cut_gate = (std::sin(rev_cut_phase) > 0.0f) ? 1.0f : 0.20f;
                    }

                    const float eng_mix =
                        (sub_lp * 0.48f +
                         ex_lp * 0.82f +
                         body_bp * (0.20f + 0.14f * smooth_thr) +
                         pop_bp * 0.42f) *
                        cut_gate * env_eng * (0.34f + 0.24f * smooth_thr + 0.14f * rpm_norm);

                    const float bank_spread = 0.04f * std::sin(1.5f * crank_phase);
                    eng_l = eng_mix * (1.0f + bank_spread);
                    eng_r = eng_mix * (1.0f - bank_spread);
                }

                const float sum_l =
                    rubber_l + front_l + rear_l + off_l + wet_l + kerb_voice + crash_voice + eng_l;
                const float sum_r =
                    rubber_r + front_r + rear_r + off_r + wet_r + kerb_voice + crash_voice + eng_r;

                const float out_l = fast_tanh(sum_l);
                const float out_r = fast_tanh(sum_r);

                out[s * 2U] = static_cast<std::int16_t>(out_l * 32760.0f);
                out[s * 2U + 1U] = static_cast<std::int16_t>(out_r * 32760.0f);
            }

            headers[b].dwFlags &= ~static_cast<DWORD>(WHDR_DONE);
            (void)waveOutWrite(hwo, &headers[b], sizeof(WAVEHDR));
            queued_any = true;
        }

        if (!queued_any) {
            (void)WaitForSingleObject(evt, 15U);
        }
    }

    (void)waveOutReset(hwo);
    for (std::uint32_t i = 0; i < kNumBuffers; ++i) {
        (void)waveOutUnprepareHeader(hwo, &headers[i], sizeof(WAVEHDR));
    }
    (void)waveOutClose(hwo);
    CloseHandle(evt);
}

} // namespace gta6sim::audio
