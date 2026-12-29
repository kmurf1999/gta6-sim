#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <atomic>
#include <cmath>
#include <cstdint>
#include <limits>
#include <thread>

#include "math/butterworth_lpf.hpp"
#include "math/seqlock.hpp"
#include "math/vec3.hpp"

using Catch::Approx;
using namespace gta6sim::math;

namespace {

struct MultiWordPayload {
    std::uint64_t seq = 0;
    std::uint64_t check_a = 0;
    std::uint64_t check_b = 0;
    std::array<std::uint64_t, 8> data{};
    std::uint64_t tail_tag = 0;
};

static_assert(sizeof(MultiWordPayload) > 64, "Stress payload must span multiple 64-bit words");

} // namespace

TEST_CASE("Vec3 operations and normalization", "[math][vec3]") {
    const Vec3 a{1.0f, 2.0f, 3.0f};
    const Vec3 b{4.0f, -5.0f, 6.0f};

    const Vec3 sum = a + b;
    REQUIRE(sum.x == Approx(5.0f));
    REQUIRE(sum.y == Approx(-3.0f));
    REQUIRE(sum.z == Approx(9.0f));

    REQUIRE(Vec3::dot(a, b) == Approx(12.0f));

    const Vec3 i{1.0f, 0.0f, 0.0f};
    const Vec3 j{0.0f, 1.0f, 0.0f};
    const Vec3 k = Vec3::cross(i, j);
    REQUIRE(k.x == Approx(0.0f));
    REQUIRE(k.y == Approx(0.0f));
    REQUIRE(k.z == Approx(1.0f));

    const Vec3 v{3.0f, 4.0f, 0.0f};
    REQUIRE(v.length() == Approx(5.0f));
    const Vec3 vn = v.normalized();
    REQUIRE(vn.x == Approx(0.6f));
    REQUIRE(vn.y == Approx(0.8f));
    REQUIRE(vn.z == Approx(0.0f));

    const Vec3 zero{};
    const Vec3 zn = zero.normalized();
    REQUIRE(zn.length_sq() == Approx(0.0f));
}

TEST_CASE("Quat rotation, Mat3 consistency, and orthonormal basis", "[math][quat]") {
    const Quat q_yaw = Quat::from_axis_angle({0.0f, 0.0f, 1.0f}, kPi * 0.5f);
    const Vec3 rotated = q_yaw.rotate({1.0f, 0.0f, 0.0f});
    REQUIRE(rotated.x == Approx(0.0f).margin(1e-5f));
    REQUIRE(rotated.y == Approx(1.0f).margin(1e-5f));
    REQUIRE(rotated.z == Approx(0.0f).margin(1e-5f));

    const Quat q = (Quat::from_axis_angle({0.0f, 0.0f, 1.0f}, 0.7f) *
                    Quat::from_axis_angle({1.0f, 0.2f, -0.3f}, -0.45f))
                       .normalized();

    const Mat3 m = Mat3::from_quat(q);
    const Vec3 sample{1.5f, -2.25f, 0.75f};
    const Vec3 r_quat = q.rotate(sample);
    const Vec3 r_mat = m.mul(sample);
    REQUIRE(r_quat.x == Approx(r_mat.x).margin(1e-5f));
    REQUIRE(r_quat.y == Approx(r_mat.y).margin(1e-5f));
    REQUIRE(r_quat.z == Approx(r_mat.z).margin(1e-5f));

    Vec3 right, fwd, up;
    q.basis(right, fwd, up);
    REQUIRE(right.length() == Approx(1.0f).margin(1e-5f));
    REQUIRE(fwd.length() == Approx(1.0f).margin(1e-5f));
    REQUIRE(up.length() == Approx(1.0f).margin(1e-5f));
    REQUIRE(Vec3::dot(right, fwd) == Approx(0.0f).margin(1e-5f));
    REQUIRE(Vec3::dot(fwd, up) == Approx(0.0f).margin(1e-5f));
    REQUIRE(Vec3::dot(up, right) == Approx(0.0f).margin(1e-5f));

    const Vec3 right_cross_fwd = Vec3::cross(right, fwd);
    REQUIRE(right_cross_fwd.x == Approx(up.x).margin(1e-5f));
    REQUIRE(right_cross_fwd.y == Approx(up.y).margin(1e-5f));
    REQUIRE(right_cross_fwd.z == Approx(up.z).margin(1e-5f));
}

TEST_CASE("Seqlock single-thread and concurrent torn-read stress test", "[math][seqlock]") {
    auto make_payload = [](std::uint64_t s) {
        MultiWordPayload p{};
        p.seq = s;
        p.check_a = s * 1315423911ULL + 7ULL;
        p.check_b = s ^ 0xA5A55A5A12345678ULL;
        for (std::size_t i = 0; i < p.data.size(); ++i) {
            p.data[i] = s + static_cast<std::uint64_t>(i) * 17ULL;
        }
        p.tail_tag = ~s;
        return p;
    };

    Seqlock<MultiWordPayload> lock;

    lock.write(make_payload(42));

    MultiWordPayload out{};
    REQUIRE(lock.try_read(out));
    REQUIRE(out.seq == 42ULL);
    REQUIRE(out.tail_tag == ~42ULL);

    std::atomic<bool> reader_started{false};
    std::atomic<bool> stop{false};
    std::atomic<std::uint64_t> reader_reads{0};
    std::atomic<std::uint64_t> torn_count{0};

    std::thread writer([&]() {
        while (!reader_started.load(std::memory_order_acquire)) {
            std::this_thread::yield();
        }
        std::uint64_t s = 43;
        for (; s <= 150042ULL; ++s) {
            lock.write(make_payload(s));
        }
        while (reader_reads.load(std::memory_order_relaxed) < 64ULL) {
            lock.write(make_payload(s));
            ++s;
            std::this_thread::yield();
        }
        stop.store(true, std::memory_order_release);
    });

    std::thread reader([&]() {
        MultiWordPayload snap{};
        std::uint64_t prev_seq = 0;
        reader_started.store(true, std::memory_order_release);
        while (!stop.load(std::memory_order_acquire)) {
            if (lock.try_read(snap)) {
                reader_reads.fetch_add(1, std::memory_order_relaxed);
                bool ok = (snap.seq >= prev_seq) &&
                          (snap.check_a == snap.seq * 1315423911ULL + 7ULL) &&
                          (snap.check_b == (snap.seq ^ 0xA5A55A5A12345678ULL)) &&
                          (snap.tail_tag == ~snap.seq);
                for (std::size_t i = 0; i < snap.data.size() && ok; ++i) {
                    if (snap.data[i] != snap.seq + static_cast<std::uint64_t>(i) * 17ULL) {
                        ok = false;
                    }
                }
                if (!ok) {
                    torn_count.fetch_add(1, std::memory_order_relaxed);
                }
                prev_seq = snap.seq;
            }
        }
        lock.read(snap);
        if (snap.tail_tag != ~snap.seq) {
            torn_count.fetch_add(1, std::memory_order_relaxed);
        }
    });

    writer.join();
    reader.join();

    REQUIRE(torn_count.load() == 0);
    REQUIRE(reader_reads.load() >= 64ULL);
}

TEST_CASE("ButterworthLPF frequency response and invalid input safety", "[math][lpf]") {
    constexpr float kFs = 480.0f;
    constexpr float kFc = 50.0f;

    ButterworthLPF lpf;
    REQUIRE_FALSE(lpf.configure(0.0f, kFs));
    REQUIRE_FALSE(lpf.configure(-10.0f, kFs));
    REQUIRE_FALSE(lpf.configure(kFc, 0.0f));
    REQUIRE_FALSE(lpf.configure(0.45f * kFs, kFs));
    REQUIRE_FALSE(lpf.configure(std::numeric_limits<float>::quiet_NaN(), kFs));
    REQUIRE_FALSE(lpf.is_configured());
    REQUIRE(lpf.process(1.25f) == Approx(1.25f));

    REQUIRE(lpf.configure(kFc, kFs));
    REQUIRE(lpf.is_configured());
    REQUIRE(lpf.cutoff_hz() == Approx(kFc));
    REQUIRE(lpf.sample_rate_hz() == Approx(kFs));

    // DC gain ~ 1.0
    lpf.reset(0.0f);
    float dc_out = 0.0f;
    for (int i = 0; i < 480; ++i) {
        dc_out = lpf.process(1.0f);
    }
    REQUIRE(dc_out == Approx(1.0f).margin(1e-4f));

    // Steady-state gain at f = fc is 1/sqrt(2) (~0.7071)
    auto measure_steady_peak = [&](float freq_hz) {
        lpf.reset(0.0f);
        float max_amp = 0.0f;
        const int total_samples = 960; // 2 seconds
        for (int n = 0; n < total_samples; ++n) {
            const float x = std::sin(2.0f * kPi * freq_hz * static_cast<float>(n) / kFs);
            const float y = lpf.process(x);
            if (n >= total_samples / 2) {
                max_amp = std::max(max_amp, std::fabs(y));
            }
        }
        return max_amp;
    };

    const float gain_at_fc = measure_steady_peak(kFc);
    REQUIRE(gain_at_fc == Approx(0.70710678f).margin(0.01f));

    // Attenuation at 3 * fc (150 Hz): theoretical 2nd-order Butterworth ~ 0.11 (<-18 dB)
    const float gain_at_3fc = measure_steady_peak(3.0f * kFc);
    REQUIRE(gain_at_3fc < 0.14f);
    REQUIRE(gain_at_3fc > 0.05f);

    // Reject subsequent invalid reconfigure without corrupting valid filter
    REQUIRE_FALSE(lpf.configure(300.0f, kFs));
    REQUIRE(lpf.cutoff_hz() == Approx(kFc));
    REQUIRE(std::isfinite(lpf.process(std::numeric_limits<float>::quiet_NaN())));
}
