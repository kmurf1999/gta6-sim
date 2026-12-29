#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <thread>
#include <type_traits>

namespace gta6sim::math {

/**
 * Single-writer, multi-reader lock-free Seqlock for trivially copyable snapshots.
 * Stores payload as atomic 64-bit words so concurrent relaxed loads/stores remain
 * free of C++20 data-race UB under sanitizers.
 */
template <typename T>
class Seqlock {
    static_assert(std::is_trivially_copyable_v<T>,
                  "Seqlock<T> requires T to be trivially copyable");

public:
    static constexpr std::size_t kWordCount =
        (sizeof(T) + sizeof(std::uint64_t) - 1U) / sizeof(std::uint64_t);

    Seqlock() noexcept = default;

    explicit Seqlock(const T& initial) noexcept {
        write(initial);
    }

    Seqlock(const Seqlock&) = delete;
    Seqlock& operator=(const Seqlock&) = delete;

    /// Single-writer publish.
    void write(const T& value) noexcept {
        std::uint64_t buf[kWordCount]{};
        std::memcpy(buf, &value, sizeof(T));

        const std::uint64_t s = seq_.load(std::memory_order_relaxed);
        seq_.store(s + 1ULL, std::memory_order_relaxed);
        std::atomic_thread_fence(std::memory_order_release);

        for (std::size_t i = 0; i < kWordCount; ++i) {
            words_[i].store(buf[i], std::memory_order_relaxed);
        }

        seq_.store(s + 2ULL, std::memory_order_release);
    }

    /// Non-blocking single attempt; returns false if a write overlapped.
    [[nodiscard]] bool try_read(T& out) const noexcept {
        const std::uint64_t s1 = seq_.load(std::memory_order_acquire);
        if ((s1 & 1ULL) != 0ULL) {
            return false;
        }

        std::uint64_t buf[kWordCount]{};
        for (std::size_t i = 0; i < kWordCount; ++i) {
            buf[i] = words_[i].load(std::memory_order_relaxed);
        }

        std::atomic_thread_fence(std::memory_order_acquire);
        const std::uint64_t s2 = seq_.load(std::memory_order_relaxed);
        if (s1 != s2) {
            return false;
        }

        std::memcpy(&out, buf, sizeof(T));
        return true;
    }

    /// Spins until a consistent, untorn snapshot is observed.
    void read(T& out) const noexcept {
        std::uint32_t spins = 0;
        while (!try_read(out)) {
            ++spins;
            if ((spins & 63U) == 0U) {
                std::this_thread::yield();
            }
        }
    }

    [[nodiscard]] std::uint64_t sequence() const noexcept {
        return seq_.load(std::memory_order_acquire);
    }

private:
    alignas(64) std::atomic<std::uint64_t> seq_{0};
    alignas(64) std::array<std::atomic<std::uint64_t>, kWordCount> words_{};
};

} // namespace gta6sim::math
