// Fixed-capacity single-producer / single-consumer ring buffer.
//
// Intended for ISR <-> main-loop hand-off (e.g. UART RX ISR pushes bytes,
// the protocol task pops them). No heap, no locks. Capacity must be a power
// of two; one slot is NOT sacrificed because head/tail are free-running
// counters.
#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace fw::util {

template <typename T, std::size_t N>
class RingBuffer {
    static_assert(N > 0 && (N & (N - 1)) == 0, "capacity must be a power of two");

public:
    bool push(const T& v) {
        const std::uint32_t head = head_.load(std::memory_order_relaxed);
        const std::uint32_t tail = tail_.load(std::memory_order_acquire);
        if (head - tail >= N) return false;  // full
        buf_[head & (N - 1)] = v;
        head_.store(head + 1, std::memory_order_release);
        return true;
    }

    bool pop(T& out) {
        const std::uint32_t tail = tail_.load(std::memory_order_relaxed);
        const std::uint32_t head = head_.load(std::memory_order_acquire);
        if (head == tail) return false;  // empty
        out = buf_[tail & (N - 1)];
        tail_.store(tail + 1, std::memory_order_release);
        return true;
    }

    std::size_t size() const {
        return static_cast<std::size_t>(head_.load(std::memory_order_acquire) -
                                        tail_.load(std::memory_order_acquire));
    }
    bool empty() const { return size() == 0; }
    bool full() const { return size() >= N; }
    static constexpr std::size_t capacity() { return N; }

    // Consumer-side only.
    void clear() { tail_.store(head_.load(std::memory_order_acquire), std::memory_order_release); }

private:
    std::array<T, N> buf_{};
    std::atomic<std::uint32_t> head_{0};
    std::atomic<std::uint32_t> tail_{0};
};

}  // namespace fw::util
