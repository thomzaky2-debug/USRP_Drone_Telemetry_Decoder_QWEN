// spsc_ring.hpp — single-producer / single-consumer lock-free ring buffer
// for moving IQ sample chunks from the UHD streaming thread to per-channel
// DSP worker threads without mutexes.
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <complex>
#include <vector>

// Stores fixed-size frames of complex samples. The producer (UHD thread)
// calls try_push(); the consumer (one DSP thread per channel) calls
// try_pop(). Both sides are wait-free on a cache-line-padded head/tail pair.
class SpscRing {
public:
    explicit SpscRing(size_t capacity_frames, size_t frame_samples)
        : cap_(next_pow2(capacity_frames)),
          frame_samples_(frame_samples),
          mask_(cap_ - 1),
          buf_(cap_ * frame_samples_) {}

    // Producer side. Returns false if the consumer is too slow (overflow).
    bool try_push(const std::complex<float>* src, size_t n) {
        const size_t head = head_.load(std::memory_order_relaxed);
        const size_t tail = tail_.load(std::memory_order_acquire);
        if (head - tail >= cap_) return false; // full -> caller counts overflow
        const size_t cnt = n < frame_samples_ ? n : frame_samples_;
        std::complex<float>* dst = &buf_[(head & mask_) * frame_samples_];
        for (size_t i = 0; i < cnt; ++i) dst[i] = src[i];
        if (cnt < frame_samples_) {
            // zero-pad remainder so consumers always see a constant-size frame
            for (size_t i = cnt; i < frame_samples_; ++i)
                dst[i] = std::complex<float>(0.0f, 0.0f);
        }
        head_.store(head + 1, std::memory_order_release);
        return true;
    }

    // Consumer side. Returns pointer to the frame and sets n to frame size,
    // or nullptr when empty.
    const std::complex<float>* try_pop(size_t& n) {
        const size_t tail = tail_.load(std::memory_order_relaxed);
        const size_t head = head_.load(std::memory_order_acquire);
        if (tail == head) return nullptr; // empty
        n = frame_samples_;
        popped_.fetch_add(1, std::memory_order_relaxed);
        tail_.store(tail + 1, std::memory_order_release);
        return &buf_[(tail & mask_) * frame_samples_];
    }

    uint64_t overflow_count() const { return overflow_.load(std::memory_order_relaxed); }
    void record_overflow() { overflow_.fetch_add(1, std::memory_order_relaxed); }
    uint64_t pop_count() const { return popped_.load(std::memory_order_relaxed); }
    size_t frame_samples() const { return frame_samples_; }

private:
    static size_t next_pow2(size_t v) {
        size_t p = 1;
        while (p < v) p <<= 1;
        return p;
    }

    // Pad atomics onto separate cache lines to avoid false sharing.
    alignas(64) std::atomic<size_t> head_{0};
    alignas(64) std::atomic<size_t> tail_{0};
    alignas(64) std::atomic<uint64_t> overflow_{0};
    alignas(64) std::atomic<uint64_t> popped_{0};

    const size_t cap_;
    const size_t frame_samples_;
    const size_t mask_;
    std::vector<std::complex<float>> buf_;
};
