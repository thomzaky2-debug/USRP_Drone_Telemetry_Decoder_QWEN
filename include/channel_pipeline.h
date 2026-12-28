// channel_pipeline.h — per-channel DSP worker: consumes IQ frames from the
// SPSC ring, runs DC blocking + burst detection + GFSK demodulation, then
// feeds bytes through SiK/MAVLink parsing and posts decoded telemetry.
#pragma once

#include "gfsk_demod.h"
#include "iq_processing.h"
#include "protocol_parser.h"
#include "spsc_ring.hpp"

#include <atomic>
#include <condition_variable>
#include <deque>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

struct TelemetryRecord {
    size_t      channel = 0;
    double      freq_hz = 0.0;      // center frequency of the channel
    uint64_t    sample_index = 0;   // approx stream position at burst start
    std::string protocol;           // "MAVLink v1", "MAVLink v2", ...
    std::string summary;            // human readable fields
    std::vector<uint8_t> raw;       // payload bytes for display
};

// Small mutex-protected queue between DSP threads and the decoder/GUI thread.
class TelemetryQueue {
public:
    void push(TelemetryRecord rec);
    bool pop(TelemetryRecord& out, int timeout_ms = -1);
    size_t size();

private:
    std::mutex m_;
    std::condition_variable cv_;
    std::deque<TelemetryRecord> q_;
};

class ChannelPipeline {
public:
    ChannelPipeline(size_t channel,
                    SpscRing* ring,
                    double sample_rate,
                    double center_freq,
                    double symbol_rate,
                    double deviation_hz,
                    TelemetryQueue* out);
    ~ChannelPipeline();

    void start();
    void stop();

    // Mark the end of a burst: flush any pending parser state.
    void flush_burst();

    uint64_t bursts_detected() const { return bursts_.load(); }
    uint64_t frames_consumed() const { return frames_.load(); }

private:
    void run();
    void handle_burst(const std::complex<float>* iq, size_t n, uint64_t base_idx);

    size_t channel_;
    SpscRing* ring_;
    double sample_rate_;
    double center_freq_;
    TelemetryQueue* out_;

    DcBlocker dc_;
    GfskDemod demod_;
    std::vector<uint8_t> bit_accum_;   // unpacked bits across blocks in a burst

    uint64_t total_frames_ = 0;        // sample-position bookkeeping
    std::atomic<uint64_t> bursts_{0};
    std::atomic<uint64_t> frames_{0};

    std::atomic<bool> running_{false};
    std::thread thread_;

    // Burst-spanning state (worker thread only).
    bool in_burst_ = false;
    uint64_t burst_start_idx_ = 0;
    size_t parsed_bytes_ = 0;   // bytes already emitted from bit_accum_
};
