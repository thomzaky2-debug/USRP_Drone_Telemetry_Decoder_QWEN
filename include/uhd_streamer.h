// uhd_streamer.h — UHD multi-channel RX streaming engine with a built-in
// signal simulator fallback so the whole pipeline can be developed and tested
// without hardware. When compiled with -DUSE_UHD, real X440 streaming is used;
// otherwise the simulator generates 8 channels of noise + GFSK bursts carrying
// MAVLink telemetry.
#pragma once

#include "spsc_ring.hpp"

#include <atomic>
#include <complex>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

struct StreamConfig {
    std::string device_args = "type=x440,addr=192.168.40.2";
    double center_freq_hz   = 2.440e9;   // common drone telemetry band
    double sample_rate      = 5e6;       // per channel
    double gain_db          = 30.0;
    size_t num_channels     = 8;
    size_t frame_samples    = 4096;      // ring frame size per channel
    size_t ring_frames      = 512;       // >= 2 MSamples buffered per channel
};

// Latest-timestamp / status info surfaced to the GUI.
struct StreamStatus {
    uint64_t packets_rx      = 0;
    uint64_t overflow_events = 0;
    double   rate_meas_msps  = 0.0;
    int64_t  ticks_last      = 0;
    bool     using_uhd       = false;
    std::string last_error;
};

class UhdStreamer {
public:
    explicit UhdStreamer(const StreamConfig& cfg);
    ~UhdStreamer();

    bool start();            // false if UHD unavailable and sim also failed
    void stop();

    // Per-channel ring access for DSP threads.
    SpscRing* ring(size_t ch) { return ch < rings_.size() ? rings_[ch].get() : nullptr; }
    size_t num_channels() const { return rings_.size(); }

    // Snapshot view of the most recent frame on a channel (for spectrum plot).
    // Copies into out_buf; returns number of valid samples.
    size_t peek(size_t ch, std::vector<std::complex<float>>& out_buf);

    StreamStatus status() const;

    bool is_simulator() const { return !uhd_active_; }

private:
    bool init_uhd();         // returns false when no hardware/UHD available
    void stream_loop();      // real UHD recv loop (compiled only with USE_UHD)
    void sim_loop();         // simulated RF environment

    StreamConfig cfg_;
    std::vector<std::unique_ptr<SpscRing>> rings_;
    mutable std::mutex latest_mutex_;
    std::vector<std::vector<std::complex<float>>> latest_; // per-ch copy for GUI
    std::atomic<bool> running_{false};
    std::atomic<bool> uhd_active_{false};
    std::thread thread_;

    std::atomic<uint64_t> packets_rx_{0};
    std::atomic<uint64_t> overflows_{0};
    std::atomic<int64_t>  ticks_last_{0};
    mutable std::mutex err_mutex_;
    std::string last_error_;
};
