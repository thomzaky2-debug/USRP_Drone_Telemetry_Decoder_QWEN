// channel_pipeline.cpp — per-channel DSP worker implementation.
#include "channel_pipeline.h"

#include <cmath>

// ---------------------------------------------------------------------------
// TelemetryQueue
// ---------------------------------------------------------------------------
void TelemetryQueue::push(TelemetryRecord rec) {
    std::lock_guard<std::mutex> lk(m_);
    q_.push_back(std::move(rec));
    cv_.notify_one();
}

bool TelemetryQueue::pop(TelemetryRecord& out, int timeout_ms) {
    std::unique_lock<std::mutex> lk(m_);
    if (timeout_ms < 0) {
        cv_.wait(lk, [this] { return !q_.empty(); });
    } else {
        if (!cv_.wait_for(lk, std::chrono::milliseconds(timeout_ms),
                          [this] { return !q_.empty(); }))
            return false;
    }
    out = std::move(q_.front());
    q_.pop_front();
    return true;
}

size_t TelemetryQueue::size() {
    std::lock_guard<std::mutex> lk(m_);
    return q_.size();
}

// ---------------------------------------------------------------------------
// ChannelPipeline
// ---------------------------------------------------------------------------
ChannelPipeline::ChannelPipeline(size_t channel,
                                 SpscRing* ring,
                                 double sample_rate,
                                 double center_freq,
                                 double symbol_rate,
                                 double deviation_hz,
                                 TelemetryQueue* out)
    : channel_(channel),
      ring_(ring),
      sample_rate_(sample_rate),
      center_freq_(center_freq),
      out_(out),
      demod_(sample_rate, symbol_rate, deviation_hz) {}

ChannelPipeline::~ChannelPipeline() { stop(); }

void ChannelPipeline::start() {
    if (running_) return;
    running_ = true;
    thread_ = std::thread(&ChannelPipeline::run, this);
}

void ChannelPipeline::stop() {
    if (!running_.exchange(false)) return;
    if (thread_.joinable()) thread_.join();
}

void ChannelPipeline::run() {
    // Burst state lives in members so it survives across frames; a burst ends
    // when two consecutive frames show no energy above the noise floor.
    int quiet_frames = 0;

    while (running_) {
        size_t n = 0;
        const std::complex<float>* frame = ring_->try_pop(n);
        if (!frame) {
            // Small sleep to avoid spinning when starved; real UHD path is
            // paced by recv().
            std::this_thread::sleep_for(std::chrono::microseconds(200));
            continue;
        }
        frames_.fetch_add(1);

        // DC block into a local working buffer (ring memory is read-only here).
        static thread_local std::vector<std::complex<float>> work;
        work.resize(n);
        for (size_t i = 0; i < n; ++i) work[i] = dc_.filter(frame[i]);

        auto bursts = detect_bursts(work.data(), n, /*window=*/64, /*threshold_db=*/8.0);

        if (!bursts.empty()) {
            bursts_.fetch_add(bursts.size());
            quiet_frames = 0;
            for (const auto& b : bursts) {
                if (!in_burst_) {
                    in_burst_ = true;
                    bit_accum_.clear();
                    parsed_bytes_ = 0;
                    demod_.reset();
                    burst_start_idx_ = total_frames_ + b.start;
                }
                handle_burst(work.data() + b.start, b.length, burst_start_idx_);
            }
        } else if (in_burst_) {
            if (++quiet_frames >= 2) flush_burst();
        }

        total_frames_ += n;
    }
    flush_burst();
}

void ChannelPipeline::flush_burst() {
    in_burst_ = false;
    bit_accum_.clear();
    parsed_bytes_ = 0;
}

void ChannelPipeline::handle_burst(const std::complex<float>* iq, size_t n,
                                   uint64_t base_idx) {
    // Unpacked bits appended across burst blocks.
    std::vector<uint8_t> bits = demod_.demod_bits(iq, n);
    bit_accum_.insert(bit_accum_.end(), bits.begin(), bits.end());

    // Pack accumulated bits into bytes (MSB first).
    const size_t nbytes = bit_accum_.size() / 8;
    std::vector<uint8_t> bytes(nbytes, 0);
    for (size_t i = 0; i < nbytes * 8; ++i)
        if (bit_accum_[i]) bytes[i / 8] |= static_cast<uint8_t>(0x80 >> (i % 8));

    // Parse over the whole byte stream, but only emit records for frames that
    // end beyond what we have already parsed (dedup across burst blocks).
    auto emit_mav = [&](const MavlinkMessage& m, const char* via) {
        TelemetryRecord rec;
        rec.channel = channel_;
        rec.freq_hz = center_freq_;
        rec.sample_index = base_idx;
        rec.protocol = std::string("MAVLink v") + std::to_string(m.version) + via;
        rec.summary = m.summary();
        rec.raw = m.payload;
        out_->push(std::move(rec));
    };

    bool found_sik = false;
    size_t max_frame_end = parsed_bytes_;
    auto sik = sik_extract(bytes.data(), bytes.size());
    for (auto& f : sik) {
        found_sik = true;
        // Frame occupies: sync(3)+type(1)+len(1)+payload+crc(2). We dedup by
        // approximate end offset = parsed prefix + payload size.
        const size_t frame_end = parsed_bytes_ + f.payload.size() + 7;
        if (frame_end <= parsed_bytes_) continue;
        auto mav = mavlink_extract(f.payload.data(), f.payload.size());
        for (auto& m : mav) emit_mav(m, " via SiK");
        max_frame_end = std::max(max_frame_end, frame_end);
    }
    if (!found_sik) {
        auto mav = mavlink_extract(bytes.data(), bytes.size());
        // Without explicit framing we cannot dedup perfectly; only scan the
        // newly appended region of the byte stream.
        if (bytes.size() > parsed_bytes_) {
            for (auto& m : mavlink_extract(bytes.data() + parsed_bytes_,
                                           bytes.size() - parsed_bytes_))
                emit_mav(m, "");
        }
    }
    parsed_bytes_ = max_frame_end < bytes.size() ? max_frame_end : bytes.size();
}
