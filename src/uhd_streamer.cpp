// uhd_streamer.cpp — real UHD 4.8 X440 streaming (compiled in when USE_UHD)
// plus a hardware-free simulator used for development, CI and demos.
#include "uhd_streamer.h"
#include "protocol_parser.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <iostream>
#include <random>

#ifdef USE_UHD
#include <uhd/usrp/multi_usrp.hpp>
#include <uhd/utils/thread_priority.hpp>
#endif

namespace {
// Build one simulated telemetry burst: GFSK-modulated bytes carrying a
// MAVLink v1 HEARTBEAT/GPS/ATTITUDE style payload wrapped in SiK framing.
std::vector<uint8_t> make_sim_payload(int variant) {
    // Craft a MAVLink v1 packet manually with correct CRC_EXTRA values.
    auto build_mav = [](uint8_t msg_id, const std::vector<uint8_t>& pl,
                        uint8_t extra) {
        std::vector<uint8_t> out;
        out.push_back(0xFE);
        out.push_back(static_cast<uint8_t>(pl.size()));
        out.push_back(0x17); // seq
        out.push_back(0x01); // sysid
        out.push_back(0x01); // compid
        out.push_back(msg_id);
        out.insert(out.end(), pl.begin(), pl.end());
        uint16_t crc = 0xFFFF;
        auto acc = [&](uint8_t d) {
            uint8_t t = d ^ (uint8_t)(crc & 0xff);
            t ^= (t << 4);
            crc = (crc >> 8) ^ ((uint16_t)t << 8) ^ t ^ ((uint16_t)(t << 3));
        };
        for (size_t i = 1; i < out.size(); ++i) acc(out[i]);
        acc(extra);
        out.push_back(uint8_t(crc & 0xFF));
        out.push_back(uint8_t(crc >> 8));
        return out;
    };

    std::vector<uint8_t> mav;
    switch (variant % 3) {
        case 0: { // HEARTBEAT (id 1, crc_extra 50)
            std::vector<uint8_t> pl(9, 0);
            float custom = 1.0f; std::memcpy(pl.data(), &custom, 4);
            pl[4] = 2;  // MAV_TYPE_QUADROTOR
            pl[5] = 3;  // AUTOPILOT_ARDUPILOTMEGA
            pl[6] = 0x81; // base mode
            pl[7] = 4;  // STATE_ACTIVE
            mav = build_mav(1, pl, 50);
            break; }
        case 1: { // GPS_RAW_INT (id 24, crc_extra 137)
            std::vector<uint8_t> pl(30, 0);
            uint32_t t = 123456789; std::memcpy(pl.data(), &t, 4);
            int32_t lat = int32_t(47.397742 * 1e7); std::memcpy(pl.data() + 4, &lat, 4);
            int32_t lon = int32_t(8.545594 * 1e7);  std::memcpy(pl.data() + 8, &lon, 4);
            int32_t alt = 48920;                     std::memcpy(pl.data() + 12, &alt, 4);
            pl[16] = 3; // fix 3D
            mav = build_mav(24, pl, 137);
            break; }
        default: { // ATTITUDE (id 30, crc_extra 21)
            std::vector<uint8_t> pl(28, 0);
            uint32_t t = 98765432; std::memcpy(pl.data(), &t, 4);
            float roll = 0.05f, pitch = -0.02f, yaw = 1.57f;
            std::memcpy(pl.data() + 4,  &roll, 4);
            std::memcpy(pl.data() + 8,  &pitch, 4);
            std::memcpy(pl.data() + 12, &yaw, 4);
            mav = build_mav(30, pl, 21);
            break; }
    }

    // Wrap in simplified SiK frame: "SIK" type len payload crc16
    std::vector<uint8_t> frame = {0x53, 0x49, 0x4B, 0x00};
    frame.push_back(static_cast<uint8_t>(mav.size()));
    frame.insert(frame.end(), mav.begin(), mav.end());
    uint16_t c = crc16_ccitt(mav.data(), mav.size());
    frame.push_back(uint8_t(c & 0xFF));
    frame.push_back(uint8_t(c >> 8));
    return frame;
}

// GFSK modulator for the simulator: maps bytes to IQ using a Gaussian-shaped
// frequency pulse approximation (rectangular here; discriminator still works).
void gfsk_modulate(const std::vector<uint8_t>& bytes, double samp_per_sym,
                   double deviation_rad_per_sample,
                   std::mt19937& rng, std::vector<std::complex<float>>& out) {
    std::uniform_int_distribution<int> bitdist(0, 1);
    double phase = 0.0;
    for (uint8_t byte : bytes) {
        for (int b = 7; b >= 0; --b) {
            const int bit = (byte >> b) & 1;
            const double f = bit ? deviation_rad_per_sample : -deviation_rad_per_sample;
            for (int s = 0; s < static_cast<int>(std::lround(samp_per_sym)); ++s) {
                phase += f;
                out.emplace_back(static_cast<float>(std::cos(phase)),
                                 static_cast<float>(std::sin(phase)));
            }
        }
    }
    (void)bitdist; (void)rng;
}
} // namespace

UhdStreamer::UhdStreamer(const StreamConfig& cfg) : cfg_(cfg) {
    rings_.reserve(cfg_.num_channels);
    latest_.resize(cfg_.num_channels);
    for (size_t ch = 0; ch < cfg_.num_channels; ++ch)
        rings_.emplace_back(std::make_unique<SpscRing>(cfg_.ring_frames, cfg_.frame_samples));
}

UhdStreamer::~UhdStreamer() { stop(); }

bool UhdStreamer::start() {
    if (running_) return true;

#ifdef USE_UHD
    if (init_uhd()) {
        uhd_active_ = true;
    } else {
        uhd_active_ = false;
    }
#else
    uhd_active_ = false;
#endif

    running_ = true;
#ifdef USE_UHD
    if (uhd_active_) {
        thread_ = std::thread(&UhdStreamer::stream_loop, this);
        return true;
    }
#endif
    thread_ = std::thread(&UhdStreamer::sim_loop, this);
    return true;
}

void UhdStreamer::stop() {
    if (!running_.exchange(false)) return;
    if (thread_.joinable()) thread_.join();
}

size_t UhdStreamer::peek(size_t ch, std::vector<std::complex<float>>& out_buf) {
    if (ch >= cfg_.num_channels) return 0;
    std::lock_guard<std::mutex> lk(latest_mutex_);
    out_buf = latest_[ch];
    return out_buf.size();
}

StreamStatus UhdStreamer::status() const {
    StreamStatus s;
    s.packets_rx = packets_rx_.load();
    s.overflow_events = overflows_.load();
    s.ticks_last = ticks_last_.load();
    s.using_uhd = uhd_active_;
    std::lock_guard<std::mutex> lk(err_mutex_);
    s.last_error = last_error_;
    return s;
}

// ---------------------------------------------------------------------------
// Simulator: 8 channels of AWGN; channels 0..3 additionally receive periodic
// GFSK bursts carrying SiK+MAVLink frames at different symbol rates.
// The burst IQ is generated in full up-front and delivered across many
// frames, so long packets are never truncated.
// ---------------------------------------------------------------------------
void UhdStreamer::sim_loop() {
    std::mt19937 rng(0xC0FFEE ^ static_cast<uint32_t>(cfg_.num_channels));
    std::normal_distribution<float> noise(0.0f, 0.05f);

    struct ChSim {
        std::vector<std::complex<float>> pending; // samples awaiting delivery
        size_t cursor = 0;                        // read position into pending
        int variant = 0;
        double samp_per_sym = 8.0;
        uint64_t until_next = 0;                  // frames until next burst
    };
    std::vector<ChSim> sims(cfg_.num_channels);
    for (size_t ch = 0; ch < cfg_.num_channels; ++ch) {
        sims[ch].variant = static_cast<int>(ch);
        sims[ch].samp_per_sym = (ch % 2 == 0) ? 8.0 : 5.0; // 625k / 1 MSym/s @5MS/s
        sims[ch].until_next = 5 + (ch * 7) % 20;
    }

    auto t_start = std::chrono::steady_clock::now();
    uint64_t frames_sent = 0;

    while (running_) {
        for (size_t ch = 0; ch < cfg_.num_channels; ++ch) {
            ChSim& s = sims[ch];

            const bool burst_active = s.cursor < s.pending.size();

            if (!burst_active) {
                s.pending.clear();
                s.cursor = 0;
                // Schedule a new burst on the first four channels.
                if (ch < 4 && s.until_next == 0) {
                    std::vector<uint8_t> payload = make_sim_payload(s.variant);
                    gfsk_modulate(payload, s.samp_per_sym, 2.0 * M_PI * 0.15, rng,
                                  s.pending);
                    s.cursor = 0;
                    s.until_next = 15 + (s.variant * 13) % 30;
                    s.variant++;
                } else if (ch < 4) {
                    --s.until_next;
                }
            }

            std::vector<std::complex<float>> frame(cfg_.frame_samples);
            size_t taken = 0;
            if (burst_active) {
                // Prepend idle lead-in samples so the burst does not start at
                // sample zero (helps the energy detector mark an edge).
                const size_t lead = std::min<size_t>(cfg_.frame_samples / 8, 256);
                for (; taken < lead; ++taken)
                    frame[taken] = std::complex<float>(noise(rng), noise(rng));
                for (; taken < cfg_.frame_samples && s.cursor < s.pending.size(); ++taken)
                    frame[taken] = s.pending[s.cursor++];
                // If burst continues, remaining tail of frame stays as burst?
                // No — fill remainder with noise; next frame resumes the burst.
                for (; taken < cfg_.frame_samples; ++taken)
                    frame[taken] = std::complex<float>(noise(rng), noise(rng));
            } else {
                for (; taken < cfg_.frame_samples; ++taken)
                    frame[taken] = std::complex<float>(noise(rng), noise(rng));
            }

            if (!rings_[ch]->try_push(frame.data(), frame.size())) {
                rings_[ch]->record_overflow();
                overflows_.fetch_add(1);
            }

            {
                std::lock_guard<std::mutex> lk(latest_mutex_);
                latest_[ch] = frame;
            }
        }

        ++frames_sent;
        packets_rx_.store(frames_sent * cfg_.num_channels);
        ticks_last_.store(std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now() - t_start).count());

        // Pace roughly like real RF (cap CPU burn in tests).
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
}

#ifdef USE_UHD
// ---------------------------------------------------------------------------
// Real UHD path (X440, 8 RX channels, fc32 host / sc16 wire). Built only when
// libuhd is available (CMake option ENABLE_UHD).
// ---------------------------------------------------------------------------
#include <uhd/types/ranges.hpp>

struct UhdImpl {
    uhd::usrp::multi_usrp::sptr usrp;
    uhd::rx_streamer::sptr rx;
};
static UhdImpl g_uhd;

bool UhdStreamer::init_uhd() {
    try {
        g_uhd.usrp = uhd::usrp::multi_usrp::make(cfg_.device_args);
        for (size_t ch = 0; ch < cfg_.num_channels; ++ch) {
            g_uhd.usrp->set_rx_rate(cfg_.sample_rate, ch);
            g_uhd.usrp->set_rx_freq(uhd::tune_request_t(cfg_.center_freq_hz), ch);
            g_uhd.usrp->set_rx_gain(cfg_.gain_db, ch);
        }
        uhd::stream_args_t sa("fc32", "sc16");
        std::vector<size_t> chans(cfg_.num_channels);
        for (size_t i = 0; i < chans.size(); ++i) chans[i] = i;
        sa.channels = chans;
        // For max throughput enable DPDK in uhd.conf / device args and hugepages.
        g_uhd.rx = g_uhd.usrp->get_rx_stream(sa);
        return true;
    } catch (const std::exception& e) {
        std::lock_guard<std::mutex> lk(err_mutex_);
        last_error_ = std::string("UHD init failed, falling back to simulator: ") + e.what();
        return false;
    }
}

void UhdStreamer::stream_loop() {
    uhd::set_thread_priority_safe();
    const size_t nchan = g_uhd.rx->get_num_channels();
    const size_t sps = g_uhd.rx->get_max_num_samps();
    std::vector<std::vector<std::complex<float>>> buffs(
        nchan, std::vector<std::complex<float>>(std::max(sps, cfg_.frame_samples)));
    std::vector<void*> ptrs;
    for (auto& b : buffs) ptrs.push_back(b.data());

    uhd::stream_cmd_t cmd(uhd::stream_cmd_t::STREAM_MODE_START_CONTINUOUS);
    cmd.stream_now = true;
    g_uhd.rx->issue_stream_cmd(cmd);

    uhd::rx_metadata_t md;
    uint64_t pkts = 0;
    while (running_) {
        size_t n = g_uhd.rx->recv(ptrs, cfg_.frame_samples, md, 1.0);
        if (md.error_code == uhd::rx_metadata_t::ERROR_CODE_TIMEOUT) continue;
        if (md.error_code == uhd::rx_metadata_t::ERROR_CODE_OVERFLOW) {
            overflows_.fetch_add(1);
            continue;
        }
        if (md.error_code != uhd::rx_metadata_t::ERROR_CODE_NONE) {
            std::lock_guard<std::mutex> lk(err_mutex_);
            last_error_ = md.strerror();
            continue;
        }
        for (size_t ch = 0; ch < nchan; ++ch) {
            if (!rings_[ch]->try_push(buffs[ch].data(), n))
                rings_[ch]->record_overflow(), overflows_.fetch_add(1);
            std::lock_guard<std::mutex> lk(latest_mutex_);
            latest_[ch].assign(buffs[ch].begin(), buffs[ch].begin() + n);
        }
        ticks_last_.store(static_cast<int64_t>(md.time.to_ticks(1e-9)));
        ++pkts;
        packets_rx_.store(pkts * nchan);
    }

    uhd::stream_cmd_t stop(uhd::stream_cmd_t::STREAM_MODE_STOP_CONTINUOUS);
    g_uhd.rx->issue_stream_cmd(stop);
}
#endif // USE_UHD
