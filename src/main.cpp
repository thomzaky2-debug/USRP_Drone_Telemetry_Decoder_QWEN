// main.cpp — application entry point.
//
// Modes:
//   ./drone_decoder                 -> Qt GUI (if built with ENABLE_GUI)
//   ./drone_decoder --headless N    -> run pipeline N seconds, print telemetry
//   ./drone_decoder --selftest      -> unit tests for parser/demod/ring
#ifdef HAVE_QT
#include <QApplication>
#include "mainwindow.h"
#endif

#include "channel_pipeline.h"
#include "protocol_parser.h"
#include "spsc_ring.hpp"
#include "uhd_streamer.h"

#include <chrono>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <memory>
#include <thread>
#include <vector>

namespace {

std::unique_ptr<UhdStreamer> make_streamer() {
    StreamConfig cfg;
    cfg.center_freq_hz = 2.440e9;
    cfg.sample_rate    = 5e6;
    cfg.gain_db        = 30.0;
    cfg.num_channels   = 8;
    cfg.frame_samples  = 4096;
    cfg.ring_frames    = 512;
    return std::make_unique<UhdStreamer>(cfg);
}

std::vector<std::unique_ptr<ChannelPipeline>> make_pipelines(
    UhdStreamer* s, TelemetryQueue* q) {
    std::vector<std::unique_ptr<ChannelPipeline>> v;
    for (size_t ch = 0; ch < s->num_channels(); ++ch) {
        // Even channels simulate 625 kSym/s, odd 1 MSym/s, deviation ~150 kHz.
        const double sym = (ch % 2 == 0) ? 625e3 : 1e6;
        v.emplace_back(std::make_unique<ChannelPipeline>(
            ch, s->ring(ch), 5e6, 2.440e9, sym, 150e3, q));
    }
    return v;
}

int run_headless(double seconds) {
    auto streamer = make_streamer();
    TelemetryQueue queue;
    auto pipelines = make_pipelines(streamer.get(), &queue);

    streamer->start();
    for (auto& p : pipelines) p->start();

    std::cout << "[headless] running pipeline for " << seconds << "s...\n";
    const auto t0 = std::chrono::steady_clock::now();
    int count = 0;
    while (std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count()
           < seconds) {
        TelemetryRecord rec;
        if (queue.pop(rec, 250)) {
            std::printf("[ch%zu %.3f MHz] %s | %s\n", rec.channel,
                        rec.freq_hz / 1e6, rec.protocol.c_str(),
                        rec.summary.c_str());
            ++count;
        }
    }

    for (auto& p : pipelines) p->stop();
    streamer->stop();

    auto st = streamer->status();
    std::printf("[headless] done: %d telemetry records, pkts=%llu overflows=%llu (%s)\n",
                count,
                static_cast<unsigned long long>(st.packets_rx),
                static_cast<unsigned long long>(st.overflow_events),
                st.using_uhd ? "UHD" : "SIMULATOR");
    return count > 0 ? 0 : 1;
}

// ---------------------------------------------------------------------------
// Self test: MAVLink CRC round-trip, SiK framing, GFSK demod of a synthetic
// modulated burst through the full byte path, and SPSC ring behavior.
// ---------------------------------------------------------------------------
int run_selftest() {
    int failures = 0;
    auto check = [&](bool cond, const char* what) {
        std::printf("[%s] %s\n", cond ? "PASS" : "FAIL", what);
        if (!cond) ++failures;
    };

    // 1. crc16_ccitt known vector: "123456789" -> 0x31C3 (XMODEM).
    {
        const char* s = "123456789";
        check(crc16_ccitt(reinterpret_cast<const uint8_t*>(s), 9) == 0x31C3,
              "crc16 XMODEM known vector");
    }

    // 2. Build a MAVLink v1 HEARTBEAT, wrap in SiK frame, extract both ways.
    std::vector<uint8_t> mav;
    {
        mav.push_back(0xFE);
        std::vector<uint8_t> pl(9, 0);
        float custom = 1.0f; std::memcpy(pl.data(), &custom, 4);
        pl[4] = 2; pl[5] = 3; pl[6] = 0x81; pl[7] = 4;
        mav.push_back(static_cast<uint8_t>(pl.size()));
        mav.push_back(0x17); mav.push_back(0x01); mav.push_back(0x01);
        mav.push_back(0x01); // msg id HEARTBEAT
        mav.insert(mav.end(), pl.begin(), pl.end());
        uint16_t crc = 0xFFFF;
        auto acc = [&](uint8_t d) {
            uint8_t t = d ^ (uint8_t)(crc & 0xff);
            t ^= (t << 4);
            crc = (crc >> 8) ^ ((uint16_t)t << 8) ^ t ^ ((uint16_t)(t << 3));
        };
        for (size_t i = 1; i < mav.size(); ++i) acc(mav[i]);
        acc(50); // HEARTBEAT crc_extra
        mav.push_back(uint8_t(crc & 0xFF));
        mav.push_back(uint8_t(crc >> 8));

        auto msgs = mavlink_extract(mav.data(), mav.size());
        bool ok = msgs.size() == 1 && msgs[0].valid && msgs[0].msg_id == 1 &&
                  msgs[0].name == "HEARTBEAT";
        check(ok, "MAVLink v1 HEARTBEAT parse + CRC");
    }

    // 3. SiK wrapper round trip.
    {
        std::vector<uint8_t> frame = {0x53, 0x49, 0x4B, 0x00};
        frame.push_back(static_cast<uint8_t>(mav.size()));
        frame.insert(frame.end(), mav.begin(), mav.end());
        uint16_t c = crc16_ccitt(mav.data(), mav.size());
        frame.push_back(uint8_t(c & 0xFF));
        frame.push_back(uint8_t(c >> 8));
        auto sik = sik_extract(frame.data(), frame.size());
        bool ok = sik.size() == 1 && sik[0].payload == mav;
        check(ok, "SiK frame parse + CRC-16");
    }

    // 4. PN9 whitening is an involution when applied twice with same seed.
    {
        std::vector<uint8_t> d = {1, 2, 3, 4, 5, 6, 7, 8};
        auto orig = d;
        pn9_dewhitened(d.data(), d.size());
        check(d != orig, "PN9 changes data");
        pn9_dewhitened(d.data(), d.size(), 0x01FF);
        check(d == orig, "PN9 self-inverse");
    }

    // 5. GFSK demod round trip: modulate the SiK frame bytes, demodulate.
    {
        std::vector<uint8_t> bytes;
        std::vector<uint8_t> frame = {0x53, 0x49, 0x4B, 0x00};
        frame.push_back(static_cast<uint8_t>(mav.size()));
        frame.insert(frame.end(), mav.begin(), mav.end());
        uint16_t c = crc16_ccitt(mav.data(), mav.size());
        frame.push_back(uint8_t(c & 0xFF));
        frame.push_back(uint8_t(c >> 8));
        bytes = frame;

        const double spp = 8.0, dev = 2.0 * M_PI * 0.15;
        std::vector<std::complex<float>> iq;
        double phase = 0;
        for (uint8_t b : bytes)
            for (int bit = 7; bit >= 0; --bit) {
                double f = ((b >> bit) & 1) ? dev : -dev;
                for (int s = 0; s < (int)spp; ++s) {
                    phase += f;
                    iq.emplace_back(std::cos(phase), std::sin(phase));
                }
            }
        GfskDemod demod(5e6, 5e6 / spp, dev);
        auto out = demod.demod(iq.data(), iq.size());
        // First bits may be lost by the differentiator at sample 0; compare
        // from byte 1 onward.
        bool ok = out.size() + 1 >= bytes.size();
        for (size_t i = 1; ok && i < bytes.size() && i < out.size(); ++i)
            if (out[i] != bytes[i]) ok = false;
        check(ok, "GFSK mod->demod byte round-trip");

        // And the demodulated stream must still yield the MAVLink packet.
        auto msgs = mavlink_extract(out.data(), out.size());
        check(!msgs.empty(), "MAVLink recovered after GFSK demod");
    }

    // 6. SPSC ring FIFO order + overflow accounting.
    {
        SpscRing ring(4, 8);
        std::complex<float> in[8];
        bool all_pushed = true;
        for (int f = 0; f < 4 && all_pushed; ++f) {
            for (int i = 0; i < 8; ++i) in[i] = {float(f * 10 + i), 0.f};
            all_pushed = ring.try_push(in, 8);
        }
        check(all_pushed, "ring accepts 4 frames");

        {
            for (int i = 0; i < 8; ++i) in[i] = {99.f, 0.f};
            check(!ring.try_push(in, 8), "ring rejects when full");
        }

        bool fifo_ok = true;
        for (int f = 0; f < 4; ++f) {
            size_t n = 0;
            const std::complex<float>* p = ring.try_pop(n);
            if (!p || n != 8 || p[0].real() != float(f * 10)) { fifo_ok = false; break; }
        }
        check(fifo_ok, "ring FIFO order");
        {
            size_t n = 0;
            check(ring.try_pop(n) == nullptr, "ring empty after drain");
        }
    }

    std::printf("selftest: %d failure(s)\n", failures);
    return failures == 0 ? 0 : 1;
}

} // namespace

int main(int argc, char** argv) {
    for (int i = 1; i < argc; ++i) {
        if (!std::strcmp(argv[i], "--selftest")) return run_selftest();
        if (!std::strcmp(argv[i], "--headless")) {
            double secs = (i + 1 < argc) ? std::atof(argv[i + 1]) : 5.0;
            return run_headless(secs);
        }
    }

#ifdef HAVE_QT
    QApplication app(argc, argv);
    auto streamer = make_streamer();
    static TelemetryQueue queue;
    auto pipelines = make_pipelines(streamer.get(), &queue);
    streamer->start();
    for (auto& p : pipelines) p->start();
    MainWindow w(streamer.get(), &queue, &pipelines);
    w.show();
    int rc = app.exec();
    for (auto& p : pipelines) p->stop();
    streamer->stop();
    return rc;
#else
    std::cout << "Built without Qt GUI. Use --headless <seconds> or --selftest.\n";
    return run_headless(5.0);
#endif
}
