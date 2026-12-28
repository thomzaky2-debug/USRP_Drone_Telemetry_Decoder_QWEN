// iq_processing.h — DC blocker, energy/burst detection helpers shared by
// all demodulators.
#pragma once

#include <complex>
#include <cstddef>
#include <cstdint>
#include <vector>

// One-pass DC removal using a running mean (cheap, block-adaptive).
void remove_dc(std::complex<float>* iq, size_t n);

// Single-pole IIR DC blocker: y[n] = x[n] - x[n-1] + R*y[n-1], R ~ 0.995.
struct DcBlocker {
    float R = 0.995f;
    float x_prev_re = 0.f, x_prev_im = 0.f;
    float y_prev_re = 0.f, y_prev_im = 0.f;

    std::complex<float> filter(std::complex<float> x) {
        float yr = x.real() - x_prev_re + R * y_prev_re;
        float yi = x.imag() - x_prev_im + R * y_prev_im;
        x_prev_re = x.real(); x_prev_im = x.imag();
        y_prev_re = yr;       y_prev_im = yi;
        return {yr, yi};
    }
    void reset() { x_prev_re = x_prev_im = y_prev_re = y_prev_im = 0.f; }
};

// Result of scanning a block for bursts.
struct BurstInfo {
    size_t start;      // first sample index of burst (relative to block)
    size_t length;     // number of samples in burst
    double peak_db;    // peak power in dB relative to noise floor estimate
};

// Short-time energy detector over magnitude-squared with a moving average.
// threshold_db is expressed relative to the estimated noise floor of the
// block (e.g. +8 dB above median power).
std::vector<BurstInfo> detect_bursts(const std::complex<float>* iq, size_t n,
                                     int window, double threshold_db);

// Estimate noise floor (median of smoothed power) in dB.
double estimate_noise_floor_db(const std::complex<float>* iq, size_t n, int window);
