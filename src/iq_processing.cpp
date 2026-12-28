// iq_processing.cpp
#include "iq_processing.h"

#include <algorithm>
#include <cmath>
#include <numeric>

void remove_dc(std::complex<float>* iq, size_t n) {
    if (n == 0) return;
    double sr = 0.0, si = 0.0;
    for (size_t i = 0; i < n; ++i) { sr += iq[i].real(); si += iq[i].imag(); }
    const float dr = static_cast<float>(sr / n);
    const float di = static_cast<float>(si / n);
    for (size_t i = 0; i < n; ++i) iq[i] -= std::complex<float>(dr, di);
}

double estimate_noise_floor_db(const std::complex<float>* iq, size_t n, int window) {
    if (n == 0 || window <= 0) return -120.0;
    // Smoothed power samples, then median as robust noise-floor estimate.
    std::vector<double> powers;
    powers.reserve(n / window + 1);
    double acc = 0.0;
    int cnt = 0;
    for (size_t i = 0; i < n; ++i) {
        acc += double(iq[i].real()) * iq[i].real() + double(iq[i].imag()) * iq[i].imag();
        if (++cnt >= window) {
            powers.push_back(acc / cnt);
            acc = 0.0;
            cnt = 0;
        }
    }
    if (powers.empty()) return -120.0;
    std::sort(powers.begin(), powers.end());
    double med = powers[powers.size() / 2];
    return 10.0 * std::log10(med + 1e-12);
}

std::vector<BurstInfo> detect_bursts(const std::complex<float>* iq, size_t n,
                                     int window, double threshold_db) {
    std::vector<BurstInfo> out;
    if (n < static_cast<size_t>(window) || window <= 0) return out;

    const double floor_db = estimate_noise_floor_db(iq, n, window);
    // Convert relative threshold into an absolute power threshold against the
    // per-window mean power.
    const double thresh_lin = std::pow(10.0, (floor_db + threshold_db) / 10.0) / window;

    bool in_burst = false;
    BurstInfo cur{};
    double run = 0.0;
    for (size_t i = 0; i < n; ++i) {
        const double p = double(iq[i].real()) * iq[i].real() +
                         double(iq[i].imag()) * iq[i].imag();
        run += p;
        if (static_cast<int>(i % window) == window - 1) {
            const double avg = run / window;
            run = 0.0;
            if (avg > thresh_lin) {
                if (!in_burst) {
                    in_burst = true;
                    cur.start = i - window + 1;
                    cur.length = 0;
                    cur.peak_db = 10.0 * std::log10(avg * window + 1e-12) - floor_db;
                } else {
                    const double pdb = 10.0 * std::log10(avg * window + 1e-12) - floor_db;
                    cur.peak_db = std::max(cur.peak_db, pdb);
                }
                cur.length = (i + 1) - cur.start;
            } else if (in_burst) {
                // require a small holdover to avoid chopping bursts on fades
                out.push_back(cur);
                in_burst = false;
            }
        }
    }
    if (in_burst) out.push_back(cur);
    return out;
}
