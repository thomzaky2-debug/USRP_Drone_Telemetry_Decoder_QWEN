// gfsk_demod.cpp
#include "gfsk_demod.h"

#include <cmath>

std::vector<uint8_t> GfskDemod::demod_bits(const std::complex<float>* iq, size_t n) {
    std::vector<uint8_t> bits;
    bits.reserve(static_cast<size_t>(n / samp_per_sym_) + 1);
    const int spp = static_cast<int>(std::lround(samp_per_sym_));
    if (spp <= 0) return bits;

    for (size_t i = 1; i < n; ++i) {
        // Quadrature discriminator: instantaneous phase increment.
        const std::complex<float> prod = iq[i] * std::conj(prev_);
        prev_ = iq[i];
        acc_ += std::arg(prod);
        if (++count_ >= spp) {
            bits.push_back(acc_ > 0.0f ? 1 : 0);
            acc_ = 0.0f;
            count_ = 0;
        }
    }
    return bits;
}

std::vector<uint8_t> GfskDemod::demod(const std::complex<float>* iq, size_t n) {
    std::vector<uint8_t> bits = demod_bits(iq, n);
    std::vector<uint8_t> bytes((bits.size() + 7) / 8, 0);
    for (size_t i = 0; i < bits.size(); ++i) {
        if (bits[i]) bytes[i / 8] |= static_cast<uint8_t>(0x80 >> (i % 8));
    }
    return bytes;
}
