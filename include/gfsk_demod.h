// gfsk_demod.h — quadrature-discriminator GFSK/FSK demodulator with simple
// integrate-and-dump symbol recovery. State persists across blocks so it can
// run continuously on a live stream.
#pragma once

#include <complex>
#include <cstddef>
#include <cstdint>
#include <vector>

class GfskDemod {
public:
    GfskDemod(double sample_rate, double symbol_rate, double deviation_hz)
        : samp_per_sym_(sample_rate / symbol_rate), dev_(deviation_hz) {}

    // Demodulate one block of IQ samples, returning packed bits (MSB first).
    std::vector<uint8_t> demod(const std::complex<float>* iq, size_t n);

    // Unpacked bit stream helper for tests/debugging (one byte per bit).
    std::vector<uint8_t> demod_bits(const std::complex<float>* iq, size_t n);

    void reset() { prev_ = std::complex<float>(1.0f, 0.0f); acc_ = 0.0f; count_ = 0; }

    double samples_per_symbol() const { return samp_per_sym_; }

private:
    double samp_per_sym_;
    double dev_;
    std::complex<float> prev_{1.0f, 0.0f};
    float acc_ = 0.0f;
    int   count_ = 0;
};
