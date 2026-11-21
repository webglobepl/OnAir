// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// HF waveform identifier test signal for the engine's synthetic source (synth_family1.h): a serial-tone waveform of the shape the identifier calls
// "STANAG 4285" (2400 baud 8-PSK on a 1800 Hz carrier, 35 % root raised cosine, a frame of 256 symbols whose first 80 are a fixed known sequence), as the
// upper-sideband audio the receiver recovers, 14336 symbols (a whole number of frames) played as a loop. Only the shape is made: nothing is decoded by the mode.
#include "dect2/engine/synth_family1.h"
#include "dect2/engine/synth_buf.h"
#include "dect2/milhf/milhf_engine.h"
#include <cmath>
#include <complex>
#include <random>

namespace dect2 {

std::unique_ptr<ModeSynth> makeMilhfSynth(const SynthConfig& s, double sampleRate) {
    if (sampleRate < 48000 - 1) return nullptr;
    const double kPi = 3.14159265358979323846, fs = 48000, baud = 2400, fc = 1800, beta = 0.35;
    const int M = 8, frame = 256, nKnown = 80, span = 8;
    const double sps = fs / baud;
    const size_t nSym = (size_t)frame * 56;
    std::mt19937 g(1000), gk(12345);
    std::vector<int> known((size_t)nKnown);
    for (auto& k : known) k = (int)(gk() % (unsigned)M);
    std::vector<std::complex<double>> sym(nSym);
    for (size_t i = 0; i < nSym; i++) {
        const int pos = (int)(i % (size_t)frame);
        const int v = pos < nKnown ? known[(size_t)pos] : (int)(g() % (unsigned)M);
        sym[i] = std::polar(1.0, 2 * kPi * v / M + kPi / M);
    }
    const int L = (int)(span * sps) | 1;
    std::vector<double> h((size_t)L);
    for (int i = 0; i < L; i++) {
        const double t = (i - L / 2) / sps;
        double v;
        if (std::fabs(t) < 1e-9) v = 1.0 - beta + 4 * beta / kPi;
        else if (std::fabs(std::fabs(4 * beta * t) - 1) < 1e-6) v = beta / std::sqrt(2.0) * ((1 + 2 / kPi) * std::sin(kPi / (4 * beta)) + (1 - 2 / kPi) * std::cos(kPi / (4 * beta)));
        else v = (std::sin(kPi * t * (1 - beta)) + 4 * beta * t * std::cos(kPi * t * (1 + beta))) / (kPi * t * (1 - std::pow(4 * beta * t, 2)));
        h[(size_t)i] = v;
    }
    const size_t n = (size_t)((double)nSym * sps);
    std::vector<cf32> x(n);
    for (size_t i = 0; i < n; i++) {
        std::complex<double> acc(0, 0);
        const long c = (long)std::floor((double)i / sps);
        for (long k = c - 5; k <= c + 5; k++) {
            if (k < 0 || k >= (long)nSym) continue;
            const long idx = (long)i - (long)std::lround((double)k * sps) + (long)h.size() / 2;
            if (idx >= 0 && idx < (long)h.size()) acc += sym[(size_t)k] * h[(size_t)idx];
        }
        const std::complex<double> v = acc * std::polar(1.0, 2 * kPi * fc * (double)i / fs);   // the analytic signal of the real audio: the upper sideband
        x[i] = cf32((float)v.real(), (float)v.imag());
    }
    auto synth = std::make_unique<BufferLoopSynth>(sampleRate, std::move(x), fs, -milhfTuning().tuneOffsetHz + s.cfoHz, s.snrDb, 0x4D494C48ULL);
    if (!synth->ok()) return nullptr;
    return synth;
}

} // namespace dect2
