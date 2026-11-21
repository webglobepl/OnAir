// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A test signal for the engine's synthetic source made from one pre-rendered period of a mode's own generator (a vector of samples), played as an endless loop.
// The period is rendered once at a modest rate (bufRate); the loop reads it at the radio's rate with 4-point Lagrange interpolation (bufRate <= rate: the signals
// are narrow, so this is exact enough), shifts it by shiftHz (the radios' tune offset and the carrier offset) and adds white noise. The noise is set from the
// signal's own measured power, so the SNR is the same whatever the generator's level is; the level is normalised to a peak of 0.6.
// Used by the synthetic signals of the trunking, PMR and navaid modes (synth_family1.h). Nothing is transmitted.
#pragma once
#include "dect2/engine/mode_synth.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <random>
#include <vector>

namespace dect2 {

class BufferLoopSynth : public ModeSynth {
public:
    BufferLoopSynth(double rate, std::vector<cf32> buf, double bufRate, double shiftHz, double snrDb, uint64_t seed)
        : rate_(rate), buf_(std::move(buf)), step_(bufRate > 0 && rate > 0 ? bufRate / rate : 1.0), w_(std::polar(1.0, 2.0 * 3.141592653589793 * shiftHz / (rate > 0 ? rate : 1.0))) {
        float pk = 0;
        double p = 0;
        size_t k = 0;
        for (const cf32& v : buf_) {
            pk = std::max(pk, std::abs(v));
            const float q = std::norm(v);
            if (q > 1e-8f) { p += q; k++; }
        }
        const float scale = pk > 0 ? 0.6f / pk : 1.f;
        for (cf32& v : buf_) v *= scale;
        const double pw = k ? p / (double)k * (double)scale * (double)scale : 0.0;
        sigma_ = snrDb < 200 && pw > 0 ? (float)(std::sqrt(pw) / std::pow(10.0, snrDb / 20.0) / std::sqrt(2.0)) : 0.f;
        std::mt19937_64 rng(seed);
        std::normal_distribution<float> g(0.f, 1.f);
        noise_.resize(1u << 16);
        for (float& v : noise_) v = g(rng);
        ni_ = (uint32_t)(seed * 2654435761u);
    }
    bool ok() const { return !buf_.empty(); }
    double sampleRate() const override { return rate_; }
    void generate(cf32* out, size_t n) override {
        const size_t N = buf_.size();
        for (size_t i = 0; i < n; i++) {
            cf32 v(0.f, 0.f);
            if (N > 0) {
                const size_t i0 = (size_t)pos_;
                const float f = (float)(pos_ - (double)i0);
                const cf32& a = buf_[(i0 + N - 1) % N];
                const cf32& b = buf_[i0 % N];
                const cf32& c = buf_[(i0 + 1) % N];
                const cf32& d = buf_[(i0 + 2) % N];
                const float w0 = -f * (f - 1) * (f - 2) / 6, w1 = (f + 1) * (f - 1) * (f - 2) / 2, w2 = -(f + 1) * f * (f - 2) / 2, w3 = (f + 1) * f * (f - 1) / 6;
                v = a * w0 + b * w1 + c * w2 + d * w3;
                pos_ += step_;
                while (pos_ >= (double)N) pos_ -= (double)N;
            }
            const std::complex<double> r = rot_;
            v = v * cf32((float)r.real(), (float)r.imag());
            rot_ *= w_;
            if ((++cnt_ & 4095u) == 0) rot_ /= std::abs(rot_);
            if (sigma_ > 0.f) {
                ni_ = ni_ * 1664525u + 1013904223u;
                const float nr = noise_[ni_ >> 16];
                ni_ = ni_ * 1664525u + 1013904223u;
                const float nq = noise_[ni_ >> 16];
                v += cf32(sigma_ * nr, sigma_ * nq);
            }
            out[i] = v;
        }
    }

private:
    double rate_;
    std::vector<cf32> buf_;
    double step_;
    std::complex<double> w_;
    std::complex<double> rot_{1.0, 0.0};
    double pos_ = 1.0;
    float sigma_ = 0.f;
    std::vector<float> noise_;
    uint32_t ni_ = 1, cnt_ = 0;
};

} // namespace dect2
