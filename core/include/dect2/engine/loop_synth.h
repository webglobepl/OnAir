// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A test signal that plays one prepared stretch of samples over and over: the shape of the aviation, RC link and extra-link generators (a few bursts and the gap
// after them). The loop is rendered once at the sample rate asked for; the carrier offset (SynthConfig::cfoHz) and the noise are applied live.
// SynthConfig::snrDb is the power of the bursts over the noise power in noiseBwHz (noiseBwHz <= 0: over the whole sample rate).
// Nothing is transmitted: the samples only exist in memory or in a file.
#pragma once
#include "dect2/dsp/gen_util.h"
#include "dect2/engine/mode_synth.h"
#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

namespace dect2 {

class LoopSynth : public ModeSynth {
public:
    // period: the samples of one pass (unit scale, any level; they are scaled to an rms of about 0.25 over the non-zero part, peak at most 0.85)
    LoopSynth(double rate, std::vector<cf32> period, const SynthConfig& cfg, double noiseBwHz = 0)
        : rate_(rate), x_(std::move(period)), noise_(1u), cfoHz_(cfg.cfoHz) {
        double p = 0, pk = 0; size_t nz = 0;
        for (const cf32& v : x_) pk = std::max(pk, (double)std::norm(v));
        for (const cf32& v : x_) { const double m = std::norm(v); if (m > pk * 1e-4) { p += m; nz++; } }   // the bursts: what is 40 dB below the peak is the gap (a scene made with a trace of noise in it)
        if (x_.empty()) x_.assign(4096, cf32(0.f, 0.f));
        const double rms = nz ? std::sqrt(p / (double)nz) : 1.0, peak = std::sqrt(pk);
        gain_ = (float)std::min(0.25 / std::max(rms, 1e-12), peak > 0 ? 0.85 / peak : 1e9);
        sigma_ = 0.f;
        if (cfg.snrDb < 90) {
            const double sigP = (double)gain_ * gain_ * rms * rms;
            const double widen = noiseBwHz > 0 && noiseBwHz < rate ? rate / noiseBwHz : 1.0;
            sigma_ = (float)std::sqrt(sigP / std::pow(10.0, cfg.snrDb / 10.0) * widen / 2.0);
        }
        if (sigma_ > 0.15f) sigma_ = 0.15f;   // keeps the sum below full scale; the carrier-to-noise ratio then falls short of snrDb rather than clip
    }
    double sampleRate() const override { return rate_; }
    // The loop was made at another sample rate (a long loop that would be too big at this one): it is interpolated (cubic) while it plays.
    void setNativeRate(double r) { native_ = r; }
    void generate(cf32* out, size_t n) override {
        const double w = 2.0 * 3.14159265358979323846 * cfoHz_ / rate_;
        const cf32 step((float)std::cos(w), (float)std::sin(w));
        const bool interp = native_ > 0 && std::fabs(native_ - rate_) > 1e-6;
        const double stp = interp ? native_ / rate_ : 1.0;
        const size_t N = x_.size();
        for (size_t i = 0; i < n; i++) {
            if (interp) {
                const size_t i1 = (size_t)upos_;
                const float t = (float)(upos_ - (double)i1);
                const cf32 p0 = x_[(i1 + N - 1) % N], p1 = x_[i1 % N], p2 = x_[(i1 + 1) % N], p3 = x_[(i1 + 2) % N];
                const cf32 v = p1 + 0.5f * t * ((p2 - p0) + t * ((2.f * p0 - 5.f * p1 + 4.f * p2 - p3) + t * (3.f * (p1 - p2) + p3 - p0)));
                out[i] = v * gain_ * rot_;
                upos_ += stp;
                if (upos_ >= (double)N) upos_ -= (double)N;
            } else {
                out[i] = x_[pos_] * gain_ * rot_;
                if (++pos_ >= N) pos_ = 0;
            }
            rot_ *= step;
            if ((i & 1023) == 1023) { const float m = std::abs(rot_); if (m > 0) rot_ /= m; }
        }
        if (sigma_ > 0) noise_.add(out, n, sigma_);
    }

private:
    double rate_;
    std::vector<cf32> x_;
    genutil::NoiseSource noise_;
    double cfoHz_;
    float gain_ = 1.f, sigma_ = 0.f;
    cf32 rot_{1.f, 0.f};
    size_t pos_ = 0;
    double native_ = 0, upos_ = 0;
};

// Band-limited interpolation of a finished signal to another sample rate (windowed sinc, 33 taps), for the generators that know one native rate.
inline std::vector<cf32> loopResample(const std::vector<cf32>& x, double inRate, double outRate) {
    if (std::fabs(inRate - outRate) < 1e-6 || x.empty()) return x;
    const double pi = 3.14159265358979323846, ratio = inRate / outRate, cut = std::min(1.0, outRate / inRate);
    std::vector<cf32> y((size_t)((double)x.size() / ratio));
    constexpr int kHalf = 16;
    for (size_t i = 0; i < y.size(); i++) {
        const double u = (double)i * ratio;
        const long c = (long)std::floor(u);
        double ar = 0, ai = 0;
        for (long j = c - kHalf + 1; j <= c + kHalf; j++) {
            if (j < 0 || j >= (long)x.size()) continue;
            const double d = u - (double)j, a = d * cut;
            const double sinc = std::fabs(a) < 1e-9 ? 1.0 : std::sin(pi * a) / (pi * a);
            const double win = 0.5 + 0.5 * std::cos(pi * d / (kHalf + 1));
            const double k = cut * sinc * win;
            ar += (double)x[(size_t)j].real() * k; ai += (double)x[(size_t)j].imag() * k;
        }
        y[i] = cf32((float)ar, (float)ai);
    }
    return y;
}

} // namespace dect2
