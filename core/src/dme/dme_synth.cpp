// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DME test signal for the engine's synthetic source (synth_family1.h): a ground beacon on an X channel (12 us pulse pairs, 3.5 us pulses with raised-cosine edges)
// answering about 2700 interrogations a second, with the ident "MUC" keyed twice as a 1350 pairs/s train (dot 0.1 s) in between, about 10 s, played as a loop. The
// pulses are rendered block by block at the radio's rate (a whole cycle at 2.4 Msps would be 24 M samples); the receiver takes the envelope of the samples.
#include "dect2/engine/synth_family1.h"
#include "dect2/dme/dme_live.h"
#include "dect2/dme/dme_rx.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <map>
#include <random>
#include <string>
#include <vector>

namespace dect2 {

namespace {

struct Pulse { double t; float a; };

const char* morse(char c) {
    static const std::map<char, const char*> m = {{'C', "-.-."}, {'M', "--"}, {'U', "..-"}, {'D', "-.."}, {'R', ".-."}, {'O', "---"}, {'L', ".-.."}, {'Z', "--.."}, {'S', "..."}, {'Y', "-.--"}};
    auto it = m.find(c);
    return it == m.end() ? "" : it->second;
}

class DmeSynth : public ModeSynth {
public:
    DmeSynth(double rate, double snrDb, uint64_t seed) : rate_(rate), rng_(seed) {
        const double sp = 12.0, rnd = 2700;
        randomPairs(0.01, 1.0, sp, rnd, 21);
        double t = addIdent(1.0, "MUC", 0.10, sp, rnd, 5);
        randomPairs(t, t + 1.5, sp, rnd, 22);
        t = addIdent(t + 1.5, "MUC", 0.10, sp, rnd, 6);
        randomPairs(t, t + 1.0, sp, rnd, 23);
        cycleSec_ = t + 1.1;
        std::sort(pulses_.begin(), pulses_.end(), [](const Pulse& a, const Pulse& b) { return a.t < b.t; });
        cycleN_ = (uint64_t)(cycleSec_ * rate_);
        sigma_ = snrDb < 200 ? (float)(kLevel / std::pow(10.0, snrDb / 20.0) / std::sqrt(2.0)) : 0.f;
        std::normal_distribution<float> g(0.f, 1.f);
        noise_.resize(1u << 16);
        for (float& v : noise_) v = g(rng_);
    }
    double sampleRate() const override { return rate_; }
    void generate(cf32* out, size_t n) override {
        size_t done = 0;
        while (done < n) {
            const size_t k = (size_t)std::min<uint64_t>(n - done, cycleN_ - pos_);
            render(out + done, k, pos_);
            pos_ += k;
            done += k;
            if (pos_ >= cycleN_) pos_ = 0;
        }
        if (sigma_ > 0.f)
            for (size_t i = 0; i < n; i++) {
                ni_ = ni_ * 1664525u + 1013904223u;
                const float a = noise_[ni_ >> 16];
                ni_ = ni_ * 1664525u + 1013904223u;
                const float b = noise_[ni_ >> 16];
                out[i] += cf32(sigma_ * a, sigma_ * b);
            }
    }

private:
    static constexpr float kLevel = 0.6f;
    static constexpr double kRise = 2.5e-6, kWidth = 3.5e-6;
    void pair(double t, double spacingUs, float amp = 1.f) { pulses_.push_back({t, amp}); pulses_.push_back({t + spacingUs * 1e-6, amp}); }
    void randomPairs(double t0, double t1, double spacingUs, double rate, unsigned seed) {
        std::mt19937 r(seed);
        std::exponential_distribution<double> ex(rate);
        std::uniform_real_distribution<float> ua(0.6f, 1.0f);
        for (double t = t0 + ex(r); t < t1; t += std::max(ex(r), 70e-6)) pair(t, spacingUs, ua(r));
    }
    double addIdent(double t0, const std::string& ident, double dot, double spacingUs, double rate, unsigned seed) {
        std::mt19937 r(seed);
        std::normal_distribution<double> jit(0.0, 2.0e-6);
        double t = t0;
        for (size_t li = 0; li < ident.size(); li++) {
            const std::string code = morse(ident[li]);
            for (size_t j = 0; j < code.size(); j++) {
                const double d = code[j] == '-' ? 3 * dot : dot;
                for (double k = 0;; k++) { const double ts = t + k / dme::kIdentRatePps; if (ts >= t + d) break; pair(ts + jit(r), spacingUs); }
                t += d;
                const double gap = (j + 1 < code.size()) ? dot : (li + 1 < ident.size() ? 3 * dot : 0);
                if (gap > 0) { randomPairs(t, t + gap, spacingUs, rate, seed + (unsigned)(t * 1000)); t += gap; }
            }
        }
        return t;
    }
    // the envelope of samples [i0, i0 + k) of the cycle
    void render(cf32* out, size_t k, uint64_t i0) const {
        std::fill(out, out + k, cf32(0.f, 0.f));
        const double tA = (double)i0 / rate_, tB = (double)(i0 + k) / rate_;
        auto it = std::lower_bound(pulses_.begin(), pulses_.end(), tA - (kWidth + kRise) - 1e-9, [](const Pulse& p, double v) { return p.t < v; });
        for (; it != pulses_.end() && it->t < tB + kRise; ++it) {
            const Pulse& p = *it;
            const double t0 = p.t - kRise / 2, t1 = p.t + kWidth + kRise / 2;
            const int64_t a = std::max<int64_t>((int64_t)i0, (int64_t)std::floor(t0 * rate_)), b = std::min<int64_t>((int64_t)(i0 + k), (int64_t)std::ceil(t1 * rate_));
            for (int64_t i = a; i < b; i++) {
                const double t = (double)i / rate_;
                double v;
                if (t < p.t - kRise / 2) v = 0;
                else if (t < p.t + kRise / 2) v = 0.5 - 0.5 * std::cos(3.141592653589793 * (t - (p.t - kRise / 2)) / kRise);
                else if (t < p.t + kWidth - kRise / 2) v = 1;
                else if (t < p.t + kWidth + kRise / 2) v = 0.5 + 0.5 * std::cos(3.141592653589793 * (t - (p.t + kWidth - kRise / 2)) / kRise);
                else v = 0;
                const float e = (float)v * p.a * kLevel;
                cf32& o = out[(size_t)(i - (int64_t)i0)];
                if (e > o.real()) o = cf32(e, 0.f);
            }
        }
    }

    double rate_;
    std::mt19937_64 rng_;
    std::vector<Pulse> pulses_;
    double cycleSec_ = 0;
    uint64_t cycleN_ = 1, pos_ = 0;
    float sigma_ = 0.f;
    std::vector<float> noise_;
    uint32_t ni_ = 7;
};

} // namespace

std::unique_ptr<ModeSynth> makeDmeSynth(const SynthConfig& s, double sampleRate) {
    if (sampleRate < 2e6 - 1) return nullptr;
    return std::make_unique<DmeSynth>(sampleRate, s.snrDb, 0x444D4531ULL);
}

} // namespace dect2
