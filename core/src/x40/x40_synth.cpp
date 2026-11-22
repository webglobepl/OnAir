// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The synthetic source of the x40 modes: plays a scene (x40_synth.h) in a loop.
#include "dect2/x40/x40_synth.h"
#include "dect2/x40/x40_rx.h"
#include <algorithm>
#include <cmath>

namespace dect2 {
namespace x40 {
bool makeScene(int v, double fs, Scene& out) { return sceneA(v, fs, out) || sceneB(v, fs, out) || sceneC(v, fs, out) || sceneD(v, fs, out) || sceneE(v, fs, out); }
} // namespace x40

namespace {
class X40Synth : public ModeSynth {
public:
    X40Synth(x40::Scene&& s, double fs) : fs_(fs), sc_(std::move(s)) {
        if (!sc_.stream) {
            float pk = 0; for (const auto& v : sc_.loop) pk = std::max(pk, std::max(std::fabs(v.real()), std::fabs(v.imag())));
            if (pk > 0.9f) { const float k = 0.9f / pk; for (auto& v : sc_.loop) v *= k; }
        }
    }
    double sampleRate() const override { return fs_; }
    void generate(cf32* out, size_t n) override {
        if (sc_.stream) {
            sc_.stream(pos_, n, out);
            for (size_t i = 0; i < n; i++) { float m = std::max(std::fabs(out[i].real()), std::fabs(out[i].imag())); if (m > 0.9f) out[i] *= 0.9f / m; }   // a stream is limited, not scaled (it cannot see its peak)
            pos_ += n;
            return;
        }
        const size_t L = sc_.loop.size();
        if (!L) { std::fill(out, out + n, cf32(0, 0)); return; }
        for (size_t i = 0; i < n; i++) { out[i] = sc_.loop[idx_]; if (++idx_ == L) idx_ = 0; }
    }
private:
    double fs_; x40::Scene sc_; size_t idx_ = 0; uint64_t pos_ = 0;
};
} // namespace

std::unique_ptr<ModeSynth> makeX40Synth(int variant, const SynthConfig&, double sampleRate) {
    if (variant < 0 || variant >= x40::kNumVariants || sampleRate <= 0) return nullptr;
    x40::Scene s;
    if (!x40::makeScene(variant, sampleRate, s)) return nullptr;
    return std::make_unique<X40Synth>(std::move(s), sampleRate);
}

} // namespace dect2
