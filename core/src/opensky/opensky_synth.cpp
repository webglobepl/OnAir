// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// OpenSky test signal for the engine's synthetic source (synth_family1.h): the published shape of OpenSky, 9600 baud four-level FSK in a 4-slot TDMA frame of
// 7.5 ms slots with two slots active, random symbols, 4 s, played as a loop. The air interface is not public: this is the shape the identifier measures.
#include "dect2/engine/synth_family1.h"
#include "dect2/engine/synth_buf.h"
#include "dect2/opensky/opensky_rx.h"
#include <random>

namespace dect2 {

namespace { constexpr double kPi = 3.14159265358979323846; }

std::unique_ptr<ModeSynth> makeOpenSkySynth(const SynthConfig& s, double sampleRate) {
    if (sampleRate < 96000 - 1) return nullptr;
    const double rate = std::min(sampleRate, 240000.0);
    const double baud = 9600, devHz = 4800, dur = 4, slotMs = 7.5;
    const int slots = 4, active = 2, levels = 4;
    std::mt19937 rng(1);
    const size_t N = (size_t)(dur * rate);
    std::vector<cf32> x(N);
    const double sps = rate / baud;
    double ph = 0, smooth = 0, sym = 0;
    const double al = 1 - std::exp(-2 * kPi * baud * 0.8 / rate);
    const size_t slotN = (size_t)(slotMs * 1e-3 * rate);
    size_t nextSym = 0;
    for (size_t i = 0; i < N; i++) {
        if (i >= nextSym) {
            nextSym = (size_t)((double)(i / sps + 1) * sps);
            const int k = (int)(rng() % (unsigned)levels);
            sym = (2.0 * k - 3.0) / 3.0;
        }
        smooth += al * (sym - smooth);
        ph += 2 * kPi * (smooth * devHz) / rate;
        if (ph > 2 * kPi) ph -= 2 * kPi;
        if (ph < -2 * kPi) ph += 2 * kPi;
        const size_t si = (i / slotN) % (size_t)slots;
        const float a = (int)si < active ? 0.4f : 0.f;
        x[i] = cf32(a * (float)std::cos(ph), a * (float)std::sin(ph));
    }
    auto synth = std::make_unique<BufferLoopSynth>(sampleRate, std::move(x), rate, -openSkyTuning().tuneOffsetHz + s.cfoHz, s.snrDb, 0x4F50534BULL);
    if (!synth->ok()) return nullptr;
    return synth;
}

} // namespace dect2
