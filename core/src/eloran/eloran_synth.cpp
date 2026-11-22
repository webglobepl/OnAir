// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Loran-C / eLoran test signal for the engine's synthetic source (synth_family1.h): a chain at GRI 99600 us with a master and two secondaries (delays
// 23456.7 us and 41234.5 us) from eloran_gen.h, 20 groups (an even number: the A / B phase codes continue across the loop), played as a loop.
#include "dect2/engine/synth_family1.h"
#include "dect2/engine/synth_buf.h"
#include "dect2/eloran/eloran_engine.h"
#include "dect2/eloran/eloran_gen.h"

namespace dect2 {

std::unique_ptr<ModeSynth> makeElLoranSynth(const SynthConfig& s, double sampleRate) {
    if (sampleRate < 250000 - 1) return nullptr;
    loran::GenParams g;
    g.fs = 250000;
    g.griUs = 99600;
    g.seconds = 20 * 99600 * 1e-6;
    g.carrierHz = 0;
    g.snrDb = 1e9;
    g.seed = 3;
    g.stations.push_back({true, 0.0, 1.0});
    g.stations.push_back({false, 23456.7, 0.9});
    g.stations.push_back({false, 41234.5, 0.8});
    auto synth = std::make_unique<BufferLoopSynth>(sampleRate, loran::generateLoran(g), g.fs, -elLoranTuning().tuneOffsetHz + s.cfoHz, s.snrDb, 0x4C4F5241ULL);
    if (!synth->ok()) return nullptr;
    return synth;
}

} // namespace dect2
