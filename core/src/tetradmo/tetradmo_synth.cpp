// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// TETRA Direct Mode test signal for the engine's synthetic source (synth_family1.h): one group call of tetradmo_gen.h (DSBs with DM-SETUP, 40 traffic bursts,
// DM-TX CEASED) from unit 0x1A2B3C to group 0x4D5E6F, then half a second of silence, played as a loop.
#include "dect2/engine/synth_family1.h"
#include "dect2/engine/synth_buf.h"
#include "dect2/tetradmo/tetradmo_gen.h"
#include "dect2/tetradmo/tetradmo_rx.h"

namespace dect2 {

std::unique_ptr<ModeSynth> makeTetraDmoSynth(const SynthConfig& s, double sampleRate) {
    if (sampleRate < 72000 - 1) return nullptr;
    TetraDmoGenConfig c;
    c.rate = 72000;
    c.noise = 0;
    std::vector<cf32> iq = tetraDmoSignal(c).iq;
    iq.insert(iq.end(), (size_t)(c.rate * 0.5), cf32(0.f, 0.f));
    auto synth = std::make_unique<BufferLoopSynth>(sampleRate, std::move(iq), c.rate, -tetraDmoTuning().tuneOffsetHz + s.cfoHz, s.snrDb, 0x54444D4FULL);
    if (!synth->ok()) return nullptr;
    return synth;
}

} // namespace dect2
