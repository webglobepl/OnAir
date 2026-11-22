// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Yaesu System Fusion test signal for the engine's synthetic source (synth_family1.h): one V/D mode 1 transmission of fusion_gen.h (header, 12 communication
// frames, terminator) from LY1ABC to CQCQCQ through repeater DB0XYZ, with slow data text, C4FM at 4800 baud, played as a loop.
#include "dect2/engine/synth_family1.h"
#include "dect2/engine/synth_buf.h"
#include "dect2/fusion/fusion_gen.h"
#include "dect2/fusion/fusion_rx.h"

namespace dect2 {

std::unique_ptr<ModeSynth> makeFusionSynth(const SynthConfig& s, double sampleRate) {
    if (sampleRate < 250000 - 1) return nullptr;
    fusion::GenParams p;
    p.dt = 0; p.commFrames = 12; p.dest = "CQCQCQ"; p.src = "LY1ABC"; p.down = "DB0XYZ"; p.up = "DB0UPL";
    p.rem[0] = "11111"; p.rem[1] = "22222"; p.rem[2] = "33333"; p.rem[3] = "44444";
    p.slow = "55.0N 25.3E LY1ABC";
    p.cm = 3; p.mr = 1; p.voip = 1;
    std::vector<uint8_t> bits;
    if (!fusion::genTransmissionBits(p, bits)) return nullptr;
    const double fs = 250000;
    auto synth = std::make_unique<BufferLoopSynth>(sampleRate, fusion::modulateC4fm(bits, fs, 0.0, 0.5f, 400), fs, -fusionTuning().tuneOffsetHz + s.cfoHz, s.snrDb, 0x46555349ULL);
    if (!synth->ok()) return nullptr;
    return synth;
}

} // namespace dect2
