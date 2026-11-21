// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// EDACS test signal for the engine's synthetic source (synth_family1.h): the control channel of edacs_gen.h (site broadcast, idle words, one group call
// assignment of group 777 from unit 4321 on LCN 3), 8 s, played as a loop. The voice channels are left out (no LCN table).
#include "dect2/engine/synth_family1.h"
#include "dect2/engine/synth_buf.h"
#include "dect2/edacs/edacs_gen.h"
#include "dect2/edacs/edacs_rx.h"

namespace dect2 {

std::unique_ptr<ModeSynth> makeEdacsSynth(const SynthConfig& s, double sampleRate) {
    if (sampleRate < 307200 - 1) return nullptr;
    EdacsGenConfig c;
    c.rate = std::min(sampleRate, 480000.0);
    c.centreHz = c.controlHz = 856000000;
    c.siteId = 5; c.systemId = 1234; c.controlLcn = 1;
    c.durSec = 8;
    c.noise = 0;
    c.seed = 11;
    EdacsGenCall call;
    call.lcn = 3; call.gid = 777; call.lid = 4321; call.group = true;
    call.startSec = 1.0; call.endSec = 3.0;
    c.calls.push_back(call);
    auto synth = std::make_unique<BufferLoopSynth>(sampleRate, edacsSystemSignal(c), c.rate, -edacsTuning().tuneOffsetHz + s.cfoHz, s.snrDb, 0x45444143ULL);
    if (!synth->ok()) return nullptr;
    return synth;
}

} // namespace dect2
