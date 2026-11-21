// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Motorola Type II test signal for the engine's synthetic source (synth_family1.h): the control channel of smartnet_gen.h (system 0x4A2C, site 3, a SmartZone
// site) with two group grants (talkgroups 0x1230 and 0x4560), 6 s, played as a loop. The voice carriers are left out.
#include "dect2/engine/synth_family1.h"
#include "dect2/engine/synth_buf.h"
#include "dect2/smartnet/smartnet_gen.h"
#include "dect2/smartnet/smartnet_rx.h"

namespace dect2 {

std::unique_ptr<ModeSynth> makeSmartnetSynth(const SynthConfig& s, double sampleRate) {
    if (sampleRate < 48000 - 1) return nullptr;
    SmartnetGenConfig c;
    c.rate = std::min(sampleRate, 480000.0);
    c.centreHz = c.controlHz = 851512500;
    c.noise = 0;
    c.durSec = 6;
    c.seed = 5;
    SmartnetGenCall a; a.chan = 0x018; a.tg = 0x1230; a.src = 12345; a.startSec = 1.0; a.endSec = 3.0; a.voiceCarrier = false;
    SmartnetGenCall b; b.chan = 0x01A; b.tg = 0x4560; b.src = 54321; b.startSec = 3.5; b.endSec = 5.0; b.voiceCarrier = false;
    c.calls = {a, b};
    auto synth = std::make_unique<BufferLoopSynth>(sampleRate, smartnetSystemSignal(c), c.rate, -smartnetTuning().tuneOffsetHz + s.cfoHz, s.snrDb, 0x534D4152ULL);
    if (!synth->ok()) return nullptr;
    return synth;
}

} // namespace dect2
