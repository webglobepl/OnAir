// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// P25 Phase 2 test signal for the engine's synthetic source (synth_family1.h): the base station downlink of p25p2_gen.h with a clear group call on slot 1
// (unit 1234567, group 1001) and an encrypted one on slot 2 (unit 777, group 2002), site and identifier messages in the idle bursts; 14 superframes
// (5 s), played as a loop.
#include "dect2/engine/synth_family1.h"
#include "dect2/engine/synth_buf.h"
#include "dect2/p25p2/p25p2_gen.h"
#include "dect2/p25p2/p25p2_proto.h"
#include "dect2/p25p2/p25p2_rx.h"

namespace dect2 {

std::unique_ptr<ModeSynth> makeP25p2Synth(const SynthConfig& s, double sampleRate) {
    if (sampleRate < 240000 - 1) return nullptr;
    P25p2GenConfig c;
    c.rate = 240000; c.snrDb = 80; c.superframes = 14;
    P25p2GenCall a; a.channel = 1; a.startSf = 1; a.nSf = 6; a.src = 1234567; a.group = 1001;
    P25p2GenCall b; b.channel = 2; b.startSf = 2; b.nSf = 5; b.src = 777; b.group = 2002; b.algId = 0x84;
    c.calls = {a, b};
    c.sysMsgs = {p25p2::msgIdenUp(1, 100, 0x100 | 6, 100, 170202500u),
                 p25p2::msgNetSts(0x11, 0xBEE00, 0x3A5, 0x1005, 0x70),
                 p25p2::msgRfssSts(0x11, 0x3A5, 1, 7, 0x1005, 0x70),
                 p25p2::msgAdjSts(0x11, 0x3A5, 1, 8, 0x1010, 0x70),
                 p25p2::msgGrpVGrant(0x00, 0x1005, 3003, 55555),
                 p25p2::msgUuVGrant(0x1006, 4004, 66666)};
    auto synth = std::make_unique<BufferLoopSynth>(sampleRate, p25p2Signal(c), c.rate, -p25p2Tuning().tuneOffsetHz + s.cfoHz, s.snrDb, 0x50323532ULL);
    if (!synth->ok()) return nullptr;
    return synth;
}

} // namespace dect2
