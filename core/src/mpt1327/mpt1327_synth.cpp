// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// MPT 1327 control channel test signal for the engine's synthetic source (synth_family1.h): system 20001 sending a group call allocation (GTC) to unit 1234 on
// channel 17, an ALOHA, a control channel announcement (BCAST), an acknowledgement, a second GTC and an adjacent site, repeated; 1200 bit/s FFSK in FM.
#include "dect2/engine/synth_family1.h"
#include "dect2/engine/synth_buf.h"
#include "dect2/mpt1327/mpt1327_engine.h"
#include "dect2/mpt1327/mpt1327_gen.h"

namespace dect2 {

std::unique_ptr<ModeSynth> makeMpt1327Synth(const SynthConfig& s, double sampleRate) {
    using namespace mpt1327;
    if (sampleRate < 48000 - 1) return nullptr;
    const std::vector<uint64_t> one = {makeGtc(5, 1234, 0, 17, 2003), makeAloha(5, 0, 0, 3, 2, 8, 1), makeBcastChannel(0, 20001, 3), makeAck(5, 77, 0, 4321, 0, 0),
                                       makeGtc(7, 88, 1, 900, 9), makeBcastChannel(4, 20001, 9, 2)};
    std::vector<uint64_t> msgs;
    for (int r = 0; r < 6; r++) msgs.insert(msgs.end(), one.begin(), one.end());
    const std::vector<uint8_t> bits = controlChannelBits(20001, msgs);
    const double fs = 48000;
    const std::vector<float> aud = ffskAudio(bits, fs, false, 0.45f);
    std::vector<float> all((size_t)(fs * 0.4), 0.f);
    all.insert(all.end(), aud.begin(), aud.end());
    all.insert(all.end(), (size_t)(fs * 0.4), 0.f);
    auto synth = std::make_unique<BufferLoopSynth>(sampleRate, fmModulate(all, fs, 4500.0, 0.0), fs, -mpt1327Tuning().tuneOffsetHz + s.cfoHz, s.snrDb, 0x4D505431ULL);
    if (!synth->ok()) return nullptr;
    return synth;
}

} // namespace dect2
