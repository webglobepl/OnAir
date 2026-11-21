// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// LTR control channel test signal for the engine's synthetic source (synth_family1.h): six words (area, goto, home, ID, free repeater, check bits from
// ltr::checksum) repeated three times with the idle filler between them, 300 bit/s subaudible data in FM, played as a loop.
#include "dect2/engine/synth_family1.h"
#include "dect2/engine/synth_buf.h"
#include "dect2/ltr/ltr_proto.h"
#include "dect2/ltr/ltr_rx.h"

namespace dect2 {

std::unique_ptr<ModeSynth> makeLtrSynth(const SynthConfig& s, double sampleRate) {
    if (sampleRate < 240000 - 1) return nullptr;
    std::vector<ltr::Word> w;
    auto add = [&](int area, int gt, int home, int id, int fr, int chk) {
        ltr::Word x; x.area = area; x.gotoCh = gt; x.home = home; x.id = id; x.freeCh = fr; x.chk = chk;
        if (chk >= 0) x.chk = ltr::checksum(x);
        w.push_back(x);
    };
    add(0, 3, 3, 17, 5, 0x2A);
    add(0, 5, 1, 101, 7, 0x11);
    add(1, 12, 12, 254, 2, 0x5C);
    add(0, 0, 8, 255, 9, 0x03);
    add(0, 7, 2, 33, 20, 0x71);
    add(0, 19, 19, 200, 1, 0x40);
    std::vector<uint8_t> bits;
    for (int i = 0; i < 40; i++) bits.push_back((uint8_t)(i & 1));   // lead-in so the slicer thresholds settle
    for (int r = 0; r < 3; r++)
        for (const auto& x : w) {
            const auto e = ltr::encodeWord(x);
            bits.insert(bits.end(), e.begin(), e.end());
            for (int i = 0; i < 12; i++) bits.push_back((uint8_t)((i * 7 + r) & 1));
        }
    const double fs = 240000;
    auto synth = std::make_unique<BufferLoopSynth>(sampleRate, ltr::modulate(bits, fs, 0.0, 600.0, 0.5f), fs, -ltrTuning().tuneOffsetHz + s.cfoHz, s.snrDb, 0x4C545231ULL);
    if (!synth->ok()) return nullptr;
    return synth;
}

} // namespace dect2
