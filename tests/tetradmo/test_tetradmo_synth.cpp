// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// TETRA DMO decodes its own synthetic signal (engine standard 323): the DM-SETUP synchronisation bursts are read and the call from unit 0x1A2B3C to group
// 0x4D5E6F on network 262/1001 is in the call list, with traffic bursts counted.
#include "dect2/tetradmo/tetradmo_rx.h"
#include "dect2/tetradmo/tetradmo_tel.h"
#include "../common/test_util.h"
#include "../common/synth_feed.h"
using namespace dect2;

int main() {
    const double rate = tetraDmoTuning().sampleRate;
    TetraDmoReceiver rx;
    rx.configure(rate);
    rx.setSignalOffset(-tetraDmoTuning().tuneOffsetHz);
    CHECK(synthtest::play(323, rate, 6.0, [&](const cf32* p, size_t n) { rx.feed(p, n); }), "no synthetic signal at %.0f Hz", rate);
    TetraDmoTelemetry t;
    CHECK(rx.telemetry(t, 0), "no telemetry");
    CHECK(t.dsb >= 4, "only %llu synchronisation bursts", (unsigned long long)t.dsb);
    bool call = false;
    for (const auto& c : t.calls) call |= c.src == 0x1A2B3C && c.dest == 0x4D5E6F && c.mni == ((262u << 14) | 1001u);
    CHECK(call, "no call for the generated addresses (%zu calls, last src %06X dest %06X)", t.calls.size(), t.lastSrc, t.lastDest);
    CHECK(t.traffic > 5, "only %llu traffic bursts", (unsigned long long)t.traffic);
    return testSummary("tetradmo_synth");
}
