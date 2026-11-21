// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Marine VHF decodes its own synthetic signal (engine standard 157): the whole-span monitor finds the ship's call on channel 16 (156.800 MHz) in a capture
// of the default 8 Msps, logs it with a sensible length and counts it on channel 16's row.
#include "dect2/marinevhf/marinevhf_rx.h"
#include "dect2/marinevhf/marinevhf_tel.h"
#include "../common/test_util.h"
#include "../common/synth_feed.h"
using namespace dect2;

int main() {
    const ModeTuning tu = marineVhfTuning();
    const double dial = 159.0e6;   // the mode's default; the signal generator places channel 16 for it
    MarineVhfReceiver rx;
    rx.setSilent(true);
    rx.configure(tu.sampleRate);
    rx.setSignalOffset(-tu.tuneOffsetHz);                  // a live radio sits tuneOffsetHz above the dial
    rx.setCenterHz(dial + tu.tuneOffsetHz);
    CHECK(synthtest::play(157, tu.sampleRate, 4.2, [&](const cf32* p, size_t n) { rx.feed(p, n); }), "no synthetic signal at %.0f Hz", tu.sampleRate);
    MarineVhfTelemetry t;
    CHECK(rx.telemetry(t, 0), "no telemetry");
    CHECK(t.callsTotal >= 1, "no call logged");
    const MarineVhfCall* c = t.calls.empty() ? nullptr : &t.calls.front();
    CHECK(c && c->number == 16, "the call is on channel %d", c ? c->number : -1);
    CHECK(c && c->durationSec > 1.0 && c->durationSec < 3.5, "call length %.2f s", c ? c->durationSec : -1.0);
    bool row = false;
    for (const auto& r : t.rows) row |= r.number == 16 && r.calls >= 1;
    CHECK(row, "channel 16 has no call in its row");
    return testSummary("marinevhf_synth");
}
