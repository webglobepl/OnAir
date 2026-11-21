// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// HF waveform identifier on its own synthetic signal (engine standard 147): the serial-tone waveform is ranked first as STANAG 4285-like (the mode names the
// shape it sees, nothing is decoded).
#include "dect2/milhf/milhf_engine.h"
#include "dect2/milhf/milhf_rx.h"
#include "../common/test_util.h"
#include "../common/synth_feed.h"
using namespace dect2;

int main() {
    const double rate = milhfTuning().sampleRate;
    MilhfReceiver rx;
    rx.configure(rate);
    rx.setSignalOffset(-milhfTuning().tuneOffsetHz);
    CHECK(synthtest::play(147, rate, 12.0, [&](const cf32* p, size_t n) { rx.feed(p, n); }), "no synthetic signal at %.0f Hz", rate);
    MilhfTelemetry t;
    CHECK(rx.telemetry(t, 0), "no telemetry");
    CHECK(t.analysed && t.dataValid, "analysed %d, signal found %d", (int)t.analysed, (int)t.dataValid);
    CHECK(!t.res.cands.empty() && t.res.cands[0].name == "STANAG 4285", "top candidate '%s'", t.res.cands.empty() ? "-" : t.res.cands[0].name.c_str());
    return testSummary("milhf_synth");
}
