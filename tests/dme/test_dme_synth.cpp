// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DME decodes its own synthetic signal (engine standard 123): the 12 us pair spacing makes it an X channel, the pair rate is measured and the ident
// keyed in Morse is read as MUC (twice, as it is sent).
#include "dect2/dme/dme_live.h"
#include "dect2/dme/dme_tel.h"
#include "../common/test_util.h"
#include "../common/synth_feed.h"
using namespace dect2;

int main() {
    const double rate = dmeTuning().sampleRate;
    DmeLiveReceiver rx;
    rx.configure(rate);
    CHECK(synthtest::play(123, rate, 12.0, [&](const cf32* p, size_t n) { rx.feed(p, n); }), "no synthetic signal at %.0f Hz", rate);
    DmeTelemetry t;
    CHECK(rx.telemetry(t, 0), "no telemetry");
    CHECK(t.channel == 1, "channel %d (1 = X)", t.channel);
    CHECK(t.pairRatePps > 1500 && t.pairRatePps < 4000, "pair rate %.0f", t.pairRatePps);
    CHECK(t.ident.find("MUC") != std::string::npos, "ident '%s'", t.ident.c_str());
    CHECK(t.blocksOk >= 3, "only %llu ident letters", (unsigned long long)t.blocksOk);
    return testSummary("dme_synth");
}
