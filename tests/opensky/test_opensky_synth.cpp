// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// OpenSky identifier on its own synthetic signal (engine standard 324): the 9600 baud, four-level, TDMA-burst shape is measured and called OpenSky-like.
#include "dect2/opensky/opensky_rx.h"
#include "dect2/opensky/opensky_tel.h"
#include <cmath>
#include "../common/test_util.h"
#include "../common/synth_feed.h"
using namespace dect2;

int main() {
    const double rate = openSkyTuning().sampleRate;
    OpenSkyReceiver rx;
    rx.configure(rate);
    rx.setSignalOffset(-openSkyTuning().tuneOffsetHz);
    CHECK(synthtest::play(324, rate, 6.0, [&](const cf32* p, size_t n) { rx.feed(p, n); }), "no synthetic signal at %.0f Hz", rate);
    OpenSkyTelemetry t;
    CHECK(rx.telemetry(t, 0), "no telemetry");
    CHECK(t.looksLikeOpenSky, "not recognised: %s", t.verdict.c_str());
    CHECK(std::fabs(t.baud - 9600) < 300, "symbol rate %.0f", t.baud);
    CHECK(t.levels == 4, "%d levels", t.levels);
    CHECK(t.burstPeriodMs > 5 && t.burstPeriodMs < 60, "burst period %.1f ms", t.burstPeriodMs);
    return testSummary("opensky_synth");
}
