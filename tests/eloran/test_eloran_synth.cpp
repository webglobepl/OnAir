// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// eLoran / Loran-C detects its own synthetic signal (engine standard 128): GRI 99600 us, the master and both secondaries with the phase codes of each,
// and the two secondaries' arrival times against the master within 5 us.
#include "dect2/eloran/eloran_engine.h"
#include <cmath>
#include "../common/test_util.h"
#include "../common/synth_feed.h"
using namespace dect2;

int main() {
    const double rate = elLoranTuning().sampleRate;
    ElLoranReceiver rx;
    rx.configure(rate);
    rx.setSignalOffset(-elLoranTuning().tuneOffsetHz);
    CHECK(synthtest::play(128, rate, 6.0, [&](const cf32* p, size_t n) { rx.feed(p, n); }), "no synthetic signal at %.0f Hz", rate);
    ElLoranTelemetry t;
    CHECK(rx.telemetry(t, 0), "no telemetry");
    CHECK(t.dataValid && t.griUs == 99600, "GRI %d valid %d", t.griUs, (int)t.dataValid);
    CHECK(t.masterFound, "master not found");
    CHECK(t.stations.size() == 3, "%zu stations, want 3", t.stations.size());
    if (t.stations.size() == 3) {
        CHECK(t.stations[0].master && t.stations[0].codeMaster && !t.stations[1].codeMaster && !t.stations[2].codeMaster, "phase codes");
        CHECK(std::fabs(t.stations[1].toaUs - 23456.7) < 5 && std::fabs(t.stations[2].toaUs - 41234.5) < 5, "arrival times %.1f %.1f us", t.stations[1].toaUs, t.stations[2].toaUs);
    }
    return testSummary("eloran_synth");
}
