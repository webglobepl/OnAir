// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Yaesu Fusion decodes its own synthetic signal (engine standard 130): headers and communication frames pass their checks, the callsigns (LY1ABC to
// CQCQCQ through DB0XYZ / DB0UPL), the data type and the slow data text are read.
#include "dect2/fusion/fusion_rx.h"
#include "../common/test_util.h"
#include "../common/synth_feed.h"
using namespace dect2;

int main() {
    const double rate = fusionTuning().sampleRate;
    FusionReceiver rx;
    rx.setSilent(true);
    rx.configure(rate);
    rx.setSignalOffset(-fusionTuning().tuneOffsetHz);
    CHECK(synthtest::play(130, rate, 6.0, [&](const cf32* p, size_t n) { rx.feed(p, n); }), "no synthetic signal at %.0f Hz", rate);
    FusionTelemetry t;
    CHECK(rx.telemetry(t, 0), "no telemetry");
    CHECK(t.headers >= 1 && t.comms >= 12, "headers %llu communication frames %llu", (unsigned long long)t.headers, (unsigned long long)t.comms);
    CHECK(t.blocksOk >= 12, "only %llu good frames", (unsigned long long)t.blocksOk);
    CHECK(t.src == "LY1ABC" && t.dest == "CQCQCQ", "callsigns '%s' -> '%s'", t.src.c_str(), t.dest.c_str());
    CHECK(t.down == "DB0XYZ" && t.up == "DB0UPL", "repeater '%s' '%s'", t.down.c_str(), t.up.c_str());
    CHECK(t.dataType == 0, "data type %d", t.dataType);
    CHECK(t.slowText.find("55.0N 25.3E") != std::string::npos, "slow text '%s'", t.slowText.c_str());
    return testSummary("fusion_synth");
}
