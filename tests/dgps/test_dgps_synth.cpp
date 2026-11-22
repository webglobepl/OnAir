// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DGPS beacon decodes its own synthetic signal (engine standard 122): station 815's RTCM messages of types 1, 3, 7 and 16 are all read with their content:
// five satellites, the position, a two-beacon almanac and the text.
#include "dect2/dgps/dgps_engine.h"
#include <cmath>
#include "../common/test_util.h"
#include "../common/synth_feed.h"
using namespace dect2;

int main() {
    const double rate = dgpsTuning().sampleRate;
    DgpsReceiver rx;
    rx.configure(rate);
    rx.setSignalOffset(-dgpsTuning().tuneOffsetHz);
    CHECK(synthtest::play(122, rate, 18.0, [&](const cf32* p, size_t n) { rx.feed(p, n); }), "no synthetic signal at %.0f Hz", rate);
    DgpsTelemetry t;
    CHECK(rx.telemetry(t, 0), "no telemetry");
    CHECK(t.blocksOk >= 4, "only %llu frames", (unsigned long long)t.blocksOk);
    CHECK(t.stationId == 815, "station %d", t.stationId);
    bool seen[17] = {};
    for (int ty : t.typesSeen) if (ty >= 0 && ty < 17) seen[ty] = true;
    CHECK(seen[1] && seen[3] && seen[7] && seen[16], "types seen: 1 %d 3 %d 7 %d 16 %d", (int)seen[1], (int)seen[3], (int)seen[7], (int)seen[16]);
    CHECK(t.hasPosition && std::fabs(t.lat - (54 + 10 / 60.0 + 59 / 3600.0)) < 0.01 && std::fabs(t.lon - (7 + 54 / 60.0 + 42 / 3600.0)) < 0.01, "position %.4f %.4f (has %d)", t.lat, t.lon, (int)t.hasPosition);
    CHECK(t.specialText == "HELLO FROM THE BEACON", "text '%s'", t.specialText.c_str());
    CHECK(t.satellites == 5, "%d satellites in the corrections", t.satellites);
    CHECK(t.almanac.size() == 2 && t.almanac[0].stationId == 425 && t.almanac[1].stationId == 466, "almanac of %zu beacons", t.almanac.size());
    CHECK(t.messagesComplete >= 4 && t.wordsBad == 0, "complete %llu, bad words %llu", (unsigned long long)t.messagesComplete, (unsigned long long)t.wordsBad);
    return testSummary("dgps_synth");
}
