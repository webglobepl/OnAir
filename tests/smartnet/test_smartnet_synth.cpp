// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Motorola Type II decodes its own synthetic signal (engine standard 322): system 0x4A2C and site 3 of a SmartZone control channel, and the group grants
// of talkgroups 0x1230 and 0x4560 are in the talkgroup list.
#include "dect2/smartnet/smartnet_rx.h"
#include "dect2/smartnet/smartnet_tel.h"
#include "../common/test_util.h"
#include "../common/synth_feed.h"
using namespace dect2;

int main() {
    const double rate = smartnetTuning().sampleRate;
    SmartnetReceiver rx;
    rx.setSilent(true);
    rx.configure(rate);
    rx.setSignalOffset(-smartnetTuning().tuneOffsetHz);
    CHECK(synthtest::play(322, rate, 8.0, [&](const cf32* p, size_t n) { rx.feed(p, n); }), "no synthetic signal at %.0f Hz", rate);
    SmartnetTelemetry t;
    CHECK(rx.telemetry(t, 0), "no telemetry");
    CHECK(t.oswOk > 100, "only %llu good words", (unsigned long long)t.oswOk);
    CHECK(t.systemId == 0x4A2C, "system %d", t.systemId);
    CHECK(t.siteId == 3 && t.smartZone, "site %d smartzone %d", t.siteId, (int)t.smartZone);
    bool a = false, b = false;
    for (const auto& g : t.talkgroups) { a |= g.tg == 0x1230; b |= g.tg == 0x4560; }
    CHECK(a && b, "talkgroups 0x1230 %d and 0x4560 %d of %zu", (int)a, (int)b, t.talkgroups.size());
    return testSummary("smartnet_synth");
}
