// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// P25 Phase 2 decodes its own synthetic signal (engine standard 182): the site (WACN, system, RFSS-site), the colour code, the clear group call on slot 1
// (unit 1234567 to group 1001) and the encrypted one on slot 2 (unit 777 to group 2002, algorithm 0x84, reported, never decoded) are in the call log.
#include "dect2/p25p2/p25p2_rx.h"
#include "dect2/p25p2/p25p2_tel.h"
#include "../common/test_util.h"
#include "../common/synth_feed.h"
using namespace dect2;

static const P25p2Call* findCall(const P25p2Telemetry& t, int slot, int src) {
    for (const auto& c : t.log) if (c.kind == 0 && c.slot == slot && c.src == src) return &c;
    return nullptr;
}

int main() {
    const double rate = p25p2Tuning().sampleRate;
    P25p2Receiver rx;
    rx.setSilent(true);
    rx.configure(rate);
    rx.setSignalOffset(-p25p2Tuning().tuneOffsetHz);
    CHECK(synthtest::play(182, rate, 7.0, [&](const cf32* p, size_t n) { rx.feed(p, n); }), "no synthetic signal at %.0f Hz", rate);
    P25p2Telemetry t;
    CHECK(rx.telemetry(t, 0), "no telemetry");
    CHECK(t.syncs >= 10, "only %llu superframe syncs", (unsigned long long)t.syncs);
    CHECK(t.blocksOk > 20, "only %llu good MAC PDUs", (unsigned long long)t.blocksOk);
    CHECK(t.nac == 0x293, "colour code %03X", t.nac);
    CHECK(t.site.valid && t.site.sysId == 0x3A5 && t.site.wacn == 0xBEE00 && t.site.rfss == 1 && t.site.site == 7, "site %03X %05X %d-%d", t.site.sysId, t.site.wacn, t.site.rfss, t.site.site);
    const P25p2Call* a = findCall(t, 1, 1234567);
    const P25p2Call* b = findCall(t, 2, 777);
    CHECK(a && a->dst == 1001 && a->group && !a->encrypted, "the clear call on slot 1 is missing or wrong");
    CHECK(b && b->dst == 2002 && b->group && b->encrypted && b->algId == 0x84, "the encrypted call on slot 2 is missing or wrong");
    return testSummary("p25p2_synth");
}
