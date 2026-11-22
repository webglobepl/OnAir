// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// EDACS decodes its own synthetic signal (engine standard 132, the one the app's synthetic source and the QA sweep play): the control channel is found, the
// site broadcast gives site 5 and control LCN 1, and the group call assignment (group 777, unit 4321) is in the talkgroup list.
#include "dect2/edacs/edacs_rx.h"
#include "dect2/edacs/edacs_tel.h"
#include "../common/test_util.h"
#include "../common/synth_feed.h"
using namespace dect2;

int main() {
    const double rate = edacsTuning().sampleRate;
    EdacsReceiver rx;
    rx.setSilent(true);
    rx.configure(rate);
    rx.setSignalOffset(-edacsTuning().tuneOffsetHz);
    CHECK(synthtest::play(132, rate, 10.0, [&](const cf32* p, size_t n) { rx.feed(p, n); }), "no synthetic signal at %.0f Hz", rate);
    EdacsTelemetry t;
    CHECK(rx.telemetry(t, 0), "no telemetry");
    CHECK(t.blocksOk > 100, "only %llu good frames in 10 s", (unsigned long long)t.blocksOk);
    CHECK(t.siteValid && t.siteId == 5, "site %d valid %d", t.siteId, (int)t.siteValid);
    CHECK(t.controlLcn == 1, "control LCN %d", t.controlLcn);
    bool tg = false;
    for (const auto& g : t.talkgroups) tg |= g.gid == 777 && g.lastLid == 4321;
    CHECK(tg, "group 777 from unit 4321 not heard (%zu talkgroups)", t.talkgroups.size());
    return testSummary("edacs_synth");
}
