// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// LTR decodes its own synthetic signal (engine standard 131): the six control words the generator sends all come out as the right talkgroups, and no
// word that was not sent is listed.
#include "dect2/ltr/ltr_proto.h"
#include "dect2/ltr/ltr_rx.h"
#include "dect2/ltr/ltr_tel.h"
#include <set>
#include <string>
#include "../common/test_util.h"
#include "../common/synth_feed.h"
using namespace dect2;

int main() {
    const double rate = ltrTuning().sampleRate;
    LtrReceiver rx;
    rx.configure(rate);
    rx.setSignalOffset(-ltrTuning().tuneOffsetHz);
    CHECK(synthtest::play(131, rate, 8.0, [&](const cf32* p, size_t n) { rx.feed(p, n); }), "no synthetic signal at %.0f Hz", rate);
    LtrTelemetry t;
    CHECK(rx.telemetry(t, 0), "no telemetry");
    std::set<std::string> want;
    const int w[6][6] = {{0, 3, 3, 17, 5, 0x2A}, {0, 5, 1, 101, 7, 0x11}, {1, 12, 12, 254, 2, 0x5C}, {0, 0, 8, 255, 9, 0x03}, {0, 7, 2, 33, 20, 0x71}, {0, 19, 19, 200, 1, 0x40}};
    for (const auto& r : w) { ltr::Word x; x.area = r[0]; x.gotoCh = r[1]; x.home = r[2]; x.id = r[3]; x.freeCh = r[4]; x.chk = ltr::checksum(x); want.insert(ltr::talkgroup(x)); }
    std::set<std::string> got;
    int stray = 0;
    for (const auto& m : t.messages) { got.insert(m.talkgroup); if (!want.count(m.talkgroup)) stray++; }
    int found = 0;
    for (const auto& s : want) found += got.count(s) ? 1 : 0;
    CHECK(found == (int)want.size(), "%d of %zu words found", found, want.size());
    CHECK(stray == 0, "%d words that were not sent", stray);
    CHECK(t.blocksOk >= 12, "only %llu good words", (unsigned long long)t.blocksOk);
    return testSummary("ltr_synth");
}
