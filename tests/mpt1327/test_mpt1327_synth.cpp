// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// MPT 1327 decodes its own synthetic signal (engine standard 129): system 20001 is read from the control channel system codewords and the group call
// allocation (GTC) to unit 1234 on channel 17 is in the message list.
#include "dect2/mpt1327/mpt1327_engine.h"
#include "../common/test_util.h"
#include "../common/synth_feed.h"
using namespace dect2;

int main() {
    const double rate = mpt1327Tuning().sampleRate;
    MptReceiver rx;
    rx.setSilent(true);
    rx.configure(rate);
    rx.setSignalOffset(-mpt1327Tuning().tuneOffsetHz);
    rx.setCenterHz(170e6);
    CHECK(synthtest::play(129, rate, 10.0, [&](const cf32* p, size_t n) { rx.feed(p, n); }), "no synthetic signal at %.0f Hz", rate);
    MptTelemetry t;
    CHECK(rx.telemetry(t, 0), "no telemetry");
    CHECK(t.sysId == 20001, "system id %d", t.sysId);
    CHECK(t.good >= 12, "only %llu good codewords", (unsigned long long)t.good);
    CHECK(t.messages >= 12, "only %llu messages", (unsigned long long)t.messages);
    bool gtc = false, ack = false;
    for (const auto& r : t.rows) {
        gtc |= r.type == "GTC" && r.channel == 17 && r.called.find("1234") != std::string::npos;
        ack |= r.type == "ACK";
    }
    CHECK(gtc, "the GTC to 1234 on channel 17 is not in the %zu rows", t.rows.size());
    CHECK(ack, "no ACK among the %zu rows", t.rows.size());
    return testSummary("mpt1327_synth");
}
