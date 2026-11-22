// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The test signal of every RC and mesh link mode (makeModeSynth, engine standard 362, protocol in modeOpt[0]) as the synthetic source plays it: fed to the
// receiver with only that protocol on, it must decode to the made-up transmitter's content (ids, hop plan, channel values, position), not just detect a burst.
#include "dect2/engine/mode_synth.h"
#include "dect2/rclink/rc_proto.h"
#include "dect2/rclink/rc_rx.h"
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

using namespace dect2;
using namespace dect2::rclink;
#include "../common/test_util.h"

static RcTelemetry play(int proto, double fs, double secs, double centreHz, double cfo = 0) {
    SynthConfig sc; sc.modeOpt[0] = proto; sc.cfoHz = cfo;
    auto syn = makeModeSynth(362, sc, fs);
    RcTelemetry t;
    if (!syn) { CHECK(false, "%s: no test signal at %.0f Hz", protoName(proto), fs); return t; }
    RcLinkReceiver rx; rx.setProtocols(proto); rx.configure(fs); rx.setCenterHz(centreHz);
    std::vector<cf32> b(65536);
    float peak = 0;
    for (size_t done = 0; done < (size_t)(fs * secs); done += b.size()) {
        syn->generate(b.data(), b.size());
        for (const cf32& s : b) peak = std::max(peak, std::max(std::fabs(s.real()), std::fabs(s.imag())));
        rx.feed(b.data(), b.size());
    }
    CHECK(peak < 1.0f, "%s: peak %.2f is over full scale", protoName(proto), peak);
    rx.flush();
    rx.telemetry(t, ~0ull);
    return t;
}
static const RcFrame* find(const RcTelemetry& t, const char* type, const std::string& id = "") {
    for (const auto& f : t.frames) if (f.type == type && (id.empty() || f.id == id)) return &f;
    return nullptr;
}

int main() {
    // Reticulum: an announce whose signature checks
    for (double cfo : {0.0, 900.0}) {
        auto t = play(Reticulum, 2e6, 7, 868e6, cfo);
        const RcFrame* a = find(t, "ANNOUNCE");
        CHECK(a && a->id.size() == 32 && a->detail.find("single") == 0, "Reticulum cfo %.0f: %zu frames, %llu preambles", cfo, t.frames.size(), (unsigned long long)t.loraPreambles);
    }
    // ExpressLRS: the SYNC frame of a link (id from the made-up binding phrase, hop, nonce, rate index) and the RC frames after it
    {
        const auto uid = elrsUidFromPhrase("onair test");
        char id[8]; snprintf(id, sizeof id, "%02X%02X", uid[4], uid[5]);
        auto t = play(Elrs, 2.4e6, 2.5, 866.425e6, 500);
        const RcFrame* s = find(t, "SYNC", id);
        CHECK(s && s->detail == "hop 5, nonce 42, rate index 3" && find(t, "RC or link stats", id), "ExpressLRS: %zu frames, %llu preambles, %llu bad", t.frames.size(), (unsigned long long)t.loraPreambles, (unsigned long long)t.blocksBad);
    }
    // MAVLink on a SiK radio: the position message and the device on the table
    {
        auto t = play(Sik, 8e6, 1.0, 433.92e6, 5e3);
        bool dev = false; for (const auto& d : t.devices) if (d.hasPos && std::fabs(d.lat - 54.6872) < 1e-5 && std::fabs(d.lon - 25.2797) < 1e-5) dev = true;
        CHECK(find(t, "GLOBAL_POSITION_INT") && dev, "MAVLink: %zu frames, %zu devices", t.frames.size(), t.devices.size());
    }
    // FrSky: the D8 channel packet of transmitter 4321 and a D16 frame
    {
        auto t = play(Frsky, 8e6, 1.0, 2440e6, 10e3);
        CHECK(find(t, "D8 channels", "4321") && find(t, "D16 frame"), "FrSky: %zu frames", t.frames.size());
    }
    // FlySky: both layouts
    { auto t = play(Flysky, 8e6, 1.0, 2440e6, -10e3); CHECK(find(t, "AFHDS channels") && find(t, "AFHDS 2A channels"), "FlySky: %zu frames", t.frames.size()); }
    // Futaba S-FHSS: transmitter id, hop channel, hop code, the four channel values
    {
        auto t = play(Sfhss, 4e6, 1.0, 2440e6, 20e3);
        const RcFrame* f = find(t, "S-FHSS channels", "BC11");
        CHECK(f && f->detail.find("CH1-4: 1520 1300 1900 1100, hop channel 7, hop code 11") == 0, "S-FHSS: %zu frames: %s", t.frames.size(), f ? f->detail.c_str() : "none");
    }
    // Spektrum DSMX: transmitter id bytes and the channel values, the hop channel told it from DSM2
    {
        auto t = play(Dsm, 8e6, 1.0, 2440e6, 0);
        const RcFrame* f = find(t, "DSMX channels", "5679");
        CHECK(f && f->detail.find("ch2 342 ch6 1024 ch3 1706") == 0, "Spektrum: %zu frames: %s", t.frames.size(), f ? f->detail.c_str() : "none");
    }
    return testSummary("rclink synth");
}
