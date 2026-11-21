// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The test signal of every extra-link mode (makeModeSynth: standard 602 wfb-ng / OpenHD, 603 with the protocol in modeOpt[0]) as the synthetic source plays it:
// fed to its receiver it must decode to the made-up link (link ids, network ids, device ids, frame counts), not just detect a burst.
#include "dect2/engine/mode_synth.h"
#include "dect2/xlink/xlink_rx.h"
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

using namespace dect2;
#include "../common/test_util.h"

static XlinkTelemetry play(int stdMode, int proto, double fs, double secs, double cfo = 0) {
    SynthConfig sc; sc.modeOpt[0] = proto; sc.cfoHz = cfo;
    auto syn = makeModeSynth(stdMode, sc, fs);
    XlinkTelemetry t;
    if (!syn) { CHECK(false, "std %d proto %d: no test signal at %.0f Hz", stdMode, proto, fs); return t; }
    XlinkReceiver rx; rx.setLogCallback([](const std::string&) {}); rx.setProtocols(proto); rx.configure(fs);
    std::vector<cf32> b(65536);
    float peak = 0;
    for (size_t done = 0; done < (size_t)(fs * secs); done += b.size()) {
        syn->generate(b.data(), b.size());
        for (const cf32& s : b) peak = std::max(peak, std::max(std::fabs(s.real()), std::fabs(s.imag())));
        rx.feed(b.data(), b.size());
    }
    CHECK(peak < 1.0f, "proto %d: peak %.2f is over full scale", proto, peak);
    rx.flush();
    rx.telemetry(t, ~0ull);
    return t;
}
static const XlinkFrame* find(const XlinkTelemetry& t, int proto, const std::string& id) {
    for (const auto& f : t.frames) if (f.proto == proto && (id.empty() || f.id == id)) return &f;
    return nullptr;
}

int main() {
    // wfb-ng and OpenHD: both made-up links of wfb-ng with their data blocks, two OpenHD streams
    {
        auto t = play(602, xlink::WfbNg, 20e6, 0.3, 45e3);
        int nw = 0, no = 0; for (const auto& f : t.frames) { if (f.proto == xlink::WfbNg) nw++; else if (f.proto == xlink::OpenHd) no++; }
        bool linkA = false, linkB = false; for (const auto& l : t.links) { if (l.id == "link 123456 port 1") linkA = true; if (l.id == "link ABCDEF port 16") linkB = true; }
        CHECK(nw >= 14 && no >= 2 && linkA && linkB, "wfb-ng: %d wfb frames, %d openhd, %zu links", nw, no, t.links.size());
    }
    // New Packet Radio: network 3 at 500 kbit/s symbol rate
    { auto t = play(603, xlink::Npr, 4e6, 0.3, 2e3); const XlinkFrame* f = find(t, xlink::Npr, "network 3"); CHECK(f && f->detail.find("500") != std::string::npos, "NPR: %zu frames", t.frames.size()); }
    // WINMOR: the pilot with its four frame-type tones
    { auto t = play(603, xlink::Winmor, 4e6, 2.0, 0); const XlinkFrame* f = find(t, xlink::Winmor, ""); CHECK(f && f->detail.find("tones 1 6 3 4") != std::string::npos, "WINMOR: %zu frames", t.frames.size()); }
    // mioty: the uplink frame of short address 1234 (the frame lasts about 7 s)
    for (double fs : {500e3, 4e6}) { auto t = play(603, xlink::Mioty, fs, 8.0, 0); CHECK(find(t, xlink::Mioty, "short 1234"), "mioty at %.0f: %zu frames", fs, t.frames.size()); }
    // DECT NR+: the type 2 control field of device BEEF in network 42
    { auto t = play(603, xlink::NrPlus, 4e6, 0.3, 0); CHECK(find(t, xlink::NrPlus, "network 42, RD BEEF"), "NR+: %zu frames", t.frames.size()); }
    return testSummary("xlink synth");
}
