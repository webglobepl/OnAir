// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Test signals of the x40 modes, group E (see x40_synth.h): CROWD36, FSK200/500, FSK200/1000, GW FSK, GSC, STL link, SCADA.
#include "dect2/x40/x40_synth.h"
#include "dect2/x40/gen/x40_gen4.h"
#include "dect2/x40/gen/x40_gen_rivet.h"
#include "dect2/x40/gen/x40_gen_gsc.h"
#include "dect2/x40/gen/x40_gen_scada.h"
#include "dect2/fm/fm_gen.h"
#include "dect2/x40/x40_rx.h"
#include <memory>

namespace dect2 {
namespace x40 {
namespace {

x40gen::Path pathOf(double off) { x40gen::Path p; p.offsetHz = off; return p; }

std::vector<int> gwText6(const char* s) { std::vector<int> v; for (int i = 0; i < 6; i++) v.push_back(x40gen::gwCode(s[i])); return v; }

// An F06 message: header block 0, block 1 (figure traffic), then n figure blocks (seed 5 in the test of the variant)
std::vector<std::vector<int>> f06Blocks(unsigned seed, int n) {
    std::vector<std::vector<int>> blocks; std::mt19937 r(seed);
    uint8_t h[16] = {}; const int count = n + 3; h[0] = (uint8_t)(count >> 3); h[1] = (uint8_t)(((count & 7) << 5) | 1); h[2] = 0; h[3] = (uint8_t)(2 << 5);
    blocks.push_back(x40gen::f06Block(0, h, seed));
    uint8_t b1[16] = {0x1b}; blocks.push_back(x40gen::f06Block(1, b1, seed + 1));
    for (int i = 0; i < n; i++) {
        int g[14];
        for (int k = 0; k < 12; k++) g[k] = (int)(r() % 1000);
        g[12] = (int)(r() % 10); g[13] = (int)(r() % 10);
        uint8_t d[16]; x40gen::f06Digits(g, d);
        blocks.push_back(x40gen::f06Block(2 + i, d, seed + 10 + (unsigned)i));
    }
    return blocks;
}

// SCADA: Modbus traffic (the test's modbusTraffic) on Bell 202 audio FSK, 8E1
scadagen::Bytes mbReq(int a, int start) { return scadagen::mbReadReq(a, 3, start, 4); }
std::vector<scadagen::Bytes> scadaFrames(int n) {
    std::vector<scadagen::Bytes> v;
    for (int k = 0; k < n / 2; k++) {
        const int a = 1 + k % 3;
        v.push_back(mbReq(a, 100 + k));
        v.push_back(scadagen::mbRegResp(a, 3, {k * 10, 1000 + k, 0x7ABC, k & 1 ? 0xFFFF : 7}));
    }
    return v;
}

} // namespace

bool sceneE(int variant, double fs, Scene& out) {
    switch (variant) {
    case Crowd36: {   // 25 five-letter groups, dial -800 Hz error, 10 dB signal to noise in 3 kHz
        const auto g = x40gen::randomGroups(31, 25, true);
        out.loop = x40gen::crowd36Signal(g, fs, pathOf(-800));
        x40gen::addSnr(out.loop, 10, fs, 3);
        return true;
    }
    case F01: {   // 15 five-figure groups, tones centred at 650 Hz
        const auto g = x40gen::randomGroups(41, 15);
        out.loop = x40gen::f01Signal(g, 650, fs, pathOf(0), false);
        x40gen::addSnr(out.loop, 15, fs, 3);
        return true;
    }
    case F06: {   // header block, figure block 1 and two figure blocks, tones centred at 1100 Hz
        out.loop = x40gen::f06Signal(f06Blocks(5, 2), 1100, fs, pathOf(0), false);
        x40gen::addSnr(out.loop, 15, fs, 3);
        return true;
    }
    case Gw: {    // two channel markers, two text packets and a ship MMSI packet; tones centred at 600 Hz
        const auto mm = x40gen::gwShipMmsi("235012389");
        const std::vector<std::string> b = {x40gen::gwMarker(0xfa), x40gen::gwPacket(2, 0, 106, gwText6("AB12E3")), x40gen::gwPacket(2, 1, 101, mm), x40gen::gwMarker(0xcc), x40gen::gwPacket(2, 0, 106, gwText6("WN,7.<"))};
        out.loop = x40gen::gwSignal(b, 600, fs, pathOf(0));
        x40gen::addSnr(out.loop, 15, fs, 3);
        return true;
    }
    case Gsc: {   // tone, numeric, alphanumeric and voice page at 18 dB signal to noise in 12.5 kHz
        const std::vector<x40gen::GscPage> pages = {
            {954853, 1, x40gen::GscType::Tone, ""},
            {10362, 2, x40gen::GscType::Numeric, "555 1234-99"},
            {123456, 3, x40gen::GscType::Alpha, "CALL THE OFFICE AT 9"},
            {789012, 4, x40gen::GscType::Voice, "", 2.0},
        };
        out.loop = x40gen::gscSignal(x40gen::gscSingle(pages), fs, x40gen::GscPath());
        x40gen::gscNoise(out.loop, 18, fs, 3);
        return true;
    }
    case Stl: {   // a +-60 kHz composite stereo link with RDS (station TESTFM), 45 dB carrier to noise, streamed (8 s at 1 Msps would be 64 MB)
        FmGenConfig c; c.rate = fs; c.cnrDb = 45; c.cfoHz = 0; c.stereo = true; c.rds = true; c.deviationHz = 60000; c.preemphUs = 75;
        c.leftHz = c.rightHz = 1000; c.seed = 1; c.rdsDevKhz = 2;
        auto gen = std::make_shared<FmGenerator>(c);
        out.stream = [gen](uint64_t, size_t n, cf32* o) { gen->generate(o, n, 0.8f); };
        return true;
    }
    case Scada: { // eight Modbus frames on Bell 202 audio FSK (1200 Bd, 8E1), C/N0 75 dB-Hz
        scadagen::Phy p; p.kind = 0; p.markHz = 1200; p.spaceHz = 2200; p.bitRate = 1200; p.fmDevHz = 3000;
        scadagen::Air a; a.fs = fs; a.cn0 = 75;
        std::vector<scadagen::Burst> bursts;
        for (const scadagen::Bytes& f : scadaFrames(8)) { scadagen::Burst b; b.bits = scadagen::uart(f, 1); b.gapAfterSec = 0.04; bursts.push_back(b); }
        out.loop = scadagen::render(p, a, bursts, 0.25, 0.9);
        return true;
    }
    default: return false;
    }
}
} // namespace x40
} // namespace dect2
