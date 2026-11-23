// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// COSPAS-SARSAT second-generation beacons (C/S T.018) on two real over-the-air recordings of issue #397: a normal burst and a self-test burst from the CNES
// system beacons at Toulouse, received about 80 km away with an RTL-SDR (R820T) by Fabrice Morel, F4MLV, ADRASEC 09 (relay station "firmin", 2026-10-26).
// The recordings are 2.4576 Msps ci16 SigMF centred on 406.050 MHz; tests/data/sarsat/sgb_real_*_307k2.s8 are 1.6 s excerpts averaged 8 to 1 (307.2 kHz),
// int8 I/Q, made by tools/make_sgb_excerpt.py. Expected values are those of the reporter's README (decoded independently by his dec406): 23 hex ID, TAC,
// position, the corrected 250 bit message, and the number of bits the BCH repaired (self-test 5, normal 0).
#include "dect2/sarsat/sarsat_gen.h"
#include "dect2/sarsat/sarsat_rx.h"
#include "dect2/sarsat/sarsat_tel.h"
#include "dect2/sarsat/sgb_proto.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>
using namespace dect2;
using namespace dect2::sarsat;
#include "../common/test_util.h"

namespace {

struct Expect {
    const char* file;
    bool selfTest;
    const char* hexId;
    int tac;
    double lat, lon;
    const char* msg63;   // the two left padding bits and the 250 corrected bits
    int corrected;
};

const Expect kCases[] = {
    {"sgb_real_selftest_307k2.s8", true, "9C77FFFA18CF00000000000", 65534, 43.56052, 1.48087, "BFFFA18C38C95C7BF00BD8DE00000000001FFFF0FFFF7FFFEF068A6AEAFB31B", 5},
    {"sgb_real_normal_307k2.s8", false, "9C77FFFE1A7F00000000000", 65535, 43.56049, 1.48080, "3FFFE1A738C95C7BE00BD8BE00000000001FFFF0FFFF7FFFEF0470400A448FD", 0},
};

// rawHex holds the 250 message bits; the reporter's text has two zero bits in front of them
std::string padded63(const std::string& rawHex) {
    std::string bits = "00";
    for (char c : rawHex) {
        const int v = (c >= 'A') ? c - 'A' + 10 : c - '0';
        for (int k = 3; k >= 0; k--) bits.push_back(((v >> k) & 1) ? '1' : '0');
    }
    bits.resize(252, '0');
    std::string s;
    for (size_t i = 0; i < 252; i += 4) s.push_back("0123456789ABCDEF"[(bits[i] - '0') * 8 + (bits[i + 1] - '0') * 4 + (bits[i + 2] - '0') * 2 + (bits[i + 3] - '0')]);
    return s;
}

}  // namespace

int main() {
    for (const Expect& e : kCases) {
        const std::string path = std::string(DECT2_SOURCE_DIR) + "/tests/data/sarsat/" + e.file;
        std::ifstream f(path, std::ios::binary);
        CHECK(f.good(), "cannot open %s", path.c_str());
        if (!f.good()) continue;
        const std::vector<char> raw((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
        const size_t n = raw.size() / 2;
        std::vector<cf32> x(n);
        for (size_t i = 0; i < n; i++) x[i] = cf32((float)(int8_t)raw[2 * i] / 512.f, (float)(int8_t)raw[2 * i + 1] / 512.f);   // 4 x 8-bit counts -> ci16 / 32768
        SarsatReceiver rx;
        rx.configure(307200.0);
        rx.setSignalOffset(-kSgbOffsetHz);   // the recording is centred on 406.050 MHz, the SGB channel
        for (size_t i = 0; i < n; i += 4096) rx.feed(x.data() + i, std::min<size_t>(4096, n - i));
        SarsatTelemetry t;
        rx.telemetry(t, 0);
        printf("%s: %zu messages\n", e.file, t.log.size());
        for (const SarsatEntry& g : t.log) printf("  %s tac %d %s lat %.5f lon %.5f corrected %d cfo %.0f snr %.1f raw %s\n", g.b.hexId.c_str(), g.b.tac, g.b.selfTest ? "self-test" : "normal", g.b.lat, g.b.lon, g.b.corrected, g.cfoHz, g.snrDb, padded63(g.b.rawHex).c_str());
        const SarsatEntry* hit = nullptr;
        for (const SarsatEntry& g : t.log) if (g.b.second && g.b.hexId == e.hexId) { hit = &g; break; }
        CHECK(hit != nullptr, "%s: the 23 hex ID %s was not decoded (%zu messages)", e.file, e.hexId, t.log.size());
        if (!hit) continue;
        const Beacon& b = hit->b;
        CHECK(b.valid && b.second, "%s: not a valid second-generation beacon", e.file);
        CHECK(b.tac == e.tac, "%s: TAC %d, want %d", e.file, b.tac, e.tac);
        CHECK(b.selfTest == e.selfTest, "%s: self-test flag %d", e.file, (int)b.selfTest);
        CHECK(b.country.find("France") != std::string::npos && b.mid == 227, "%s: country '%s' MID %d", e.file, b.country.c_str(), b.mid);
        CHECK(b.hasPos && std::fabs(b.lat - e.lat) < 2e-4 && std::fabs(b.lon - e.lon) < 2e-4, "%s: position %.5f %.5f, want %.5f %.5f", e.file, b.lat, b.lon, e.lat, e.lon);
        CHECK(padded63(b.rawHex) == e.msg63, "%s: message %s", e.file, padded63(b.rawHex).c_str());
        CHECK(b.corrected == e.corrected, "%s: BCH repaired %d bits, want %d", e.file, b.corrected, e.corrected);
        CHECK(t.log.size() == 1, "%s: %zu messages, expected 1", e.file, t.log.size());
    }
    return testSummary("real sgb");
}
