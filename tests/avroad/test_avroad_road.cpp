// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// 802.11p, DSRC framing, GBAS bursts. The BSM layout is checked against a published example; signals are simulated only.
#include "avroad_gen.h"
#include "dect2/avroad/avroad_proto.h"
#include "dect2/avroad/avroad_rx.h"
#include "dect2/avroad/avroad_tel.h"
#include "dect2/wifi/wifi_ofdm.h"
#include <cstdio>

using namespace dect2;
using namespace dect2::avroad;
using namespace avgen;

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

static AvRoadTelemetry run(int v, const std::vector<cf32>& x, double fs) {
    AvRoadReceiver r; r.setVariant(v); r.configure(fs);
    for (size_t i = 0; i < x.size(); i += 65536) r.feed(x.data() + i, std::min<size_t>(65536, x.size() - i));
    std::vector<cf32> tail((size_t)(fs * 0.3)); r.feed(tail.data(), tail.size());
    AvRoadTelemetry t; r.telemetry(t, 0);
    return t;
}
static std::vector<uint8_t> unhex(const char* s) { std::vector<uint8_t> v; for (; s[0] && s[1]; s += 2) { unsigned b; sscanf(s, "%2x", &b); v.push_back((uint8_t)b); } return v; }

namespace ofdm = dect2::wifi::ofdm;



static void testIts() {
    const std::vector<uint8_t> real = unhex("0014251200000A252F24E6D03FEF9CCC88740D5F7FFFFFFFF098D5F0FDFA1FA1007FFF00004B1090");
    Bsm b; CHECK(bsmParse(real.data(), real.size(), b), "the published BSM example parses");
    CHECK(b.msgCnt == 72 && b.id == 0x2894 && b.lat == 402364127 && b.lon == -833667351 && b.elev == 2750, "published BSM: count %d id %X lat %d lon %d elev %d", b.msgCnt, b.id, b.lat, b.lon, b.elev);
    CHECK(b.heading == 22000, "published BSM heading %d", b.heading);
    std::vector<uint8_t> wsm = {0x03, 0x00, 0x20, 0x00, (uint8_t)(real.size())};  // version 3, TPID, PSID, a length
    wsm.insert(wsm.end(), real.begin(), real.end());
    const auto bsmF = dataFrame(0x88DC, wsm);
    const auto camF = dataFrame(0x8947, [] { std::vector<uint8_t> g(40, 0x11); auto c = cam(0xCAFE01, 54.68, 25.28); g.insert(g.end(), c.begin(), c.end()); return g; }());
    { Cam c; auto v = cam(77, -12.3, 45.6); CHECK(camParse(v.data() + 4, v.size() - 4, c) && c.station == 77 && std::abs(c.lat - (-123000000)) <= 2 && std::abs(c.lon - 456000000) <= 2, "CAM parse %u %d %d", c.station, c.lat, c.lon); }
    for (bool qpsk : {true, false}) for (double fs : {10e6, 20e6}) for (double cfo : {0.0, 40e3}) {
        auto x = itsScene(10e6, {bsmF, camF}, qpsk, cfo, 30, 3);
        if (fs != 10e6) { std::vector<cf32> up(x.size() * 2); for (size_t i = 0; i < x.size(); i++) { up[2 * i] = x[i]; up[2 * i + 1] = x[i]; } x = up; }
        AvRoadTelemetry t = run(ItsG5, x, fs);
        CHECK(t.blocksOk == 2 && t.rows.size() == 2, "qpsk %d fs %.0f cfo %.0f: %llu", qpsk, fs, cfo, (unsigned long long)t.blocksOk);
        if (t.rows.size() == 2) {
            CHECK(t.rows[1].kind == "BSM" && t.rows[1].id == "00002894" && t.rows[1].hasPos && std::fabs(t.rows[1].lat - 40.2364127) < 1e-6, "BSM row %s %s %f", t.rows[1].kind.c_str(), t.rows[1].id.c_str(), t.rows[1].lat);
            CHECK(t.rows[0].kind == "CAM" && t.rows[0].id == std::to_string(0xCAFE01) && std::fabs(t.rows[0].lat - 54.68) < 1e-6, "CAM row %s %f", t.rows[0].kind.c_str(), t.rows[0].lat);
        }
    }
    {
        printf("its snr in 10 MHz (QPSK 1/2):");
        for (double snr : {20.0, 12.0, 8.0, 6.0, 4.0, 2.0}) {
            int got = 0;
            for (unsigned s = 1; s <= 8; s++) got += (int)run(ItsG5, itsScene(10e6, {bsmF}, true, 2000, snr, s), 10e6).blocksOk;
            printf(" %.0f dB %d/8", snr, got);
            if (snr >= 8) CHECK(got == 8, "snr %.0f: %d/8", snr, got);
        }
        printf("\n");
    }
    { std::vector<cf32> x(10000000 / 2); addNoise(x, 0, 1, 2); CHECK(run(ItsG5, x, 10e6).blocksOk == 0, "noise"); }
}

static void testDsrc() {
    std::vector<uint8_t> bcast = {0xFF, 0xFF, 0xFF, 0xFF, 0x03, 0x50, 0x12, 0x34, 0x56, 0xF8, 0xF8, 0xF8, 0x01};
    std::vector<uint8_t> priv = {0x10, 0x22, 0x31, 0x03, 0xAB, 0xCD, 0x7E, 0xFE, 0xFF, 0xFF};      // data that needs stuffing and a flag pattern inside
    { DsrcFrame d; std::vector<uint8_t> v = priv; uint16_t c = dsrcFcs(v.data(), v.size()); v.push_back((uint8_t)c); v.push_back((uint8_t)(c >> 8)); CHECK(dsrcFrame(v.data(), v.size(), d) && !d.broadcast && d.bytes == priv.size(), "frame"); v[2] ^= 1; CHECK(!dsrcFrame(v.data(), v.size(), d), "FCS catches a bit"); }
    for (double fs : {4e6, 8e6, 5e6}) for (double cfo : {0.0, 50e3}) {
        auto x = dsrcScene(fs, {bcast, priv}, 25, cfo, 2);
        AvRoadTelemetry t = run(Dsrc, x, fs);
        CHECK(t.blocksOk == 2 && t.rows.size() == 2, "fs %.0f cfo %.0f: %llu", fs, cfo, (unsigned long long)t.blocksOk);
        if (t.rows.size() == 2) { CHECK(t.rows[1].kind == "Beacon broadcast" && t.rows[0].kind == "Private link", "kinds"); CHECK(t.rows[0].text.find("31") == std::string::npos || t.rows[0].text.find("private") != std::string::npos, "no identifier shown: %s", t.rows[0].text.c_str()); }
    }
    {
        printf("dsrc snr (carrier to noise in the sample rate):");
        for (double snr : {25.0, 18.0, 14.0, 12.0, 10.0}) { int got = 0; for (unsigned s = 1; s <= 8; s++) got += (int)run(Dsrc, dsrcScene(4e6, {bcast}, snr, 2000, s), 4e6).blocksOk; printf(" %.0f dB %d/8", snr, got); if (snr >= 18) CHECK(got == 8, "snr %.0f %d", snr, got); }
        printf("\n");
    }
    { std::vector<cf32> x(4000000); addNoise(x, 0, 1, 7); CHECK(run(Dsrc, x, 4e6).blocksOk == 0, "noise"); }
    // Low modulation depth (EN 12253 allows less than full)
    { auto x = dsrcScene(4e6, {bcast}, 30, 0, 2, 0.5); CHECK(run(Dsrc, x, 4e6).blocksOk == 1, "modulation depth 50%%"); }
}

static void testGbas() {
    double fs = 250000;
    auto x = gbasScene(fs, {1, 3, 5}, 10, 500, 20, 2);
    AvRoadTelemetry t = run(Gbas, x, fs);
    CHECK(t.blocksOk >= 25, "bursts %llu", (unsigned long long)t.blocksOk);
    CHECK(t.headline.find("3 of 8") == 0, "%s", t.headline.c_str());
    CHECK(t.headline.find("10 500") != std::string::npos, "symbol rate: %s", t.headline.c_str());
    x = gbasScene(fs, {0, 1, 2, 3, 4, 5, 6, 7}, 6, 0, 15, 3); t = run(Gbas, x, fs);
    CHECK(t.headline.find("8 of 8") == 0, "%s", t.headline.c_str());
    { std::vector<cf32> nn((size_t)(fs * 3)); addNoise(nn, 0, 1, 4); CHECK(run(Gbas, nn, fs).blocksOk == 0, "noise"); }
}

int main() {
    testIts(); testDsrc(); testGbas();
    printf(fails ? "FAILED %d\n" : "all ok\n", fails);
    return fails != 0;
}
