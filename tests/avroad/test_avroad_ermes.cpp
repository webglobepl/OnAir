// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// ERMES: the specification's codeword examples, then simulated batches. No real recording exists to our knowledge: simulated only.
#include "avroad_gen.h"
#include "dect2/avroad/avroad_proto.h"
#include "dect2/avroad/avroad_rx.h"
#include "dect2/avroad/avroad_tel.h"
#include <cstdio>

using namespace dect2;
using namespace dect2::avroad;
using namespace avgen;

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

static AvRoadTelemetry run(const std::vector<cf32>& x, double fs) {
    AvRoadReceiver r; r.setVariant(Ermes); r.configure(fs);
    for (size_t i = 0; i < x.size(); i += 4096) r.feed(x.data() + i, std::min<size_t>(4096, x.size() - i));
    std::vector<cf32> tail((size_t)(fs * 0.3)); r.feed(tail.data(), tail.size());
    AvRoadTelemetry t; r.telemetry(t, 0);
    return t;
}


int main() {
    {
        CHECK(ermesEncode(1) == 0b000000000000000001101011001101, "spec example, message 1");
        CHECK(ermesEncode(0x3FFFF) == 0b111111111111111111110001001011, "spec example, all ones");
        uint32_t i; int f = 0;
        CHECK(ermesDecode(ermesEncode(0x12345) ^ (1u << 3) ^ (1u << 20), i, &f) && i == 0x12345 && f == 2, "two errors");
        CHECK(!ermesDecode(ermesEncode(0x12345) ^ (1u << 3) ^ (1u << 20) ^ (1u << 28), i, &f), "three errors detected");
        CHECK(ermesMessageText(2, ermesAlpha("HELLO")) == "HELLO", "alpha text");
    }
    ErmesSystem s; s.country = 40; s.oper = 2; s.area = 5; s.cycle = 12; s.subseq = 3; s.batch = 4; s.ssit = 0; s.ssif = 3 << 11 | 18 << 6 | 21 << 1;
    ErmesMsg m1{0x2ABCD5 & 0x3FFFFF, 2, ermesAlpha("HELLO WORLD")};
    auto digits = [](const std::string& t) { std::vector<uint8_t> b; for (char c : t) { const int v = c - '0'; for (int i = 3; i >= 0; i--) b.push_back((uint8_t)(v >> i & 1)); } while (b.size() % 18) b.push_back((b.size() % 4 == 1 || b.size() % 4 == 0) ? 1 : 0); std::vector<uint32_t> w; for (size_t i = 0; i + 18 <= b.size(); i += 18) { uint32_t v = 0; for (int k = 0; k < 18; k++) v = v << 1 | b[i + (size_t)k]; w.push_back(v); } return w; };
    ErmesMsg m2{0x123454, 1, digits("1234567890")};
    auto mk = [&](double fs, double ppm, double cfo) { std::vector<cf32> x((size_t)(fs * 0.05)); double p = 0; ermesAddWords(x, ermesBatch(s, {1000, 200, 30}, {m1, m2}), fs, 0, p, ppm); x.resize(x.size() + (size_t)(fs * 0.1)); mix(x, cfo, fs); return x; };
    for (double fs : {48000.0, 250000.0, 1000000.0}) for (double cfo : {-1500.0, 0.0, 1200.0}) for (double ppm : {-50.0, 50.0}) {
        AvRoadTelemetry t = run(mk(fs, ppm, cfo), fs);
        bool ok = t.blocksOk == 1 && t.rows.size() == 3;
        CHECK(ok, "fs %.0f cfo %.0f ppm %.0f: batches %llu rows %zu", fs, cfo, ppm, (unsigned long long)t.blocksOk, t.rows.size());
        if (ok) {
            CHECK(t.rows[1].text == "HELLO WORLD" && t.rows[1].id == std::to_string(m1.addr), "message 1: %s %s", t.rows[1].id.c_str(), t.rows[1].text.c_str());
            CHECK(t.rows[0].text.rfind("1234567890", 0) == 0, "message 2: %s", t.rows[0].text.c_str());
            CHECK(t.rows[2].text == "1000 200 30 ", "addresses: %s", t.rows[2].text.c_str());
        }
        bool net = false; for (auto& f : t.facts) if (f.second.find("country 40 operator 2 area 5, cycle 12 subsequence 3 batch E, zone 3 hour 18 day 21") != std::string::npos) net = true;
        CHECK(net, "system information");
    }
    // Last batch of a subsequence (190 codewords), no addresses and empty message partition
    { ErmesSystem z = s; z.batch = 15; std::vector<cf32> x(4800); double p = 0; ermesAddWords(x, ermesBatch(z, {}, {}), 48000, 0, p, 0); x.resize(x.size() + 4800); AvRoadTelemetry t = run(x, 48000); CHECK(t.blocksOk == 1 && t.rows.empty(), "empty last batch: %llu %zu", (unsigned long long)t.blocksOk, t.rows.size()); }
    // Noise sweep in 25 kHz
    {
        printf("ermes snr in 25 kHz:");
        for (double snr : {35.0, 25.0, 20.0, 16.0, 13.0, 10.0}) {
            int got = 0;
            for (unsigned se = 1; se <= 5; se++) { auto x = mk(48000, 0, 300); addNoise(x, snr + 10 * std::log10(48000 / 25000.0), 1, se); got += run(x, 48000).blocksOk == 1; }
            printf(" %.0f dB %d/5", snr, got);
            if (snr >= 20) CHECK(got == 5, "snr %.0f: %d of 5", snr, got);
        }
        printf("\n");
    }
    { std::vector<cf32> x(48000 * 4); addNoise(x, 0, 1, 2); CHECK(run(x, 48000).blocksOk == 0, "noise only"); }
    printf(fails ? "FAILED %d\n" : "all ok\n", fails);
    return fails != 0;
}
