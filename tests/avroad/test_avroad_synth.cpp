// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The test signal of every aviation, rail and road mode (makeModeSynth, engine standards 402 - 413), as the synthetic source plays it: each one is fed to its
// receiver and must be decoded to the made-up content it carries (aircraft and train ids, positions, message text, rotation period), not just detected.
#include "dect2/avroad/avroad_rx.h"
#include "dect2/avroad/avroad_tel.h"
#include "dect2/engine/mode_synth.h"
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

using namespace dect2;
using namespace dect2::avroad;
#include "../common/test_util.h"

static AvRoadTelemetry play(int v, double fs, double secs, double cfo = 0, double snr = 30) {
    SynthConfig sc; sc.snrDb = snr; sc.cfoHz = cfo;
    auto syn = makeModeSynth(402 + v, sc, fs);
    AvRoadTelemetry t;
    if (!syn) { CHECK(false, "%s: no test signal at %.0f Hz", variantName(v), fs); return t; }
    CHECK(std::fabs(syn->sampleRate() - fs) < 1.0, "%s: rate %.0f", variantName(v), syn->sampleRate());
    AvRoadReceiver r; r.setVariant(v); r.setCenterHz(avRoadTuning(v).defMhz * 1e6); r.configure(fs);
    std::vector<cf32> b(65536);
    const size_t total = (size_t)(fs * secs);
    float peak = 0;
    for (size_t done = 0; done < total; done += b.size()) {
        syn->generate(b.data(), b.size());
        for (const cf32& s : b) peak = std::max(peak, std::max(std::fabs(s.real()), std::fabs(s.imag())));
        r.feed(b.data(), b.size());
    }
    CHECK(peak < 1.0f, "%s: peak %.2f is over full scale", variantName(v), peak);
    std::vector<cf32> tail((size_t)(fs * 0.3)); r.feed(tail.data(), tail.size());
    r.telemetry(t, 0);
    return t;
}
static const AvRoadRow* row(const AvRoadTelemetry& t, const std::string& kind, const std::string& id) {
    for (auto& r : t.rows) if (r.kind == kind && (id.empty() || r.id == id)) return &r;
    return nullptr;
}
static std::string fact(const AvRoadTelemetry& t, const char* k) { for (auto& f : t.facts) if (f.first == k) return f.second; return ""; }
static bool near(double a, double b, double tol) { return std::fabs(a - b) <= tol; }

int main() {
    // FANET: two made-up trackers with their position; with a carrier offset and at another rate
    for (double cfo : {0.0, 20e3}) for (double fs : {1e6, 2e6}) {
        auto t = play(Fanet, fs, 1.5, cfo);
        const AvRoadRow* a = row(t, "Tracking", "01:004D"); const AvRoadRow* b = row(t, "Tracking", "01:004E");
        CHECK(a && b && a->hasPos && near(a->lat, 54.0, 0.01) && near(a->lon, 25.0, 0.01) && near(b->lat, 54.1, 0.01), "FANET cfo %.0f fs %.0f: %llu frames, rows %zu", cfo, fs, (unsigned long long)t.blocksOk, t.rows.size());
    }
    // OGN: two trackers, ids and aircraft type
    for (double cfo : {0.0, -15e3}) {
        auto t = play(Ogn, 1e6, 1.5, cfo);
        const AvRoadRow* a = row(t, "Position", "111111 OGN"); const AvRoadRow* b = row(t, "Position", "222222 OGN");
        CHECK(a && b && a->text.find("glider") == 0 && a->hasPos && near(a->lat, 54.0, 0.01) && b->text.find("paraglider") == 0 && near(b->lon, 24.0, 0.01), "OGN cfo %.0f: %llu packets, rows %zu", cfo, (unsigned long long)t.blocksOk, t.rows.size());
    }
    // GBAS: three of eight slots busy, 10 500 symbols per second
    { auto t = play(Gbas, 250e3, 8); CHECK(t.blocksOk >= 20 && t.headline.find("3 of 8") == 0 && t.headline.find("10 500") != std::string::npos, "GBAS: %llu bursts, %s", (unsigned long long)t.blocksOk, t.headline.c_str()); }
    // LDACS, AeroMACS and C-V2X: the receiver finds the numerology (cyclic prefix) and measures the carrier offset
    for (int v : {Ldacs, Aeromacs, Cv2x}) for (double cfo : {0.0, 2000.0}) {
        auto t = play(v, avRoadTuning(v).sampleRate, 0.6, cfo);
        CHECK(t.blocksOk > 0 && !fact(t, "prefix correlation").empty(), "%s cfo %.0f: detections %llu, %s", variantName(v), cfo, (unsigned long long)t.blocksOk, t.headline.c_str());
        if (t.blocksOk && cfo != 0) { double g = 0; sscanf(fact(t, "carrier offset").c_str(), "%lf", &g); CHECK(near(g, cfo, 300), "%s carrier offset %.0f want %.0f", variantName(v), g, cfo); }
        if (v == Aeromacs) CHECK(fact(t, "frame structure").find("bursts") == 0, "AeroMACS frame structure: %s", fact(t, "frame structure").c_str());
    }
    // End of train: two units with their pressure
    for (double fs : {1e6, 250e3}) {
        auto t = play(EotHot, fs, 2.0, 2000);
        const AvRoadRow* a = row(t, "End of train", "12345"); const AvRoadRow* b = row(t, "End of train", "54321");
        CHECK(a && b && a->text.find("90 psi") != std::string::npos && b->text.find("72 psi") != std::string::npos, "EOT fs %.0f: %llu frames, rows %zu", fs, (unsigned long long)t.blocksOk, t.rows.size());
    }
    // DSRC: the broadcast beacon and the private link
    { auto t = play(Dsrc, 4e6, 0.5, 20e3); CHECK(row(t, "Beacon broadcast", "") && row(t, "Private link", ""), "DSRC: %llu frames, rows %zu", (unsigned long long)t.blocksOk, t.rows.size()); }
    // 802.11p: the published BSM example and a CAM
    {
        auto t = play(ItsG5, 10e6, 0.4, 30e3);
        const AvRoadRow* b = row(t, "BSM", "00002894"); const AvRoadRow* c = row(t, "CAM", std::to_string(0xCAFE01));
        CHECK(b && c && b->hasPos && near(b->lat, 40.2364127, 1e-5) && c->hasPos && near(c->lat, 54.68, 1e-5), "ITS-G5: %llu frames, rows %zu", (unsigned long long)t.blocksOk, t.rows.size());
    }
    // ERMES: the alphanumeric message, the numeric one, the addresses and the system information
    {
        auto t = play(Ermes, 1e6, 2.5, 1000);
        const AvRoadRow* m1 = row(t, "Message", std::to_string(0x2ABCD5 & 0x3FFFFF)); const AvRoadRow* ad = row(t, "Addresses", "");
        CHECK(m1 && m1->text == "HELLO WORLD" && ad && ad->text == "1000 200 30 ", "ERMES: %llu batches, rows %zu", (unsigned long long)t.blocksOk, t.rows.size());
        bool net = false; for (auto& f : t.facts) if (f.second.find("country 40 operator 2 area 5, cycle 12 subsequence 3 batch E, zone 3 hour 18 day 21") != std::string::npos) net = true;
        CHECK(net, "ERMES system information");
        bool num = false; for (auto& r : t.rows) if (r.text.rfind("1234567890", 0) == 0) num = true;
        CHECK(num, "ERMES numeric message");
    }
    // Radars: the rotation period, the pulse repetition frequency
    {
        auto t = play(MarineRadar, 2e6, 14);
        double got = 0; const bool ok = sscanf(t.headline.c_str(), "rotation %lf", &got) == 1;
        CHECK(ok && near(got, 1.25, 0.03) && fact(t, "PRF").find("1000 Hz") == 0, "marine radar: %s | PRF %s", t.headline.c_str(), fact(t, "PRF").c_str());
        auto w = play(WeatherRadar, 2e6, 24);
        double g2 = 0; const bool ok2 = sscanf(w.headline.c_str(), "rotation %lf", &g2) == 1;
        CHECK(ok2 && near(g2, 3.0, 0.1) && fact(w, "PRF").find("dual") == 0, "weather radar: %s | PRF %s", w.headline.c_str(), fact(w, "PRF").c_str());
    }
    return testSummary("avroad synth");
}
