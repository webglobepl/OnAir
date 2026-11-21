// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The built-in synthetic signals of x40 variants 0 - 14 (RcPpm .. VlfMsk), played through the receiver the way the engine does: each must decode to specific content.
#include "x40_synth_check.h"
#include "dect2/x40/gen/x40_gen2.h"
#include "dect2/x40/x40_synth.h"
#include <cmath>
#include <cstring>
using namespace synthchk;

static double afterNum(const std::string& s, const char* w) { const auto p = s.find(w); return p == std::string::npos ? -1 : atof(s.c_str() + p + strlen(w)); }
// the seconds of one pass of the scene (for the scenes that carry a list of events once)
static double loopSeconds(int variant) {
    x40::Scene sc; const double fs = x40Tuning(variant).sampleRate;
    if (!x40::makeScene(variant, fs, sc) || sc.loop.empty()) return 0;
    return (double)sc.loop.size() / fs;
}
static void done(const char* name, int before, const X40Telemetry& t) { if (g_fails != before) { printf("  (%s)\n", name); listFacts(t); } }

int main() {
    int b;
    {   // 0 RcPpm: five channels 1.0 .. 2.0 ms
        b = g_fails; X40Telemetry t; if (play(x40::RcPpm, 1.0, t)) {
            SYN_CHECK(t.blocksOk >= 30, "rcppm: %llu good frames", (unsigned long long)t.blocksOk);
            SYN_CHECK(!t.rows.empty() && t.rows[0].id == "5 ch", "rcppm: row id '%s'", t.rows.empty() ? "" : t.rows[0].id.c_str());
            SYN_CHECK(std::fabs(factNum(t, "channel 5") - 2.0) < 0.02, "rcppm: channel 5 = %.3f", factNum(t, "channel 5"));
            SYN_CHECK(std::fabs(factNum(t, "channel 1") - 1.0) < 0.02, "rcppm: channel 1 = %.3f", factNum(t, "channel 1"));
            SYN_CHECK(std::fabs(factNum(t, "channel 3") - 1.5) < 0.02, "rcppm: channel 3 = %.3f", factNum(t, "channel 3"));
            done("rcppm", b, t); }
    }
    {   // 1 Uvb76: buzz every 2.4 s, 1.2 s long
        b = g_fails; X40Telemetry t; if (play(x40::Uvb76, 40.0, t)) {
            SYN_CHECK(std::fabs(factNum(t, "buzz rate") - 25.0) < 0.6, "uvb76: buzz rate %.2f want 25", factNum(t, "buzz rate"));
            SYN_CHECK(std::fabs(factNum(t, "buzz length") - 1.2) < 0.12, "uvb76: buzz length %.2f want 1.2", factNum(t, "buzz length"));
            done("uvb76", b, t); }
    }
    {   // 2 Graves: carrier 150 Hz, two echoes, the first at +420 Hz
        b = g_fails; X40Telemetry t; if (play(x40::Graves, 22.0, t)) {
            const int got = countKind(t, "Meteor echo");
            SYN_CHECK(got == 2, "graves: %d echoes want 2", got);
            SYN_CHECK(std::fabs(t.cfoHz - 150.0) < 4.0, "graves: carrier %.1f want 150", t.cfoHz);
            if (got == 2) { const double d = atof(t.rows.back().id.c_str()); SYN_CHECK(std::fabs(d - 420.0) < 12.0, "graves: first echo Doppler %.0f want 420", d); }
            done("graves", b, t); }
    }
    {   // 3 Jove: two short, two long bursts
        b = g_fails; X40Telemetry t; if (play(x40::Jove, 60.0, t)) {
            const int s = countKind(t, "Short burst"), l = countKind(t, "Long burst");
            SYN_CHECK(s == 2 && l == 2, "jove: %d short %d long, want 2 and 2", s, l);
            done("jove", b, t); }
    }
    {   // 4 Beacon: steady, 180 Hz off centre
        b = g_fails; X40Telemetry t; if (play(x40::Beacon, 40.0, t)) {
            std::string cls = "none"; for (auto& r : t.rows) if (r.kind == "Path change") { cls = r.id; break; }
            SYN_CHECK(cls == "steady", "beacon: class '%s' want steady", cls.c_str());
            SYN_CHECK(std::fabs(t.cfoHz - 180.0) < 3.0, "beacon: line offset %.1f want 180", t.cfoHz);
            done("beacon", b, t); }
    }
    {   // 5 Em4100: tag 0123456789
        b = g_fails; X40Telemetry t; if (play(x40::Em4100, 2.0, t)) {
            int n = 0; bool has = false; for (auto& r : t.rows) if (r.kind == "Tag") { n++; if (r.id == "0123456789") has = true; }
            SYN_CHECK(has, "em4100: tag 0123456789 not read (%d tag rows)", n);
            SYN_CHECK(n == 1, "em4100: %d tag rows want 1", n);
            done("em4100", b, t); }
    }
    {   // 6 UhfRfid: the eight reader commands, each once, with their content
        b = g_fails; X40Telemetry t; const double d = loopSeconds(x40::UhfRfid); if (d > 0 && play(x40::UhfRfid, d, t)) {
            static const char* kinds[] = {"Query", "ACK", "QueryRep", "QueryAdjust", "NAK", "Select", "Req_RN", "Read"};
            for (auto k : kinds) SYN_CHECK(countKind(t, k) == 1, "uhfrfid: %d '%s' rows want 1", countKind(t, k), k);
            SYN_CHECK(t.rows.size() == 8, "uhfrfid: %zu rows want 8", t.rows.size());
            for (auto& r : t.rows) {
                if (r.kind == "Query") SYN_CHECK(r.id == "Q=4 S2" && r.text.find("Miller 4") != std::string::npos && r.text.find("16 slots") != std::string::npos && r.text.find("target B") != std::string::npos, "uhfrfid: query %s | %s", r.id.c_str(), r.text.c_str());
                if (r.kind == "ACK") SYN_CHECK(r.id == "BEEF", "uhfrfid: ack %s", r.id.c_str());
                if (r.kind == "Req_RN") SYN_CHECK(r.id == "1234", "uhfrfid: req_rn %s", r.id.c_str());
                if (r.kind == "Select") SYN_CHECK(r.text.find("1010011100110101") != std::string::npos && r.text.find("from bit 32") != std::string::npos, "uhfrfid: select %s", r.text.c_str());
                if (r.kind == "Read") SYN_CHECK(r.text.find("4 words") != std::string::npos && r.text.find("User") != std::string::npos && r.text.find("A5A5") != std::string::npos, "uhfrfid: read %s", r.text.c_str());
            }
            done("uhfrfid", b, t); }
        else if (d <= 0) { printf("FAIL: uhfrfid scene has no loop\n"); g_fails++; }
    }
    {   // 7 Qi: nine packets with their content
        b = g_fails; X40Telemetry t; const double d = loopSeconds(x40::Qi); if (d > 0 && play(x40::Qi, d, t)) {
            auto find = [&](const char* id, const char* frag) { for (auto& r : t.rows) if (r.id == id && r.text.find(frag) != std::string::npos) return true; return false; };
            SYN_CHECK(t.rows.size() == 9, "qi: %zu packets want 9", t.rows.size());
            SYN_CHECK(find("Signal strength", "160"), "qi: signal strength");
            SYN_CHECK(find("End power transfer", "charge complete"), "qi: end power transfer");
            SYN_CHECK(find("Control error", "-10"), "qi: control error");
            SYN_CHECK(find("Received power", "80"), "qi: received power");
            SYN_CHECK(find("Charge status", "100 %"), "qi: charge status");
            SYN_CHECK(find("Power control hold-off", "10 ms"), "qi: hold-off");
            SYN_CHECK(find("Configuration", "power class 0, maximum power value 12"), "qi: configuration");
            SYN_CHECK(find("Identification", "version 1.1") && find("Identification", "manufacturer code 001D") && find("Identification", "12345678"), "qi: identification");
            done("qi", b, t); }
        else if (d <= 0) { printf("FAIL: qi scene has no loop\n"); g_fails++; }
    }
    {   // 8 FmMon: stereo, pilot, RDS, SCA
        b = g_fails; X40Telemetry t; if (play(x40::FmMon, 6.0, t)) {
            x40gen::Fm f; f.sca67 = 4000; f.sca92 = 3000; f.offsetHz = 12000; (void)x40gen::fmStation(f, 250000.0, 6.0);   // f.peakHz of the scene's own multiplex
            const double pk = factNum(t, "peak deviation") * 1000; SYN_CHECK(std::fabs(pk - f.peakHz) < 0.15 * f.peakHz, "fmmon: peak %.0f want %.0f", pk, f.peakHz);
            const double pil = factNum(t, "pilot 19 kHz") * 1000; SYN_CHECK(std::fabs(pil - 7500) < 400, "fmmon: pilot %.0f", pil);
            const double rds = factNum(t, "RDS 57 kHz") * 1000; SYN_CHECK(std::fabs(rds - 2000) < 350, "fmmon: rds %.0f", rds);
            const double lmr = factNum(t, "stereo (L-R) band") * 1000; SYN_CHECK(std::fabs(lmr - 15000 / std::sqrt(2.0)) < 900, "fmmon: L-R %.0f", lmr);
            const double aud = factNum(t, "audio (L+R)") * 1000; SYN_CHECK(std::fabs(aud - std::hypot(30000, 12000)) < 6000 && aud > 25000, "fmmon: audio %.0f", aud);
            const double o = factNum(t, "carrier offset") * 1000; SYN_CHECK(std::fabs(o - 12000) < 1200, "fmmon: offset %.0f want 12000", o);
            SYN_CHECK(factStr(t, "RDS 57 kHz").find("present") != std::string::npos, "fmmon: RDS '%s'", factStr(t, "RDS 57 kHz").c_str());
            SYN_CHECK(factStr(t, "SCA 67 / 92 kHz").find("absent") == std::string::npos, "fmmon: SCA '%s'", factStr(t, "SCA 67 / 92 kHz").c_str());
            SYN_CHECK(t.headline.rfind("stereo", 0) == 0, "fmmon: headline '%s'", t.headline.c_str());
            done("fmmon", b, t); }
    }
    {   // 9 AmMon: 50 % + 20 % modulation, 350 Hz off centre
        b = g_fails; X40Telemetry t; if (play(x40::AmMon, 5.0, t)) {
            SYN_CHECK(std::fabs(factNum(t, "modulation (RMS, as a sine)") - 53.9) < 3.0, "ammon: modulation %.1f want 53.9", factNum(t, "modulation (RMS, as a sine)"));
            SYN_CHECK(std::fabs(factNum(t, "carrier offset") - 350.0) < 1.5, "ammon: offset %.2f want 350", factNum(t, "carrier offset"));
            const std::string pn = factStr(t, "positive / negative peaks"); const auto sl = pn.find('/');
            const double pos = atof(pn.c_str() + 1), neg = sl == std::string::npos ? -999 : std::fabs(atof(pn.c_str() + sl + 1));
            SYN_CHECK(std::fabs(pos - 69) < 6 && std::fabs(neg - 69) < 6, "ammon: peaks '%s'", pn.c_str());
            SYN_CHECK(factNum(t, "over-modulation") < 0.1, "ammon: over-modulation '%s'", factStr(t, "over-modulation").c_str());
            SYN_CHECK(factStr(t, "mains hum") == "none seen", "ammon: hum '%s'", factStr(t, "mains hum").c_str());
            const double bw = afterNum(factStr(t, "audio bandwidth"), "below ");
            SYN_CHECK(bw > 3.2 && bw < 4.5, "ammon: audio bandwidth %.2f ('%s')", bw, factStr(t, "audio bandwidth").c_str());
            done("ammon", b, t); }
    }
    {   // 10 PlNoise: impulses at 100 Hz = twice the 50 Hz mains
        b = g_fails; X40Telemetry t; if (play(x40::PlNoise, 20.0, t)) {
            int n = 0; std::string f; for (auto& r : t.rows) if (r.kind == "Pattern" && r.id != "gone") { n++; f = r.id + " | " + r.text; }
            SYN_CHECK(n == 1 && f.find("twice the 50 Hz") != std::string::npos && std::fabs(atof(f.c_str()) - 100.0) < 0.65, "plnoise: %d pattern rows, '%s'", n, f.c_str());
            done("plnoise", b, t); }
    }
    {   // 11 Radar: constant PRI 1 ms, 2 us pulses, 180 kHz inside the pulse
        b = g_fails; X40Telemetry t; if (play(x40::Radar, 6.0, t)) {
            SYN_CHECK(factStr(t, "PRI type") == "constant PRI", "radar: PRI type '%s'", factStr(t, "PRI type").c_str());
            SYN_CHECK(std::fabs(factNum(t, "PRI") - 1000.0) < 10.0, "radar: PRI '%s' want 1000 us", factStr(t, "PRI").c_str());
            SYN_CHECK(std::fabs(factNum(t, "pulse width (half power)") - 2.0) < 0.35 * 2.0 + 0.15, "radar: pulse width '%s' want 2 us", factStr(t, "pulse width (half power)").c_str());
            SYN_CHECK(std::fabs(factNum(t, "frequency inside the pulse") - 180.0) < 25.0, "radar: frequency inside the pulse '%s' want 180", factStr(t, "frequency inside the pulse").c_str());
            int e = 0; for (auto& r : t.rows) if (r.kind == "Emitter" && r.id != "gone") e++;
            SYN_CHECK(e == 1, "radar: %d emitter rows want 1", e);
            done("radar", b, t); }
    }
    {   // 12 GnssJam: swept interferer, 12 us period, 1.96 MHz range
        b = g_fails; X40Telemetry t; if (play(x40::GnssJam, 4.0, t)) {
            SYN_CHECK(factStr(t, "state").rfind("swept", 0) == 0, "gnssjam: state '%s'", factStr(t, "state").c_str());
            const double range = factNum(t, "sweep range"), period = factNum(t, "sweep period");
            SYN_CHECK(std::fabs(range - 1.96) < 0.2 * 1.96, "gnssjam: sweep range %.2f want 1.96 MHz", range);
            SYN_CHECK(std::fabs(period - 12.0) < 1.0, "gnssjam: sweep period %.2f want 12 us", period);
            done("gnssjam", b, t); }
    }
    {   // 13 Passband: six signals named, each with its class
        b = g_fails; X40Telemetry t; if (play(x40::Passband, 22.0, t)) {
            auto classAt = [&](double khz) { std::string c; for (auto& r : t.rows) if (r.kind == "Signal" && std::fabs(atof(r.id.c_str()) - khz) < 0.5) c = r.text.substr(0, r.text.find(':')); return c; };
            SYN_CHECK(classAt(10) == "unmodulated carrier", "passband: 10 kHz '%s'", classAt(10).c_str());
            SYN_CHECK(classAt(-6) == "CW (keyed)", "passband: -6 kHz '%s'", classAt(-6).c_str());
            SYN_CHECK(classAt(4) == "narrow data (PSK / FSK)", "passband: 4 kHz '%s'", classAt(4).c_str());
            SYN_CHECK(classAt(-1.5) == "SSB / voice-like", "passband: -1.5 kHz '%s'", classAt(-1.5).c_str());
            SYN_CHECK(classAt(-16) == "wideband steady signal (FM or high-rate data)", "passband: -16 kHz '%s'", classAt(-16).c_str());
            SYN_CHECK(classAt(17) == "CW (keyed)", "passband: 17 kHz '%s'", classAt(17).c_str());
            const int n = countKind(t, "Signal"); SYN_CHECK(n == 6, "passband: %d signal rows want 6", n);
            done("passband", b, t); }
    }
    {   // 14 VlfMsk: 200 bit/s, carrier 30 Hz from 24.0 kHz = NAA
        b = g_fails; X40Telemetry t; if (play(x40::VlfMsk, 40.0, t)) {
            SYN_CHECK(factStr(t, "state").rfind("MSK", 0) == 0, "vlfmsk: state '%s'", factStr(t, "state").c_str());
            SYN_CHECK(std::fabs(factNum(t, "bit rate") - 200.0) < 2.5, "vlfmsk: bit rate '%s' want 200", factStr(t, "bit rate").c_str());
            SYN_CHECK(std::fabs(factNum(t, "carrier") - 30.0) < 4.0, "vlfmsk: carrier '%s' want 30", factStr(t, "carrier").c_str());
            SYN_CHECK(factStr(t, "carrier near the listed").find("NAA") != std::string::npos, "vlfmsk: station hint '%s'", factStr(t, "carrier near the listed").c_str());
            done("vlfmsk", b, t); }
    }
    printf(g_fails ? "x40 synth A: %d FAILED\n" : "x40 synth A: ok\n", g_fails);
    return g_fails ? 1 : 0;
}
