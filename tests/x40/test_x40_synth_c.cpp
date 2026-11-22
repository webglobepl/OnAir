// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The built-in synthetic signals of the x40 modes of group C (SSB test, SINAD, FSK analyser, Y-factor, CW keying, noise floor, NFM deviation, AFSK, OOK pulse, TX stability, occupied bandwidth, PAPR,
// spectral kurtosis, glitch finder) played into the receiver at the mode's own rate and frequency: each must decode specific content, the values of the mode's own test (tests/x40/test_x40_<name>.cpp).
#include "x40_synth_check.h"
#include <cmath>
#include <cstring>

using namespace synthchk;
using dect2::X40Telemetry;

// "-31.0 dB under one tone" -> 31, not a floor; "under -70 dB ..." -> a floor
static bool lv(const std::string& s, double& v) { if (s.rfind("under -", 0) == 0) { v = atof(s.c_str() + 7); return true; } v = std::fabs(atof(s.c_str())); return false; }
static double theory(double dev, double noisePower, double fs) { const double S = dev * dev / 2, N = noisePower / fs * (std::pow(3000.0, 3) - std::pow(300.0, 3)) / 3; return 10 * std::log10((S + N) / N); }
static double f1(const X40Telemetry& t, const char* key, const char* what) { for (auto& f : t.facts) if (f.first == key) { const char* p = strstr(f.second.c_str(), what); return p ? atof(p + strlen(what)) : atof(f.second.c_str()); } return -999; }
static double num(const std::string& s, const char* key) { const char* p = strstr(s.c_str(), key); return p ? atof(p + strlen(key)) : -9999; }
static double nth(const std::string& s, int k) { const char* p = s.c_str(); for (int i = 0; i < k; i++) { p = strchr(p, '/'); if (!p) return -999; p++; } return atof(p); }

// the raised cosine of the 25 kBd, roll-off 0.35 signal: its 99 % bandwidth and -26 dB bandwidth
static double rc(double f, double rs, double a) { f = std::fabs(f); const double f1_ = (1 - a) * rs / 2, f2 = (1 + a) * rs / 2; if (f <= f1_) return 1; if (f >= f2) return 0; return 0.5 * (1 + std::cos(3.14159265358979323846 / (a * rs) * (f - f1_))); }
static double obw99(double rs, double a) { double tot = 0; const double df = rs / 20000; for (double f = -rs; f < rs; f += df) tot += rc(f, rs, a) * df; double c = 0, lo = 0; for (double f = -rs; f < rs; f += df) { c += rc(f, rs, a) * df; if (c >= 0.005 * tot) { lo = f; break; } } return -2 * lo; }
static double bwDb(double rs, double a, double dB) { double hi = 0; const double th = std::pow(10.0, -dB / 10); for (double f = 0; f < rs; f += rs / 20000) if (rc(f, rs, a) >= th) hi = f; return 2 * hi; }

struct Reg { double mhz0, mhz1; bool pulsed; double sk; };
static std::vector<Reg> regions(const X40Telemetry& t) { std::vector<Reg> v; for (auto& f : t.facts) if (f.first.rfind("region", 0) == 0) { Reg r{}; char kind[20] = {0}; if (sscanf(f.second.c_str(), "%lf MHz to %lf MHz: %19[^,], SK %lf", &r.mhz0, &r.mhz1, kind, &r.sk) == 4) { r.pulsed = std::string(kind).find("pulsed") == 0; v.push_back(r); } } return v; }
static const Reg* at(const std::vector<Reg>& v, double mhz) { for (auto& r : v) if (mhz >= r.mhz0 - 0.004 && mhz <= r.mhz1 + 0.004) return &r; return nullptr; }

static std::vector<std::string> rowsOf(const X40Telemetry& t, const char* kind) { std::vector<std::string> v; for (auto& r : t.rows) if (r.kind == kind) v.push_back(r.id + " | " + r.text); return v; }

int main() {
    // 28 SsbTest: one tone 1000 Hz, upper sideband, carrier -50, opposite sideband -55, harmonics 2, 3 at -60, -58
    { X40Telemetry t; if (play(28, 14.0, t)) {
        double v; const bool cu = lv(factStr(t, "carrier leak"), v);
        SYN_CHECK(!cu && std::fabs(v - 50) < 1.5, "ssbtest: carrier leak %.1f want 50 (%s)", v, factStr(t, "carrier leak").c_str());
        lv(factStr(t, "opposite sideband"), v); SYN_CHECK(std::fabs(v - 55) < 1.5, "ssbtest: opposite sideband %.1f want 55", v);
        const double hh[2] = {60, 58};
        for (int i = 0; i < 2; i++) { const bool u = lv(factStr(t, ("harmonic " + std::to_string(i + 2) + " of the audio tone").c_str()), v); SYN_CHECK(!u && std::fabs(v - hh[i]) < 1.5, "ssbtest: harmonic %d %.1f want %.0f", i + 2, v, hh[i]); }
        SYN_CHECK(factStr(t, "sideband").rfind("upper", 0) == 0, "ssbtest: sideband '%s'", factStr(t, "sideband").c_str());
        SYN_CHECK(t.headline.rfind("one tone 1000 Hz", 0) == 0, "ssbtest: headline '%s'", t.headline.c_str());
        if (g_fails) listFacts(t); } }

    // 29 Sinad: 1000 Hz tone, 3 kHz deviation, carrier to noise 30 dB in 16 kHz, offset 3000 Hz drifting 5 Hz/s
    { X40Telemetry t; if (play(29, 10.0, t)) {
        const double noise = std::pow(10.0, -3.0) * 48000 / 16000, want = theory(3000, noise, 48000), got = factNum(t, "SINAD");
        SYN_CHECK(std::fabs(got - want) < 1.5, "sinad: SINAD %.1f want %.1f (%s)", got, want, t.headline.c_str());
        SYN_CHECK(std::fabs(factNum(t, "peak deviation") - 3.0) < 0.1, "sinad: deviation %.2f want 3.0", factNum(t, "peak deviation"));
        SYN_CHECK(std::fabs(factNum(t, "test tone") - 1000.0) < 1.0, "sinad: tone %.1f want 1000", factNum(t, "test tone"));
        SYN_CHECK(std::fabs(factNum(t, "carrier offset") - 3025.0) < 60, "sinad: offset %.0f want 3025", factNum(t, "carrier offset"));
        if (g_fails) listFacts(t); } }

    // 30 FskAnalyser: 9600 Bd GFSK BT 0.5, +-2400 Hz, centre +5000 Hz, clock +150 ppm
    { X40Telemetry t; if (play(30, 12.0, t)) {
        const std::string mi = factStr(t, "modulation index"); const char* p = strstr(mi.c_str(), "= ");
        const double baud = factNum(t, "symbol rate"), shift = factNum(t, "shift"), centre = factNum(t, "centre frequency"), h = p ? atof(p + 2) : -9;
        SYN_CHECK(factStr(t, "modulation").rfind("2-level", 0) == 0, "fskan: modulation '%s'", factStr(t, "modulation").c_str());
        SYN_CHECK(std::fabs(baud - 9600 * (1 + 150e-6)) < 0.004 * 9600 + 1, "fskan: baud %.1f want 9601.4", baud);
        SYN_CHECK(std::fabs(shift - 4800 * 0.93) < 0.05 * 4800, "fskan: shift %.0f want %.0f", shift, 4800 * 0.93);
        SYN_CHECK(std::fabs(centre - 5000) < 40, "fskan: centre %.0f want 5000", centre);
        SYN_CHECK(std::fabs(h - 0.5 * 0.93) < 0.06 * 0.5 + 0.02, "fskan: h %.2f want %.2f", h, 0.5 * 0.93);
        if (g_fails) listFacts(t); } }

    // 31 YFactor: the source switched every 2 s, 3 dB hot over cold
    { X40Telemetry t; if (play(31, 20.0, t)) {
        const double y = factNum(t, "Y-factor");
        SYN_CHECK(std::fabs(y - 3.0) < 0.12, "yfactor: Y %.3f want 3.0 (%s)", y, t.headline.c_str());
        SYN_CHECK(atoi(factStr(t, "steps").c_str()) >= 6, "yfactor: steps '%s'", factStr(t, "steps").c_str());
        if (g_fails) listFacts(t); } }

    // 32 CwKeying: 20 wpm, dah 3 dits, weight 1, 6 ms rise and fall, no scatter
    { X40Telemetry t; if (play(32, 20.0, t)) {
        const double wpm = f1(t, "speed", ""), dah = f1(t, "dit and dah", "dah / dit "), rise = f1(t, "rise time (10 - 90 %)", ""), fall = f1(t, "fall time (90 - 10 %)", ""), cv = f1(t, "dit scatter", ""), weight = f1(t, "weight", "");
        const double wantRise = 0.5904 * 6.0;
        SYN_CHECK(std::fabs(wpm - 20.0) < 0.8, "cwkeying: wpm %.2f want 20", wpm);
        SYN_CHECK(std::fabs(dah - 3.0) < 0.2, "cwkeying: dah ratio %.2f want 3.0", dah);
        SYN_CHECK(std::fabs(rise - wantRise) < 0.25 * wantRise + 0.5, "cwkeying: rise %.2f want %.2f", rise, wantRise);
        SYN_CHECK(std::fabs(fall - wantRise) < 0.25 * wantRise + 0.5, "cwkeying: fall %.2f want %.2f", fall, wantRise);
        SYN_CHECK(cv > -1 && cv < 3, "cwkeying: scatter %.1f %% for a keyer", cv);
        SYN_CHECK(std::fabs(weight - 1.0) < 0.11, "cwkeying: weight %.2f want 1.0", weight);
        if (g_fails) listFacts(t); } }

    // 33 NoiseFloor: a 10 s rise in the sub-band at 145.3 MHz from 32 s, ended; nothing at the narrow signal's sub-band (144.6 MHz); the floor read back
    { X40Telemetry t; if (play(33, 48.0, t)) {
        int rises = 0, backs = 0; double rd = 0; std::string where;
        for (auto& r : t.rows) { if (r.kind == "Noise rise") { rises++; double v = 0; const char* p = strstr(r.text.c_str(), ": "); if (p) sscanf(p + 2, "%lf", &v); if (v > rd) { rd = v; where = r.id; } } if (r.kind == "Noise back") backs++; }
        SYN_CHECK(rises >= 1 && backs == rises, "noisefloor: rises %d backs %d", rises, backs);
        SYN_CHECK(countKind(t, "Whole band") == 0, "noisefloor: whole band rows %d", countKind(t, "Whole band"));
        SYN_CHECK(std::fabs(atof(where.c_str()) - 145.3) < 0.15, "noisefloor: largest rise at '%s' want near 145.3 MHz", where.c_str());
        SYN_CHECK(rd > 8, "noisefloor: rise %.1f dB want > 8", rd);
        for (auto& r : t.rows) if (r.kind == "Noise rise") SYN_CHECK(std::fabs(atof(r.id.c_str()) - 144.6) > 0.15, "noisefloor: a rise at the narrow signal's sub-band %s", r.id.c_str());
        const double want = 10 * std::log10(1e-3 / 4096) + 20 * std::log10(2.0), w = factNum(t, "band-wide floor");
        SYN_CHECK(std::fabs(w - want) < 0.5, "noisefloor: band-wide floor %.2f want %.2f", w, want);
        if (g_fails) listFacts(t); } }

    // 34 NfmDev: CTCSS 100.0 Hz at 400 Hz deviation, voice peak about 1.5 kHz, offset 1500 Hz drifting 3 Hz/s
    { X40Telemetry t; if (play(34, 10.0, t)) {
        double vp = 0; for (double tt = 0; tt < 20; tt += 1e-4) vp = std::max(vp, std::fabs((0.45 * std::sin(2 * 3.14159265358979 * 523.0 * tt) + 0.3 * std::sin(2 * 3.14159265358979 * 1117.0 * tt + 1.0) + 0.2 * std::sin(2 * 3.14159265358979 * 1931.0 * tt + 2.0) + 0.1 * std::sin(2 * 3.14159265358979 * 2707.0 * tt + 0.3)) * 1600));
        const double ctc = factNum(t, "CTCSS tone"), dv = factNum(t, "CTCSS deviation"), vpr = factNum(t, "voice peak deviation") * 1000, off = factNum(t, "carrier offset");
        SYN_CHECK(std::fabs(vpr - vp) < 0.08 * vp, "nfmdev: voice peak %.0f Hz want %.0f", vpr, vp);
        SYN_CHECK(std::fabs(ctc - 100.0) < 0.4, "nfmdev: CTCSS tone %.2f want 100.0", ctc);
        SYN_CHECK(factStr(t, "CTCSS tone").find("100.0") != std::string::npos, "nfmdev: nearest standard tone '%s'", factStr(t, "CTCSS tone").c_str());
        SYN_CHECK(std::fabs(dv - 400) < 0.08 * 400, "nfmdev: tone deviation %.0f want 400", dv);
        SYN_CHECK(std::fabs(off - 1515) < 40, "nfmdev: offset %.0f want 1515", off);
        if (g_fails) listFacts(t); } }

    // 35 Afsk: six 0.5 s bursts of 1200 Bd AFSK in 14 s, 3 kHz deviation, no twist
    { X40Telemetry t; if (play(35, 14.0, t)) {
        const auto b = rowsOf(t, "Burst");
        SYN_CHECK(b.size() >= 5 && b.size() <= 7, "afsk: %zu bursts want 6", b.size());
        const double mk = factNum(t, "mark tone"), sp = factNum(t, "space tone"), tw = factNum(t, "twist (space over mark)"), pk = factNum(t, "peak deviation of the burst") * 1000;
        SYN_CHECK(std::fabs(mk - 1200) < 25 && std::fabs(sp - 2200) < 70, "afsk: tones %.0f / %.0f want 1200 / 2200", mk, sp);
        SYN_CHECK(std::fabs(tw - 0.0) < 1.5, "afsk: twist %.1f want 0", tw);
        SYN_CHECK(std::fabs(pk - 3000) < 0.16 * 3000, "afsk: peak %.0f want 3000", pk);
        double len = 0; for (auto& r : t.rows) if (r.kind == "Burst") len = atof(r.text.c_str());
        SYN_CHECK(std::fabs(len - 0.5) < 0.12, "afsk: burst length %.2f want 0.5", len);
        if (g_fails) listFacts(t); } }

    // 36 OokPulse: 24-bit PT2262-like frames, T = 350 us
    { X40Telemetry t; if (play(36, 2.0, t)) {
        const std::string bits = "101100101001110010100110";
        std::vector<std::pair<std::string, std::string>> f; for (auto& r : t.rows) if (r.kind == "Frame") { const size_t b = r.text.find(' '); f.push_back({r.id, r.text.substr(0, b)}); }
        SYN_CHECK(f.size() >= 3, "ookpulse: %zu frames want 3 or more", f.size());
        for (auto& fr : f) { SYN_CHECK(fr.first.rfind("PWM 24 bits", 0) == 0, "ookpulse: id '%s'", fr.first.c_str()); SYN_CHECK(fr.second == bits, "ookpulse: bits %s want %s", fr.second.c_str(), bits.c_str()); }
        const std::string tm = factStr(t, "timing"); const char* sp_ = strstr(tm.c_str(), "short pulse "), *lp_ = strstr(tm.c_str(), "long pulse ");
        SYN_CHECK(sp_ && lp_, "ookpulse: timing '%s'", tm.c_str());
        if (sp_ && lp_) { const double sp = atof(sp_ + 12), lp = atof(lp_ + 11); SYN_CHECK(std::fabs(sp - 350) < 40 && std::fabs(lp - 1050) < 90, "ookpulse: timing '%s' want 350 / 1050 us", tm.c_str()); }
        SYN_CHECK(atoi(factStr(t, "repeats of this frame").c_str()) >= 3, "ookpulse: repeats '%s'", factStr(t, "repeats of this frame").c_str());
        if (g_fails) listFacts(t); } }

    // 37 TxStability: two key-ups analysed (the 0.4 s one is skipped): final +500 Hz, start offset 250 Hz settling with tau 0.15 s, no drift
    { X40Telemetry t; if (play(37, 26.0, t)) {
        std::vector<std::string> rows; for (auto& r : t.rows) if (r.kind == "Transmission") rows.push_back(r.text);
        SYN_CHECK(rows.size() == 2, "txstability: %zu transmissions analysed (the 0.4 s key-up is skipped), want 2", rows.size());
        if (rows.size() == 2) for (size_t k = 0; k < 2; k++) {
            const double final0 = 500, startOff = 250, tau = 0.15, u1 = k == 0 ? 6.0 : 4.0; (void)u1;
            const double wantStart = final0 + startOff * (std::exp(-0.05 / tau) - std::exp(-0.2 / tau)), wantFinal = final0, settleBand = std::max(10.0, 0.1 * startOff);
            const double wantSettle = tau * std::log(std::fabs(startOff) / settleBand);
            const std::string& s = rows[rows.size() - 1 - k];
            const double st = num(s, "start "), fin = num(s, "final "), se = num(s, "settled in "), dr = num(s, "drift ");
            SYN_CHECK(std::fabs(fin - wantFinal) < 25, "txstability: final %+.0f want %+.0f", fin, wantFinal);
            SYN_CHECK(std::fabs(st - wantStart) < 0.12 * std::fabs(startOff) + 25, "txstability: start %+.0f want about %+.0f", st, wantStart);
            SYN_CHECK(std::fabs(se - wantSettle) < 0.12 + 0.2 * wantSettle, "txstability: settle %.2f want %.2f", se, wantSettle);
            SYN_CHECK(std::fabs(dr - 0.0) < (k == 0 ? 1.5 : 5.0), "txstability: drift %+.2f want 0", dr);
        }
        if (g_fails) listFacts(t); } }

    // 38 OccBw: QPSK 25 kBd, roll-off 0.35, centred
    { X40Telemetry t; if (play(38, 6.0, t)) {
        const double rs = 25000, a = 0.35;
        const double obw = factNum(t, "occupied bandwidth (99 %)") * 1000, b26 = nth(factStr(t, "bandwidth at -20 / -26 dB"), 1);
        const double wantObw = obw99(rs, a), want26 = bwDb(rs, a, 26);
        const std::string cs = factStr(t, "centre of the signal"); const char* pp = strchr(cs.c_str(), '('); const double cHz = pp ? atof(pp + 1) : -99999;
        SYN_CHECK(std::fabs(obw - wantObw) < 0.03 * wantObw + 300, "occbw: 99 %% bandwidth %.0f Hz want %.0f", obw, wantObw);
        SYN_CHECK(std::fabs(b26 * 1000 - want26) < 0.06 * want26 + 500, "occbw: -26 dB bandwidth %.0f Hz want %.0f", b26 * 1000, want26);
        SYN_CHECK(std::fabs(cHz - 0.0) < 0.02 * rs + 100, "occbw: centre %.0f Hz want 0 (%s)", cHz, cs.c_str());
        if (g_fails) listFacts(t); } }

    // 39 Papr: Gaussian noise: the CCDF against the exact theory 10 log(-ln tail)
    { X40Telemetry t; if (play(39, 12.0, t)) {
        const double th[4] = {10 * std::log10(-std::log(0.1)), 10 * std::log10(-std::log(0.01)), 10 * std::log10(-std::log(0.001)), 10 * std::log10(-std::log(0.0001))};
        const double g10 = factNum(t, "CCDF 10 %"), g1 = factNum(t, "CCDF 1 %"), g01 = factNum(t, "CCDF 0.1 %"), g001 = factNum(t, "CCDF 0.01 %");
        SYN_CHECK(std::fabs(g10 - th[0]) < 0.1 && std::fabs(g1 - th[1]) < 0.15 && std::fabs(g01 - th[2]) < 0.3 && std::fabs(g001 - th[3]) < 0.6, "papr: CCDF 10 / 1 / 0.1 / 0.01 %%: %.2f / %.2f / %.2f / %.2f want %.2f / %.2f / %.2f / %.2f", g10, g1, g01, g001, th[0], th[1], th[2], th[3]);
        SYN_CHECK(factStr(t, "reading").rfind("Gaussian-like", 0) == 0, "papr: reading '%s'", factStr(t, "reading").c_str());
        if (g_fails) listFacts(t); } }

    // 40 SpecKurt: a steady carrier at 145.3 MHz and a pulsed one (duty 10 %, period 4 ms) at 144.6 MHz
    { X40Telemetry t; if (play(40, 12.0, t)) {
        auto v = regions(t); const Reg* c = at(v, 145.3), *p = at(v, 144.6);
        SYN_CHECK(c && !c->pulsed && c->sk < 0.4, "speckurt: the steady carrier at 145.3 MHz (%s)", c ? "wrong class or SK" : "missing");
        SYN_CHECK(p && p->pulsed && p->sk > 2.5 && p->sk < 5.5, "speckurt: the pulsed carrier at 144.6 MHz SK %.2f want 2.5 - 5.5", p ? p->sk : -1.0);
        SYN_CHECK(countKind(t, "Pulsed") >= 1 && countKind(t, "Steady") >= 1, "speckurt: rows pulsed %d steady %d", countKind(t, "Pulsed"), countKind(t, "Steady"));
        if (g_fails) listFacts(t); } }

    // 41 Glitch: samples dropped (1, 2, 3, 5 at 1.0, 1.5, 2.0, 2.5 s) and repeated (1, 2 at 3.0 and 3.5 s)
    { X40Telemetry t; if (play(41, 4.4, t)) {
        const auto drops = rowsOf(t, "Dropped samples"), reps = rowsOf(t, "Repeated samples");
        SYN_CHECK(drops.size() == 4 && reps.size() == 2, "glitch: %zu drops, %zu repeats (want 4 and 2)", drops.size(), reps.size());
        std::vector<std::pair<double, int>> got; for (auto& s : drops) { const char* p = strstr(s.c_str(), "about "); got.push_back({atof(s.c_str()), p ? atoi(p + 6) : -1}); } std::sort(got.begin(), got.end());
        if (got.size() == 4) {
            SYN_CHECK(got[0].second == 1 && got[1].second == 2 && got[2].second == 3 && got[3].second == 5, "glitch: drop sizes %d %d %d %d want 1 2 3 5", got[0].second, got[1].second, got[2].second, got[3].second);
            const double tt[4] = {1.0, 1.5, 2.0, 2.5}; for (int i = 0; i < 4; i++) SYN_CHECK(std::fabs(got[(size_t)i].first - tt[i]) < 0.001, "glitch: drop time %.4f want %.1f", got[(size_t)i].first, tt[i]);
        }
        if (g_fails) { for (auto& s : drops) printf("    %s\n", s.c_str()); for (auto& s : reps) printf("    %s\n", s.c_str()); listFacts(t); } } }

    printf(g_fails ? "x40 synth C: %d FAILED\n" : "x40 synth C: ok\n", g_fails);
    return g_fails ? 1 : 0;
}
