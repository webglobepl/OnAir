// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The built-in test signals of x40 group B (variants 15 - 27) played into the receiver the way the engine does: each must decode to the specific values its scene was built with.
#include "x40_synth_check.h"
#include <cmath>
#include <cstring>
using namespace dect2;
using synthchk::play; using synthchk::factNum; using synthchk::factStr; using synthchk::countKind; using synthchk::listFacts; using synthchk::g_fails;

#define BLOCK_BEGIN(v, secs) X40Telemetry t; if (!play(v, secs, t)) return; const int failsBefore = g_fails; (void)failsBefore;
#define BLOCK_END() if (g_fails != failsBefore) listFacts(t);

static double fsOf(int v) { return x40Tuning(v).sampleRate; }

// ---- 15 Occupancy ----
struct BBusy { double mhz, duty; int events; };
static std::vector<BBusy> bBusiest(const X40Telemetry& t) {
    std::vector<BBusy> v;
    for (auto& f : t.facts) if (f.first.rfind("busiest", 0) == 0) { BBusy b{}; if (sscanf(f.second.c_str(), "%lf MHz: busy %lf %% of the time, %d", &b.mhz, &b.duty, &b.events) == 3) v.push_back(b); }
    return v;
}
static double chanCentre(double fs, int d) {
    const int chBins = std::max(2, (int)std::lround(25000 / (fs / 2048))), nCh = (int)std::floor(2 * 0.45 * 2048 / chBins);
    return (nCh / 2 + d - nCh / 2.0 + 0.5) * chBins * (fs / 2048);
}
static void tOccupancy() {
    const double T = 40.0, fs = fsOf(x40::Occupancy);
    BLOCK_BEGIN(x40::Occupancy, T)
    auto b = bBusiest(t);
    SYN_CHECK(b.size() == 4, "occupancy: %zu busy channels listed, want 4 (%s)", b.size(), t.headline.c_str());
    const int dch[4] = {-12, -3, 6, 15}; const double duty[4] = {0.5, 0.2, 0.9, 0.35}, per[4] = {2.0, 1.0, 5.0, 1.6};
    for (int k = 0; k < 4; k++) {
        const double hz = chanCentre(fs, dch[k]) + 0.1 * 25000; bool found = false;
        for (auto& r : b) if (std::fabs(r.mhz * 1e6 - (145e6 + hz)) < 16000) {
            found = true;
            SYN_CHECK(std::fabs(r.duty - 100 * duty[k]) < 3.5, "occupancy: %.0f kHz duty %.1f want %.0f", hz / 1000, r.duty, 100 * duty[k]);
            const int want = (int)(T / per[k]); SYN_CHECK(std::abs(r.events - want) <= 1, "occupancy: %.0f kHz events %d want %d", hz / 1000, r.events, want);
        }
        SYN_CHECK(found, "occupancy: tone %.0f kHz not found", hz / 1000);
    }
    SYN_CHECK(t.rows.size() > 20, "occupancy: rows %zu", t.rows.size());
    BLOCK_END()
}

// ---- 16 Evm ----
static void tEvm() {
    BLOCK_BEGIN(x40::Evm, 8.0)
    const std::string mod = factStr(t, "modulation").substr(0, factStr(t, "modulation").find(' '));
    SYN_CHECK(mod == "QPSK", "evm: modulation %s (%s)", mod.c_str(), t.headline.c_str());
    const double rs = 9600, rate = factNum(t, "symbol rate"), off = factNum(t, "carrier offset"), mer = factNum(t, "MER");
    SYN_CHECK(std::fabs(rate - rs * (1 + 150e-6)) < 0.002 * rs + 1, "evm: symbol rate %.1f want %.1f", rate, rs * (1 + 150e-6));
    SYN_CHECK(std::fabs(off - 7300) < 60, "evm: carrier offset %.1f want 7300", off);
    SYN_CHECK(mer > 24 && mer < 31.5, "evm: MER %.1f at 28 dB Es/N0", mer);
    BLOCK_END()
}

// ---- 17 FreqAcc ----
static void tFreqAcc() {
    BLOCK_BEGIN(x40::FreqAcc, 20.0)
    const double off = 12.34, centre = 10e6;
    SYN_CHECK(std::fabs(factNum(t, "offset") - off) < 0.1, "freqacc: offset %.3f want %.2f (%s)", factNum(t, "offset"), off, t.headline.c_str());
    SYN_CHECK(std::fabs(factNum(t, "error") - off / centre * 1e6) < 0.01, "freqacc: ppm %.4f want %.4f", factNum(t, "error"), off / centre * 1e6);
    SYN_CHECK(std::fabs(factNum(t, "carrier to noise density") - 60) < 2.0, "freqacc: C/N0 %.1f want 60", factNum(t, "carrier to noise density"));
    BLOCK_END()
}

// ---- 18 PttLog ----
struct BTx { double start, len; int kind; };
static std::vector<BTx> parseTx(const X40Telemetry& t) {
    std::vector<BTx> v; for (auto& r : t.rows) { BTx x{}; if (r.kind != "Transmission" && r.kind != "Kerchunk") continue; if (sscanf(r.text.c_str(), "start %lf s, length %lf s", &x.start, &x.len) == 2) { x.kind = r.kind == "Kerchunk"; v.push_back(x); } }
    std::sort(v.begin(), v.end(), [](const BTx& a, const BTx& b) { return a.start < b.start; }); return v;
}
static void tPttLog() {
    BLOCK_BEGIN(x40::PttLog, 140.0)
    struct Iv { double a, b; };
    // the overs of the scene that end before 140 s (a 0.12 s fade inside the first, a 0.7 s gap between 111.0 and 111.7 that splits one into two)
    const std::vector<Iv> on = {{10, 14.2}, {20, 22.5}, {30, 31.0}, {40.3, 40.6}, {50, 60.5}, {75, 76.2}, {90, 98}, {100, 101.5}, {110.0, 111.0}, {111.7, 113.0}, {130, 135}};
    auto got = parseTx(t);
    SYN_CHECK(got.size() == on.size(), "pttlog: %zu transmissions, want %zu", got.size(), on.size());
    for (size_t i = 0; i < std::min(got.size(), on.size()); i++) {
        SYN_CHECK(std::fabs(got[i].start - on[i].a) < 0.1 && std::fabs(got[i].len - (on[i].b - on[i].a)) < 0.15, "pttlog: #%zu start %.2f len %.2f want %.2f / %.2f", i, got[i].start, got[i].len, on[i].a, on[i].b - on[i].a);
        SYN_CHECK(got[i].kind == ((on[i].b - on[i].a) < 0.5 ? 1 : 0), "pttlog: kind of #%zu", i);
    }
    SYN_CHECK(factStr(t, "transmissions").rfind("11 (1 under", 0) == 0, "pttlog: count fact: %s", factStr(t, "transmissions").c_str());
    double busy = 0; for (auto& v : on) busy += v.b - v.a;
    const double duty = factNum(t, "duty cycle"), want = 100 * busy / (140.0 - 5.0);
    SYN_CHECK(std::fabs(duty - want) < 1.0, "pttlog: duty %.2f want %.2f", duty, want);
    BLOCK_END()
}

// ---- 19 Intermod ----
static int countVerdict(const X40Telemetry& t, double mhz, const char* what) {
    int n = 0; for (auto& r : t.rows) if (r.kind == "Product" && std::fabs(atof(r.id.c_str()) - mhz) < 0.0004 && r.text.find(what) != std::string::npos) n++; return n;
}
static void tIntermod() {
    BLOCK_BEGIN(x40::Intermod, 60.0)
    const double centre = 145e6, f1 = 120000, f2 = 190000;
    const double m1 = (centre + 2 * f1 - f2) / 1e6, m2 = (centre + 2 * f2 - f1) / 1e6;
    SYN_CHECK(countVerdict(t, m1, "follows the intermod law") >= 1, "intermod: 2f1-f2 (%.4f MHz) not reported as a product: %s", m1, t.headline.c_str());
    SYN_CHECK(countVerdict(t, m2, "follows the intermod law") >= 1, "intermod: 2f2-f1 (%.4f MHz) not reported", m2);
    SYN_CHECK(countVerdict(t, m1, "independent") == 0 && countVerdict(t, m2, "independent") == 0, "intermod: a product called independent");
    BLOCK_END()
}

// ---- 20 Spur ----
static bool hasRow(const X40Telemetry& t, const char* kind, double hzOff, double centre, const char* what) {
    for (auto& r : t.rows) if (r.kind == kind && std::fabs(atof(r.id.c_str()) * 1e6 - (centre + hzOff)) < 800 && r.text.find(what) != std::string::npos) return true; return false;
}
static void tSpur() {
    BLOCK_BEGIN(x40::Spur, 70.0)
    const double fs = fsOf(x40::Spur), centre = 145e6, f1 = 130000, f2 = -210000;
    SYN_CHECK(hasRow(t, "Image", -f1, centre, "follows the signal"), "spur: image of signal 1 not found (%s)", t.headline.c_str());
    SYN_CHECK(hasRow(t, "Image", -f2, centre, "follows the signal"), "spur: image of signal 2 not found");
    SYN_CHECK(hasRow(t, "Harmonic", 2 * f1, centre, "2nd harmonic"), "spur: 2nd harmonic not found");
    SYN_CHECK(hasRow(t, "Harmonic", 3 * f1, centre, "3rd harmonic") || hasRow(t, "Harmonic", 3 * f1 - fs, centre, "3rd harmonic") || hasRow(t, "Harmonic", 3 * f1 + fs, centre, "3rd harmonic"), "spur: 3rd harmonic not found");
    SYN_CHECK(hasRow(t, "Spur", 250000, centre, "fixed spur"), "spur: fixed spur at 250 kHz not found");
    SYN_CHECK(countKind(t, "DC") == 1, "spur: DC rows %d", countKind(t, "DC"));
    int nImg = 0;
    for (auto& f : t.facts) if (f.first.rfind("finding", 0) == 0 && f.second.rfind("image of", 0) == 0) { double dB = 0; const char* p = strstr(f.second.c_str(), "MHz, "); if (p && sscanf(p + 5, "%lf dB below it", &dB) == 1) { nImg++; SYN_CHECK(std::fabs(dB - 34.0) < 2.5, "spur: image %.1f dB below, want 34", dB); } }
    SYN_CHECK(nImg >= 1, "spur: no image rejection fact");
    BLOCK_END()
}

// ---- 21 DopplerLog ----
struct BOrbit {
    double hKm, betaDeg, f0, tca; double Re = 6371.0, mu = 398600.4418;
    double Ro() const { return Re + hKm; }
    double omega() const { return std::sqrt(mu / (Ro() * Ro() * Ro())); }
    double rangeRate(double t) const {
        const double kPi = 3.14159265358979323846;
        const double th = omega() * (t - tca), b = betaDeg * kPi / 180, Rr = Ro(), Vs = omega() * Rr;
        const double sx = Rr * std::cos(th), sy = Rr * std::sin(th), ox = Re * std::cos(b), oz = Re * std::sin(b);
        const double dx = sx - ox, dy = sy, dz = -oz, rho = std::sqrt(dx * dx + dy * dy + dz * dz);
        return (dx * (-Vs * std::sin(th)) + dy * (Vs * std::cos(th))) / rho;
    }
    double doppler(double t) const { return -f0 * rangeRate(t) * 1000 / 299792458.0; }
    double elevation(double t) const { const double kPi = 3.14159265358979323846; const double b = betaDeg * kPi / 180; const double th = omega() * (t - tca); const double ox = Re * std::cos(b), oz = Re * std::sin(b); const double sx = Ro() * std::cos(th), sy = Ro() * std::sin(th); const double dx = sx - ox, dy = sy, dz = -oz; const double up = (dx * std::cos(b) + dz * std::sin(b)); return std::asin(up / std::sqrt(dx * dx + dy * dy + dz * dz)) * 180 / kPi; }
};
static void tDopplerLog() {
    BOrbit o{550.0, 5.0, 437.5e6, 400.0};
    double ts = 400, te = 400; while (o.elevation(ts) > 3.0) ts -= 1; while (o.elevation(te) > 3.0) te += 1;
    BLOCK_BEGIN(x40::DopplerLog, te + 60.0)
    double steep = 0; for (double tt = ts; tt < te; tt += 0.25) steep = std::max(steep, std::fabs(o.doppler(tt + 0.25) - o.doppler(tt)) / 0.25);
    std::string pass; double tca = -1, fc = 0, span = 0, slope = 0, rms = 0;
    for (auto& r : t.rows) if (r.kind == "Pass" && r.id.rfind("TCA", 0) == 0) { pass = r.text; sscanf(r.id.c_str(), "TCA %lf", &tca); const char* q = strstr(r.text.c_str(), "carrier "); if (q) sscanf(q + 8, "%lf Hz; Doppler span +-%lf Hz; steepest %lf Hz/s at TCA; fit %lf", &fc, &span, &slope, &rms); }
    SYN_CHECK(!pass.empty(), "dopplerlog: no pass summary (%s, rows %zu)", t.headline.c_str(), t.rows.size());
    if (!pass.empty()) {
        SYN_CHECK(std::fabs(tca - 400.0) < 3.0, "dopplerlog: TCA %.1f want 400", tca);
        SYN_CHECK(std::fabs(fc - 0.0) < 40.0, "dopplerlog: no-Doppler carrier %.1f want 0", fc);
        SYN_CHECK(std::fabs(slope - steep) < 0.15 * steep, "dopplerlog: steepest slope %.1f want %.1f", slope, steep);
    }
    BLOCK_END()
}

// ---- 22 HopAnalyser ----
static double factFmt(const X40Telemetry& t, const char* key, const char* fmtS) { double v = -1; for (auto& f : t.facts) if (f.first == key) sscanf(f.second.c_str(), fmtS, &v); return v; }
static void tHop() {
    BLOCK_BEGIN(x40::HopAnalyser, 4.0)
    const double rate = factFmt(t, "hop rate", "%lf"), spacing = factFmt(t, "channel spacing", "%lf") * 1000, chs = factFmt(t, "channels", "%lf"), dwell = factFmt(t, "dwell", "%lf") / 1000;
    SYN_CHECK(std::fabs(rate - 500.0) < 0.03 * 500.0, "hop: rate %.1f want 500 (%s)", rate, t.headline.c_str());
    SYN_CHECK((int)chs == 16, "hop: channels %.0f want 16", chs);
    SYN_CHECK(std::fabs(spacing - 50000) < 0.04 * 50000, "hop: spacing %.0f want 50000", spacing);
    SYN_CHECK(std::fabs(dwell - 0.0017) < std::max(0.0002, 0.3 * 0.002), "hop: dwell %.4f want about 0.0017", dwell);
    SYN_CHECK(countKind(t, "Hopper") >= 1, "hop: no Hopper row");
    BLOCK_END()
}

// ---- 23 Birdie ----
struct BItem { double mhz = 0, level = 0, drift = 0, jitter = 0; bool bare = false; };
static std::vector<BItem> bItems(const X40Telemetry& t) {
    std::vector<BItem> v;
    for (auto& f : t.facts) if (f.first.rfind("carrier ", 0) == 0) { BItem x; char kind[40] = {0}; double sd; int a, b;
        if (sscanf(f.second.c_str(), "%lf MHz, %lf dB over the noise (+-%lf dB), %39[^,], drift %lf Hz/min, scatter %lf Hz, present %d of %d", &x.mhz, &x.level, &sd, kind, &x.drift, &x.jitter, &a, &b) >= 6) { x.bare = std::string(kind).find("bare") == 0; v.push_back(x); } }
    return v;
}
static const BItem* findNear(const std::vector<BItem>& v, double hz, double centre, double tol) { for (auto& x : v) if (std::fabs(x.mhz * 1e6 - (centre + hz)) < tol) return &x; return nullptr; }
static void tBirdie() {
    const double T = 70.0;
    BLOCK_BEGIN(x40::Birdie, T)
    const double centre = 145e6; auto v = bItems(t);
    const BItem* a = findNear(v, 123456.7 + 0.5 * T * 0.95, centre, 40), *b = findNear(v, -75000.3, centre, 6), *w = findNear(v, 300000.0, centre, 8);
    SYN_CHECK(a != nullptr, "birdie: drifting carrier missing (%zu listed: %s)", v.size(), t.headline.c_str());
    if (a) { SYN_CHECK(std::fabs(a->drift - 30.0) < 3.0, "birdie: drift %.1f Hz/min want 30", a->drift); SYN_CHECK(a->bare, "birdie: drifting carrier not 'bare'"); }
    SYN_CHECK(b != nullptr && b->bare && std::fabs(b->drift) < 1.0, "birdie: steady carrier: %s", b ? "listed but drifts or not bare" : "missing");
    SYN_CHECK(w != nullptr, "birdie: weak carrier (41 dB in its bin) missing");
    SYN_CHECK(findNear(v, -240000.0, centre, 400) == nullptr, "birdie: keyed carrier listed as persistent");
    bool fmListed = false;
    for (auto& x : v) if (std::fabs(x.mhz * 1e6 - (centre + 450000)) < 15000) { fmListed = true; SYN_CHECK(!x.bare, "birdie: an FM signal listed as a bare carrier"); }
    (void)fmListed;
    SYN_CHECK(countKind(t, "Carrier") >= 3, "birdie: carrier rows %d", countKind(t, "Carrier"));
    BLOCK_END()
}

// ---- 24 Burst ----
static int countNear(const X40Telemetry& t, double mhz, double tolHz, const char* wide) {
    int n = 0; for (auto& r : t.rows) if (r.kind == "Burst" && std::fabs(atof(r.id.c_str()) * 1e6 - mhz * 1e6) < tolHz && (!wide || r.text.find(wide) != std::string::npos)) n++; return n;
}
static double lenOf(const std::string& s) { const char* p = strstr(s.c_str(), "length "); return p ? atof(p + 7) : -1; }
static void tBurst() {
    BLOCK_BEGIN(x40::Burst, 6.5)
    const double centre = 433.92e6, tol = 12000;
    SYN_CHECK(countNear(t, (centre + 120000) / 1e6, tol, nullptr) == 24, "burst: fob bursts %d want 24 (%s)", countNear(t, (centre + 120000) / 1e6, tol, nullptr), t.headline.c_str());
    SYN_CHECK(countNear(t, (centre - 310000) / 1e6, tol, nullptr) == 9, "burst: sensor bursts %d want 9", countNear(t, (centre - 310000) / 1e6, tol, nullptr));
    SYN_CHECK(countNear(t, (centre + 500000) / 1e6, 60000, "wide") == 6, "burst: wide bursts %d want 6", countNear(t, (centre + 500000) / 1e6, 60000, "wide"));
    SYN_CHECK(countNear(t, (centre - 700000) / 1e6, tol, nullptr) >= 4, "burst: fast bursts %d want 5", countNear(t, (centre - 700000) / 1e6, tol, nullptr));
    SYN_CHECK(countNear(t, (centre + 120000) / 1e6, tol, "narrow") == 24, "burst: fob not all narrow");
    double sum = 0; int c = 0; for (auto& rw : t.rows) if (rw.kind == "Burst" && std::fabs(atof(rw.id.c_str()) * 1e6 - (centre + 120000)) < tol) { sum += lenOf(rw.text); c++; }
    const double mean = c ? sum / c : 0;
    SYN_CHECK(std::fabs(mean - 3.2) < 0.4, "burst: fob length %.2f ms want 3.2", mean);
    bool rep = false; for (auto& rw : t.rows) if (rw.kind == "Repeating" && std::fabs(atof(rw.id.c_str()) * 1e6 - (centre + 120000)) < tol) { const char* e = strstr(rw.text.c_str(), "every "); if (e) { const double p = atof(e + 6); rep = std::fabs(p - 0.25) < 0.005; } }
    SYN_CHECK(rep, "burst: the 0.25 s repetition not reported");
    for (auto& rw : t.rows) if (rw.kind == "Repeating") SYN_CHECK(std::fabs(atof(rw.id.c_str()) * 1e6 - (centre - 310000)) > tol, "burst: irregular bursts called repeating");
    BLOCK_END()
}

// ---- 25 Fading ----
static void tFading() {
    BLOCK_BEGIN(x40::Fading, 75.0)
    const double fd = 5.0;
    auto fnum = [&](const char* key) { double v = -999; for (auto& q : t.facts) if (q.first == key) sscanf(q.second.c_str(), "%lf", &v); return v; };
    const double lcr = fnum("fade rate at -10 dB"), afd = fnum("average fade length at -10 dB") / 1000, dopp = fnum("Doppler spread");
    double kdb = 99; for (auto& q : t.facts) if (q.first == "Rician K-factor") kdb = q.second.rfind("0 (Rayleigh", 0) == 0 ? -99.0 : atof(q.second.c_str());
    SYN_CHECK(std::fabs(lcr - 0.717 * fd) < 0.3 * 0.717 * fd, "fading: fade rate %.2f want %.2f (%s)", lcr, 0.717 * fd, t.headline.c_str());
    SYN_CHECK(std::fabs(afd - 0.1328 / fd) < 0.35 * 0.1328 / fd, "fading: fade length %.4f want %.4f", afd, 0.1328 / fd);
    SYN_CHECK(std::fabs(dopp - fd / std::sqrt(2.0)) < 0.3 * fd / std::sqrt(2.0), "fading: Doppler spread %.1f want %.1f", dopp, fd / std::sqrt(2.0));
    SYN_CHECK(kdb < 0, "fading: Rayleigh read as K %.1f dB", kdb);
    SYN_CHECK(std::fabs(factNum(t, "scintillation index S4") - 1.0) < 0.12, "fading: S4 %.3f want 1.0", factNum(t, "scintillation index S4"));
    BLOCK_END()
}

// ---- 26 InputHealth ----
static double numFact(const X40Telemetry& t, const char* key, const char* what) { for (auto& f : t.facts) if (f.first == key) { const char* p = strstr(f.second.c_str(), what); return p ? atof(p + strlen(what)) : atof(f.second.c_str()); } return -999; }
static void tInputHealth() {
    BLOCK_BEGIN(x40::InputHealth, 3.0)
    const double rms = numFact(t, "level (RMS)", ""), g = numFact(t, "IQ gain mismatch (Q against I)", ""), ph = numFact(t, "IQ phase error", ""), dcI = numFact(t, "DC offset", "I ");
    SYN_CHECK(std::fabs(rms - (-26.0 + 10 * std::log10(1 + 0.18))) < 1.5, "inputhealth: RMS %.1f dBFS", rms);
    SYN_CHECK(std::fabs(g - 0.8) < 0.15, "inputhealth: gain mismatch %.2f want 0.8", g);
    SYN_CHECK(std::fabs(ph - 2.5) < 0.4, "inputhealth: phase %.2f want 2.5", ph);
    SYN_CHECK(std::fabs(dcI - 0.5) < 0.05, "inputhealth: DC I %.3f want 0.5", dcI);
    SYN_CHECK(factStr(t, "verdict").rfind("level good", 0) == 0, "inputhealth: verdict %s", factStr(t, "verdict").c_str());
    SYN_CHECK(numFact(t, "clipping", "") < 5, "inputhealth: clipping %.1f ppm", numFact(t, "clipping", ""));
    BLOCK_END()
}

// ---- 27 PhaseNoise ----
static double Lat(const X40Telemetry& t, const char* at) { for (auto& f : t.facts) if (f.first == std::string("phase noise at ") + at) return atof(f.second.c_str()); return -999; }
static double theory(double dnu, double floorDb, double f) { return 10 * std::log10(dnu / (2 * 3.14159265358979323846 * f * f) + std::pow(10.0, floorDb / 10)); }
static void tPhaseNoise() {
    BLOCK_BEGIN(x40::PhaseNoise, 24.0)
    const struct { const char* name; double f; } pts[4] = {{"100 Hz", 100}, {"1 kHz", 1000}, {"10 kHz", 10000}, {"100 kHz", 100000}};
    for (auto& p : pts) {
        const double got = Lat(t, p.name), want = theory(20.0, -125.0, p.f);
        SYN_CHECK(std::fabs(got - want) < 1.5, "phasenoise: %s: %.1f dBc/Hz want %.1f (%s)", p.name, got, want, t.headline.c_str());
    }
    BLOCK_END()
}

int main() {
    tOccupancy(); tEvm(); tFreqAcc(); tPttLog(); tIntermod(); tSpur(); tDopplerLog(); tHop(); tBirdie(); tBurst(); tFading(); tInputHealth(); tPhaseNoise();
    printf(g_fails ? "x40 synth B: %d FAILED\n" : "x40 synth B: ok\n", g_fails);
    return g_fails ? 1 : 0;
}
