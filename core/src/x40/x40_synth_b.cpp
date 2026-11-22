// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Test signals of the x40 modes, group B (see x40_synth.h): variants 15 - 27 (Occupancy .. PhaseNoise). The scenes are the main cases of tests/x40/test_x40_<name>.cpp, generated at the
// mode's tuning rate. The wide ones (2 Msps) are streamed block by block; the generators are the tests' own (copied here where they were private to a test).
#include "dect2/x40/x40_synth.h"
#include "dect2/x40/gen/x40_gen4.h"
#include "dect2/x40/x40_rx.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <memory>
#include <random>
#include <vector>

namespace dect2 {
namespace x40 {
namespace {
namespace xg = ::x40gen;
constexpr double kPiB = 3.14159265358979323846;

// A chunk generator g(t0, n) -> n samples from time t0 on, driven in consecutive blocks by the synth
template <class G> void asStream(Scene& out, double fs, std::shared_ptr<G> g) {
    out.stream = [g, fs](uint64_t i0, size_t n, cf32* o) {
        const std::vector<cf32> x = (*g)((double)i0 / fs, n);
        std::copy(x.begin(), x.end(), o);
    };
}

// A constant-frequency phasor by recurrence (the same as cos / sin of an accumulated phase, without the trigonometry per sample)
struct Rot {
    std::complex<double> z{1.0, 0.0}, w{1.0, 0.0}; unsigned n = 0;
    void set(double hz, double fs) { w = std::polar(1.0, 2 * kPiB * hz / fs); }
    cf32 next() { z *= w; if ((++n & 4095u) == 0) z /= std::abs(z); return cf32((float)z.real(), (float)z.imag()); }
};

// ---- 15 Occupancy (test_x40_occupancy.cpp, first case: tones at four channels with duty 0.5, 0.2, 0.9, 0.35, 25 dB in 25 kHz) ----
double chanCentre(double fs, int d) {
    const int chBins = std::max(2, (int)std::lround(25000 / (fs / 2048))), nCh = (int)std::floor(2 * 0.45 * 2048 / chBins);
    return (nCh / 2 + d - nCh / 2.0 + 0.5) * chBins * (fs / 2048);
}
void occupancyScene(double fs, Scene& out) {
    auto sc = std::make_shared<xg::ToneScene>(fs, xg::noiseFor(25, 25000, fs), 5);
    const int dch[4] = {-12, -3, 6, 15};
    const double duty[4] = {0.5, 0.2, 0.9, 0.35}, per[4] = {2.0, 1.0, 5.0, 1.6};
    for (int k = 0; k < 4; k++) {
        xg::SchedTone s; s.hz = chanCentre(fs, dch[k]) + 0.1 * 25000; s.duty = duty[k]; s.period = per[k]; s.phase0 = 0.3 * k;
        sc->tones.push_back(s);
    }
    asStream(out, fs, sc);
}

// ---- 16 Evm (test_x40_evm.cpp: QPSK 9600 Bd, roll-off 0.35, offset 7300 Hz, clock error 150 ppm, rotated constellation, 28 dB Es/N0) ----
void evmScene(double fs, Scene& out) {
    auto x = xg::mpsk(4, 9600, 0.35, fs, 8.0, 7300, 0.0, 150, 4, true);
    xg::addNoise(x, xg::noiseEsN0(28, 9600, fs), 12);
    out.loop = std::move(x);
}

// ---- 17 FreqAcc (test_x40_freqacc.cpp: a carrier 12.34 Hz off, 30 dB in 1 kHz) ----
void freqAccScene(double fs, Scene& out) {
    auto sc = std::make_shared<xg::ToneScene>(fs, xg::noiseFor(30, 1000, fs), 3);
    xg::SchedTone s; s.hz = 12.34; sc->tones.push_back(s);
    asStream(out, fs, sc);
}

// ---- 18 PttLog (test_x40_pttlog.cpp: the scripted session of overs, kerchunks and fades; carrier at 0 Hz, 24 dB in 12.5 kHz) ----
struct Iv { double a, b; };
struct KeyedScene {
    double fs, hz, drift, noise; std::vector<Iv> on, drop; xg::Rng rng; double ph = 0;
    KeyedScene(double f, double h, double d, double n, unsigned s) : fs(f), hz(h), drift(d), noise(n), rng(s) {}
    static double edge(double t, double a, double b) {          // 1 inside [a, b], 5 ms ramps
        if (t < a - 0.005 || t > b + 0.005) return 0; if (t >= a && t <= b) return 1;
        return t < a ? 0.5 - 0.5 * std::cos(kPiB * (t - (a - 0.005)) / 0.005) : 0.5 + 0.5 * std::cos(kPiB * (t - b) / 0.005);
    }
    std::vector<cf32> operator()(double t0, size_t n) {
        std::vector<cf32> x(n); const float sg = (float)std::sqrt(noise / 2);
        for (size_t i = 0; i < n; i++) {
            const double t = t0 + i / fs; double a = 0;
            for (auto& v : on) a = std::max(a, edge(t, v.a, v.b));
            for (auto& v : drop) a = std::min(a, 1.0 - edge(t, v.a, v.b));
            ph += 2 * kPiB * (hz + drift * t) / fs;
            x[i] = (float)a * cf32((float)std::cos(ph), (float)std::sin(ph)) + xg::cg(rng, sg, sg);
        }
        return x;
    }
};
void pttLogScene(double fs, Scene& out) {
    auto k = std::make_shared<KeyedScene>(fs, 0.0, 0.0, xg::noiseFor(24, 12500, fs), 7u);
    k->on = {{10, 14.2}, {20, 22.5}, {30, 31.0}, {40.3, 40.6}, {50, 60.5}, {75, 76.2}, {90, 98}, {100, 101.5}, {110.0, 111.0}, {111.7, 113.0}, {130, 135}, {150, 150.35}, {170, 171.3}, {200, 215}, {300, 303}};
    k->drop = {{12.0, 12.12}, {55, 55.12}, {94, 94.15}, {132, 132.2}};
    asStream(out, fs, k);
}

// ---- 19 Intermod (test_x40_intermod.cpp, case 1: two fading tones through a cubic nonlinearity, k = 0.8; the test ran at 1 Msps, the noise per sample is the same) ----
struct IntermodScene {
    double fs, f1, f2, swing, k, noise; xg::Rng rng; Rot r1, r2; uint64_t cnt = 0; double a1 = 0.2, a2 = 0.2;
    IntermodScene(double f, double fa, double fb, double sw, double kk, double nz) : fs(f), f1(fa), f2(fb), swing(sw), k(kk), noise(nz), rng(3) { r1.set(f1, fs); r2.set(f2, fs); }
    std::vector<cf32> operator()(double t0, size_t n) {
        std::vector<cf32> x(n); const float sg = (float)std::sqrt(noise / 2);
        for (size_t i = 0; i < n; i++, cnt++) {
            if ((cnt & 15) == 0) {      // the levels swing at 0.07 and 0.11 Hz: held for 16 samples
                const double t = t0 + i / fs;
                a1 = 0.2 * std::pow(10.0, swing * std::sin(2 * kPiB * 0.071 * t) / 20); a2 = 0.2 * std::pow(10.0, swing * std::sin(2 * kPiB * 0.113 * t + 1.0) / 20);
            }
            cf32 v = (float)a1 * r1.next() + (float)a2 * r2.next();
            const float pw = std::norm(v); v += (float)k * v * pw;
            x[i] = v + xg::cg(rng, sg, sg);
        }
        return x;
    }
};
void intermodScene(double fs, Scene& out) {
    asStream(out, fs, std::make_shared<IntermodScene>(fs, 120000.0, 190000.0, 5.0, 0.8, 2e-6));
}

// ---- 20 Spur (test_x40_spur.cpp, case 1: IQ mismatch -34 dB, DC, 2nd and 3rd harmonic of signal 1, a fixed spur at 250 kHz; fading signals at +130 and -210 kHz) ----
struct SpurScene {
    double fs, swing, imgAmp, imgPhase, dc, h2, h3, spurAmp, noise; xg::Rng rng; Rot r1, r2, rs; uint64_t cnt = 0; double a1 = 0.2, a2 = 0.2; cf32 imgRot;
    SpurScene(double f, double f1, double f2, double sw, double ia, double ip, double d, double hh2, double hh3, double spurHz, double sa, double nz)
        : fs(f), swing(sw), imgAmp(ia), imgPhase(ip), dc(d), h2(hh2), h3(hh3), spurAmp(sa), noise(nz), rng(5) {
        r1.set(f1, fs); r2.set(f2, fs); rs.set(spurHz, fs); imgRot = (float)imgAmp * cf32((float)std::cos(imgPhase), (float)std::sin(imgPhase));
    }
    std::vector<cf32> operator()(double t0, size_t n) {
        std::vector<cf32> x(n); const float sg = (float)std::sqrt(noise / 2);
        for (size_t i = 0; i < n; i++, cnt++) {
            if ((cnt & 15) == 0) {
                const double t = t0 + i / fs;
                a1 = 0.2 * std::pow(10.0, swing * std::sin(2 * kPiB * 0.067 * t) / 20); a2 = 0.2 * std::pow(10.0, swing * std::sin(2 * kPiB * 0.101 * t + 2.0) / 20);
            }
            const cf32 e1 = (float)a1 * r1.next();
            const cf32 s = e1 + (float)a2 * r2.next();
            cf32 v = s + imgRot * std::conj(s);                    // IQ mismatch: image at -f
            v += (float)h2 * e1 * e1 + (float)h3 * e1 * e1 * e1;    // harmonics of the first signal only
            v += cf32((float)dc, 0) + (float)spurAmp * rs.next();
            x[i] = v + xg::cg(rng, sg, sg);
        }
        return x;
    }
};
void spurScene(double fs, Scene& out) {
    asStream(out, fs, std::make_shared<SpurScene>(fs, 130000.0, -210000.0, 5.0, 0.02, 0.7, 0.01, 0.5, 1.5, 250000.0, 0.005, 2e-6));
}

// ---- 21 DopplerLog (test_x40_dopplerlog.cpp, case 1: a 550 km pass at 5 degrees cross-track, TCA at 400 s, carrier 437.5 MHz, no radio offset) ----
struct Orbit {
    double hKm, betaDeg, f0, tca; double Re = 6371.0, mu = 398600.4418;
    double Ro() const { return Re + hKm; }
    double omega() const { return std::sqrt(mu / (Ro() * Ro() * Ro())); }
    double rangeRate(double t) const {
        const double th = omega() * (t - tca), b = betaDeg * kPiB / 180, Rr = Ro(), Vs = omega() * Rr;
        const double sx = Rr * std::cos(th), sy = Rr * std::sin(th), ox = Re * std::cos(b), oz = Re * std::sin(b);
        const double dx = sx - ox, dy = sy, dz = -oz, rho = std::sqrt(dx * dx + dy * dy + dz * dz);
        return (dx * (-Vs * std::sin(th)) + dy * (Vs * std::cos(th))) / rho;       // km/s
    }
    double doppler(double t) const { return -f0 * rangeRate(t) * 1000 / 299792458.0; }
    double elevation(double t) const { const double b = betaDeg * kPiB / 180; const double th = omega() * (t - tca); const double ox = Re * std::cos(b), oz = Re * std::sin(b); const double sx = Ro() * std::cos(th), sy = Ro() * std::sin(th); const double dx = sx - ox, dy = sy, dz = -oz; const double up = (dx * std::cos(b) + dz * std::sin(b)); return std::asin(up / std::sqrt(dx * dx + dy * dy + dz * dz)) * 180 / kPiB; }
};
struct PassScene {
    Orbit o; double fs, lo, loDrift, noise, fadeDb, tStart, tEnd; xg::Rng rng{7}; double ph = 0, f = 0, amp = 0; bool in = false; uint64_t cnt = 0;
    std::vector<cf32> operator()(double t0, size_t n) {
        std::vector<cf32> x(n); const float sg = (float)std::sqrt(noise / 2);
        for (size_t i = 0; i < n; i++, cnt++) {
            const double t = t0 + i / fs;
            if ((cnt & 63) == 0) {      // the geometry is evaluated every 64 samples (1.3 ms)
                in = t >= tStart && t < tEnd && o.elevation(t) > 3.0;
                if (in) { f = lo + loDrift * t + o.doppler(t); amp = 0.1 * std::pow(10.0, fadeDb * std::sin(2 * kPiB * 0.31 * t) / 20); }
            }
            cf32 v(0, 0);
            if (in) { ph += 2 * kPiB * f / fs; v = (float)amp * cf32((float)std::cos(ph), (float)std::sin(ph)); }
            x[i] = v + xg::cg(rng, sg, sg);
        }
        return x;
    }
};
void dopplerLogScene(double fs, Scene& out) {
    const double f0 = 437.5e6;
    Orbit o{550.0, 5.0, f0, 400.0};
    double ts = 400, te = 400; while (o.elevation(ts) > 3.0) ts -= 1; while (o.elevation(te) > 3.0) te += 1;
    auto p = std::make_shared<PassScene>(PassScene{o, fs, 0.0, 0.0, fs / std::pow(10.0, 50.0 / 10), 0.0, ts, te});
    asStream(out, fs, p);
}

// ---- 22 HopAnalyser (test_x40_hop.cpp, case 1: 16 channels 50 kHz apart, 2 ms dwell, 0.3 ms guard, 10 kbit/s FSK, 30 dB in 25 kHz) ----
struct HopScene {
    double fs, centre, spacing, dwell, guard, jitter, ppm, lo, drift, noise, amp = 1; int nCh; xg::Rng rng{11}; std::mt19937 g{5};
    double ph = 0, tNext = 0, tEnd = 0, f = 0, fskHz = 0; bool init = false;
    std::vector<cf32> operator()(double t0, size_t n) {
        std::vector<cf32> x(n); const float sg = (float)std::sqrt(noise / 2);
        for (size_t i = 0; i < n; i++) {
            const double t = t0 + i / fs;
            if (!init || t >= tNext) {
                init = true; const int ch = (int)(g() % (unsigned)nCh); f = centre + (ch - (nCh - 1) / 2.0) * spacing;
                const double d = dwell * (1 + ppm * 1e-6) * (1 + jitter * ((double)(g() % 2001) / 1000.0 - 1.0));
                tEnd = t + d - guard; tNext = t + d;
            }
            const bool on = t < tEnd;
            if (((long)(t * 10000)) != ((long)((t - 1.0 / fs) * 10000))) fskHz = ((g() & 1) ? 1 : -1) * 3000.0;      // 10 kbit/s FSK, +-3 kHz
            ph += 2 * kPiB * (f + fskHz + lo + drift * t) / fs;
            x[i] = (on ? (float)amp * cf32((float)std::cos(ph), (float)std::sin(ph)) : cf32(0, 0)) + xg::cg(rng, sg, sg);
        }
        return x;
    }
};
void hopScene(double fs, Scene& out) {
    auto h = std::make_shared<HopScene>();
    h->fs = fs; h->centre = 0; h->spacing = 50000; h->dwell = 0.002; h->guard = 0.0003; h->jitter = 0; h->ppm = 0; h->lo = 0; h->drift = 0; h->noise = xg::noiseFor(30, 25000, fs); h->nCh = 16;
    asStream(out, fs, h);
}

// ---- 23 Birdie (test_x40_birdie.cpp, case 1 without the radio shift: a drifting carrier, a steady one, a weak one, a keyed one and an FM carrier in noise of 2e-6 per sample) ----
struct BirdieScene {
    double fs, noise; xg::Rng rng{4}, fr{9}; Rot rA, rB, rW, rK, rF; double lp = 0; uint64_t cnt = 0;
    BirdieScene(double f, double nz) : fs(f), noise(nz) { rB.set(-75000.3, fs); rW.set(300000.0, fs); rK.set(-240000.0, fs); }
    std::vector<cf32> operator()(double t0, size_t n) {
        std::vector<cf32> x(n); const float sg = (float)std::sqrt(noise / 2);
        for (size_t i = 0; i < n; i++, cnt++) {
            const double t = t0 + i / fs;
            lp += 0.02 * (fr.g() - lp);
            if ((cnt & 31) == 0) { rA.set(123456.7 + 0.5 * t, fs); rF.set(450000.0 + 3000 * lp * 4, fs); }     // the drifting and the frequency-modulated carrier: their frequency is updated every 32 samples
            const bool keyed = std::fmod(t + 4000.0, 4.0) < 2.0;
            cf32 v = 0.05f * rA.next() + 0.02f * rB.next() + 0.0015f * rW.next() + 0.03f * rF.next();
            const cf32 k = rK.next(); if (keyed) v += 0.05f * k;
            x[i] = v + xg::cg(rng, sg, sg);
        }
        return x;
    }
};
void birdieScene(double fs, Scene& out) { asStream(out, fs, std::make_shared<BirdieScene>(fs, 2e-6)); }

// ---- 24 Burst (test_x40_burst.cpp, first case without the radio offset: key-fob, sensor, wide and fast bursts around 433.92 MHz, 30 dB in 25 kHz) ----
struct BurstSpec { double t, dur, hz, bw, amp; };
struct BurstScene {
    double fs, noise; std::vector<BurstSpec> bursts; xg::Rng rng{4}; std::vector<double> ph;
    std::vector<cf32> operator()(double t0, size_t n) {
        std::vector<cf32> x(n); const float sg = (float)std::sqrt(noise / 2);
        for (auto& v : x) v = xg::cg(rng, sg, sg);
        if (ph.size() < bursts.size()) ph.assign(bursts.size(), 0.0);
        for (size_t k = 0; k < bursts.size(); k++) {
            const BurstSpec& b = bursts[k]; if (b.t + b.dur < t0 || b.t > t0 + n / fs) continue;
            const size_t i0 = (size_t)std::max(0.0, (b.t - t0) * fs), i1 = (size_t)std::min((double)n, (b.t + b.dur - t0) * fs);
            const int nt = b.bw > 0 ? (int)(b.bw / 4000) : 1;
            for (size_t i = i0; i < i1; i++) {
                const double t = t0 + i / fs; cf32 v(0, 0);
                for (int m = 0; m < nt; m++) { const double f = b.hz + (nt > 1 ? (m - (nt - 1) / 2.0) * b.bw / nt : 0); const double p = 2 * kPiB * f * t + 1.7 * m * m; v += cf32((float)std::cos(p), (float)std::sin(p)); }
                x[i] += (float)(b.amp / nt) * v * (float)(nt > 1 ? std::sqrt((double)nt) : 1.0);
            }
        }
        return x;
    }
};
void burstScene(double fs, Scene& out) {
    auto sc = std::make_shared<BurstScene>(); sc->fs = fs; sc->noise = xg::noiseFor(30, 25000, fs);
    xg::Rng r(2); for (int i = 0; i < 24; i++) sc->bursts.push_back({0.2 + 0.25 * i * (1 + 0.001 * r.g()), 0.0032, 120000, 0, 1.0});
    const double ts[9] = {0.7, 1.1, 1.9, 2.0, 3.3, 3.7, 4.4, 5.0, 5.4}; for (double t : ts) sc->bursts.push_back({t, 0.0011, -310000, 0, 1.0});
    for (int i = 0; i < 6; i++) sc->bursts.push_back({0.5 + 0.9 * i, 0.001, 500000, 400000, 3.0});
    for (int i = 0; i < 5; i++) sc->bursts.push_back({1.3 + 1.1 * i, 0.00035, -700000, 0, 1.0});
    asStream(out, fs, sc);
}

// ---- 25 Fading (test_x40_fading.cpp, case 1: Rayleigh, maximum Doppler 5 Hz, carrier 800 Hz off and drifting 3 Hz/s; the test ran at 16 ksps, the tuning rate is 48 ksps) ----
struct FadeChan {
    double fs, fd, K, lo, drift, noise; int N = 48; std::vector<cf32> ph, rot; xg::Rng rng{7}; double ph0 = 0; bool init = false;
    void setup() {
        xg::Rng r(3); ph.resize((size_t)N); rot.resize((size_t)N);
        for (int n = 0; n < N; n++) {
            const double a = 2 * kPiB * (n + r.g() * 0.0 + 0.37) / N + 0.7 * std::sin(1.3 * n), p = 2 * kPiB * std::fabs(std::sin(7.9 * n + 1));
            ph[(size_t)n] = cf32((float)std::cos(p), (float)std::sin(p));
            const double w = 2 * kPiB * fd * std::cos(a) / fs; rot[(size_t)n] = cf32((float)std::cos(w), (float)std::sin(w));
        }
        init = true;
    }
    std::vector<cf32> operator()(double t0, size_t n) {
        if (!init) setup();
        std::vector<cf32> x(n); const float sg = (float)std::sqrt(noise / 2);
        const float los = (float)std::sqrt(K / (K + 1)), sc = (float)std::sqrt(1.0 / (K + 1) / N);
        for (size_t i = 0; i < n; i++) {
            const double t = t0 + i / fs;
            cf32 s(0, 0); for (int k = 0; k < N; k++) { ph[(size_t)k] *= rot[(size_t)k]; s += ph[(size_t)k]; }
            if ((i & 1023) == 0) for (int k = 0; k < N; k++) ph[(size_t)k] /= std::abs(ph[(size_t)k]);      // keep the rotators on the unit circle
            ph0 += 2 * kPiB * (lo + drift * t) / fs; const cf32 car((float)std::cos(ph0), (float)std::sin(ph0));
            x[i] = (los + sc * s) * car + xg::cg(rng, sg, sg);
        }
        return x;
    }
};
void fadingScene(double fs, Scene& out) {
    auto c = std::make_shared<FadeChan>(); c->fs = fs; c->fd = 5.0; c->K = 0.0; c->lo = 800; c->drift = 3.0; c->noise = 1e-4;
    asStream(out, fs, c);
}

// ---- 26 InputHealth (test_x40_inputhealth.cpp, case 1: a clean radio at -26 dBFS with DC +0.5 % / -0.3 %, gain mismatch 0.8 dB, phase error 2.5 degrees) ----
struct RadioScene {
    double fs, pw, dcI, dcQ, gainDb, phaseDeg, clip; xg::Rng rng{3}; double p1 = 0, p2 = 0;
    std::vector<cf32> operator()(double, size_t n) {
        std::vector<cf32> x(n); const float sg = (float)std::sqrt(pw / 2); const double g = std::pow(10.0, gainDb / 20), ph = phaseDeg * kPiB / 180;
        for (size_t i = 0; i < n; i++) {
            p1 += 2 * kPiB * 123456.0 / fs; p2 += 2 * kPiB * (-300000.0) / fs;
            cf32 s = xg::cg(rng, sg, sg); s += (float)std::sqrt(pw) * 0.3f * (cf32((float)std::cos(p1), (float)std::sin(p1)) + cf32((float)std::cos(p2), (float)std::sin(p2)));
            double I = s.real(), Q = s.imag();
            const double Qm = g * (Q * std::cos(ph) + I * std::sin(ph));
            I += dcI; double Qo = Qm + dcQ;
            I = std::max(-clip, std::min(clip, I)); Qo = std::max(-clip, std::min(clip, Qo));
            x[i] = cf32((float)I, (float)Qo);
        }
        return x;
    }
};
void inputHealthScene(double fs, Scene& out) {
    auto r = std::make_shared<RadioScene>(); r->fs = fs; r->pw = 0.0025; r->dcI = 0.005; r->dcQ = -0.003; r->gainDb = 0.8; r->phaseDeg = 2.5; r->clip = 1.0;
    asStream(out, fs, r);
}

// ---- 27 PhaseNoise (test_x40_phasenoise.cpp, case 1 at 250 ksps: linewidth 20 Hz, white phase floor -125 dBc/Hz, carrier 12345.6 Hz off and drifting 2 Hz/s) ----
struct OscScene {
    double fs, dnu, floorDb, hz, drift, noise, spurHz = 0, spurDbc = -200; xg::Rng rng{9}; double phi = 0, ph = 0, ps = 0;
    std::vector<cf32> operator()(double t0, size_t n) {
        std::vector<cf32> x(n); const double sw = std::sqrt(2 * kPiB * dnu / fs), sfl = std::sqrt(2.0 * std::pow(10.0, floorDb / 10) * 2 * fs / 2 / 2);    // white phase: S_phi (rad^2/Hz one-sided) = 2 L
        const float sg = (float)std::sqrt(noise / 2); const double spurAmp = 2 * std::pow(10.0, spurDbc / 20);        // phase modulation index m for a spur of level m/2 (in amplitude)
        for (size_t i = 0; i < n; i++) {
            const double t = t0 + i / fs; phi += sw * rng.g(); ps += 2 * kPiB * spurHz / fs;
            const double total = phi + sfl * rng.g() + spurAmp * std::sin(ps);
            ph += 2 * kPiB * (hz + drift * t) / fs;
            const double a = ph + total;
            x[i] = cf32((float)std::cos(a), (float)std::sin(a)) + xg::cg(rng, sg, sg);
        }
        return x;
    }
};
void phaseNoiseScene(double fs, Scene& out) {
    auto o = std::make_shared<OscScene>(); o->fs = fs; o->dnu = 20.0; o->floorDb = -125.0; o->hz = 12345.6; o->drift = 2.0; o->noise = 1e-9;
    asStream(out, fs, o);
}
} // namespace

bool sceneB(int variant, double fs, Scene& out) {
    switch (variant) {
        case Occupancy: occupancyScene(fs, out); return true;
        case Evm: evmScene(fs, out); return true;
        case FreqAcc: freqAccScene(fs, out); return true;
        case PttLog: pttLogScene(fs, out); return true;
        case Intermod: intermodScene(fs, out); return true;
        case Spur: spurScene(fs, out); return true;
        case DopplerLog: dopplerLogScene(fs, out); return true;
        case HopAnalyser: hopScene(fs, out); return true;
        case Birdie: birdieScene(fs, out); return true;
        case Burst: burstScene(fs, out); return true;
        case Fading: fadingScene(fs, out); return true;
        case InputHealth: inputHealthScene(fs, out); return true;
        case PhaseNoise: phaseNoiseScene(fs, out); return true;
        default: return false;
    }
}
} // namespace x40
} // namespace dect2
