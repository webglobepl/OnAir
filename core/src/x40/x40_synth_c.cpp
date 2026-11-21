// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Test signals of the x40 modes, group C (see x40_synth.h): the signals of the SSB test meter, SINAD, FSK analyser, Y-factor, CW keying, noise floor, NFM deviation, AFSK, OOK pulse, TX stability,
// occupied bandwidth, PAPR, spectral kurtosis and glitch finder. Each is the first (main) case of the mode's own test (tests/x40/test_x40_<name>.cpp), the generator logic is the test's.
#include "dect2/x40/x40_synth.h"
#include "dect2/x40/gen/x40_gen4.h"
#include "dect2/x40/x40_rx.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <random>
#include <string>
#include <vector>

namespace dect2 {
namespace x40 {
namespace {
namespace gg = x40gen;
constexpr double kP = x40gen::kPi;

// A generator of the tests (called with the time of its first sample and a count, returns the samples; keeps its own state) as a stream, scaled by `scale`
template <class G> void asStream(Scene& s, G gen, double fs, float scale) {
    auto g = std::make_shared<G>(std::move(gen));
    s.stream = [g, fs, scale](uint64_t i0, size_t n, cf32* out) {
        const std::vector<cf32> v = (*g)((double)i0 / fs, n);
        for (size_t i = 0; i < n; i++) out[i] = v[i] * scale;
    };
}

// ---- SsbTest: one tone at 1000 Hz of an upper-sideband transmitter, the radio tuned off by d Hz: carrier -50 dBc, opposite sideband -55, harmonics 2..5 at -60 -58 -70 -66
void addT(gg::ToneScene& sc, double hz, double dbc) { gg::SchedTone t; t.hz = hz; t.amp = std::pow(10.0, dbc / 20); sc.tones.push_back(t); }

// ---- SINAD: an FM carrier modulated with a test tone, with noise
struct SinadSrc {
    double fs, dev, tone, lo, drift, noise, h2 = 0, h3 = 0; gg::Rng rng{5}; double ph = 0;
    std::vector<cf32> operator()(double t0, size_t n) {
        std::vector<cf32> x(n); const float sg = (float)std::sqrt(noise / 2);
        for (size_t i = 0; i < n; i++) {
            const double t = t0 + i / fs, w = 2 * kP * tone * t;
            const double m = std::sin(w) + h2 * std::sin(2 * w + 0.4) + h3 * std::sin(3 * w + 1.1);
            ph += 2 * kP * (lo + drift * t + dev * m) / fs;
            x[i] = cf32((float)std::cos(ph), (float)std::sin(ph)) + gg::cg(rng, sg, sg);
        }
        return x;
    }
};

// ---- FSK analyser: 2- or 4-level FSK with Gaussian pulse shaping, noise, a carrier offset and a symbol clock error
std::vector<cf32> fskSig(int levels, double baud, double dev, double bt, double fs, double seconds, double off, double ppm, unsigned seed, double noise) {
    std::mt19937 g(seed); const long nsym = (long)(seconds * baud * (1 + ppm * 1e-6)) + 40; std::vector<double> a((size_t)nsym);
    for (auto& v : a) { if (levels == 2) v = (g() & 1) ? 1.0 : -1.0; else { const int q = (int)(g() % 4); v = (q == 0 ? -3 : q == 1 ? -1 : q == 2 ? 1 : 3) / (levels == 4 ? 3.0 : 1.0); } }
    const double T = 1.0 / baud / (1 + ppm * 1e-6); const size_t N = (size_t)(fs * seconds); std::vector<cf32> x(N);
    const double sigma = (bt > 0 ? std::sqrt(std::log(2.0)) / (2 * kP * bt) : 0.12) * T;
    double ph = 0; gg::Rng r(seed + 1); const float sg = (float)std::sqrt(noise / 2);
    for (size_t i = 0; i < N; i++) {
        const double t = i / fs; const long k0 = (long)std::floor(t / T); double f = 0;
        for (long k = k0 - 3; k <= k0 + 3; k++) { if (k < 0 || k >= nsym) continue; const double tc = (k + 0.5) * T; const double w = 0.5 * (std::erf((t - tc + T / 2) / (std::sqrt(2.0) * sigma)) - std::erf((t - tc - T / 2) / (std::sqrt(2.0) * sigma))); f += a[(size_t)k] * w; }
        ph += 2 * kP * (off + dev * f) / fs;
        x[i] = cf32((float)std::cos(ph), (float)std::sin(ph)) + gg::cg(r, sg, sg);
    }
    return x;
}

// ---- CW keying: a keyed carrier with raised-cosine rise and fall
const char* const kMorse[26] = {".-", "-...", "-.-.", "-..", ".", "..-.", "--.", "....", "..", ".---", "-.-", ".-..", "--", "-.", "---", ".--.", "--.-", ".-.", "...", "-", "..-", "...-", ".--", "-..-", "-.--", "--.."};
struct Iv { double a, b; };
struct Keyer { double wpm = 20, dahRatio = 3.0, weight = 1.0, charGap = 3, wordGap = 7, cv = 0; };
std::vector<Iv> sendText(const std::string& text, const Keyer& k, unsigned seed, double start = 1.0) {
    std::vector<Iv> v; std::mt19937 g(seed); const double T = 1.2 / k.wpm; double t = start;
    auto jit = [&]() { return 1.0 + k.cv * (((double)(g() % 2001) / 1000.0) - 1.0); };
    for (char c : text) {
        if (c == ' ') { t += (k.wordGap - k.charGap) * T; continue; }
        const char* m = kMorse[c - 'A'];
        for (const char* e = m; *e; e++) {
            const double d = (*e == '.' ? 1.0 : k.dahRatio) * T * k.weight * jit();
            v.push_back({t, t + d}); t += d + T * (2.0 - k.weight);
        }
        t += (k.charGap - 1.0) * T;
    }
    return v;
}
struct CwSrc {
    double fs, hz, drift, noise, ramp, chirpHz, chirpTau; std::vector<Iv> iv; gg::Rng rng{9}; double ph = 0, fadeDb = 0;
    double amp(double t) const { double a = 0; for (auto& v : iv) { if (t < v.a - ramp / 2 || t > v.b + ramp / 2) continue; double q; if (t < v.a + ramp / 2) q = 0.5 - 0.5 * std::cos(kP * (t - (v.a - ramp / 2)) / ramp); else if (t > v.b - ramp / 2) q = 0.5 + 0.5 * std::cos(kP * (t - (v.b - ramp / 2)) / ramp); else q = 1; a = std::max(a, q); } return a; }
    double chirpAt(double t) const { for (auto& v : iv) if (t >= v.a && t <= v.b + 0.02) return chirpHz * std::exp(-(t - v.a) / chirpTau); return 0; }
    std::vector<cf32> operator()(double t0, size_t n) {
        std::vector<cf32> x(n); const float sg = (float)std::sqrt(noise / 2);
        for (size_t i = 0; i < n; i++) { const double t = t0 + i / fs; const double f = hz + drift * t + chirpAt(t); ph += 2 * kP * f / fs; const double a = amp(t) * std::pow(10.0, fadeDb * std::sin(2 * kP * 0.2 * t) / 20); x[i] = (float)a * cf32((float)std::cos(ph), (float)std::sin(ph)) + gg::cg(rng, sg, sg); }
        return x;
    }
};

// ---- Noise floor: white noise of power p0; between t1 and t2 extra noise in the sub-band around hz (a one-pole low-pass of bandwidth bw mixed up); a strong narrow signal all along
struct NfSrc {
    double fs, p0, hz, bw, extra, t1, t2, narrowAmp, narrowHz; gg::Rng rng{3}, rng2{4}; cf32 lp{0, 0}; double ph = 0, pn = 0;
    std::vector<cf32> operator()(double t0, size_t n) {
        std::vector<cf32> x(n); const float a = (float)(1 - std::exp(-2 * kP * bw / 2 / fs));
        const float s = (float)std::sqrt(p0 / 2); const float ra = (float)std::sqrt(extra * p0 * 2 * 2 * kP * bw / 2 / fs / 2) * 3.0f;
        for (size_t i = 0; i < n; i++) {
            const double t = t0 + i / fs;
            cf32 v = gg::cg(rng, s, s);
            ph += 2 * kP * hz / fs; pn += 2 * kP * narrowHz / fs;
            if (t >= t1 && t < t2) { lp += a * (gg::cg(rng2, 1, 1) - lp); v += ra * lp * cf32((float)std::cos(ph), (float)std::sin(ph)); }
            if (narrowAmp > 0) v += (float)narrowAmp * cf32((float)std::cos(pn), (float)std::sin(pn));
            x[i] = v;
        }
        return x;
    }
};

// ---- NFM deviation: a voice-like audio (peak voiceDev) plus a CTCSS tone, FM, noise
struct NfmSrc {
    double fs, voiceDev, ctcss, ctcssDev, lo, drift, noise; gg::Rng rng{5}; double ph = 0;
    double audio(double t) const { return (0.45 * std::sin(2 * kP * 523.0 * t) + 0.3 * std::sin(2 * kP * 1117.0 * t + 1.0) + 0.2 * std::sin(2 * kP * 1931.0 * t + 2.0) + 0.1 * std::sin(2 * kP * 2707.0 * t + 0.3)) * voiceDev; }
    std::vector<cf32> operator()(double t0, size_t n) {
        std::vector<cf32> x(n); const float sg = (float)std::sqrt(noise / 2);
        for (size_t i = 0; i < n; i++) { const double t = t0 + i / fs; const double dev = audio(t) + ctcssDev * std::sin(2 * kP * ctcss * t + 0.5); ph += 2 * kP * (lo + drift * t + dev) / fs; x[i] = cf32((float)std::cos(ph), (float)std::sin(ph)) + gg::cg(rng, sg, sg); }
        return x;
    }
};

// ---- AFSK: bursts of 1200 / 2200 Hz audio frequency shift keying on an FM carrier
struct TncSrc {
    double fs, dev, twistDb, baud, ppm, lo, noise, period, burstLen; gg::Rng rng{5}; std::mt19937 g{7}; double aph = 0, ph = 0; int bit = 0; double tNextBit = 0;
    std::vector<cf32> operator()(double t0, size_t n) {
        std::vector<cf32> x(n); const float sg = (float)std::sqrt(noise / 2);
        const double aMark = 1.0, aSpace = std::pow(10.0, twistDb / 20), norm = std::max(aMark, aSpace);
        for (size_t i = 0; i < n; i++) {
            const double t = t0 + i / fs; const double u = std::fmod(t, period); const bool on = t >= 0.5 && u < burstLen;
            double m = 0;
            if (on) { if (t >= tNextBit) { bit ^= (g() & 1); tNextBit = t + 1.0 / (baud * (1 + ppm * 1e-6)); } const double f = bit ? 2200.0 : 1200.0; aph += 2 * kP * f / fs; m = (bit ? aSpace : aMark) / norm * std::sin(aph); }
            ph += 2 * kP * (lo + dev * m) / fs;
            x[i] = cf32((float)std::cos(ph), (float)std::sin(ph)) + gg::cg(rng, sg, sg);
        }
        return x;
    }
};

// ---- OOK pulse: a remote-control style frame train (PT2262-like PWM)
struct Seg { double dur; bool hi; };
std::vector<Seg> pwmFrame(const std::string& bits, double T, double jit, unsigned seed) {
    std::vector<Seg> s; std::mt19937 g(seed); auto j = [&]() { return 1.0 + jit * (((double)(g() % 2001) / 1000.0) - 1.0); };
    for (char b : bits) { if (b == '0') { s.push_back({1 * T * j(), true}); s.push_back({3 * T * j(), false}); } else { s.push_back({3 * T * j(), true}); s.push_back({1 * T * j(), false}); } }
    s.push_back({1 * T * j(), true}); s.push_back({31 * T * j(), false}); return s;
}
std::vector<Seg> repeatFrame(const std::vector<Seg>& f, int n, double gap) { std::vector<Seg> s; for (int i = 0; i < n; i++) { s.insert(s.end(), f.begin(), f.end()); s.push_back({gap, false}); } return s; }
struct OokSrc {
    double fs, lo, noise; std::vector<Seg> segs; double start = 0.2; gg::Rng rng{3}; double ph = 0; std::vector<double> edges;
    void prep() { double t = start; edges.clear(); for (auto& s : segs) { edges.push_back(t); t += s.dur; } edges.push_back(t); }
    bool level(double t) const { if (t < start || t >= edges.back()) return false; const size_t i = (size_t)(std::upper_bound(edges.begin(), edges.end(), t) - edges.begin()) - 1; return segs[i].hi; }
    std::vector<cf32> operator()(double t0, size_t n) {
        if (edges.empty()) prep();
        std::vector<cf32> x(n); const float sg = (float)std::sqrt(noise / 2);
        for (size_t i = 0; i < n; i++) { const double t = t0 + i / fs; ph += 2 * kP * lo / fs; x[i] = (level(t) ? cf32((float)std::cos(ph), (float)std::sin(ph)) : cf32(0, 0)) + gg::cg(rng, sg, sg); }
        return x;
    }
};

// ---- TX stability: key-ups with a start offset that settles to the final frequency, with drift and noise
struct TxSrc {
    double fs, final0, startOff, tau, drift, modDev, noise; std::vector<Iv> iv; gg::Rng rng{3}; double ph = 0;
    std::vector<cf32> operator()(double t0, size_t n) {
        std::vector<cf32> x(n); const float sg = (float)std::sqrt(noise / 2);
        for (size_t i = 0; i < n; i++) {
            const double t = t0 + i / fs; double amp = 0, f = 0;
            for (auto& v : iv) if (t >= v.a && t < v.b) { const double u = t - v.a; amp = std::min(1.0, u / 0.004) * std::min(1.0, (v.b - t) / 0.004); f = final0 + startOff * std::exp(-u / tau) + drift * u + modDev * std::sin(2 * kP * 1000 * t); }
            ph += 2 * kP * f / fs;
            x[i] = (float)amp * cf32((float)std::cos(ph), (float)std::sin(ph)) + gg::cg(rng, sg, sg);
        }
        return x;
    }
};

// ---- Glitch: a clean tone; the caller removes and repeats samples
void toneInto(std::vector<cf32>& x, size_t n, double fs, double hz, double amp, double noise, unsigned seed) {
    gg::Rng r(seed); x.clear(); x.reserve(n + 8); x.resize(n); double ph = 0; const float sg = (float)std::sqrt(noise / 2);
    for (size_t i = 0; i < n; i++) { ph += 2 * kP * hz / fs; x[i] = (float)amp * cf32((float)std::cos(ph), (float)std::sin(ph)) + gg::cg(r, sg, sg); }
}

// ---- Y-factor: noise of power p0 (a gain drift of 0.01 dB per second) with a noise source adding the hot state in every other `half` seconds
struct YfSrc {
    double fs, p0, ydb, half; gg::Rng rng{5};
    std::vector<cf32> operator()(double t0, size_t n) {
        std::vector<cf32> x(n);
        const double drift = std::pow(10.0, 0.01 * t0 / 10), hot = std::pow(10.0, ydb / 10);
        const float sc = (float)std::sqrt(p0 * drift / 2), sh = (float)std::sqrt(p0 * drift * hot / 2);
        for (size_t i = 0; i < n; i++) { const double t = t0 + i / fs; const bool on = (long)(t / half) % 2 == 1; const float s = on ? sh : sc; x[i] = gg::cg(rng, s, s); }
        return x;
    }
};

// ---- PAPR: complex Gaussian noise
struct GaussSrc {
    gg::Rng rng; float s;
    GaussSrc(unsigned seed, double pw) : rng(seed), s((float)std::sqrt(pw / 2)) {}
    std::vector<cf32> operator()(double, size_t n) { std::vector<cf32> x(n); for (auto& v : x) v = gg::cg(rng, s, s); return x; }
};
} // namespace

bool sceneC(int variant, double fs, Scene& out) {
    switch (variant) {
    case SsbTest: {   // 14 s of one tone (1000 Hz, upper sideband), the radio off by d Hz; every frequency is a whole number of cycles in 14 s, so the loop is seamless
        const double d = fs == 48000 ? 35.0 : fs == 12000 ? -20.0 : 8.0;
        gg::ToneScene sc(fs, gg::noiseFor(95, 3000, fs), 4);
        addT(sc, d, -50); addT(sc, d + 1000, 0); addT(sc, d - 1000, -55);
        const double hh[4] = {-60, -58, -70, -66};
        for (int i = 0; i < 4; i++) addT(sc, d + 1000.0 * (i + 2), hh[i]);
        out.loop = sc(0.0, (size_t)(14.0 * fs));
        return true; }
    case Sinad: {     // 10 s: 1000 Hz tone, 3 kHz deviation, carrier to noise 30 dB in 16 kHz, offset 3000 Hz drifting 5 Hz per second
        SinadSrc f{fs, 3000, 1000, 3000.0, 5.0, gg::noiseFor(30, 16000, fs)};
        out.loop = f(0.0, (size_t)(10.0 * fs));
        return true; }
    case FskAnalyser: {   // 12 s of 9600 Bd GFSK (BT 0.5, +-2400 Hz), 5 kHz off, clock +150 ppm, carrier to noise 30 dB in 50 kHz
        out.loop = fskSig(2, 9600, 2400, 0.5, fs, 12.0, 5000, 150, 3, gg::noiseFor(30, 50000, fs));
        return true; }
    case YFactor: {   // a noise source switched on and off every 2 s (hot state 3 dB over the cold one), as a stream (2 Msps); scaled to keep the peaks under the stream limit
        asStream(out, YfSrc{fs, 1.0, 3.0, 2.0}, fs, 0.1f);
        return true; }
    case CwKeying: {  // 20 wpm text, 6 ms rise and fall, carrier to noise 40 dB in 500 Hz, the loop ends 3 s after the last element
        const std::string text = "CQ CQ DE WIAW WIAW K PARIS PARIS QRZ TEST";
        Keyer k; CwSrc s{fs, 0.0, 0.0, gg::noiseFor(40, 500, fs), 0.006, 0.0, 0.02}; s.iv = sendText(text, k, 4);
        const double end = s.iv.back().b + 3.0;
        out.loop = s(0.0, (size_t)(end * fs));
        return true; }
    case NoiseFloor: {   // white noise; a 10 s rise of the noise in the sub-band at +300 kHz from 32 s (a strong narrow signal at -400 kHz all along); doubled in amplitude (+6.02 dB)
        asStream(out, NfSrc{fs, 1e-3, 300000, 250000, 2.0, 32.0, 42.0, 0.05, -400000}, fs, 2.0f);
        return true; }
    case NfmDev: {    // 10 s: voice peak about 1.5 kHz, CTCSS 100.0 Hz at 400 Hz deviation, offset 1500 Hz drifting 3 Hz per second, carrier to noise 30 dB in 16 kHz
        NfmSrc tx{fs, 1600, 100.0, 400, 1500, 3.0, gg::noiseFor(30, 16000, fs)};
        out.loop = tx(0.0, (size_t)(10.0 * fs));
        return true; }
    case Afsk: {      // 14 s: 0.5 s bursts of 1200 Bd AFSK every 2 s, 3 kHz deviation, no twist, carrier to noise 30 dB in 16 kHz
        TncSrc tx{fs, 3000, 0, 1200, 0, 0, gg::noiseFor(30, 16000, fs), 2.0, 0.5};
        out.loop = tx(0.0, (size_t)(14.0 * fs));
        return true; }
    case OokPulse: {  // 1 s: four 24-bit PT2262-like frames (T = 350 us) from 0.2 s, carrier to noise 25 dB in 100 kHz
        OokSrc o{fs, 0.0, gg::noiseFor(25, 100000, fs), repeatFrame(pwmFrame("101100101001110010100110", 350e-6, 0.0, 3), 4, 0.0)};
        out.loop = o(0.0, (size_t)(1.0 * fs));
        return true; }
    case TxStability: {   // 26 s: key-ups 4 - 10 s, 14 - 14.4 s (too short to analyse) and 18 - 22 s; final +500 Hz, starting 250 Hz higher, settling with tau 0.15 s
        TxSrc tx{fs, 500, 250, 0.15, 0, 0, gg::noiseFor(35, 16000, fs), {{4.0, 10.0}, {14.0, 14.4}, {18.0, 22.0}}};
        out.loop = tx(0.0, (size_t)(26.0 * fs));
        return true; }
    case OccBw: {     // 6 s of QPSK, 25 kBd, root-raised-cosine 0.35, Es/N0 40 dB
        out.loop = gg::mpsk(4, 25000, 0.35, fs, 6.0, 0, 0, 0, 3); gg::addNoise(out.loop, gg::noiseEsN0(40, 25000, fs), 5);
        return true; }
    case Papr: {      // Gaussian noise (the stream, doubled in amplitude)
        asStream(out, GaussSrc(5, 1e-2), fs, 2.0f);
        return true; }
    case SpecKurt: {  // 2 s (whole cycles of every tone and pulse period): a steady carrier at +300 kHz and a pulsed one (duty 10 %, period 4 ms) at -400 kHz, in noise
        gg::ToneScene sc(fs, 1.0, 4);
        { gg::SchedTone s; s.hz = 300000; s.amp = 8.0; sc.tones.push_back(s); }
        { gg::SchedTone s; s.hz = -400000; s.amp = 40.0; s.period = 0.004; s.duty = 0.1; sc.tones.push_back(s); }
        out.loop = sc(0.0, (size_t)(2.0 * fs));
        return true; }
    case Glitch: {    // 4.5 s of a 123456 Hz tone with samples dropped (1, 2, 3, 5 at 1.0, 1.5, 2.0, 2.5 s) and repeated (1, 2 at 3.0, 3.5 s)
        std::vector<cf32> x; toneInto(x, (size_t)(fs * 4.5), fs, 123456.0, 1.0, 1e-4, 3);
        struct Ev { double t; int n; };
        const Ev ev[] = {{3.5, -2}, {3.0, -1}, {2.5, 5}, {2.0, 3}, {1.5, 2}, {1.0, 1}};      // later first, so earlier indices stay valid
        for (auto& e : ev) {
            const size_t i = (size_t)(e.t * fs);
            if (e.n > 0) x.erase(x.begin() + (long)i, x.begin() + (long)i + e.n);
            else { const std::vector<cf32> rep(x.begin() + (long)i, x.begin() + (long)i + (-e.n)); x.insert(x.begin() + (long)i, rep.begin(), rep.end()); }
        }
        out.loop = std::move(x);
        return true; }
    default: return false;
    }
}
} // namespace x40
} // namespace dect2
