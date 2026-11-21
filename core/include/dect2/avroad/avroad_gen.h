// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Test signals for the aviation, rail and road receivers: the frame builders and scene generators the tests and the synthetic source (makeAvRoadSynth) share.
// Nothing is transmitted: the samples only exist in memory or in a file.
#pragma once
#include "dect2/avroad/avroad_proto.h"
#include "dect2/common/ring.h"
#include "dect2/mesh/mesh_lora.h"
#include "dect2/wifi/wifi_ofdm.h"
#include <algorithm>
#include <functional>
#include <cmath>
#include <complex>
#include <cstdint>
#include <random>
#include <string>
#include <vector>

namespace avgen {
using dect2::cf32;
using namespace dect2::avroad;
namespace lora = dect2::lora;

inline constexpr double kPi = 3.14159265358979323846;

inline void addNoise(std::vector<cf32>& x, double snrDb, double sigPower, unsigned seed) {
    std::mt19937 r(seed);
    std::normal_distribution<float> n(0, (float)std::sqrt(sigPower / std::pow(10.0, snrDb / 10) / 2));
    for (auto& v : x) v += cf32(n(r), n(r));
}

inline void mix(std::vector<cf32>& x, double hz, double fs) {
    double p = 0; const double d = 2 * kPi * hz / fs;
    for (auto& v : x) { v *= cf32((float)std::cos(p), (float)std::sin(p)); p += d; }
}

// Tone-keyed FM (AFSK): bits at rate, tones f0 / f1, peak deviation dev
inline void appendAfskFm(std::vector<cf32>& out, const std::vector<uint8_t>& bits, double bitRate, double fs, double f0, double f1, double dev, double& tonePhase, double& carrierPhase, double clockPpm = 0) {
    const double spb = fs / bitRate * (1 + clockPpm * 1e-6);
    double pos = 0; size_t i = 0;
    while (i < bits.size()) {
        const double f = bits[i] ? f1 : f0;
        tonePhase += 2 * kPi * f / fs;
        const float a = (float)std::sin(tonePhase);
        carrierPhase += 2 * kPi * dev * a / fs;
        out.push_back(cf32((float)std::cos(carrierPhase), (float)std::sin(carrierPhase)));
        if (++pos >= spb) { pos -= spb; i++; }
    }
}

// ---- AAR end of train frame (PyEOT field positions)
struct EotFields { int chaining = 0, batt = 3, type = 0; uint32_t unit = 12345; int psi = 90, charge = 100, spare = 0, valve = 1, conf = 0, turbine = 0, motion = 1, mkrBatt = 0, mkrLight = 1; };
inline std::vector<uint8_t> eotDataBits(const EotFields& f) {
    std::vector<uint8_t> d(45);
    auto lsb = [&](int a, int n, uint32_t v) { for (int i = 0; i < n; i++) d[a + i] = v >> i & 1; };
    lsb(0, 2, (uint32_t)f.chaining);
    d[2] = f.batt & 1; d[3] = f.batt >> 1 & 1;
    d[4] = f.type >> 2 & 1; d[5] = f.type >> 1 & 1; d[6] = f.type & 1;
    lsb(7, 17, f.unit); lsb(24, 7, (uint32_t)f.psi); lsb(31, 7, (uint32_t)f.charge);
    d[38] = f.spare; d[39] = f.valve; d[40] = f.conf; d[41] = f.turbine; d[42] = f.motion; d[43] = f.mkrBatt; d[44] = f.mkrLight;
    return d;
}
inline std::vector<uint8_t> eotFrameBits(const std::vector<uint8_t>& d, int preamble = 69) {
    const char* gen = "1111001101000001111", *key = "101011011101110000";
    std::vector<uint8_t> r(63, 0);
    for (int i = 0; i < 45; i++) r[i] = d[44 - i];
    for (int i = 0; i < 45; i++) if (r[i]) for (int j = 0; j < 19; j++) r[i + j] ^= (uint8_t)(gen[j] - '0');
    std::vector<uint8_t> b;
    for (int i = 0; i < preamble; i++) b.push_back((uint8_t)((i ^ (preamble - 1)) & 1));      // ends in 0 1 0 1 ... so that the sync below continues the pattern
    for (const char* s = "11100010010"; *s; s++) b.push_back((uint8_t)(*s - '0'));
    b.insert(b.end(), d.begin(), d.end());
    for (int i = 0; i < 18; i++) b.push_back((uint8_t)(r[45 + i] ^ (key[i] - '0')));
    return b;
}

// ---- Two-level FM: bits (Manchester or plain chips) at chipRate, +-dev, Gaussian-free
inline void appendFsk(std::vector<cf32>& out, const std::vector<uint8_t>& chips, double chipRate, double fs, double dev, double& ph, double amp = 1, double ppm = 0) {
    const double spc = fs / chipRate * (1 + ppm * 1e-6);
    double acc = 0; size_t i = 0;
    while (i < chips.size()) {
        ph += 2 * kPi * (chips[i] ? dev : -dev) / fs;
        out.push_back(cf32((float)(amp * std::cos(ph)), (float)(amp * std::sin(ph))));
        if (++acc >= spc) { acc -= spc; i++; }
    }
}


// ---- OGN
inline std::vector<uint8_t> ognPacket(uint32_t addr, int acft, double lat, double lon, int altM) {
    std::vector<uint8_t> p(26);
    uint32_t h = addr | 3u << 24;
    if (__builtin_popcount(h & 0x0FFFFFFF) & 1) h ^= 0x08000000;
    int32_t la = (int32_t)std::lround(lat * 600000) >> 3, lo = (int32_t)std::lround(lon * 600000) >> 4;
    uint32_t w[5] = {h, (uint32_t)(la & 0xFFFFFF) | 12u << 24, (uint32_t)(lo & 0xFFFFFF), (uint32_t)altM | 123u << 14, 512u | (uint32_t)acft << 20};
    for (int i = 0; i < 5; i++) memcpy(p.data() + 4 * i, &w[i], 4);
    ognWhiten(p.data());
    ognParity(p.data());
    return p;
}
inline std::vector<uint8_t> ognChips(const std::vector<uint8_t>& p, int preamble = 8) {
    std::vector<uint8_t> c;
    auto man = [&](int b) { c.push_back((uint8_t)(b ^ 1)); c.push_back((uint8_t)b); };   // bit 1 is chips 01
    for (int i = 0; i < preamble; i++) man(i & 1);
    uint32_t s = 0x0AF3656C;
    for (int i = 31; i >= 0; i--) man(s >> i & 1);
    for (uint8_t v : p) for (int i = 7; i >= 0; i--) man(v >> i & 1);
    return c;
}
inline std::vector<cf32> ognScene(double fs, double chanHz, const std::vector<std::vector<uint8_t>>& pk, double ppm = 0, double gap = 0.02) {
    std::vector<cf32> x((size_t)(fs * 0.01)); double ph = 0;
    for (auto& p : pk) { appendFsk(x, ognChips(p), 100e3, fs, 50e3, ph, 1, ppm); x.resize(x.size() + (size_t)(fs * gap)); }
    mix(x, chanHz, fs);
    return x;
}

// ---- FANET
inline std::vector<uint8_t> fanetTrack(int mfg, int dev, double lat, double lon, int alt) {
    std::vector<uint8_t> p = {1, (uint8_t)mfg, (uint8_t)dev, (uint8_t)(dev >> 8)};
    int32_t la = (int32_t)std::lround(lat * 93206), lo = (int32_t)std::lround(lon * 46603);
    for (int i = 0; i < 3; i++) p.push_back((uint8_t)(la >> (8 * i)));
    for (int i = 0; i < 3; i++) p.push_back((uint8_t)(lo >> (8 * i)));
    uint16_t t = (uint16_t)(alt & 0x7FF) | 1 << 12 | 1 << 15;
    p.push_back((uint8_t)t); p.push_back((uint8_t)(t >> 8));
    p.push_back(40); p.push_back(12); p.push_back(64);
    return p;
}
inline std::vector<cf32> fanetIq(double fs, const std::vector<std::vector<uint8_t>>& pk, double bw, double freq, double ppm = 0) {
    lora::Params lp; lp.sf = 7; lp.bwHz = bw; lp.cr = 5; lp.preamble = 12; lp.syncWord = 0xF1; lp.crc = true;
    std::vector<cf32> out((size_t)(fs * (0.05 + 0.06 * (double)pk.size())));
    double t = 0.02;
    for (auto& p : pk) { lora::TxFrame f; f.p = lp; f.data = lora::encode(lp, p.data(), p.size()); f.startSec = t; f.freqHz = freq; f.sroPpm = ppm; f.amp = 1; f.render(out.data(), out.size(), 0, fs); t = f.endSec() + 0.01; }
    return out;
}

// ---- ERMES
struct ErmesMsg { uint32_t addr; int cat; std::vector<uint32_t> data; };
// One batch of codewords
inline std::vector<uint32_t> ermesBatch(const ErmesSystem& s, std::vector<uint32_t> addrs, const std::vector<ErmesMsg>& msgs) {
    std::vector<uint32_t> w;
    w.push_back(kErmesPreamble); w.push_back(kErmesSync);
    uint32_t si0 = (uint32_t)s.country << 11 | (uint32_t)s.oper << 8 | (uint32_t)s.area << 2 | (uint32_t)s.eti << 1 | (uint32_t)s.bai;
    uint32_t si1 = (uint32_t)s.fsi << 13 | (uint32_t)s.cycle << 7 | (uint32_t)s.subseq << 4 | (uint32_t)s.batch;
    uint32_t ssi = (uint32_t)s.ssit << 14 | (uint32_t)s.ssif;
    w.push_back(ermesEncode(si0)); w.push_back(ermesEncode(si1)); w.push_back(ermesEncode(ssi));
    for (uint32_t a : addrs) w.push_back(ermesEncode(a));
    const int I = (int)addrs.size(), J = 9 - (4 + I) % 9;
    for (int i = 0; i < J; i++) w.push_back(kErmesApt);
    // message words in plain order
    std::vector<uint32_t> m;
    m.push_back(kErmesDelim);
    for (auto& g : msgs) {
        m.push_back(ermesEncode(g.addr >> 4));
        m.push_back(ermesEncode((g.addr & 0xF) << 14 | 1u << 9 | (uint32_t)g.cat << 3));
        for (uint32_t d : g.data) m.push_back(ermesEncode(d));
        m.push_back(kErmesDelim);
    }
    const int total = s.batch == 15 ? 190 : 154;
    while ((int)(w.size() + m.size()) < total) m.push_back(kErmesDelim);
    while (w.size() + m.size() > (size_t)total) m.pop_back();
    // interleave nine by thirty
    for (size_t b = 0; b + 9 <= m.size(); b += 9) {
        uint32_t tx[9] = {}; int k = 0;
        for (int col = 0; col < 30; col++) for (int row = 0; row < 9; row++) { if (m[b + (size_t)row] >> (29 - col) & 1) tx[k / 30] |= 1u << (29 - k % 30); k++; }
        for (uint32_t v : tx) w.push_back(v);
    }
    return w;
}
inline constexpr float kLevel[4] = {-4687.5f, -1562.5f, 4687.5f, 1562.5f};   // symbol 00, 01, 10, 11
inline void ermesAddWords(std::vector<cf32>& x, const std::vector<uint32_t>& w, double fs, double ph0, double& phase, double ppm) {
    (void)ph0;
    const double sps = fs / 3125 * (1 + ppm * 1e-6);
    double acc = 0; int cur = 0; int wi = 0, bi = 28;
    float lp = 0; const float a = (float)(1 - std::exp(-2 * kPi * 3000 / fs));
    while (wi < (int)w.size()) {
        cur = (int)(w[(size_t)wi] >> bi & 3);
        lp += a * (kLevel[cur] - lp);
        phase += 2 * kPi * lp / fs;
        x.push_back(cf32((float)std::cos(phase), (float)std::sin(phase)));
        if (++acc >= sps) { acc -= sps; bi -= 2; if (bi < 0) { bi = 28; wi++; } }
    }
}
inline std::vector<uint32_t> ermesAlpha(const std::string& t) {
    std::vector<uint8_t> b;
    auto put = [&](int v) { for (int i = 6; i >= 0; i--) b.push_back((uint8_t)(v >> i & 1)); };
    for (char c : t) put(c);
    while (b.size() % 18) put(0x11);
    std::vector<uint32_t> w; for (size_t i = 0; i + 18 <= b.size(); i += 18) { uint32_t v = 0; for (int k = 0; k < 18; k++) v = v << 1 | b[i + (size_t)k]; w.push_back(v); }
    return w;
}

// ---- 802.11p
// Discrete Fourier synthesis of one OFDM symbol (64 points, unitary as in the wifi code)
inline void ppduSynth(std::vector<cf32>& out, const std::vector<cf32>& X) {
    std::vector<cf32> t(64);
    for (int n = 0; n < 64; n++) { std::complex<double> acc(0); for (int k = 0; k < 64; k++) acc += std::complex<double>(X[(size_t)k]) * std::polar(1.0, 2 * kPi * k * n / 64); t[(size_t)n] = cf32(acc / std::sqrt(52.0)); }
    for (int i = 48; i < 64; i++) out.push_back(t[(size_t)i]);
    out.insert(out.end(), t.begin(), t.end());
}
inline int car(int k) { return k < 0 ? k + 64 : k; }
// 802.11a framing at either rate; samples at 20 Msps
inline std::vector<cf32> ppdu(const std::vector<uint8_t>& mpdu, bool qpsk) {
    uint32_t c = 0xFFFFFFFF; for (uint8_t b : mpdu) { c ^= b; for (int i = 0; i < 8; i++) c = c & 1 ? (c >> 1) ^ 0xEDB88320u : c >> 1; } c = ~c;
    std::vector<uint8_t> f = mpdu; for (int i = 0; i < 4; i++) f.push_back((uint8_t)(c >> (8 * i)));
    if (!qpsk) return dect2::wifi::ofdm::txPpdu(f);
    // start from the 6 Mbit/s PPDU for the preamble, then replace SIGNAL and DATA
    std::vector<cf32> head = dect2::wifi::ofdm::txPpdu(f); head.resize(dect2::wifi::ofdm::kStfLen + dect2::wifi::ofdm::kLtfLen);
    static const int kP[4] = {-21, -7, 7, 21}, kPb[4] = {1, 1, 1, -1};
    std::vector<int> dc; for (int k = -26; k <= 26; k++) if (k && k != -21 && k != -7 && k != 7 && k != 21) dc.push_back(k);
    auto put = [&](std::vector<cf32>& o, const uint8_t* bits, int ncbps, int pol) {
        std::vector<cf32> X(64, cf32(0, 0));
        const int nb = ncbps / 48;
        for (int k = 0; k < ncbps; k++) {
            const int j = ncbps / 16 * (k % 16) + k / 16;
            int s = j / nb;
            float v = bits[k] ? 1.f : -1.f;
            cf32& d = X[(size_t)car(dc[(size_t)s])];
            if (nb == 1) d = cf32(v, 0); else if (j % 2 == 0) d += cf32(v * 0.70711f, 0); else d += cf32(0, v * 0.70711f);
        }
        for (int i = 0; i < 4; i++) X[(size_t)car(kP[i])] = cf32((float)(kPb[i] * pol), 0);
        ppduSynth(o, X);
    };
    std::vector<uint8_t> sig = {0, 1, 0, 1, 0};
    int len = (int)f.size();
    for (int i = 0; i < 12; i++) sig.push_back((uint8_t)(len >> i & 1));
    uint8_t par = 0; for (uint8_t b : sig) par ^= b; sig.push_back(par);
    for (int i = 0; i < 6; i++) sig.push_back(0);
    auto sc = dect2::wifi::ofdm::convEncode(sig);
    put(head, sc.data(), 48, dect2::wifi::ofdm::pilotPolarity(0));
    std::vector<uint8_t> d(16, 0);
    for (uint8_t b : f) for (int k = 0; k < 8; k++) d.push_back((uint8_t)(b >> k & 1));
    size_t tailAt = d.size();
    d.resize(((tailAt + 6 + 47) / 48) * 48, 0);
    dect2::wifi::ofdm::scramble(d, 0x5D);
    for (size_t i = 0; i < 6; i++) d[tailAt + i] = 0;
    auto coded = dect2::wifi::ofdm::convEncode(d);
    for (size_t s = 0; s * 96 < coded.size(); s++) put(head, coded.data() + s * 96, 96, dect2::wifi::ofdm::pilotPolarity((int)s + 1));
    return head;
}

inline std::vector<uint8_t> dataFrame(uint16_t eth, const std::vector<uint8_t>& body) {
    std::vector<uint8_t> f(26, 0); f[0] = 0x88;
    for (int i = 0; i < 6; i++) { f[4 + (size_t)i] = 0xFF; f[10 + (size_t)i] = (uint8_t)(0x10 + i); f[16 + (size_t)i] = 0xFF; }
    for (uint8_t b : {0xAA, 0xAA, 0x03, 0, 0, 0}) f.push_back(b);
    f.push_back((uint8_t)(eth >> 8)); f.push_back((uint8_t)eth);
    f.insert(f.end(), body.begin(), body.end());
    return f;
}
inline std::vector<uint8_t> cam(uint32_t station, double lat, double lon, int proto = 2) {
    std::vector<uint8_t> v = {0x07, 0xD1, 0, 0, (uint8_t)proto, 2, (uint8_t)(station >> 24), (uint8_t)(station >> 16), (uint8_t)(station >> 8), (uint8_t)station, 0x12, 0x34};
    uint64_t la = (uint64_t)(int64_t)std::llround(lat * 1e7 + 900000000), lo = (uint64_t)(int64_t)std::llround(lon * 1e7 + 1800000000);
    std::vector<uint8_t> bits;
    auto put = [&](uint64_t x, int n) { for (int i = n - 1; i >= 0; i--) bits.push_back((uint8_t)(x >> i & 1)); };
    put(0, 3); put(0, 1); put(5, 8); put(la, 31); put(lo, 32); put(0, 200);
    for (size_t i = 0; i + 8 <= bits.size(); i += 8) { uint8_t b = 0; for (int k = 0; k < 8; k++) b = (uint8_t)(b << 1 | bits[i + (size_t)k]); v.push_back(b); }
    return v;
}
// The 20 Msps PPDU played as a 10 MHz channel: its samples are at 10 Msps
inline std::vector<cf32> itsScene(double fs, const std::vector<std::vector<uint8_t>>& mpdus, bool qpsk, double cfo, double snr, unsigned seed) {
    std::vector<cf32> x((size_t)(fs * 0.001));
    for (auto& m : mpdus) { auto p = ppdu(m, qpsk); x.insert(x.end(), p.begin(), p.end()); x.resize(x.size() + (size_t)(fs * 0.0008)); }
    mix(x, cfo, fs);
    double power = 0; size_t c = 0; for (auto& v : x) if (std::norm(v) > 0) { power += std::norm(v); c++; }
    addNoise(x, snr, c ? power / (double)c : 1, seed);
    return x;
}

// ---- DSRC
inline void fm0(std::vector<uint8_t>& lvl, int bit, int& cur) {
    cur ^= 1; lvl.push_back((uint8_t)cur);
    if (!bit) cur ^= 1;
    lvl.push_back((uint8_t)cur);
}
inline std::vector<cf32> dsrcScene(double fs, const std::vector<std::vector<uint8_t>>& frames, double snr, double cfo, unsigned seed, double depth = 1.0) {
    std::vector<uint8_t> half; int cur = 0;
    for (int i = 0; i < 64; i++) fm0(half, 1, cur);            // run-in
    auto send = [&](uint8_t b) { for (int i = 0; i < 8; i++) fm0(half, b >> i & 1, cur); };
    for (auto& fr : frames) {
        std::vector<uint8_t> f = fr; const uint16_t c = dsrcFcs(f.data(), f.size()); f.push_back((uint8_t)c); f.push_back((uint8_t)(c >> 8));
        send(0x7E);
        int ones = 0;
        for (uint8_t b : f) for (int i = 0; i < 8; i++) { int v = b >> i & 1; fm0(half, v, cur); if (v) { if (++ones == 5) { fm0(half, 0, cur); ones = 0; } } else ones = 0; }
        send(0x7E);
        for (int i = 0; i < 40; i++) fm0(half, 1, cur);
    }
    const double sph = fs / 1e6;
    std::vector<cf32> x((size_t)(fs * 0.0005));
    double p = 0; const double d = 2 * kPi * cfo / fs;
    for (uint8_t l : half) { const size_t e = x.size() + (size_t)sph; while (x.size() < e) { x.push_back(std::polar(l ? 1.f : (float)(1 - depth), (float)p)); p += d; } }
    x.resize(x.size() + (size_t)(fs * 0.0005));
    addNoise(x, snr, 0.5, seed);
    return x;
}

// ---- GBAS
inline std::vector<cf32> gbasScene(double fs, const std::vector<int>& slots, int frames, double cfo, double snr, unsigned seed) {
    std::mt19937 r(seed); std::uniform_int_distribution<int> d(0, 7);
    std::vector<cf32> x((size_t)(fs * (0.1 + 0.5 * frames)));
    double phase = 0;
    for (int f = 0; f < frames; f++) for (int s : slots) {
        const double t0 = 0.05 + 0.5 * f + 0.0625 * s;
        const int syms = (int)(0.05 * 10500);
        const double sps = fs / 10500;
        double state = 0; std::vector<cf32> sy; for (int i = 0; i < syms; i++) { state += d(r) * kPi / 4; sy.push_back(std::polar(1.f, (float)state)); }
        const size_t a = (size_t)(t0 * fs);
        for (int i = 0; i < syms; i++) { for (int k = 0; k < (int)sps; k++) { double u = (k + 0.5) / sps; double w = std::sin(kPi * u); x[a + (size_t)(i * sps) + (size_t)k] += sy[(size_t)i] * (float)w; } }
    }
    mix(x, cfo, fs); (void)phase;
    addNoise(x, snr, 0.5, seed);
    return x;
}

// ---- Radar and OFDM structure
// A rotating beam: Gaussian main lobe plus a flat sidelobe level. prf(t): the pulse repetition frequency in force.
struct Beam { double rpm, beamDeg, widthUs; float peakDb; float sideDb; };
inline std::vector<cf32> radar(double fs, double seconds, const std::function<Beam(double)>& beam, const std::function<double(int)>& pri, unsigned seed) {
    std::vector<cf32> x((size_t)(fs * seconds));
    addNoise(x, 0, 1, seed);
    double t = 0.1; int k = 0; std::mt19937 r(seed + 9); std::uniform_real_distribution<double> ph(0, 2 * kPi);
    double az = 0, lastT = 0;
    while (t < seconds - 0.01) {
        const Beam b = beam(t);
        az += (t - lastT) * 360 * b.rpm / 60; lastT = t;
        const double da = std::remainder(az, 360.0);
        double g = -12 * (da * da) / (b.beamDeg * b.beamDeg);       // dB, -3 dB at half beamwidth
        if (g < b.sideDb) g = b.sideDb;
        const float a = std::pow(10.f, (b.peakDb + (float)g) / 20);
        const size_t from = (size_t)(t * fs), len = std::max<size_t>(1, (size_t)(b.widthUs * 1e-6 * fs));
        const cf32 c = std::polar(a, (float)ph(r));
        for (size_t i = from; i < from + len && i < x.size(); i++) x[i] += c;
        t += pri(k++);
    }
    return x;
}
// CP-OFDM random QPSK at the mode's rate; bursts optional
inline std::vector<cf32> ofdmCp(double rate, int nfft, int ncp, double seconds, double frameSec, double duty, double cfo, double snr, unsigned seed) {
    std::mt19937 r(seed); std::uniform_int_distribution<int> b(0, 3);
    std::vector<cf32> x;
    const size_t total = (size_t)(rate * seconds);
    std::vector<cf32> sym((size_t)nfft);
    while (x.size() < total) {
        // an inverse DFT of 300 used carriers would be slow for many symbols: draw a band-limited sequence, which has the same CP property
        for (auto& s : sym) { const int k = b(r); s = std::polar(1.f, (float)(kPi * (k * 2 + 1) / 4)); }
        for (int i = 0; i < ncp; i++) x.push_back(sym[(size_t)(nfft - ncp + i)]);
        for (int i = 0; i < nfft; i++) x.push_back(sym[(size_t)i]);
    }
    x.resize(total);
    if (frameSec > 0) for (size_t i = 0; i < total; i++) { double p = std::fmod((double)i / rate, frameSec) / frameSec; if (p > duty) x[i] = 0; }
    mix(x, cfo, rate);
    addNoise(x, snr, 1, seed + 4);
    return x;
}

} // namespace avgen
