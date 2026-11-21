// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Test signals of the x40 modes, group A (see x40_synth.h).
#include "dect2/x40/x40_synth.h"
#include "dect2/x40/gen/x40_gen4.h"
#include "dect2/x40/x40_rx.h"
#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

namespace dect2 {
namespace x40 {
namespace {

// the commands of tests/x40/test_x40_uhfrfid.cpp: every command type once
std::vector<std::pair<x40gen::Bits, bool>> uhfSequence() {
    using namespace x40gen;
    return {{uhfQuery(4, 2, 3, 2, 1, 1, 0), true}, {uhfAck(0xBEEF), false}, {uhfQRep(2), false}, {uhfQAdj(1, 6), false}, {uhfNak(), false},
            {uhfSelect(4, 0, 1, 32, "1010011100110101"), false}, {uhfReqRn(0x1234), false}, {uhfRead(3, 5, 4, 0xA5A5), false}};
}

// the packets of tests/x40/test_x40_qi.cpp
std::vector<x40gen::Bits> qiPackets() {
    using x40gen::qiPacket;
    return {qiPacket({0x01, 0xA0}), qiPacket({0x02, 0x01}), qiPacket({0x03, 0xF6}), qiPacket({0x04, 0x50}), qiPacket({0x05, 0x64}), qiPacket({0x06, 0x0A}),
            qiPacket({0x51, 0x0C, 0x00, 0x00, 0x00, 0x00}), qiPacket({0x71, 0x11, 0x00, 0x1D, 0x12, 0x34, 0x56, 0x78}), qiPacket({0x04, 0x12}, 8)};
}

// the radar noise and pulses, rendered block by block into a wrapped plan of N0 samples (x40gen::runRadar does the same into a receiver)
struct RadarState {
    std::vector<x40gen::RadarPulse> pl; x40gen::Rng rn{1}; double fs = 1; size_t N0 = 1; float scale = 1;
    void addPulses(cf32* out, size_t L0, size_t n) const {
        const double ta = (double)L0 / fs, tb = (double)(L0 + n) / fs;
        auto it = std::lower_bound(pl.begin(), pl.end(), ta - 5e-6, [](const x40gen::RadarPulse& u, double v) { return u.t < v; });
        for (; it != pl.end() && it->t < tb; ++it) {
            const auto& u = *it;
            const size_t a = (size_t)std::max(0.0, (u.t - ta) * fs), b = (size_t)std::min((double)n, (u.t + u.w - ta) * fs + 1);
            for (size_t i = a; i < b; i++) {
                const double tt = (double)(L0 + i) / fs - u.t; const double edge = std::min(1.0, std::min(tt, u.w - tt) * fs / 1.5 + 0.0);
                const double g = std::max(0.0, std::min(1.0, 0.5 + edge));
                const double ph = 2 * x40gen::kPi * u.f * tt;
                out[i] += (float)(u.amp * g) * cf32((float)std::cos(ph), (float)std::sin(ph));
            }
        }
    }
    void render(uint64_t i0, size_t n, cf32* out) {
        for (size_t i = 0; i < n; i++) out[i] = x40gen::cg(rn, 1.0, 1.0);
        size_t done = 0;
        while (done < n) {
            const size_t L0 = (size_t)((i0 + done) % N0), seg = std::min(n - done, N0 - L0);
            addPulses(out + done, L0, seg);
            done += seg;
        }
        for (size_t i = 0; i < n; i++) out[i] *= scale;
    }
};

} // namespace

bool sceneA(int variant, double fs, Scene& out) {
    namespace G = x40gen;   // qualified on purpose: the x40 variant names (Qi, Radar, ...) would hide the generators' types
    switch (variant) {
    case 0: {   // RcPpm: five channels 1.0 / 1.25 / 1.5 / 1.75 / 2.0 ms, 20 ms frames (test_x40_rcppm "channel values reach the readout")
        G::Ppm p; p.chMs = {1.0, 1.25, 1.5, 1.75, 2.0};
        out.loop = G::ppm(p, fs, 1.0);
        return true;
    }
    case 1: {   // Uvb76: buzz every 2.4 s, 1.2 s long, carrier to noise 25 dB in the 4.5 kHz audio band (test_x40_uvb76), streamed: a loop at 1 Msps would be huge
        struct St { G::Rng rn{11}; };
        auto st = std::make_shared<St>();
        const double sg = std::sqrt(std::pow(10.0, -25.0 / 10) * fs / 4500.0 / 2 / 2);
        const float scale = 0.25f;   // the carrier reaches 1.42, the noise 4 sigma more
        out.stream = [st, fs, sg, scale](uint64_t i0, size_t n, cf32* o) {
            for (size_t i = 0; i < n; i++) {
                const double t = (double)(i0 + i) / fs; double a = 0;
                if (std::fmod(t, 2.4) < 1.2) { const double ph = std::fmod(t * 30.0, 1.0); a = (ph * 2 - 1) * 0.7; }
                o[i] = (cf32((float)(1 + 0.6 * a), 0) + G::cg(st->rn, sg, sg)) * scale;
            }
        };
        return true;
    }
    case 2: {   // Graves: carrier at 150 Hz, two echoes (6 s and 14 s, Doppler 420 and 240 Hz, amplitude 0.05), noise 20 dB over a bin (test_x40_graves)
        std::vector<G::Echo> e = {{6.0, 1.5, 420.0, 0.05}, {14.0, 2.5, 420.0 * 0.5 + 30, 0.05}};
        auto x = G::graves(fs, 22.0, 150.0, 1.0, e);
        const double amp = 0.02, snrBin = 20.0;
        G::addNoise(x, amp * amp * 510.0 / std::pow(10.0, snrBin / 10) * fs / 2202.0, 21);
        out.loop = std::move(x);
        return true;
    }
    case 3: {   // Jove: short bursts at 10 s and 50 s (0.06 and 0.08 s), long at 20 s and 35 s (0.5 and 3 s), 4.8 dB over the noise, 60 s (test_x40_jove)
        struct St { G::Rng rn{1}; };
        auto st = std::make_shared<St>();
        const std::vector<G::Burst> bs = {{10, 0.06, 3.0}, {20, 0.5, 3.0}, {35, 3.0, 3.0}, {50, 0.08, 3.0}};
        const size_t N0 = (size_t)(fs * 60.0);
        const float scale = 0.1f;
        out.stream = [st, fs, bs, N0, scale](uint64_t i0, size_t n, cf32* o) {
            for (size_t i = 0; i < n; i++) {
                const double t = (double)((i0 + i) % N0) / fs; double pw = 1;
                for (auto& e : bs) if (t >= e.start && t < e.start + e.len) pw += e.extra;
                const double s = std::sqrt(pw / 2);
                o[i] = G::cg(st->rn, s, s) * scale;
            }
        };
        return true;
    }
    case 4: {   // Beacon: steady beacon 180 Hz off centre, 30 dB over a 1.17 Hz bin (test_x40_beacon), streamed
        struct St { G::Rng rn{1}; double p = 0; };
        auto st = std::make_shared<St>();
        const double power = 1.0 * 510.0 * 2.0 / std::pow(10.0, 30.0 / 10) * fs / 2202.0;
        const double sg = std::sqrt(power / 2);
        const float scale = 0.02f;   // the noise sigma is 7.6 per quadrature, the beacon 1
        out.stream = [st, fs, sg, scale](uint64_t, size_t n, cf32* o) {
            for (size_t i = 0; i < n; i++) {
                st->p += 2 * G::kPi * 180.0 / fs; if (st->p > 2 * G::kPi) st->p -= 2 * G::kPi;
                o[i] = (cf32((float)std::cos(st->p), (float)std::sin(st->p)) + G::cg(st->rn, sg, sg)) * scale;
            }
        };
        return true;
    }
    case 5: {   // Em4100: tag 0123456789, RF/64, 8 % load, carrier to noise 50 dB in 10 kHz, 2 s (test_x40_em4100)
        G::EmTag g;
        auto x = G::emTag(g, fs, 2.0); G::addNoise(x, G::noiseFor(50.0, 10000, fs), 1);
        out.loop = std::move(x);
        return true;
    }
    case 6: {   // UhfRfid: the eight reader commands, carrier to noise 30 dB in 600 kHz (test_x40_uhfrfid)
        auto x = G::uhfReader(G::Uhf{}, uhfSequence(), fs); G::addNoise(x, G::noiseFor(30.0, 600000, fs), 1);
        out.loop = std::move(x);
        return true;
    }
    case 7: {   // Qi: nine receiver-to-transmitter packets, carrier to noise 60 dB in 10 kHz (test_x40_qi)
        auto x = G::qiSignal(G::Qi{}, qiPackets(), fs); G::addNoise(x, G::noiseFor(60.0, 10000, fs), 1);
        out.loop = std::move(x);
        return true;
    }
    case 8: {   // FmMon: stereo with pilot, RDS, SCA 67 / 92 kHz, 12 kHz off centre (test_x40_fmmon)
        G::Fm f; f.sca67 = 4000; f.sca92 = 3000; f.offsetHz = 12000;
        out.loop = G::fmStation(f, fs, 6.0);
        return true;
    }
    case 9: {   // AmMon: 50 % and 20 % modulation, 350 Hz off centre (test_x40_ammon)
        G::Am a; a.offsetHz = 350;
        out.loop = G::amStation(a, fs, 5.0);
        return true;
    }
    case 10: {   // PlNoise: impulses at 100 Hz (twice the 50 Hz mains), 10 % missing, 20 s (test_x40_plnoise)
        G::Pl p; p.rateHz = 100;
        out.loop = G::plNoise(p, fs, 20.0);
        return true;
    }
    case 11: {   // Radar: constant PRI 1 ms, 2 us pulses, 180 kHz inside the pulse, 25 dB over the noise (test_x40_radar), streamed
        G::RadarPlan p; p.priPattern = {1e-3}; p.pw = 2e-6; p.offsetHz = 180e3; p.durationSec = 10;
        auto st = std::make_shared<RadarState>();
        st->pl = G::radarPulses(p); st->fs = fs; st->N0 = (size_t)(fs * p.durationSec); st->scale = 0.03f;   // the pulse reaches 17.8 sigma
        out.stream = [st](uint64_t i0, size_t n, cf32* o) { st->render(i0, n, o); };
        return true;
    }
    case 12: {   // GnssJam: swept (chirp) interferer 15 dB over the noise, 12 us period, 1.96 MHz range (test_x40_gnssjam), streamed
        G::Jam j; j.kind = G::Jam::Chirp; j.centerHz = 0.3e6; j.spanHz = 0.7 * 0.7 * fs; j.periodSec = 12e-6; j.jamDb = 15;
        auto g = std::make_shared<G::JamGen>(j, fs);
        const float scale = 0.06f;   // the chirp is 7.9 times the noise sigma
        out.stream = [g, scale](uint64_t i0, size_t n, cf32* o) { g->render(i0, n, o); for (size_t i = 0; i < n; i++) o[i] *= scale; };
        return true;
    }
    case 13: {   // Passband: six signals at once, 22 s (test_x40_passband "all at once")
        std::vector<G::PbSig> all = {{G::PbSig::Carrier, 10000, 25}, {G::PbSig::Cw, -6000, 25}, {G::PbSig::Rtty, 4000, 28}, {G::PbSig::Ssb, -3000, 40}, {G::PbSig::Wide, -16000, 42}, {G::PbSig::Cw, 17000, 22}};
        G::PbGen g(all, fs, 3);
        out.loop.resize((size_t)(fs * 22.0));
        g.render(0, out.loop.size(), out.loop.data());
        return true;
    }
    case 14: {   // VlfMsk: 200 bit/s MSK, carrier 30 Hz from the tuned 24.0 kHz, 12 dB over the noise in 2 kHz, 40 s (test_x40_vlfmsk)
        G::Msk m; m.rateBd = 200; m.fcHz = 30; m.snrDb = 12;
        out.loop = G::mskSignal(m, fs, 40.0);
        return true;
    }
    default: return false;
    }
}
} // namespace x40
} // namespace dect2
