// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The test signals of the aviation, rail and road modes (avroad_synth.h). The frame and scene builders are in avroad_gen.h (shared with the tests).
#include "dect2/avroad/avroad_gen.h"
#include "dect2/avroad/avroad_rx.h"
#include "dect2/avroad/avroad_synth.h"
#include "dect2/dsp/gen_util.h"
#include "dect2/engine/loop_synth.h"
#include <cstdio>

namespace dect2 {
namespace {
using namespace avgen;

constexpr float kNoSnr = 200.f;   // the scenes take a signal-to-noise ratio for their own noise; the synthetic source adds its own, so ask for none

std::vector<uint8_t> unhexBytes(const char* s) { std::vector<uint8_t> v; for (; s[0] && s[1]; s += 2) { unsigned b = 0; sscanf(s, "%2x", &b); v.push_back((uint8_t)b); } return v; }

// a rotating beam, pulse by pulse, endless (a looped buffer of several rotations at 10 Msps would not fit in memory)
class RadarSynth : public ModeSynth {
public:
    RadarSynth(const SynthConfig& cfg, double rate, bool weather) : rate_(rate), weather_(weather), noise_(1u) {
        rot_ = weather ? 3.0 : 1.25;
        beamDeg_ = weather ? 1.0 : 2.0;
        widthUs_ = weather ? 2.0 : 0.8;
        sideDb_ = weather ? -40.f : -28.f;
        const double maxOffDb = weather ? 8.0 : 0.0;   // the weather volume's top sweep sits 8 dB above the nominal level
        ampMax_ = 0.5;
        const double snr = cfg.snrDb < 90 ? cfg.snrDb : 90.0;
        sigma_ = (float)(ampMax_ / std::pow(10.0, (snr + maxOffDb) / 20.0) / std::sqrt(2.0));
        if (sigma_ > 0.1f) sigma_ = 0.1f;
        offsetDb_ = maxOffDb;
        nextT_ = 0.05;
    }
    double sampleRate() const override { return rate_; }
    void generate(cf32* out, size_t n) override {
        std::fill(out, out + n, cf32(0.f, 0.f));
        const int64_t end = pos_ + (int64_t)n;
        if (activeUntil_ > pos_) { const int64_t to = std::min(activeUntil_, end); for (int64_t i = pos_; i < to; i++) out[i - pos_] = active_; }
        while (nextT_ * rate_ < (double)end) {
            const int64_t at = (int64_t)(nextT_ * rate_);
            const double rotSweep = (double)(int64_t)(nextT_ / rot_);
            (void)rotSweep;
            az_ += (nextT_ - lastT_) * 360.0 / rot_; lastT_ = nextT_;
            const double da = std::remainder(az_, 360.0);
            double g = -12.0 * da * da / (beamDeg_ * beamDeg_);
            if (g < sideDb_) g = sideDb_;
            // weather: four sweeps at falling levels, then a new volume
            double lvl = g;
            if (weather_) { static const double kStep[4] = {8, 4, 0, -4}; lvl += kStep[(int)(nextT_ / rot_) % 4] - offsetDb_; }
            const float a = (float)(ampMax_ * std::pow(10.0, lvl / 20.0));
            ph_ += 2.399963;
            active_ = std::polar(a, (float)ph_);
            const int64_t len = std::max<int64_t>(1, (int64_t)(widthUs_ * 1e-6 * rate_));
            const int64_t from = std::max(at, pos_);
            for (int64_t i = from; i < std::min(at + len, end); i++) out[i - pos_] = active_;
            activeUntil_ = at + len;
            const double pri = weather_ ? (k_ % 2 ? 1.0 / 900 : 1.0 / 1200) : 1.0 / 1000;
            k_++;
            nextT_ += pri;
        }
        pos_ = end;
        if (sigma_ > 0) noise_.add(out, n, sigma_);
    }

private:
    double rate_; bool weather_;
    genutil::NoiseSource noise_;
    double rot_ = 1.25, beamDeg_ = 2, widthUs_ = 0.8, ampMax_ = 0.5, offsetDb_ = 0, nextT_ = 0, lastT_ = 0, az_ = 0, ph_ = 0;
    float sideDb_ = -28.f, sigma_ = 0.f;
    int64_t pos_ = 0, activeUntil_ = 0;
    cf32 active_{0.f, 0.f};
    int k_ = 0;
};

std::vector<cf32> eotLoop(double fs) {
    std::vector<cf32> x((size_t)(fs * 0.05)); double tp = 0, cp = 0;
    EotFields a; a.unit = 12345; a.psi = 90;
    EotFields b; b.unit = 54321; b.psi = 72; b.motion = 0; b.type = 3;
    for (auto& f : {a, b}) { appendAfskFm(x, eotFrameBits(eotDataBits(f)), 1200, fs, 1800, 1200, 3000, tp, cp, 0); x.resize(x.size() + (size_t)(fs * 0.15)); }
    return x;
}

std::vector<cf32> ermesLoop(double fs) {
    ErmesSystem s; s.country = 40; s.oper = 2; s.area = 5; s.cycle = 12; s.subseq = 3; s.batch = 4; s.ssit = 0; s.ssif = 3 << 11 | 18 << 6 | 21 << 1;
    ErmesMsg m1{0x2ABCD5 & 0x3FFFFF, 2, ermesAlpha("HELLO WORLD")};
    std::vector<uint8_t> b; for (char c : std::string("1234567890")) { const int v = c - '0'; for (int i = 3; i >= 0; i--) b.push_back((uint8_t)(v >> i & 1)); }
    while (b.size() % 18) b.push_back((b.size() % 4 == 1 || b.size() % 4 == 0) ? 1 : 0);
    std::vector<uint32_t> dw; for (size_t i = 0; i + 18 <= b.size(); i += 18) { uint32_t v = 0; for (int k = 0; k < 18; k++) v = v << 1 | b[i + (size_t)k]; dw.push_back(v); }
    ErmesMsg m2{0x123454, 1, dw};
    std::vector<cf32> x((size_t)(fs * 0.05)); double p = 0;
    ermesAddWords(x, ermesBatch(s, {1000, 200, 30}, {m1, m2}), fs, 0, p, 0);
    x.resize(x.size() + (size_t)(fs * 0.4));
    return x;
}

std::vector<cf32> itsLoop(double fs) {
    const std::vector<uint8_t> real = unhexBytes("0014251200000A252F24E6D03FEF9CCC88740D5F7FFFFFFFF098D5F0FDFA1FA1007FFF00004B1090");
    std::vector<uint8_t> wsm = {0x03, 0x00, 0x20, 0x00, (uint8_t)(real.size())};
    wsm.insert(wsm.end(), real.begin(), real.end());
    const auto bsmF = dataFrame(0x88DC, wsm);
    std::vector<uint8_t> g(40, 0x11); { auto c = cam(0xCAFE01, 54.68, 25.28); g.insert(g.end(), c.begin(), c.end()); }
    const auto camF = dataFrame(0x8947, g);
    auto x = itsScene(10e6, {bsmF, camF}, true, 0, kNoSnr, 3);
    x.resize(x.size() + (size_t)(10e6 * 0.02));
    return loopResample(x, 10e6, fs);
}

std::vector<cf32> dsrcLoop(double fs) {
    std::vector<uint8_t> bcast = {0xFF, 0xFF, 0xFF, 0xFF, 0x03, 0x50, 0x12, 0x34, 0x56, 0xF8, 0xF8, 0xF8, 0x01};
    std::vector<uint8_t> priv = {0x10, 0x22, 0x31, 0x03, 0xAB, 0xCD, 0x7E, 0xFE, 0xFF, 0xFF};
    auto x = dsrcScene(fs, {bcast, priv}, kNoSnr, 0, 2);
    x.resize(x.size() + (size_t)(fs * 0.02));
    return x;
}

// OFDM of a given numerology made at its own rate, then brought to the rate asked for
std::vector<cf32> ofdmLoop(double fs, double native, int nfft, int ncp, double frameSec, double duty) {
    auto x = ofdmCp(native, nfft, ncp, 0.1, frameSec, duty, 0, kNoSnr, 3);
    return loopResample(x, native, fs);
}

} // namespace

std::unique_ptr<ModeSynth> makeAvRoadSynth(int v, const SynthConfig& cfg, double fs) {
    if (fs <= 0 || v < 0 || v >= avroad::kNumVariants) return nullptr;
    const double bw = avRoadTuning(v).bandwidthMhz * 1e6;
    auto loop = [&](std::vector<cf32> x, double noiseBw) { return std::unique_ptr<ModeSynth>(new LoopSynth(fs, std::move(x), cfg, noiseBw)); };
    switch (v) {
    case avroad::Fanet: {
        if (fs < 500e3) return nullptr;
        return loop(fanetIq(fs, {fanetTrack(1, 77, 54.0, 25.0, 900), fanetTrack(1, 78, 54.1, 25.1, 950)}, 250e3, 0), bw);
    }
    case avroad::Ogn: {
        if (fs < 1e6) return nullptr;
        const auto a = ognPacket(0x111111, 1, 54.0, 25.0, 1000), b = ognPacket(0x222222, 7, 55.0, 24.0, 2000);
        auto x = ognScene(fs, -100e3, {a, b}, 0, 0.02);
        x.resize(x.size() + (size_t)(fs * 0.15));
        return loop(std::move(x), 200e3);
    }
    case avroad::Gbas: {
        auto x = gbasScene(fs, {1, 3, 5}, 2, 0, kNoSnr, 2);
        x.resize((size_t)(fs * 1.0));   // exactly two 0.5 s frames, so the slots stay on their grid from one pass to the next
        return loop(std::move(x), bw);
    }
    case avroad::Ldacs: return loop(ofdmLoop(fs, 625000, 64, 11, 0, 1), 500e3);
    case avroad::Aeromacs: return loop(ofdmLoop(fs, 5600000, 512, 64, 5e-3, 0.6), 5e6);
    case avroad::Cv2x: return loop(ofdmLoop(fs, 15360000, 1024, 72, 0, 1), 10e6);
    case avroad::EotHot: return loop(eotLoop(fs), 12.5e3);
    case avroad::Dsrc: return loop(dsrcLoop(fs), 1e6);
    case avroad::ItsG5: return loop(itsLoop(fs), 10e6);
    case avroad::Ermes: return loop(ermesLoop(fs), 25e3);
    case avroad::MarineRadar: return std::make_unique<RadarSynth>(cfg, fs, false);
    case avroad::WeatherRadar: return std::make_unique<RadarSynth>(cfg, fs, true);
    default: return nullptr;
    }
}

} // namespace dect2
