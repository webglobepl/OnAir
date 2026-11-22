// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The test signals of the RC and mesh link modes (rc_synth.h).
#include "dect2/rclink/rc_synth.h"
#include "dect2/dsp/gen_util.h"
#include "dect2/engine/loop_synth.h"
#include "dect2/mesh/mesh_lora.h"
#include "dect2/rclink/rc_gen.h"
#include "dect2/rclink/rc_proto.h"
#include "dect2/rclink/rc_rx.h"
#include <cstring>

namespace dect2 {
namespace {
using namespace rcgen;

// LoRa frames repeating every periodSec, rendered block by block (a wide capture of a LoRa frame several seconds long does not fit in a looped buffer)
class LoraLoopSynth : public ModeSynth {
public:
    LoraLoopSynth(double rate, std::vector<lora::TxFrame> frames, double periodSec, const SynthConfig& cfg, double bwHz)
        : rate_(rate), frames_(std::move(frames)), period_(periodSec), noise_(1u) {
        float amp = 0.3f;
        for (auto& f : frames_) { f.freqHz += cfg.cfoHz; amp = f.amp; }
        sigma_ = 0.f;
        if (cfg.snrDb < 90) {
            const double widen = bwHz > 0 && bwHz < rate ? rate / bwHz : 1.0;
            sigma_ = (float)std::sqrt((double)amp * amp / std::pow(10.0, cfg.snrDb / 10.0) * widen / 2.0);
            if (sigma_ > 0.15f) sigma_ = 0.15f;
        }
    }
    double sampleRate() const override { return rate_; }
    void generate(cf32* out, size_t n) override {
        std::fill(out, out + n, cf32(0.f, 0.f));
        const double t0 = (double)pos_ / rate_, t1 = (double)(pos_ + (int64_t)n) / rate_;
        for (long r = (long)std::floor(t0 / period_) - 1; r <= (long)std::floor(t1 / period_); r++) {
            if (r < 0) continue;
            for (const lora::TxFrame& f : frames_) {
                lora::TxFrame g = f; g.startSec += (double)r * period_;
                if (g.endSec() > t0 && g.startSec < t1) g.render(out, n, t0, rate_);
            }
        }
        pos_ += (int64_t)n;
        if (sigma_ > 0) noise_.add(out, n, sigma_);
    }

private:
    double rate_;
    std::vector<lora::TxFrame> frames_;
    double period_;
    genutil::NoiseSource noise_;
    float sigma_ = 0.f;
    int64_t pos_ = 0;
};

lora::TxFrame loraFrame(const lora::Params& p, const std::vector<uint8_t>& payload, double startSec, double offsetHz) {
    lora::TxFrame f; f.p = p; f.data = lora::encode(p, payload.data(), payload.size()); f.startSec = startSec; f.freqHz = offsetHz; f.amp = 0.3f;
    return f;
}

std::unique_ptr<ModeSynth> reticulum(const SynthConfig& cfg, double fs) {
    uint8_t seed[32], x25519[32], rnd[10];
    for (int i = 0; i < 32; i++) { seed[i] = (uint8_t)(i * 5 + 2); x25519[i] = (uint8_t)(150 + i); }
    for (int i = 0; i < 10; i++) rnd[i] = (uint8_t)(i * 7);
    const auto ann = rclink::reticulumAnnounce(seed, x25519, "nomadnetwork.node", rnd, {}, 1);
    std::vector<uint8_t> lp = {0x10};
    lp.insert(lp.end(), ann.begin(), ann.end());
    lora::Params p; p.sf = 8; p.bwHz = 125000; p.cr = 5; p.preamble = 18; p.syncWord = 0x12; p.crc = true; p.ldro = lora::autoLdro(8, 125000);
    std::vector<lora::TxFrame> f = {loraFrame(p, lp, 0.05, 0)};
    return std::make_unique<LoraLoopSynth>(fs, std::move(f), 3.0, cfg, 125e3);
}

std::unique_ptr<ModeSynth> elrs(const SynthConfig& cfg, double fs) {
    const auto uid = rclink::elrsUidFromPhrase("onair test");
    std::vector<uint8_t> sync(8, 0), rc(8, 0);
    sync[0] = 2; sync[1] = 5; sync[2] = 42; sync[3] = 3; sync[5] = uid[4]; sync[6] = uid[5];
    uint8_t m[7]; std::memcpy(m, sync.data(), 7);
    uint16_t c = rclink::elrsCrc(14, rclink::kElrsCrc14Poly, m, 7, rclink::elrsCrcInit(uid[4], uid[5]));
    sync[0] |= (uint8_t)((c >> 8) << 2); sync[7] = (uint8_t)c;
    rc[1] = 0xAB; rc[2] = 0xCD; rc[3] = 0x12; rc[4] = 0x34; rc[5] = 0x56; rc[6] = 0x80;
    std::memcpy(m, rc.data(), 7);
    c = rclink::elrsCrc(14, rclink::kElrsCrc14Poly, m, 7, (uint16_t)(rclink::elrsCrcInit(uid[4], uid[5]) ^ 9));
    rc[0] |= (uint8_t)((c >> 8) << 2); rc[7] = (uint8_t)c;
    lora::Params p; p.sf = 7; p.bwHz = 500000; p.cr = 7; p.preamble = 8; p.syncWord = 0x12; p.crc = false; p.implicitHdr = true; p.implicitLen = 8;
    // EU868 (the default domain): the SYNC frame on hop channel 6, the RC frame on channel 7 of 13
    const auto& dm = rclink::rcElrsDomains()[2];
    const double step = (dm.stopHz - dm.startHz) / (dm.channels - 1), mid = 0.5 * (dm.startHz + dm.stopHz);
    std::vector<lora::TxFrame> f = {loraFrame(p, sync, 0.02, dm.startHz + 6 * step - mid + 400), loraFrame(p, rc, 0.12, dm.startHz + 7 * step - mid - 300)};
    return std::make_unique<LoraLoopSynth>(fs, std::move(f), 0.3, cfg, 500e3);
}

std::vector<uint8_t> frameBytes(std::vector<uint8_t> head, const std::vector<uint8_t>& body) { head.insert(head.end(), body.begin(), body.end()); head.push_back(0x55); head.push_back(0x55); return head; }

std::vector<cf32> sikLoop(double fs) {
    std::vector<uint8_t> pos(28, 0);
    const int32_t lat = 546872000, lon = 252797000, alt = 180000;
    std::memcpy(&pos[4], &lat, 4); std::memcpy(&pos[8], &lon, 4); std::memcpy(&pos[12], &alt, 4);
    const auto mav = rclink::mavlinkFrame(1, 33, 1, 1, 1, pos);
    const std::vector<uint8_t> pre = {0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0x2D, 0xD4};
    const int kbps = 64;
    std::vector<cf32> x((size_t)(0.3 * fs), cf32(0, 0));
    for (int b = 0; b < 2; b++) addGfsk(x, (size_t)((0.005 + b * 0.14) * fs), toBits(frameBytes(pre, rclink::sikBuild(25, mav, 300, false))), kbps * 1e3, kbps * 1e3 * 0.5, fs, 0, 0.4f);
    return x;
}

std::vector<cf32> frskyLoop(double fs) {
    std::vector<cf32> x((size_t)(0.06 * fs), cf32(0, 0));
    const uint16_t c8[8] = {1500, 1600, 1700, 1800, 2000, 2200, 2400, 2600};
    const auto d8 = rclink::frskyD8Build(0x4321, 9, c8);
    std::vector<uint8_t> air = {0xAA, 0xAA, 0xAA, 0xAA, 0xD3, 0x91};
    air.insert(air.end(), d8.begin(), d8.end());
    addGfsk(x, (size_t)(0.002 * fs), toBits(air), 31044, 31700, fs, 0, 0.4f);
    std::vector<uint8_t> dx = {0xAA, 0xAA, 0xAA, 0xAA, 0xD3, 0x91};
    auto xf = rclink::frskyXBuild(0xBEEF, 3, std::vector<uint8_t>(20, 0x11));
    dx.insert(dx.end(), xf.begin(), xf.end());
    addGfsk(x, (size_t)(0.03 * fs), toBits(dx), 70e3, 57e3, fs, 0, 0.4f);
    return x;
}

std::vector<cf32> flyskyLoop(double fs) {
    std::vector<cf32> x((size_t)(0.03 * fs), cf32(0, 0));
    const uint16_t fc[8] = {1500, 1400, 1300, 1200, 1100, 1000, 1700, 1900};
    const auto fp = rclink::flyskyBuild(0x11223344, fc);
    std::vector<uint8_t> fa = {0xAA, 0xAA, 0x54, 0x75, 0xC5, 0x2A};
    fa.insert(fa.end(), fp.begin(), fp.end());
    addGfsk(x, (size_t)(0.002 * fs), toBits(fa), 500e3, 186e3, fs, 0, 0.4f);
    const uint16_t f2c[14] = {1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500};
    const auto f2p = rclink::afhds2aBuild(0xAABBCCDD, 0x01020304, f2c);
    std::vector<uint8_t> f2a = {0xAA, 0xAA, 0x54, 0x75, 0xC5, 0x2A};
    f2a.insert(f2a.end(), f2p.begin(), f2p.end());
    addGfsk(x, (size_t)(0.015 * fs), toBits(f2a), 500e3, 186e3, fs, 0, 0.4f);
    return x;
}

std::vector<cf32> sfhssLoop(double fs) {
    std::vector<cf32> x((size_t)(0.02 * fs), cf32(0, 0));
    const uint16_t ch[4] = {1520, 1300, 1900, 1100};
    for (int k = 0; k < 2; k++) {
        const auto p = rclink::sfhssBuild(0xBC11, 7 + k, 11, 2 | k, ch);
        std::vector<uint8_t> air = {0xAA, 0xAA, 0xAA, 0xAA, 0xD3, 0x91};
        air.insert(air.end(), p.begin(), p.end());
        addGfsk(x, (size_t)((0.002 + 0.0032 * k) * fs), toBits(air), 128143, 38086, fs, k * 150e3, 0.4f);
    }
    return x;
}

std::vector<cf32> dsmLoop(double fs) {
    const uint8_t id[4] = {0x12, 0x34, 0x56, 0x79};
    const int col = rclink::dsmSopColumn(id);
    const auto hops = rclink::dsmxChannels(id);
    const int ix[7] = {1, 5, 2, 3, 0, 4, -1};
    const uint16_t val[7] = {0x156, 0x400, 0x6AA, 0x400, 0x300, 0x500, 0};
    int a = -1, b = -1;   // the 2440 MHz centre: rf channel n is at offset (n - 40) MHz; two hop channels of the transmitter near it
    for (int c : hops) if (std::abs(c - 40) <= 3) { if (a < 0) a = c; else if (b < 0) b = c; }
    if (a < 0) a = 40;
    if (b < 0) b = a;
    std::vector<cf32> x((size_t)(0.02 * fs), cf32(0, 0));
    int n = 0;
    for (int c : {a, b}) {
        const rclink::DsmCodes k = rclink::dsmCodes(rclink::dsmPnRow(c, true), col);
        const auto pk = rclink::dsmDataPacket(id, true, n == 1, 11, ix, val);
        const auto chips = rclink::dsmChips(k, pk, (uint16_t)(n ? 0x1234 : ~0x1234));
        addGfsk(x, (size_t)((0.001 + 0.006 * n) * fs), chips, 1e6, 250e3, fs, (c - 40) * 1e6, 0.4f);
        n++;
    }
    return x;
}

} // namespace

std::unique_ptr<ModeSynth> makeRcLinkSynth(const SynthConfig& cfg, double fs) {
    if (fs < 1e6) return nullptr;
    auto loop = [&](std::vector<cf32> x, double bw) { return std::unique_ptr<ModeSynth>(new LoopSynth(fs, std::move(x), cfg, bw)); };
    switch (cfg.modeOpt[0]) {
    case 0: case rclink::Reticulum: return reticulum(cfg, fs);
    case rclink::Elrs: return elrs(cfg, fs);
    case rclink::Sik: return loop(sikLoop(fs), 200e3);
    case rclink::Frsky: return loop(frskyLoop(fs), 150e3);
    case rclink::Flysky: return loop(flyskyLoop(fs), 600e3);
    case rclink::Sfhss: return loop(sfhssLoop(fs), 300e3);
    case rclink::Dsm: if (fs < 4e6) return nullptr; return loop(dsmLoop(fs), 1.5e6);
    default: return nullptr;
    }
}

} // namespace dect2
