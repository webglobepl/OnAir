// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The test signals of the extra-link modes (xlink_synth.h).
#include "dect2/xlink/xlink_synth.h"
#include "dect2/engine/loop_synth.h"
#include "dect2/xlink/ht_phy.h"
#include "dect2/xlink/mioty.h"
#include "dect2/xlink/npr.h"
#include "dect2/xlink/nrplus.h"
#include "dect2/xlink/winmor.h"
#include "dect2/xlink/xlink_gen.h"
#include "dect2/xlink/xlink_proto.h"
#include <random>

namespace dect2 {
namespace {

std::vector<cf32> wfbLoop() {
    using namespace xlink::ht;
    using namespace xlgen;
    std::vector<cf32> sig(3000, cf32(0, 0));
    const uint32_t cidA = 0x123456u << 8 | 1, cidB = 0xABCDEFu << 8 | 16;
    push(sig, htPpdu(wfbSession(cidA), 1), 1500);
    for (int fr = 0; fr < 12; fr++) push(sig, htPpdu(wfbData(cidA, 1, fr, 500), 2), 700);   // one FEC block of (8, 12) fragments
    push(sig, htPpdu(wfbData(cidB, 7, 0, 800), 3, true), 900);
    push(sig, htPpdu(openhd(1, 13, 0x1122334455667788ULL, 1200), 3), 900);
    push(sig, htPpdu(openhd(2, 14, 42, 300), 1), 900);
    sig.resize(sig.size() + 200000, cf32(0, 0));   // 10 ms before the next pass
    return sig;
}

std::vector<cf32> nprLoop() {
    using namespace xlink::npr;
    std::mt19937 g(4 * 100 + 3);
    std::vector<uint8_t> payload(120); for (auto& b : payload) b = (uint8_t)g();
    auto f = txFrame(4, 3, payload, 8);
    std::vector<cf32> s(2000, cf32(0, 0));
    s.insert(s.end(), f.begin(), f.end());
    s.resize(s.size() + 40000, cf32(0, 0));
    return s;
}

std::vector<cf32> winmorLoop() {
    using namespace xlink::winmor;
    const std::array<int, 4> tn{{1, 6, 3, 4}};
    auto f = txPilotFrame(24, tn, 0, 12);
    std::vector<cf32> s(9000, cf32(0, 0));
    s.insert(s.end(), f.begin(), f.end());
    s.resize(s.size() + 12000, cf32(0, 0));
    return s;
}

std::vector<cf32> miotyLoop() {
    using namespace xlink::mioty;
    std::mt19937 g(14);
    std::vector<uint8_t> m(18); for (auto& b : m) b = (uint8_t)g();
    m[0] = 0x00; m[1] = 0x12; m[2] = 0x34;   // data only, short address 1234
    const int64_t T = (int64_t)kSps;
    return txFrame(m, 5, kRate, -12 * kCarrierStep, 30 * T, (size_t)(30 * T + 16000 * T));
}

std::vector<cf32> nrplusLoop() {
    using namespace xlink::nrplus;
    auto hdr = [](int type, int tx, int net) {
        Header h; h.type = type; h.lengthType = 0; h.length = 3; h.networkId = net; h.txId = tx; h.power = 7; h.mcs = 2;
        if (type == 2) { h.format = 0; h.rxId = 0xFFFF; h.streams = 0; h.rv = 1; h.ndi = 1; h.harq = 5; h.fbFormat = 1; h.fbInfo = 0x123; }
        return h;
    };
    std::vector<cf32> x(700, cf32(0, 0));
    for (const Header& h : {hdr(2, 0xBEEF, 0x42), hdr(1, 0x1234, 0x42)}) {
        auto p = txPacket(headerBits(h), 10, 5);
        x.insert(x.end(), p.begin(), p.end());
        x.resize(x.size() + 900, cf32(0, 0));
    }
    x.resize(x.size() + 17000, cf32(0, 0));
    return x;
}

} // namespace

std::unique_ptr<ModeSynth> makeXlinkSynth(int stdMode, const SynthConfig& cfg, double fs) {
    if (fs <= 0) return nullptr;
    auto loop = [&](std::vector<cf32> x, double native, double bw) {
        auto* ls = new LoopSynth(fs, loopResample(x, native, fs), cfg, bw);
        return std::unique_ptr<ModeSynth>(ls);
    };
    // a long loop kept at its own rate and interpolated while it plays (at this rate it would be tens of megabytes)
    auto live = [&](std::vector<cf32> x, double native, double bw) {
        auto* ls = new LoopSynth(fs, std::move(x), cfg, bw);
        ls->setNativeRate(native);
        return std::unique_ptr<ModeSynth>(ls);
    };
    if (stdMode == 602) {
        if (fs < 20e6) return nullptr;
        return loop(wfbLoop(), xlink::ht::kRate, 20e6);
    }
    if (stdMode != 603) return nullptr;
    switch (cfg.modeOpt[0]) {
    case 0: case xlink::Npr: return loop(nprLoop(), xlink::npr::kSymbolRates[4] * 8, 500e3);
    case xlink::Winmor: return live(winmorLoop(), xlink::winmor::kRate, 3e3);
    case xlink::NrPlus: return loop(nrplusLoop(), xlink::nrplus::kRate, 1.728e6);
    case xlink::Mioty: return live(miotyLoop(), xlink::mioty::kRate, 100e3);   // a frame lasts about 7 s
    default: return nullptr;
    }
}

} // namespace dect2
