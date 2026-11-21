// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DGPS beacon test signal for the engine's synthetic source (synth_family1.h): station 815 sending RTCM SC-104 type 1 (corrections for five satellites),
// type 3 (its position), type 16 (the text "HELLO FROM THE BEACON") and type 7 (an almanac of two beacons) at 200 bit/s MSK, played as a loop.
#include "dect2/engine/synth_family1.h"
#include "dect2/engine/synth_buf.h"
#include "dect2/dgps/dgps_engine.h"
#include "dect2/dgps/dgps_rx.h"
#include <cmath>

namespace dect2 {

std::unique_ptr<ModeSynth> makeDgpsSynth(const SynthConfig& s, double sampleRate) {
    if (sampleRate < 48000 - 1) return nullptr;
    std::vector<uint8_t> bits;
    int seq = 0;
    auto frame = [&](dgps::Header h, const std::vector<uint32_t>& body) {
        h.length = (int)body.size();
        h.stationId = 815; h.seq = seq & 7; h.zcount = 4083 + 5 * seq; h.health = 0;
        seq++;
        const size_t lead = bits.empty() ? 137 : 40;   // leading bits so the bit timing has to be found
        for (size_t i = 0; i < lead; i++) bits.push_back((uint8_t)((i * 7 + (i >> 3)) & 1));
        const auto m = dgps::encodeMessage(h, body, 0);
        bits.insert(bits.end(), m.begin(), m.end());
        for (int i = 0; i < 60; i++) bits.push_back((uint8_t)(i & 1));
    };
    {   // type 1: five satellites
        std::vector<dgps::SatCorr> sats;
        auto add = [&](int sat, double prc, double rrc, int iod, int udre) { dgps::SatCorr c; c.sat = sat; c.prcRaw = (int)std::lround(prc / 0.02); c.rrcRaw = (int)std::lround(rrc / 0.002); c.iod = iod; c.udre = udre; sats.push_back(c); };
        add(24, -4.76, 0.012, 207, 1); add(4, 1.66, -0.022, 0, 0); add(25, -2.54, 0.050, 120, 1); add(1, 4.52, -0.008, 58, 0); add(19, -6.62, 0.010, 181, 1);
        dgps::Header h; h.type = 1;
        frame(h, dgps::bodyType1(sats));
    }
    { dgps::Header h; h.type = 3; frame(h, dgps::bodyType3(3705136.80, 514898.59, 5148735.87)); }
    { dgps::Header h; h.type = 16; frame(h, dgps::bodyType16("HELLO FROM THE BEACON")); }
    {
        dgps::Almanac a, b;
        a.latitude = 52.0; a.longitude = 4 + 7 / 60.0; a.rangeKm = 120; a.frequencyKhz = 287.5; a.health = 0; a.stationId = 425; a.bitRate = 200;
        b.latitude = 56 + 18 / 60.0; b.longitude = 12 + 27 / 60.0; b.rangeKm = 150; b.frequencyKhz = 293.5; b.health = 1; b.stationId = 466; b.bitRate = 100;
        dgps::Header h; h.type = 7;
        frame(h, dgps::bodyType7({a, b}));
    }
    const double fs = 4800;
    auto synth = std::make_unique<BufferLoopSynth>(sampleRate, dgps::modulate(bits, fs, 0.0, 0.5f), fs, -dgpsTuning().tuneOffsetHz + s.cfoHz, s.snrDb, 0x44475053ULL);
    if (!synth->ok()) return nullptr;
    return synth;
}

} // namespace dect2
