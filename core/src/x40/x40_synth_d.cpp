// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Test signals of the x40 modes, group D (see x40_synth.h): Marker, FskModem, SsrInt, Dcr, Xpa, Xpa2. The scenes are the main cases of tests/x40/test_x40_<name>.cpp.
#include "dect2/x40/x40_synth.h"
#include "dect2/x40/gen/x40_gen4.h"
#include "dect2/x40/gen/x40_gen_rivet.h"
#include "dect2/x40/gen/x40_gen_dcr.h"
#include "dect2/x40/x40_rx.h"

namespace dect2 {
namespace x40 {
namespace {
// the data of the FskModem scene (the test reads the same bytes: tests/x40/test_x40_synth_d.cpp)
std::vector<uint8_t> modemPayload(unsigned seed, size_t n) {
    std::vector<uint8_t> v; x40gen::Rng r(seed);
    for (size_t i = 0; i < n; i++) v.push_back((uint8_t)(32 + (int)std::fabs(r.g() * 30) % 90));
    return v;
}
x40gen::Path synthPath(double off) { x40gen::Path p; p.offsetHz = off; return p; }
} // namespace

bool sceneD(int variant, double fs, Scene& out) {
    switch (variant) {
    case Marker: {   // outer marker: 400 Hz dashes, two per second, keyed from 1 s to 9 s, carrier to noise 30 dB in 12 kHz; 14 s loop
        x40gen::KeyedAm k; k.fs = fs; k.elems = x40gen::outerMarker(); k.toneHz = 400; k.lo = 0; k.fadeDepth = 0; k.noise = x40gen::noiseFor(30, 12000, fs);
        k.startSec = 1.0; k.stopSec = 9.0; k.seed = 5;
        out.loop = k(0.0, (size_t)(14.0 * fs));
        return true;
    }
    case FskModem: {   // Bell 103 originate, 24 bytes of 8N1, upper sideband, 25 dB in 3 kHz
        const auto data = modemPayload(7, 24);
        out.loop = x40gen::modemBurst(0, data, fs, 1.0, 1.0, 0.4, 0.0, false, x40gen::noiseFor(25, 3000, fs) * 0.25, 3, 0.0, 1, 0);
        return true;
    }
    case SsrInt: {   // Mode A interrogations (P2 low: main beam), 300 per second, 1 s loop (4 Msps: 32 MB)
        x40gen::SsrTrain tr; tr.kind = 2; tr.prf = 300; tr.p2 = 0.05; tr.amp = 1.0;
        out.loop = x40gen::ssrScene(fs, 1.0, {tr}, 1e-4, 0.0, 5);
        return true;
    }
    case Dcr: {   // the standard's user code test 1 (1031 Hz tone, UC 1) on the calling channel 351.2875 MHz (the centre): scan mode needs a carrier first to start its decoder
        dcrgen::Seg pre; for (int i = 0; i < 600; i++) { pre.sym.push_back(3); pre.sym.push_back(3); pre.sym.push_back(-3); pre.sym.push_back(-3); } pre.gapSec = 0.0;   // 1 s of preamble
        dcrgen::Seg s; s.sym = dcrgen::specTransmission(dcrgen::specSignals()[0], 24); s.gapSec = 0.5;
        dcrgen::Imp m; m.fs = fs; m.amp = 0.5; m.snrDb = 30; m.seed = 5;
        out.loop = dcrgen::capture({pre, s}, m, 0.3, 2.0);
        return true;
    }
    case Xpa: {   // 10 Bd, off-centre +950 Hz, 30 five-figure groups, 10 dB in 3 kHz
        const auto g = x40gen::randomGroups(11, 30);
        out.loop = x40gen::xpaSignal(g, false, 10, fs, synthPath(950));
        x40gen::addSnr(out.loop, 10, fs, 3);
        return true;
    }
    case Xpa2: {   // 7.8125 Bd, off-centre +700 Hz, 24 groups, 0 dB in 3 kHz
        const auto g = x40gen::randomGroups(21, 24);
        out.loop = x40gen::xpaSignal(g, true, 7.8125, fs, synthPath(700));
        x40gen::addSnr(out.loop, 0, fs, 3);
        return true;
    }
    default: return false;
    }
}
} // namespace x40
} // namespace dect2
