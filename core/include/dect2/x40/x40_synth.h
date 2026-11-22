// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The test signals of the x40 modes (docs/X40-4.0.md): what each mode decodes on the built-in synthetic source and in the QA sweep. The scenes are built
// from the generators in dect2/x40/gen/ (they were test-only until 4.5). Nothing is transmitted.
#pragma once
#include "dect2/common/ring.h"
#include "dect2/engine/mode_synth.h"
#include <cstdint>
#include <functional>
#include <memory>
#include <vector>

namespace dect2 {
namespace x40 {

// One variant's test signal at complex rate fs: either a finite stretch that is played in a loop (loop), or a generator for long or wide signals (stream:
// called with consecutive blocks, i0 = the index of the first sample, so it may keep state). The scene carries its own noise. Samples may be of any size:
// the synth scales a scene whose peak is above 0.9 down to 0.9 (the source rounds to 8 bits).
struct Scene {
    std::vector<cf32> loop;
    std::function<void(uint64_t i0, size_t n, cf32* out)> stream;
};

// Each fills `out` and returns true when it owns the variant, false otherwise (x40_synth_a.cpp .. x40_synth_e.cpp)
bool sceneA(int variant, double fs, Scene& out);   // variants 0 - 14   (RcPpm .. VlfMsk)
bool sceneB(int variant, double fs, Scene& out);   // variants 15 - 27  (Occupancy .. PhaseNoise)
bool sceneC(int variant, double fs, Scene& out);   // variants 28 - 41  (SsbTest .. Glitch)
bool sceneD(int variant, double fs, Scene& out);   // variants 42 - 47  (Marker, FskModem, SsrInt, Dcr, Xpa, Xpa2)
bool sceneE(int variant, double fs, Scene& out);   // variants 48 - 54  (Crowd36, F01, F06, Gw, Gsc, Stl, Scada)
bool makeScene(int variant, double fs, Scene& out);   // the one that owns it

} // namespace x40

// The synthetic signal of the x40 variant (engine standard = family + 2), or nullptr when it has none.
std::unique_ptr<ModeSynth> makeX40Synth(int variant, const SynthConfig& cfg, double sampleRate);

} // namespace dect2
