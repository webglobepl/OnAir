// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Plays the built-in synthetic signal of an x40 mode (what the app and the QA sweep play: makeModeSynth) into the receiver at the mode's own
// sample rate and frequency, the way the engine does, and returns what the receiver published. The tests of tests/x40/test_x40_synth_*.cpp then
// require specific decoded content from it.
#pragma once
#include "dect2/engine/mode_synth.h"
#include "dect2/engine/mode_tuning.h"
#include "dect2/x40/x40_rx.h"
#include "dect2/x40/x40_tel.h"
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

namespace synthchk {
using namespace dect2;
inline int g_fails = 0;
#define SYN_CHECK(c, ...) do { if (!(c)) { printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); synthchk::g_fails++; } } while (0)

// The signal of `variant` for `seconds` of signal time. Returns false (and counts a failure) when the mode has no synthetic signal.
inline bool play(int variant, double seconds, X40Telemetry& tel) {
    const ModeTuning t = x40Tuning(variant);
    auto syn = makeModeSynth(t.stdMode, SynthConfig{}, t.sampleRate);
    if (!syn) { printf("FAIL: variant %d (%s, std %d) has no synthetic signal\n", variant, t.id, t.stdMode); g_fails++; return false; }
    const double fs = syn->sampleRate();
    X40Receiver rx; rx.setVariant(variant); rx.configure(fs); rx.setSignalOffset(0); rx.setCenterHz(t.defMhz * 1e6);
    std::vector<cf32> blk(4096);
    const size_t N = (size_t)(seconds * fs);
    for (size_t i = 0; i < N; i += blk.size()) { const size_t n = std::min(blk.size(), N - i); syn->generate(blk.data(), n); rx.feed(blk.data(), n); }
    rx.telemetry(tel, 0);
    return true;
}
inline double factNum(const X40Telemetry& t, const char* key) { for (auto& f : t.facts) if (f.first == key) return std::atof(f.second.c_str()); return -999; }
inline std::string factStr(const X40Telemetry& t, const char* key) { for (auto& f : t.facts) if (f.first == key) return f.second; return ""; }
inline int countKind(const X40Telemetry& t, const char* kind) { int n = 0; for (auto& r : t.rows) if (r.kind == kind) n++; return n; }
inline void listFacts(const X40Telemetry& t) { for (auto& f : t.facts) printf("    fact %s = %s\n", f.first.c_str(), f.second.c_str()); for (size_t i = 0; i < t.rows.size() && i < 6; i++) printf("    row %s | %s | %s\n", t.rows[i].kind.c_str(), t.rows[i].id.c_str(), t.rows[i].text.c_str()); }
}
