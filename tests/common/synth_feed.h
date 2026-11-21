// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Shared by the "mode decodes its own synthetic signal" tests (4.5): plays the engine's synthetic source of one mode (makeModeSynth, the generator the app's
// synthetic source and the QA sweep use) for a number of seconds into a receiver, then half a second of silence so the receiver publishes its last report.
#pragma once
#include "dect2/engine/mode_synth.h"
#include "dect2/source/source.h"
#include <algorithm>
#include <vector>

namespace synthtest {

// false: the mode makes no signal at this rate (nullptr from makeModeSynth)
template <class Feed>
bool play(int engineStd, double rate, double secs, Feed&& feed, double snrDb = 40.0, double cfoHz = 0.0) {
    dect2::SynthConfig c;
    c.mode = engineStd;
    c.snrDb = snrDb;
    c.cfoHz = cfoHz;
    auto s = dect2::makeModeSynth(engineStd, c, rate);
    if (!s) return false;
    std::vector<dect2::cf32> b(4096);
    const size_t total = (size_t)(secs * rate);
    for (size_t i = 0; i < total; i += b.size()) {
        const size_t n = std::min(b.size(), total - i);
        s->generate(b.data(), n);
        feed(b.data(), n);
    }
    std::fill(b.begin(), b.end(), dect2::cf32(0.f, 0.f));
    const size_t tail = (size_t)(0.5 * rate);
    for (size_t i = 0; i < tail; i += b.size()) feed(b.data(), std::min(b.size(), tail - i));
    return true;
}

} // namespace synthtest
