// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Marine VHF test signal for the engine's synthetic source (synth_family1.h): a ship calling on channel 16 (156.800 MHz), narrow FM with a 1 kHz tone
// (plus its 1.7 times harmonic) at 3 kHz deviation, on for 2 s and off for 2 s, played as a loop. The channel sits where the plan puts it for the dial the
// mode starts on (159.0 MHz, or SynthConfig::modeVal[0] in Hz): the mode watches the whole span, so the call is found on channel 16 wherever the dial is, as
// long as the capture is wide enough to hold it (about 5 Msps at the default dial); a narrower capture gets no signal.
#include "dect2/engine/synth_family1.h"
#include "dect2/engine/synth_buf.h"
#include "dect2/marinevhf/marinevhf_rx.h"
#include <cmath>

namespace dect2 {

std::unique_ptr<ModeSynth> makeMarineVhfSynth(const SynthConfig& s, double sampleRate) {
    if (sampleRate < 48000 - 1) return nullptr;
    const double kPi = 3.14159265358979323846;
    const double dial = s.modeVal[0] > 1e6 ? s.modeVal[0] : 159.0e6, chanHz = 156.8e6;
    const double shift = chanHz - (dial + marineVhfTuning().tuneOffsetHz) + s.cfoHz;
    if (std::fabs(shift) > 0.45 * sampleRate) return nullptr;
    const double fs = 48000, tone = 1000.0;
    const size_t N = (size_t)(4.0 * fs), a = (size_t)(0.5 * fs), b = (size_t)(2.5 * fs);
    std::vector<cf32> x(N, cf32(0.f, 0.f));
    double phi = 0;
    for (size_t i = a; i < b; i++) {
        const double t = (double)i / fs;
        const double m = 0.6 * std::sin(2 * kPi * tone * t) + 0.4 * std::sin(2 * kPi * 1.7 * tone * t);
        phi += 2 * kPi * 3000.0 * m / fs;
        const double ramp = std::min({1.0, (double)(i - a) / (0.005 * fs), (double)(b - i) / (0.005 * fs)});   // a 5 ms key-up / key-down ramp
        const float amp = (float)(0.5 - 0.5 * std::cos(kPi * ramp));
        x[i] = cf32(amp * (float)std::cos(phi), amp * (float)std::sin(phi));
    }
    auto synth = std::make_unique<BufferLoopSynth>(sampleRate, std::move(x), fs, shift, s.snrDb, 0x4D415249ULL);
    if (!synth->ok()) return nullptr;
    return synth;
}

} // namespace dect2
