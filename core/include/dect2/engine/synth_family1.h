// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Synthetic test signals of the trunking, PMR, navaid and identifier modes (4.5): each plays the mode's own generator (the one its tests use) through the
// engine's synthetic source, so the mode decodes its own signal like every other mode with a test signal. The signal sits at the radio's tune offset
// (-tuneOffsetHz) plus SynthConfig::cfoHz, as a live radio holds it. Each function returns nullptr when the sample rate cannot carry the signal.
// SynthConfig: snrDb (30 = a little noise), cfoHz; Marine VHF also takes modeVal[0] = the dial frequency in Hz (0: 159.0 MHz, the mode's default).
#pragma once
#include "dect2/engine/mode_synth.h"
#include <memory>

namespace dect2 {

std::unique_ptr<ModeSynth> makeEdacsSynth(const SynthConfig& cfg, double sampleRate);      // engine std 132
std::unique_ptr<ModeSynth> makeMpt1327Synth(const SynthConfig& cfg, double sampleRate);    // 129
std::unique_ptr<ModeSynth> makeSmartnetSynth(const SynthConfig& cfg, double sampleRate);   // 322
std::unique_ptr<ModeSynth> makeLtrSynth(const SynthConfig& cfg, double sampleRate);        // 131
std::unique_ptr<ModeSynth> makeP25p2Synth(const SynthConfig& cfg, double sampleRate);      // 182
std::unique_ptr<ModeSynth> makeTetraDmoSynth(const SynthConfig& cfg, double sampleRate);   // 323
std::unique_ptr<ModeSynth> makeFusionSynth(const SynthConfig& cfg, double sampleRate);     // 130
std::unique_ptr<ModeSynth> makeOpenSkySynth(const SynthConfig& cfg, double sampleRate);    // 324
std::unique_ptr<ModeSynth> makeMarineVhfSynth(const SynthConfig& cfg, double sampleRate);  // 157
std::unique_ptr<ModeSynth> makeDgpsSynth(const SynthConfig& cfg, double sampleRate);       // 122
std::unique_ptr<ModeSynth> makeDmeSynth(const SynthConfig& cfg, double sampleRate);        // 123
std::unique_ptr<ModeSynth> makeElLoranSynth(const SynthConfig& cfg, double sampleRate);    // 128
std::unique_ptr<ModeSynth> makeMilhfSynth(const SynthConfig& cfg, double sampleRate);      // 147

} // namespace dect2
