// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Test signals of the twelve aviation, rail and road modes (engine standards 402 - 413), played by the synthetic source and written by the sweep tools.
// Made-up aircraft, trains, vehicles and paging messages; nothing is transmitted: the samples only exist in memory or in a file.
// One signal per mode, looped: FANET and OGN trackers, GBAS bursts, LDACS / AeroMACS / C-V2X OFDM (structure only: the receiver measures the cyclic prefix),
// an end-of-train frame, a DSRC beacon pair, 802.11p BSM and CAM frames, an ERMES batch, and rotating marine and weather radar beams.
// SynthConfig::snrDb is the signal over the noise in the mode's own bandwidth (radars: the main lobe's peak over the noise per sample); cfoHz moves the carrier.
#pragma once
#include "dect2/engine/mode_synth.h"
#include <memory>

namespace dect2 {
std::unique_ptr<ModeSynth> makeAvRoadSynth(int variant, const SynthConfig& cfg, double sampleRate);   // variant: avroad::Variant
}
