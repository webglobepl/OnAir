// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Test signals of the RC and mesh link modes (engine standard 362): Reticulum announce on LoRa, ExpressLRS SYNC and RC frames, a MAVLink position on a SiK radio,
// FrSky D8 and D16, FlySky AFHDS and AFHDS 2A, Futaba S-FHSS and Spektrum DSMX. Made-up transmitters (ids, keys, positions); nothing is transmitted.
// SynthConfig::modeOpt[0]: the protocol mask (rclink::Proto: 1 Reticulum, 2 ExpressLRS, 4 MAVLink, 8 FrSky, 16 FlySky, 32 S-FHSS, 64 Spektrum), 0 = Reticulum.
// The signals sit on the radio's centre (Spektrum on the DSMX hop channel nearest to a 2440 MHz centre); cfoHz moves them. snrDb is signal over noise in the burst's bandwidth.
#pragma once
#include "dect2/engine/mode_synth.h"
#include <memory>

namespace dect2 {
std::unique_ptr<ModeSynth> makeRcLinkSynth(const SynthConfig& cfg, double sampleRate);
}
