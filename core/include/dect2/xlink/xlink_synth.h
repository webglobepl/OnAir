// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Test signals of the extra-link modes: wfb-ng and OpenHD (engine standard 602, 802.11n frames), and the narrow-band members (standard 603): New Packet Radio,
// WINMOR, mioty and DECT NR+. Made-up links and devices (link ids, MAC fields, network ids); nothing is transmitted.
// Standard 603 picks the protocol from SynthConfig::modeOpt[0] (xlink::Proto: 4 NPR, 8 WINMOR, 16 mioty, 32 NR+; 0 = NPR).
// snrDb is the signal over the noise in the signal's own bandwidth; cfoHz moves it.
#pragma once
#include "dect2/engine/mode_synth.h"
#include <memory>

namespace dect2 {
std::unique_ptr<ModeSynth> makeXlinkSynth(int stdMode, const SynthConfig& cfg, double sampleRate);
}
