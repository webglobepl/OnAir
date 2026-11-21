// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Test signals of the radio-control and mesh link tests: GFSK bursts and LoRa frames written straight into a sample buffer. Only for the tests: the app
// has no way to transmit these.
#pragma once
#include "dect2/common/ring.h"
#include "dect2/mesh/mesh_lora.h"
#include "dect2/rclink/rc_gen.h"
#include <cmath>
#include <complex>
#include <cstdint>
#include <random>
#include <vector>

namespace rctest {
using dect2::cf32;

using dect2::rcgen::addGfsk;
using dect2::rcgen::toBits;
using dect2::rcgen::addLora;

inline void addNoise(std::vector<cf32>& x, double sigma, unsigned seed = 7) {
    std::mt19937 g(seed);
    std::normal_distribution<float> n(0.f, (float)sigma);
    for (auto& v : x) v += cf32(n(g), n(g));
}

} // namespace rctest
