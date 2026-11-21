// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Test signals of the x40 modes, group E (see x40_synth.h).
#include "dect2/x40/x40_synth.h"
#include "dect2/x40/gen/x40_gen4.h"
#include "dect2/x40/x40_rx.h"

namespace dect2 {
namespace x40 {
bool sceneE(int variant, double fs, Scene& out) {
    (void)variant; (void)fs; (void)out;
    return false;
}
} // namespace x40
} // namespace dect2
