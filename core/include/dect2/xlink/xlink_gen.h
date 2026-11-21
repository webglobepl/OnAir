// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Frame builders of the wfb-ng and OpenHD test signal (the real header layouts, made-up link ids and payloads), shared by the tests and the synthetic source
// (makeXlinkSynth). Nothing is transmitted: the samples only exist in memory or in a file.
#pragma once
#include "dect2/common/ring.h"
#include "dect2/wifi/wifi_proto.h"
#include <cstdint>
#include <vector>

namespace dect2::xlgen {

inline std::vector<uint8_t> mac(const uint8_t a2[6], const uint8_t a3[6]) {
    std::vector<uint8_t> f = {0x08, 0x01, 0, 0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    f.insert(f.end(), a2, a2 + 6);
    f.insert(f.end(), a3, a3 + 6);
    f.push_back(0); f.push_back(0);
    return f;
}

inline std::vector<uint8_t> fcs(std::vector<uint8_t> f) {
    const uint32_t c = wifi::crc32(f.data(), f.size());
    for (int i = 0; i < 4; i++) f.push_back((uint8_t)(c >> (8 * i)));
    return f;
}

inline std::vector<uint8_t> wfbData(uint32_t cid, uint64_t block, int frag, int payload) {
    uint8_t a[6] = {0x57, 0x42, (uint8_t)(cid >> 24), (uint8_t)(cid >> 16), (uint8_t)(cid >> 8), (uint8_t)cid};
    auto f = mac(a, a);
    f.push_back(1);
    const uint64_t nonce = (block << 8) | (uint64_t)frag;
    for (int i = 7; i >= 0; i--) f.push_back((uint8_t)(nonce >> (8 * i)));
    for (int i = 0; i < payload; i++) f.push_back((uint8_t)(i * 7 + 3));
    return fcs(f);
}

inline std::vector<uint8_t> wfbSession(uint32_t cid) {
    uint8_t a[6] = {0x57, 0x42, (uint8_t)(cid >> 24), (uint8_t)(cid >> 16), (uint8_t)(cid >> 8), (uint8_t)cid};
    auto f = mac(a, a);
    f.push_back(2);
    for (int i = 0; i < 24 + 64 + 16; i++) f.push_back((uint8_t)i);
    return fcs(f);
}

inline std::vector<uint8_t> openhd(int peer, int port, uint64_t nonce, int payload) {
    uint8_t a2[6], a3[6];
    a2[0] = a3[0] = (uint8_t)peer;
    a2[5] = a3[5] = (uint8_t)port;
    for (int i = 0; i < 4; i++) { a2[1 + i] = (uint8_t)(nonce >> (8 * i)); a3[1 + i] = (uint8_t)(nonce >> (32 + 8 * i)); }
    auto f = mac(a2, a3);
    for (int i = 0; i < payload; i++) f.push_back((uint8_t)(i + 1));
    return fcs(f);
}

inline void push(std::vector<cf32>& a, const std::vector<cf32>& b, int gap) {
    a.insert(a.end(), b.begin(), b.end());
    a.resize(a.size() + (size_t)gap, cf32(0, 0));
}

} // namespace dect2::xlgen
