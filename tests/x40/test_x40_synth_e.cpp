// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The built-in test signals of CROWD36, FSK200/500, FSK200/1000, GW FSK, GSC, STL link and SCADA (x40_synth_e.cpp), played into the receiver at the mode's
// own sample rate: each must give real decoded content (the groups, blocks, packets, pages, the link readings or the frames that were sent).
#include "x40_synth_check.h"
#include "dect2/x40/gen/x40_gen_rivet.h"
#include "dect2/x40/gen/x40_gen_scada.h"
#include "dect2/x40/scada_proto.h"
#include "dect2/x40/stl_cfg.h"
#include <cstring>
#include <random>
using namespace synthchk;

static bool has(const dect2::X40Telemetry& t, const char* kind, const std::string& id, const std::string& what) {
    for (auto& r : t.rows) if (r.kind == kind && (id.empty() || r.id == id) && r.text.find(what) != std::string::npos) return true;
    return false;
}
static int packets(const dect2::X40Telemetry& t) { return countKind(t, "Packet") + countKind(t, "Channel marker") + countKind(t, "ACK") + countKind(t, "Position"); }

// the figures of the F06 test message (seed 5, n figure blocks), in the order of the scene
static std::vector<std::string> f06Texts(unsigned seed, int n) {
    std::vector<std::string> v; std::mt19937 r(seed);
    for (int i = 0; i < n; i++) {
        std::string t;
        for (int k = 0; k < 12; k++) t += std::to_string(1000 + (int)(r() % 1000)).substr(1);
        t += std::to_string((int)(r() % 10)); t += std::to_string((int)(r() % 10));
        v.push_back(t);
    }
    return v;
}

static double numberAfter(const std::string& s, const char* key) { const size_t k = s.find(key); return k == std::string::npos ? -1 : std::atof(s.c_str() + k + std::strlen(key)); }

int main() {
    dect2::stlConfig().silent = true;
    // ---- 48 CROWD36: 25 groups of letters
    {
        dect2::X40Telemetry t; play(48, 8, t);
        const auto g = x40gen::randomGroups(31, 25, true);
        const int f = x40gen::groupsFound(g, x40gen::rowText(t, "Text"));
        SYN_CHECK(f >= 24, "CROWD36: %d of 25 groups read", f);
        SYN_CHECK(countKind(t, "Sync") >= 1, "CROWD36: no sync row");
        if (f < 24) listFacts(t);
    }
    // ---- 49 F01: 15 groups of figures
    {
        dect2::X40Telemetry t; play(49, 8, t);
        const auto g = x40gen::randomGroups(41, 15);
        const int f = x40gen::groupsFound(g, x40gen::rowText(t, "Text"));
        SYN_CHECK(f >= 14, "F01: %d of 15 groups read", f);
        if (f < 14) listFacts(t);
    }
    // ---- 50 F06: header, block 1, figure blocks 2 and 3
    {
        dect2::X40Telemetry t; play(50, 10, t);
        const auto txt = f06Texts(5, 2);
        int ok = 0;
        for (auto& r : t.rows) {
            if (r.kind != "Block" || r.id.size() < 2) continue;
            const int idx = std::atoi(r.id.c_str() + 1);
            if (idx < 2 || idx > 3) continue;
            if (r.text.find("CRC OK") != std::string::npos && r.text.rfind(txt[(size_t)idx - 2], 0) == 0) ok++;
        }
        std::string h; for (auto& r : t.rows) if (r.kind == "Header") h = r.text;
        SYN_CHECK(ok >= 2, "F06: %d of 2 figure blocks with CRC OK and the right figures", ok);
        SYN_CHECK(h.find("5 blocks, 1 message(s)") != std::string::npos && h.find("Message 1 at block #2") != std::string::npos, "F06: header row '%s'", h.c_str());
        if (ok < 2 || h.empty()) listFacts(t);
    }
    // ---- 51 Gw: two markers, text, MMSI
    {
        dect2::X40Telemetry t; play(51, 10.5, t);
        const bool m1 = has(t, "Channel marker", "", "0xfa (KPH, San Francisco, USA)"), m2 = has(t, "Channel marker", "", "0xcc (LFI");
        const bool p1 = has(t, "Packet", "", "| AB12E3"), p2 = has(t, "Packet", "", "MMSI : 235012389"), p3 = has(t, "Packet", "", "| WN,7.<");
        SYN_CHECK(m1 && m2 && p1 && p2 && p3, "GW: markers %d %d, text %d %d, MMSI %d", m1, m2, p1, p3, p2);
        SYN_CHECK(packets(t) == 5, "GW: %d rows for 5 bursts", packets(t));
        if (!(m1 && m2 && p1 && p2 && p3)) listFacts(t);
    }
    // ---- 52 Gsc: tone, numeric, alpha, voice page
    {
        dect2::X40Telemetry t; play(52, 18, t);
        const bool a = has(t, "Tone page", "954853", "address 1"), b = has(t, "Numeric page", "010362", "555 1234-99"), d = has(t, "Alpha page", "123456", "CALL THE OFFICE AT 9");
        const bool v = has(t, "Voice page", "789012", "address 4"), e = countKind(t, "Voice end") >= 1;
        SYN_CHECK(a && b && d && v && e, "GSC: tone %d numeric %d alpha %d voice %d end %d", a, b, d, v, e);
        if (!(a && b && d && v && e)) listFacts(t);
    }
    // ---- 53 Stl: composite stereo with RDS
    {
        dect2::X40Telemetry t; play(53, 8, t);
        const std::string what = factStr(t, "what is this");
        SYN_CHECK(what == "composite (stereo multiplex)", "STL: heard '%s'", what.c_str());
        SYN_CHECK(factStr(t, "pilot 19 kHz").rfind("locked", 0) == 0, "STL: pilot '%s'", factStr(t, "pilot 19 kHz").c_str());
        SYN_CHECK(factStr(t, "RDS").find("TESTFM") != std::string::npos, "STL: RDS '%s'", factStr(t, "RDS").c_str());
        SYN_CHECK(factNum(t, "peak deviation") > 20, "STL: peak deviation %.1f kHz", factNum(t, "peak deviation"));
        SYN_CHECK(std::fabs(t.cfoHz) < 3000, "STL: offset %.0f Hz", t.cfoHz);
        if (what != "composite (stereo multiplex)") listFacts(t);
    }
    // ---- 54 Scada: eight Modbus frames on Bell 202 audio FSK 8E1
    {
        namespace sc = dect2::scada;
        { sc::Store& st = sc::store(); std::lock_guard<std::mutex> lk(st.mu); st.tr.clear(); st.phy.clear(); }
        dect2::X40Telemetry t; play(54, 6, t);
        std::vector<scadagen::Bytes> sent;
        for (int k = 0; k < 4; k++) {
            const int a = 1 + k % 3;
            sent.push_back(scadagen::mbReadReq(a, 3, 100 + k, 4));
            sent.push_back(scadagen::mbRegResp(a, 3, {k * 10, 1000 + k, 0x7ABC, k & 1 ? 0xFFFF : 7}));
        }
        std::vector<sc::Message> msgs; std::string phy; std::string reg100, reg102;
        {
            sc::Store& st = sc::store(); std::lock_guard<std::mutex> lk(st.mu);
            msgs.assign(st.tr.messages().begin(), st.tr.messages().end()); phy = st.phy;
            for (auto& d : st.tr.devices()) if (d.proto == sc::Modbus && d.addr == 1) {
                auto i0 = d.points.find({4, 100}), i2 = d.points.find({4, 102});
                if (i0 != d.points.end()) reg100 = i0->second.value;
                if (i2 != d.points.end()) reg102 = i2->second.value;
            }
        }
        int got = 0, bad = 0;
        for (const auto& f : sent) { bool hit = false; for (auto& m : msgs) if (m.crc == 1 && m.raw == f) hit = true; got += hit; }
        std::string link; for (auto& m : msgs) if (m.crc == 1) link = m.link;
        for (auto& m : msgs) if (m.crc == 0) bad++;
        SYN_CHECK(got == 8, "SCADA: %d of 8 frames decoded with a good CRC", got);
        SYN_CHECK(bad == 0, "SCADA: %d frames with a failed CRC", bad);
        SYN_CHECK(link == "Bell 202 AFSK 1200 Bd, 8E1", "SCADA: link named '%s'", link.c_str());
        SYN_CHECK(reg100 == "0 (0x0000)" && reg102 == "31420 (0x7ABC)", "SCADA: registers '%s' '%s'", reg100.c_str(), reg102.c_str());
        const double mk = numberAfter(phy, "tones "), sp = numberAfter(phy, " / "), dv = numberAfter(phy, "deviation about ");
        SYN_CHECK(std::fabs(mk - 1200) < 60 && std::fabs(sp - 2200) < 60, "SCADA: tones %.0f / %.0f ('%s')", mk, sp, phy.c_str());
        SYN_CHECK(std::fabs(dv - 3.0) < 0.6, "SCADA: FM deviation %.1f kHz", dv);
        if (got != 8) { printf("    phy: %s\n", phy.c_str()); listFacts(t); }
    }
    printf(g_fails ? "x40 synth E: %d FAILED\n" : "x40 synth E: ok\n", g_fails);
    return g_fails ? 1 : 0;
}
