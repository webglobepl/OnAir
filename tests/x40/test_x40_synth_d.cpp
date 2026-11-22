// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The built-in synthetic signals of Marker, FskModem, SsrInt, Dcr, Xpa and Xpa2 (core/src/x40/x40_synth_d.cpp) through the real receiver: what they decode must be
// the content that was put into them (the cases of tests/x40/test_x40_<name>.cpp).
#include "x40_synth_check.h"
#include "dect2/x40/gen/x40_gen4.h"
#include "dect2/x40/gen/x40_gen_rivet.h"
#include <cstring>
#include <map>
#include <string>
#include <vector>
using namespace synthchk;

static std::vector<int> bytesOf(const std::string& s) { std::vector<int> v; const size_t a = s.find(": "), b = s.find("| "); if (a == std::string::npos || b == std::string::npos) return v; std::string h = s.substr(a + 2, b - a - 2); for (size_t i = 0; i + 1 < h.size(); i += 3) v.push_back((int)strtol(h.substr(i, 2).c_str(), nullptr, 16)); return v; }
static std::vector<uint8_t> payload(unsigned seed, size_t n) { std::vector<uint8_t> v; x40gen::Rng r(seed); for (size_t i = 0; i < n; i++) v.push_back((uint8_t)(32 + (int)std::fabs(r.g() * 30) % 90)); return v; }
static const X40Row* findRow(const X40Telemetry& t, const char* kind, const char* idPart, const char* textPart = nullptr) {
    for (auto& r : t.rows) if (r.kind == kind && r.id.find(idPart) != std::string::npos && (!textPart || r.text.find(textPart) != std::string::npos)) return &r;
    return nullptr;
}

int main() {
    // ---- 42 Marker: the outer marker (400 Hz dashes, 2 per second)
    { X40Telemetry t; if (play(x40::Marker, 14.0, t)) {
        int n = 0; const X40Row* m = nullptr; for (auto& r : t.rows) if (r.kind == "Marker") { n++; m = &r; }
        SYN_CHECK(n == 1 && m && m->id == "Outer marker", "marker: %d marker rows (%s)", n, m ? m->id.c_str() : "");
        if (m) { const char* p = strstr(m->text.c_str(), "Hz, "); const double rate = p ? atof(p + 4) : -1; SYN_CHECK(rate >= 1.7 && rate <= 2.3, "marker: keying %.2f per second (%s)", rate, m->text.c_str()); }
        SYN_CHECK(countKind(t, "Tone only") == 0, "marker: %d tone-only rows", countKind(t, "Tone only"));
        if (g_fails) listFacts(t); } }

    // ---- 43 FskModem: Bell 103 originate, 24 bytes, upper sideband
    { X40Telemetry t; if (play(x40::FskModem, 3.6, t)) {
        const auto data = payload(7, 24);
        int n = 0; const X40Row* m = nullptr; for (auto& r : t.rows) if (r.kind == "Message") { n++; m = &r; }
        SYN_CHECK(n == 1, "fskmodem: %d messages", n);
        if (n == 1) {
            SYN_CHECK(m->id.rfind("Bell 103 originate", 0) == 0, "fskmodem: named '%s'", m->id.c_str());
            const auto b = bytesOf(m->text); int bad = 0; for (size_t i = 0; i < data.size(); i++) if (i >= b.size() || b[i] != data[i]) bad++;
            SYN_CHECK(bad == 0 && b.size() >= data.size(), "fskmodem: %d of %zu bytes wrong (%zu read)", bad, data.size(), b.size());
            SYN_CHECK(m->text.find("upper sideband") != std::string::npos, "fskmodem: sideband in '%s'", m->text.c_str());
        }
        if (g_fails) listFacts(t); } }

    // ---- 44 SsrInt: Mode A interrogations, 300 per second
    { X40Telemetry t; if (play(x40::SsrInt, 5.0, t)) {
        std::map<std::string, int> cnt; double sp = -1; int rows = 0;
        for (auto& r : t.rows) if (r.kind == "Interrogations") {
            rows++; std::string s = r.text; const size_t e = s.find("; P1 about"); if (e != std::string::npos) s = s.substr(0, e);
            size_t pos = 0;
            while (pos < s.size()) {
                const size_t q = s.find("; ", pos); const std::string part = s.substr(pos, q == std::string::npos ? std::string::npos : q - pos);
                const size_t c = part.rfind(": "); if (c != std::string::npos) { const std::string name = part.substr(0, c); cnt[name] += atoi(part.c_str() + c + 2); const size_t o = part.rfind('('); if (name.rfind("Mode A", 0) == 0 && o != std::string::npos) sp = atof(part.c_str() + o + 1); }
                if (q == std::string::npos) break; pos = q + 2;
            }
        }
        int a = 0, other = 0; for (auto& kv : cnt) { if (kv.first.rfind("Mode A", 0) == 0) a += kv.second; else other += kv.second; }
        SYN_CHECK(a >= 1080 && a <= 1650, "ssrint: %d Mode A interrogations (about 1495 sent)", a);
        SYN_CHECK(other == 0, "ssrint: %d interrogations of other modes", other);
        SYN_CHECK(std::fabs(sp - 8.0) < 0.12, "ssrint: Mode A spacing %.2f us (want 8)", sp);
        if (g_fails) listFacts(t); } }

    // ---- 45 Dcr: the standard's user code test 1 on the calling channel (call sign 100000001, 24 audio frames = 96 voice frames sent)
    { X40Telemetry t; if (play(x40::Dcr, 5.5, t)) {
        SYN_CHECK(findRow(t, "Call", "UC 1", "normal") != nullptr, "dcr: no normal call of user code 1");
        SYN_CHECK(findRow(t, "Call sign", "100000001") != nullptr, "dcr: call sign 100000001 not shown");
        SYN_CHECK(findRow(t, "Call end", "UC 1", "end-of-communication message") != nullptr, "dcr: no end-of-communication message");
        unsigned long long vf = 0; sscanf(factStr(t, "voice frames").c_str(), "%llu", &vf);
        SYN_CHECK(vf >= 88 && vf <= 100, "dcr: %llu voice frames counted (96 sent)", vf);
        if (g_fails) listFacts(t); } }

    // ---- 46 Xpa: 30 five-figure groups at 10 Bd
    { X40Telemetry t; const auto g = x40gen::randomGroups(11, 30); if (play(x40::Xpa, (double)x40gen::xpaTones(g, false).size() / 10.0 + 2.5, t)) {
        const int f = x40gen::groupsFound(g, x40gen::rowText(t, "Groups"));
        SYN_CHECK(f >= (int)g.size() - 1, "xpa: %d of %zu groups", f, g.size());
        SYN_CHECK(countKind(t, "End") >= 1, "xpa: no end of message");
        SYN_CHECK(t.headline.find("10 Bd") != std::string::npos, "xpa: speed in '%s'", t.headline.c_str());
        if (g_fails) listFacts(t); } }

    // ---- 47 Xpa2: 24 five-figure groups at 7.8125 Bd
    { X40Telemetry t; const auto g = x40gen::randomGroups(21, 24); if (play(x40::Xpa2, (double)x40gen::xpaTones(g, true).size() / 7.8125 + 2.5, t)) {
        const int f = x40gen::groupsFound(g, x40gen::rowText(t, "Groups"));
        SYN_CHECK(f >= (int)g.size() - 1, "xpa2: %d of %zu groups", f, g.size());
        SYN_CHECK(countKind(t, "End") >= 1, "xpa2: no end of message");
        if (g_fails) listFacts(t); } }

    printf(g_fails ? "x40 synth D: %d FAILED\n" : "x40 synth D: ok\n", g_fails);
    return g_fails ? 1 : 0;
}
