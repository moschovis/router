// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file drc_checker_test.cpp
// @brief Phase 6A tests of the independent post-route DRC and of the op-amp
//        symbol / pin audit:
//
//   1. Clean routed board: the dual op-amp reference amplifier, placed and
//      routed on 2 layers (and on 1 layer with wire jumpers), has 0
//      violations and 0 unconnected pins.
//   2. Same-layer overlap / short detection: crossing tracks of two nets on
//      B.Cu are a Short at the exact crossing point, a F.Cu × B.Cu crossing
//      is legal, a too-close parallel pair is a Clearance violation, and
//      tracks injected into the real routed board are caught.
//   3. Disconnected op-amp pin: removing the copper that reaches U1 pad 3
//      reports exactly "U1 pin 3 on net IN".
//   4. Op-amp .asc end-to-end: opamp2 pins snap onto WIRE endpoints in all
//      eight orientations (R0..R270, M0..M270; positions hand-derived below),
//      a named Opamps\\LT1001 binds by role, and a schematic with an M180 and
//      an R270 op-amp maps to DIP-8 pads [3, 2, 7, 4, 6], is placed, routed
//      and passes the DRC with every active op-amp pin connected.
//
// Units: LTspice schematic units (y down) in the .asc texts, board nm (y up)
// everywhere else. Links router_core only (headless).
#include "footprint/component_mapper.hpp"
#include "footprint/design_rules.hpp"
#include "placer/auto_placer.hpp"
#include "router/board_bridge.hpp"
#include "router/drc_checker.hpp"
#include "router/wire_jumper.hpp"
#include "spice/asc_parser.hpp"

#include <algorithm>
#include <array>
#include <cstdio>
#include <map>
#include <string>
#include <string_view>
#include <vector>

using pcb::Coord;
using pcb::LayerId;
using pcb::Point;
using pcb::footprint::ComponentMapper;
using pcb::footprint::DesignRules;
using pcb::footprint::MappedDesign;
using pcb::footprint::RulePreset;
using pcb::placer::AutoPlacer;
using pcb::placer::PlacedBoard;
using pcb::placer::PlacerConfig;
using pcb::router::BoardBridge;
using pcb::router::DrcChecker;
using pcb::router::DrcReport;
using pcb::router::DrcViolationKind;
using pcb::router::RoutePath;
using pcb::router::RoutingResult;
using pcb::router::WireJumper;

static int failures = 0;
#define CHECK(cond)                                                                                \
    do {                                                                                           \
        if (!(cond)) { std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); ++failures; }   \
    } while (0)

namespace {

// The benchmark amplifier (dual TL072 as U1A / U1B, same schematic as the
// router / export tests).
constexpr std::string_view kAmp = R"(Version 4
SHEET 1 1600 600
WIRE 768 48 768 -16
WIRE 768 -16 832 -16
WIRE 832 -16 832 64
FLAG -400 16 VCC
IOPIN -400 16 BiDir
FLAG -400 96 0
FLAG -300 16 0
FLAG -300 96 VEE
FLAG 368 80 IN
IOPIN 368 80 In
FLAG 368 48 FB
FLAG 400 32 VCC
FLAG 400 96 VEE
FLAG 432 64 MID
FLAG 516 16 MID
FLAG 516 96 FB
FLAG 616 16 FB
FLAG 616 96 0
FLAG 768 80 MID
FLAG 800 32 VCC
FLAG 800 96 VEE
FLAG 832 64 BUF
FLAG 916 16 BUF
FLAG 916 96 BASE
FLAG 1064 0 VCC
FLAG 1000 48 BASE
FLAG 1064 96 OUT
FLAG 1116 16 OUT
IOPIN 1116 16 Out
FLAG 1116 96 0
FLAG 1216 0 0
FLAG 1216 64 OUT
FLAG 1316 0 VCC
FLAG 1316 64 0
FLAG 216 0 IN
FLAG 216 64 0
SYMBOL voltage -400 0 R0
SYMATTR InstName V1
SYMATTR Value 12
SYMBOL voltage -300 0 R0
SYMATTR InstName V2
SYMATTR Value 12
SYMBOL Opamps\opamp2 400 0 R0
SYMATTR InstName U1A
SYMATTR Value TL072
SYMBOL res 500 0 R0
SYMATTR InstName R1
SYMATTR Value 10k
SYMBOL res 600 0 R0
SYMATTR InstName R2
SYMATTR Value 1k
SYMBOL Opamps\opamp2 800 0 R0
SYMATTR InstName U1B
SYMATTR Value TL072
SYMBOL res 900 0 R0
SYMATTR InstName R3
SYMATTR Value 470
SYMBOL npn 1000 0 R0
SYMATTR InstName Q1
SYMATTR Value 2N3904
SYMBOL res 1100 0 R0
SYMATTR InstName R4
SYMATTR Value 1k
SYMBOL diode 1200 0 R0
SYMATTR InstName D1
SYMATTR Value 1N4148
SYMBOL polcap 1300 0 R0
SYMATTR InstName C2
SYMATTR Value 100µ
SYMBOL cap 200 0 R0
SYMATTR InstName C1
SYMATTR Value 100n
TEXT 0 300 Left 2 !.tran 10m
)";

// Two single op-amps, one mirrored (M180) and one rotated (R270): a
// non-inverting stage U1 (gain 11) into an inverting stage U2. Every op-amp
// pin reaches its net only through a WIRE whose endpoint is the transformed
// pin position (hand-derived, see test_opamp_orientations):
//   U1 @ (400, 400) M180: In+ (368,320)  In- (368,352)  V+ (400,368)  V- (400,304)  OUT (432,336)
//   U2 @ (1000,400) R270: In+ (1080,432) In- (1048,432) V+ (1032,400) V- (1096,400) OUT (1064,368)
constexpr std::string_view kTwoOpamps = R"(Version 4
SHEET 1 1600 800
WIRE 368 320 304 320
WIRE 368 352 304 352
WIRE 400 368 400 432
WIRE 400 304 400 240
WIRE 432 336 496 336
WIRE 1080 432 1080 496
WIRE 1048 432 1048 496
WIRE 1032 400 968 400
WIRE 1096 400 1160 400
WIRE 1064 368 1064 304
FLAG 304 320 IN
IOPIN 304 320 In
FLAG 304 352 FB1
FLAG 400 432 VCC
IOPIN 400 432 BiDir
FLAG 400 240 VEE
IOPIN 400 240 BiDir
FLAG 496 336 MID
FLAG 1080 496 0
FLAG 1048 496 FB2
FLAG 968 400 VCC
FLAG 1160 400 VEE
FLAG 1064 304 OUT
IOPIN 1064 304 Out
FLAG 616 16 FB1
FLAG 616 96 0
FLAG 716 16 MID
FLAG 716 96 FB1
FLAG 816 16 MID
FLAG 816 96 FB2
FLAG 916 16 FB2
FLAG 916 96 OUT
SYMBOL Opamps\opamp2 400 400 M180
SYMATTR InstName U1
SYMATTR Value TL071
SYMBOL Opamps\opamp2 1000 400 R270
SYMATTR InstName U2
SYMATTR Value TL071
SYMBOL res 600 0 R0
SYMATTR InstName R1
SYMATTR Value 1k
SYMBOL res 700 0 R0
SYMATTR InstName R2
SYMATTR Value 10k
SYMBOL res 800 0 R0
SYMATTR InstName R3
SYMATTR Value 10k
SYMBOL res 900 0 R0
SYMATTR InstName R4
SYMATTR Value 22k
TEXT 0 600 Left 2 !.tran 10m
)";

struct Routed {
    PlacedBoard   placed;
    DesignRules   rules;
    RoutingResult routing;
};

Routed place_and_route(std::string_view asc, RulePreset preset) {
    Routed r;
    r.rules = DesignRules::for_preset(preset);
    const MappedDesign d = ComponentMapper{}.map(pcb::spice::parse_asc(asc));
    r.placed = AutoPlacer::place(d, r.rules, PlacerConfig::for_rules(r.rules));
    r.routing = BoardBridge::route(r.placed, r.rules, 2);
    return r;
}

void print_report(const char* what, const DrcReport& rep) {
    std::printf("  %s:\n", what);
    for (const std::string& l : rep.summary_lines(12)) std::printf("    %s\n", l.c_str());
}

bool has_unconnected(const DrcReport& rep, std::string_view ref, std::string_view pin, std::string_view net) {
    return std::ranges::any_of(rep.unconnected_pins,
                               [&](const auto& u) { return u.ref == ref && u.pin == pin && u.net == net; });
}

/// Absolute centre of pad `pad` of part `ref` (nm), or {-1, -1}.
Point pad_center(const PlacedBoard& pb, std::string_view ref, std::uint32_t pad) {
    const auto* c = pb.find(ref);
    if (c == nullptr) return {-1, -1};
    const auto& defs = c->footprint().pads;
    const std::vector<Point> pos = c->absolute_pad_positions();
    for (std::size_t i = 0; i < defs.size(); ++i)
        if (defs[i].pin == pad) return pos[i];
    return {-1, -1};
}

// ---------------------------------------------------------------------------
// 1. Clean routed board
// ---------------------------------------------------------------------------

void test_clean_board(const Routed& amp) {
    std::printf("[1] clean routed amplifier\n");
    CHECK(amp.routing.success);
    const DrcReport rep = DrcChecker::verify(amp.placed, amp.rules, amp.routing.routed_paths, {}, 2);
    print_report("2-layer LabDIY", rep);
    CHECK(rep.violations.empty());
    CHECK(rep.unconnected_pins.empty());
    CHECK(rep.passed());
    CHECK(rep.net_count > 0 && rep.connected_net_count == rep.net_count);
    CHECK(rep.feature_count > 0 && rep.pair_count > 0);

    // FabHouse: thin tracks (0.25 mm) and tight clearance (0.20 mm).
    const Routed fab = place_and_route(kAmp, RulePreset::FabHouse);
    const DrcReport rf = DrcChecker::verify(fab.placed, fab.rules, fab.routing.routed_paths, {}, 2);
    print_report("2-layer FabHouse", rf);
    CHECK(fab.routing.success);
    CHECK(rf.passed());

    // 1-layer board with wire jumpers: the jumper wire is the only thing that
    // joins its two holes, so connectivity proves the jumper model.
    const auto jr = pcb::router::WireJumperSynthesizer::route_with_jumpers(amp.placed, amp.rules);
    const DrcReport rj = DrcChecker::verify(amp.placed, amp.rules, jr.bottom_layer_paths, jr.jumpers, 1);
    print_report("1-layer + jumpers", rj);
    CHECK(jr.success);
    CHECK(rj.passed());
    if (!jr.jumpers.empty()) {
        // Without the wires, at least one net falls apart.
        const DrcReport no_wires = DrcChecker::verify(amp.placed, amp.rules, jr.bottom_layer_paths, {}, 1);
        CHECK(!no_wires.unconnected_pins.empty());
    }
}

// ---------------------------------------------------------------------------
// 2. Same-layer overlap / short detection
// ---------------------------------------------------------------------------

RoutePath track(const std::string& net, int layer, Point a, Point b) {
    RoutePath p;
    p.net_name = net;
    p.tracks.push_back({LayerId::from_index(static_cast<std::size_t>(layer)), {a, b}});
    return p;
}

void test_short_detection(const Routed& amp) {
    std::printf("[2] same-layer overlap / short detection\n");
    const DesignRules lab = DesignRules::for_preset(RulePreset::LabDIY);  // 0.80 mm track, 0.40 mm clearance
    PlacedBoard empty;
    empty.width_nm = 50'000'000;
    empty.height_nm = 50'000'000;
    const Point c{25'000'000, 25'000'000};

    // (a) IN and OUT cross on B.Cu (LayerId 1 of a 2-layer board): a short at c.
    {
        const std::vector<RoutePath> paths = {track("IN", 1, {c.x - 5'000'000, c.y}, {c.x + 5'000'000, c.y}),
                                              track("OUT", 1, {c.x, c.y - 5'000'000}, {c.x, c.y + 5'000'000})};
        const DrcReport rep = DrcChecker::verify(empty, lab, paths, {}, 2);
        print_report("B.Cu cross", rep);
        CHECK(rep.violations.size() == 1);
        CHECK(rep.short_count() == 1);
        if (!rep.violations.empty()) {
            const auto& v = rep.violations.front();
            CHECK(v.kind == DrcViolationKind::Short);
            CHECK(v.layer == "B.Cu");
            CHECK((v.net_a == "IN" && v.net_b == "OUT") || (v.net_a == "OUT" && v.net_b == "IN"));
            CHECK(v.location == c);  // exact crossing point
            CHECK(v.gap_nm < 0);
            CHECK(v.message.find("Short on B.Cu") != std::string::npos);
        }
    }
    // (b) The same crossing with IN on F.Cu: legal on two layers.
    {
        const std::vector<RoutePath> paths = {track("IN", 0, {c.x - 5'000'000, c.y}, {c.x + 5'000'000, c.y}),
                                              track("OUT", 1, {c.x, c.y - 5'000'000}, {c.x, c.y + 5'000'000})};
        const DrcReport rep = DrcChecker::verify(empty, lab, paths, {}, 2);
        CHECK(rep.violations.empty());
    }
    // (c) Parallel B.Cu tracks 1.0 mm apart centre to centre: copper gap
    //     1.0 − 0.8 = 0.2 mm < 0.4 mm → Clearance, not Short. At exactly
    //     0.8 + 0.4 = 1.2 mm they are legal (the rule is inclusive).
    {
        const std::vector<RoutePath> close = {track("A", 1, {10'000'000, 20'000'000}, {30'000'000, 20'000'000}),
                                              track("B", 1, {10'000'000, 21'000'000}, {30'000'000, 21'000'000})};
        const DrcReport rep = DrcChecker::verify(empty, lab, close, {}, 2);
        CHECK(rep.violations.size() == 1);
        if (!rep.violations.empty()) {
            CHECK(rep.violations.front().kind == DrcViolationKind::Clearance);
            CHECK(rep.violations.front().gap_nm == 200'000);
        }
        const std::vector<RoutePath> legal = {track("A", 1, {10'000'000, 20'000'000}, {30'000'000, 20'000'000}),
                                              track("B", 1, {10'000'000, 21'200'000}, {30'000'000, 21'200'000})};
        CHECK(DrcChecker::verify(empty, lab, legal, {}, 2).violations.empty());
    }
    // (d) Board edge: a track 0.5 mm from the outline (copper edge 0.1 mm) on a
    //     LabDIY board (edge clearance 1.0 mm).
    {
        const std::vector<RoutePath> edge = {track("A", 1, {500'000, 10'000'000}, {500'000, 20'000'000})};
        const DrcReport rep = DrcChecker::verify(empty, lab, edge, {}, 2);
        CHECK(rep.violations.size() == 1 && rep.violations.front().kind == DrcViolationKind::EdgeClearance);
    }
    // (e) Two overlapping tracks injected into the real routed board on B.Cu.
    {
        std::vector<RoutePath> paths = amp.routing.routed_paths;
        const Point m{amp.placed.width_nm / 2, amp.placed.height_nm / 2};
        paths.push_back(track("IN", 1, {m.x - 3'000'000, m.y}, {m.x + 3'000'000, m.y}));
        paths.push_back(track("OUT", 1, {m.x, m.y - 3'000'000}, {m.x, m.y + 3'000'000}));
        const DrcReport rep = DrcChecker::verify(amp.placed, amp.rules, paths, {}, 2);
        print_report("injected into the amplifier", rep);
        const bool found = std::ranges::any_of(rep.violations, [&](const auto& v) {
            return v.kind == DrcViolationKind::Short && v.layer == "B.Cu" && v.location == m &&
                   ((v.net_a == "IN" && v.net_b == "OUT") || (v.net_a == "OUT" && v.net_b == "IN"));
        });
        CHECK(found);
        CHECK(!rep.passed());
    }
}

// ---------------------------------------------------------------------------
// 3. Disconnected op-amp pin
// ---------------------------------------------------------------------------

void test_disconnected_pin(const Routed& amp) {
    std::printf("[3] disconnected op-amp pin\n");
    // U1 is the consolidated TL072: pad 3 = In+ of unit A = net IN.
    const auto* u1 = amp.placed.find("U1");
    CHECK(u1 != nullptr);
    if (u1 == nullptr) return;
    const Point p3 = pad_center(amp.placed, "U1", 3);
    const Coord land = (pcb::footprint::effective_pad_diameter(*u1->footprint().find_pad(3), amp.rules) + 1) / 2;
    const Coord reach = land + (amp.rules.track_width + 1) / 2;  // a segment touching the land

    // Drop every track segment (any layer) and via that touches U1 pad 3.
    std::vector<RoutePath> paths;
    std::size_t removed = 0;
    for (const RoutePath& p : amp.routing.routed_paths) {
        RoutePath q = p;
        q.tracks.clear();
        for (const auto& t : p.tracks)
            for (std::size_t k = 0; k + 1 < t.points.size(); ++k) {
                if (DrcChecker::segment_distance(t.points[k], t.points[k + 1], p3, p3) <= static_cast<double>(reach)) {
                    ++removed;
                    continue;
                }
                q.tracks.push_back({t.layer, {t.points[k], t.points[k + 1]}});
            }
        q.vias.clear();
        for (const Point v : p.vias)
            if (DrcChecker::segment_distance(v, v, p3, p3) > static_cast<double>(land + (amp.rules.via_diameter + 1) / 2))
                q.vias.push_back(v);
        paths.push_back(std::move(q));
    }
    std::printf("  removed %zu segment(s) at U1 pad 3\n", removed);
    CHECK(removed > 0);
    const DrcReport rep = DrcChecker::verify(amp.placed, amp.rules, paths, {}, 2);
    print_report("broken U1.3", rep);
    CHECK(rep.violations.empty());  // removing copper cannot create a clearance problem
    CHECK(has_unconnected(rep, "U1", "3", "IN"));
    for (const auto& u : rep.unconnected_pins) CHECK(u.net == "IN");  // only that net is affected
    const bool message = std::ranges::any_of(rep.unconnected_pins, [](const auto& u) {
        return u.message.starts_with("Unconnected pin: U1 pin 3 on net IN");
    });
    CHECK(message);
}

// ---------------------------------------------------------------------------
// 4. Op-amp .asc symbols: orientations, named symbols, end to end
// ---------------------------------------------------------------------------

/// opamp2 pin offsets for every orientation, derived BY HAND (not with
/// transform_offset) from the R0 frame In+ (-32,80), In- (-32,48),
/// V+ (0,32), V- (0,96), OUT (32,64), y down:
///   Rn  rotates clockwise on screen: R90 (x,y)→(−y,x), R180 →(−x,−y), R270 →(y,−x);
///   Mn  mirrors x first, then rotates by n: M0 (−x,y), M90 (−y,−x), M180 (x,−y), M270 (y,x).
struct OrientCase {
    const char*                     name;
    std::array<std::array<int, 2>, 5> pins;  // In+, In-, V+, V-, OUT
};
constexpr std::array<OrientCase, 8> kOrient{{
    {"R0", {{{-32, 80}, {-32, 48}, {0, 32}, {0, 96}, {32, 64}}}},
    {"R90", {{{-80, -32}, {-48, -32}, {-32, 0}, {-96, 0}, {-64, 32}}}},
    {"R180", {{{32, -80}, {32, -48}, {0, -32}, {0, -96}, {-32, -64}}}},
    {"R270", {{{80, 32}, {48, 32}, {32, 0}, {96, 0}, {64, -32}}}},
    {"M0", {{{32, 80}, {32, 48}, {0, 32}, {0, 96}, {-32, 64}}}},
    {"M90", {{{-80, 32}, {-48, 32}, {-32, 0}, {-96, 0}, {-64, -32}}}},
    {"M180", {{{-32, -80}, {-32, -48}, {0, -32}, {0, -96}, {32, -64}}}},
    {"M270", {{{80, -32}, {48, -32}, {32, 0}, {96, 0}, {64, 32}}}},
}};
constexpr std::array<const char*, 5> kPinNames{"In+", "In-", "V+", "V-", "OUT"};
constexpr std::array<const char*, 5> kPinNets{"NP", "NM", "VP", "VM", "NO"};
constexpr std::array<std::uint32_t, 5> kDip8Pad{3, 2, 7, 4, 6};

/// One op-amp at (400, 400) in orientation `o`. Every pin is reached only by
/// a WIRE that starts exactly on the expected pin position and ends at a
/// private flag far away (x 1200, one row per pin), so a pin connects to its
/// flag's net only if the parser puts it on that exact endpoint.
std::string single_opamp_asc(const char* symbol, const OrientCase& o) {
    std::string s = "Version 4\nSHEET 1 2000 2000\n";
    for (std::size_t i = 0; i < 5; ++i) {
        const int x = 400 + o.pins[i][0], y = 400 + o.pins[i][1];
        // Each wire runs from the pin to a private point far away, at a
        // distinct row, so wires never touch each other or another pin.
        const int fx = 1200, fy = 1000 + static_cast<int>(i) * 64;
        s += "WIRE " + std::to_string(x) + " " + std::to_string(y) + " " + std::to_string(fx) + " " +
             std::to_string(fy) + "\n";
        s += "FLAG " + std::to_string(fx) + " " + std::to_string(fy) + " " + kPinNets[i] + "\n";
    }
    s += std::string{"SYMBOL "} + symbol + " 400 400 " + o.name + "\nSYMATTR InstName U1\nSYMATTR Value TL071\n";
    return s;
}

/// Hermetic parse: the installed LTspice library (Phase 6B discovery) would
/// otherwise supply the real LT1001.asy and hide the opamp2 fallback.
const pcb::spice::AscParseOptions kNoSystemLibs = [] {
    pcb::spice::AscParseOptions o;
    o.search_ltspice_libraries = false;
    return o;
}();

void test_opamp_orientations() {
    std::printf("[4a] opamp2 pin snapping in 8 orientations\n");
    for (const char* symbol : {"Opamps\\opamp2", "Opamps\\LT1001"}) {
        for (const OrientCase& o : kOrient) {
            const auto g = pcb::spice::parse_asc(single_opamp_asc(symbol, o), kNoSystemLibs);
            const auto* c = g.find_component("U1");
            CHECK(c != nullptr && c->pins.size() == 5);
            if (c == nullptr || c->pins.size() != 5) continue;
            int ok = 0;
            for (std::size_t i = 0; i < 5; ++i) {
                const auto& p = c->pins[i];
                const bool pos = p.name == kPinNames[i] && p.position.x == 400 + o.pins[i][0] &&
                                 p.position.y == 400 + o.pins[i][1];
                const bool net = p.net_name == kPinNets[i];
                if (!pos || !net)
                    std::printf("  %s %s pin %s at (%d,%d) net '%s'\n", symbol, o.name, p.name.c_str(), p.position.x,
                                p.position.y, p.net_name.c_str());
                ok += pos && net;
            }
            CHECK(ok == 5);

            // DIP-8 binding by role: In+ 3, In- 2, V+ 7, V- 4, OUT 6.
            const MappedDesign d = ComponentMapper{}.map(g);
            const auto* m = d.find("U1");
            CHECK(m != nullptr && m->footprint_id == "DIP-8");
            if (m == nullptr) continue;
            for (std::size_t i = 0; i < 5; ++i) {
                const auto it = m->pin_to_pad.find(kPinNames[i]);
                CHECK(it != m->pin_to_pad.end() && it->second == kDip8Pad[i]);
                const auto pn = m->pad_nets.find(kDip8Pad[i]);
                CHECK(pn != m->pad_nets.end() && g.net(pn->second).name == kPinNets[i]);
            }
        }
    }
    // The named symbol's geometry is an assumption: it must say so.
    const auto g = pcb::spice::parse_asc(single_opamp_asc("Opamps\\LT1001", kOrient[0]), kNoSystemLibs);
    const bool warned = std::ranges::any_of(g.warnings, [](const auto& w) {
        return w.message.find("assuming the opamp2 pin frame") != std::string::npos;
    });
    CHECK(warned);
}

void test_opamp_end_to_end() {
    std::printf("[4b] rotated / mirrored op-amps: parse -> DIP-8 -> place -> route -> DRC\n");
    const auto g = pcb::spice::parse_asc(kTwoOpamps);
    const MappedDesign d = ComponentMapper{}.map(g);
    const std::map<std::string, std::array<const char*, 5>> expect = {
        {"U1", {"IN", "FB1", "VCC", "VEE", "MID"}},  // In+, In-, V+, V-, OUT
        {"U2", {"0", "FB2", "VCC", "VEE", "OUT"}},
    };
    for (const auto& [ref, nets] : expect) {
        const auto* m = d.find(ref);
        CHECK(m != nullptr && m->footprint_id == "DIP-8" && m->is_resolved());
        if (m == nullptr) continue;
        for (std::size_t i = 0; i < 5; ++i) {
            const auto pn = m->pad_nets.find(kDip8Pad[i]);
            const bool ok = pn != m->pad_nets.end() && g.net(pn->second).name == nets[i];
            if (!ok) std::printf("  %s pad %u is not on net %s\n", ref.c_str(), kDip8Pad[i], nets[i]);
            CHECK(ok);
        }
        CHECK(m->pad_nets.size() == 5);  // pads 1, 5, 8 stay unconnected
    }

    const DesignRules rules = DesignRules::for_preset(RulePreset::LabDIY);
    const PlacedBoard placed = AutoPlacer::place(d, rules, PlacerConfig::for_rules(rules));
    const RoutingResult rr = BoardBridge::route(placed, rules, 2);
    std::printf("  routed %zu/%zu nets, %zu vias\n", rr.routed_paths.size(), rr.routable_nets, rr.via_count);
    CHECK(rr.success);

    // The pads the router sees carry the nets the schematic drew.
    const pcb::Board b = BoardBridge::to_board(placed, rules, 2);
    for (const auto& [ref, nets] : expect)
        for (std::size_t i = 0; i < 5; ++i) {
            const auto pad = b.find_pad(ref, std::to_string(kDip8Pad[i]));
            CHECK(pad.has_value() && b.pad(*pad).net.valid() && b.net(b.pad(*pad).net).name() == nets[i]);
        }

    const DrcReport rep = DrcChecker::verify(placed, rules, rr.routed_paths, {}, 2);
    print_report("two op-amps", rep);
    CHECK(rep.violations.empty());
    CHECK(rep.unconnected_pins.empty());
    CHECK(rep.passed());
    for (const auto& [ref, nets] : expect)
        for (std::size_t i = 0; i < 5; ++i)
            CHECK(!has_unconnected(rep, ref, std::to_string(kDip8Pad[i]), nets[i]));
}

}  // namespace

int main() {
    const Routed amp = place_and_route(kAmp, RulePreset::LabDIY);
    test_clean_board(amp);
    test_short_detection(amp);
    test_disconnected_pin(amp);
    test_opamp_orientations();
    test_opamp_end_to_end();
    if (failures != 0) {
        std::printf("%d check(s) FAILED\n", failures);
        return 1;
    }
    std::printf("all drc_checker tests passed\n");
    return 0;
}
