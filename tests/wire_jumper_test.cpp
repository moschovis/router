// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file wire_jumper_test.cpp
// @brief Phase 4B.1 tests: M3 mounting-hole drills in BoardBridge, a forced
//        single-layer crossing that needs exactly one jumper, and straightness
//        / span / grid validation of every extracted jumper (synthetic cross
//        and the deadlocked LabDIY reference amplifier).
#include "footprint/component_mapper.hpp"
#include "footprint/design_rules.hpp"
#include "footprint/footprint_db.hpp"
#include "placer/auto_placer.hpp"
#include "router/board_bridge.hpp"
#include "router/wire_jumper.hpp"
#include "spice/asc_parser.hpp"

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <string>
#include <string_view>
#include <vector>

using pcb::LayerId;
using pcb::Point;
using pcb::footprint::DesignRules;
using pcb::footprint::MappedComponent;
using pcb::footprint::RulePreset;
using pcb::placer::PlacedBoard;
using pcb::placer::PlacedComponent;
using pcb::placer::PlacerConfig;
using pcb::router::BoardBridge;
using pcb::router::JumperConfig;
using pcb::router::JumperRoutingResult;
using pcb::router::WireJumper;
using pcb::router::WireJumperSynthesizer;

static int failures = 0;
#define CHECK(cond)                                                                                \
    do {                                                                                           \
        if (!(cond)) { std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); ++failures; }   \
    } while (0)

namespace {

constexpr std::int64_t P = pcb::placer::kPlacementPitch;

// Dual op-amp amplifier (same schematic as the other pipeline tests).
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

/// Single-pin header on net `net` with pad 1 at (x, y).
PlacedComponent pin(const char* ref, std::uint32_t net, std::int64_t x, std::int64_t y) {
    PlacedComponent c;
    c.component.ref = ref;
    c.component.footprint_id = "PinHeader_1x01_P2.54mm";
    c.component.footprint = *pcb::footprint::find_footprint("PinHeader_1x01_P2.54mm");
    c.component.pad_nets[1] = pcb::spice::NetId{net};
    c.origin = {x, y};
    return c;
}

/// Minimal forced cross on a 30.48 mm board without mounting holes: net A
/// joins West to East, net B joins South to North, all through the centre.
/// Each pin sits 2.54 mm from its edge; under LabDIY rules no track fits
/// between a pin and the edge (needs 1.7 mm from the pad centre AND 1.4 mm
/// from the edge), so the two nets must cross — impossible on one layer.
PlacedBoard forced_cross() {
    PlacedBoard b;
    b.width_nm = b.height_nm = 12 * P;
    b.net_names = {"A", "B"};
    b.components = {pin("JW", 0, 1 * P, 6 * P), pin("JE", 0, 11 * P, 6 * P),
                    pin("JS", 1, 6 * P, 1 * P), pin("JN", 1, 6 * P, 11 * P)};
    return b;
}

/// True if p lies on the closed segment [a, b] (exact integers).
bool on_segment(Point p, Point a, Point b) {
    const pcb::Wide cross = (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
    return cross == 0 && p.x >= std::min(a.x, b.x) && p.x <= std::max(a.x, b.x) && p.y >= std::min(a.y, b.y) &&
           p.y <= std::max(a.y, b.y);
}

/// Independent checks of one jumper against the configuration.
void check_jumper(const WireJumper& j, const JumperConfig& cfg, const DesignRules& rules) {
    const std::int64_t dx = j.pad2.x - j.pad1.x, dy = j.pad2.y - j.pad1.y;
    CHECK(dx == 0 || dy == 0);                 // axis-aligned, hence zero turns
    CHECK(j.is_horizontal == (dy == 0));
    CHECK(j.length_nm == std::max(std::llabs(dx), std::llabs(dy)));
    CHECK(j.length_nm >= cfg.min_span_nm && j.length_nm <= cfg.max_span_nm);
    if (cfg.snap_to_grid)
        for (const Point q : {j.pad1, j.pad2}) CHECK(q.x % P == 0 && q.y % P == 0);
    CHECK(j.drill_diameter_nm == 800'000);
    CHECK(j.pad_diameter_nm == rules.min_pad_diameter);
    CHECK(j.ref.starts_with("JMP") && !j.net_name.empty() && j.net_id >= 0);
}

/// The jumper-plane tracks of the raw paths are exactly the jumpers, each a
/// single straight segment; vias are exactly the jumper holes.
void check_raw_paths(const JumperRoutingResult& r) {
    std::size_t spans = 0, holes = 0;
    for (const auto& p : r.raw_paths) {
        holes += p.vias.size();
        for (const auto& t : p.tracks) {
            const auto z = t.layer.index();
            if (z != pcb::router::kJumperPlaneH && z != pcb::router::kJumperPlaneV) continue;
            ++spans;
            CHECK(t.points.size() == 2);  // zero turns
            const auto& a = t.points.front();
            const auto& b = t.points.back();
            CHECK(z == pcb::router::kJumperPlaneH ? a.y == b.y : a.x == b.x);
        }
    }
    CHECK(spans == r.jumpers.size() + r.rejected_jumpers.size());
    CHECK(holes <= 2 * spans);  // jumpers of one net may share a hole
    // Holes are exactly the jumper ends, per net (no stray vias, no floating ends).
    for (const auto& p : r.raw_paths) {
        std::vector<Point> ends;
        for (const auto* list : {&r.jumpers, &r.rejected_jumpers})
            for (const WireJumper& j : *list)
                if (j.net_name == p.net_name) { ends.push_back(j.pad1); ends.push_back(j.pad2); }
        std::ranges::sort(ends);
        ends.erase(std::unique(ends.begin(), ends.end()), ends.end());
        CHECK(ends == p.vias);
    }
}

// ---------------------------------------------------------------------------
// 1. Mounting-hole drills
// ---------------------------------------------------------------------------
void test_mounting_hole_drills() {
    for (const RulePreset preset : {RulePreset::LabDIY, RulePreset::FabHouse}) {
        const DesignRules rules = DesignRules::for_preset(preset);
        PlacerConfig cfg = PlacerConfig::for_rules(rules);
        cfg.user_keepouts.push_back({{20 * P, 20 * P}, 2 * P});
        cfg.custom_width_nm = cfg.custom_height_nm = 50'000'000;
        const auto design = pcb::footprint::ComponentMapper{}.map(pcb::spice::parse_asc(kAmp));
        const PlacedBoard placed = pcb::placer::AutoPlacer::place(design, rules, cfg);
        CHECK(placed.mounting_hole_count == 4 && placed.keepouts.size() == 5);

        const pcb::Board b = BoardBridge::to_board(placed, rules);
        for (std::size_t k = 0; k < placed.keepouts.size(); ++k) {
            const auto id = b.find_pad("KEEPOUT" + std::to_string(k + 1), "1");
            CHECK(id.has_value());
            if (!id) continue;
            const pcb::Pad& p = b.pad(*id);
            CHECK(!p.plated && !p.net.valid());
            CHECK(p.drill == (k < 4 ? 3'200'000 : 0));  // corners: real M3 drill; user zone: none
            CHECK(p.position == placed.keepouts[k].center);
        }
        // Component pads stay plated, with their own drills.
        for (const pcb::Pad& p : b.pads())
            if (!p.pin.component.starts_with("KEEPOUT")) CHECK(p.plated && p.drill > 0);
    }
    // No mounting holes -> no drilled keepouts.
    const DesignRules fab = DesignRules::for_preset(RulePreset::FabHouse);
    PlacerConfig off = PlacerConfig::for_rules(fab);
    off.enable_mounting_holes = false;
    const auto design = pcb::footprint::ComponentMapper{}.map(pcb::spice::parse_asc(kAmp));
    const PlacedBoard placed = pcb::placer::AutoPlacer::place(design, fab, off);
    CHECK(placed.mounting_hole_count == 0 && placed.keepouts.empty());
}

// ---------------------------------------------------------------------------
// 2. Forced cross -> exactly one jumper
// ---------------------------------------------------------------------------
void test_forced_cross() {
    const DesignRules lab = DesignRules::for_preset(RulePreset::LabDIY);
    const PlacedBoard cross = forced_cross();

    const auto planar = BoardBridge::route(cross, lab, 1);
    CHECK(!planar.success && planar.unrouted_net_count >= 1);

    const JumperConfig cfg;
    const JumperRoutingResult r = WireJumperSynthesizer::plan_jumpers(cross, lab, cfg);
    std::printf("  forced cross: %s, %zu jumper(s)", r.success ? "complete" : "INCOMPLETE", r.jumpers.size());
    for (const auto& j : r.jumpers)
        std::printf(" [%s %s (%.2f,%.2f)-(%.2f,%.2f) %.2f mm %s]", j.ref.c_str(), j.net_name.c_str(),
                    static_cast<double>(j.pad1.x) / 1e6, static_cast<double>(j.pad1.y) / 1e6,
                    static_cast<double>(j.pad2.x) / 1e6, static_cast<double>(j.pad2.y) / 1e6,
                    static_cast<double>(j.length_nm) / 1e6, j.is_horizontal ? "H" : "V");
    for (const auto& why : r.rejection_reasons) std::printf(" rejected: %s", why.c_str());
    std::printf("\n");

    CHECK(!r.planar_success && r.used_jumper_pass);
    CHECK(r.success && r.unrouted_net_count == 0 && r.unrouted_net_names.empty());
    CHECK(r.jumpers.size() == 1 && r.rejected_jumpers.empty());
    if (r.jumpers.size() == 1) {
        const WireJumper& j = r.jumpers.front();
        CHECK(j.ref == "JMP1");
        check_jumper(j, cfg, lab);
        // It hops over the other net's straight track through the centre: a
        // horizontal jumper (net A) spans x = 15.24 mm, a vertical one (net B)
        // spans y = 15.24 mm.
        const std::int64_t mid = 6 * P;
        if (j.is_horizontal) CHECK(j.net_name == "A" && std::min(j.pad1.x, j.pad2.x) < mid && std::max(j.pad1.x, j.pad2.x) > mid);
        else CHECK(j.net_name == "B" && std::min(j.pad1.y, j.pad2.y) < mid && std::max(j.pad1.y, j.pad2.y) > mid);
        CHECK(r.total_jumper_length_nm == j.length_nm);
    }
    check_raw_paths(r);
    CHECK(r.routing.board.layer_count() == 3);
    CHECK(r.routing.board.layer(LayerId{1}).name == "B.Cu");
    CHECK(r.total_wirelength_nm > 0);

    // Deterministic.
    const JumperRoutingResult again = WireJumperSynthesizer::plan_jumpers(cross, lab, cfg);
    CHECK(again.jumpers.size() == r.jumpers.size());
    for (std::size_t i = 0; i < std::min(again.jumpers.size(), r.jumpers.size()); ++i)
        CHECK(again.jumpers[i].pad1 == r.jumpers[i].pad1 && again.jumpers[i].pad2 == r.jumpers[i].pad2);

    // FabHouse's thin tracks squeeze between the pins and the edge: the same
    // cross is planar there, so no jumper is planned.
    const DesignRules fab = DesignRules::for_preset(RulePreset::FabHouse);
    const JumperRoutingResult fr = WireJumperSynthesizer::plan_jumpers(cross, fab, cfg);
    CHECK(fr.planar_success == BoardBridge::route(cross, fab, 1).success);
    if (fr.planar_success) CHECK(fr.success && fr.jumpers.empty() && !fr.used_jumper_pass);

    // A minimum span longer than the board makes every jumper invalid: the
    // candidate is reported as rejected and its net as unrouted.
    JumperConfig strict = cfg;
    strict.min_span_nm = strict.max_span_nm = 40 * P;
    const JumperRoutingResult sr = WireJumperSynthesizer::plan_jumpers(cross, lab, strict);
    CHECK(!sr.success && sr.jumpers.empty() && !sr.rejected_jumpers.empty());
    CHECK(sr.rejection_reasons.size() == sr.rejected_jumpers.size());
    for (const auto& j : sr.rejected_jumpers)
        CHECK(std::ranges::binary_search(sr.unrouted_net_names, j.net_name));

    // Bad configuration.
    bool threw = false;
    JumperConfig bad = cfg;
    bad.max_span_nm = bad.min_span_nm - 1;
    try { (void)WireJumperSynthesizer::plan_jumpers(cross, lab, bad); } catch (const std::invalid_argument&) { threw = true; }
    CHECK(threw);
}

// ---------------------------------------------------------------------------
// 3. Straightness and span bounds on a real design
// ---------------------------------------------------------------------------
void test_amplifier_jumpers() {
    const DesignRules lab = DesignRules::for_preset(RulePreset::LabDIY);
    const auto design = pcb::footprint::ComponentMapper{}.map(pcb::spice::parse_asc(kAmp));
    const PlacedBoard placed = pcb::placer::AutoPlacer::place(design, lab, PlacerConfig::for_rules(lab));
    const JumperConfig cfg;
    const JumperRoutingResult r = WireJumperSynthesizer::plan_jumpers(placed, lab, cfg);
    std::printf("  LabDIY amplifier: planar %s; with jumpers %s, %zu jumper(s), %zu rejected, %.2f mm copper, "
                "%.2f mm wire, %d unrouted\n",
                r.planar_success ? "ok" : "deadlocked", r.success ? "complete" : "INCOMPLETE", r.jumpers.size(),
                r.rejected_jumpers.size(), static_cast<double>(r.total_wirelength_nm) / 1e6,
                static_cast<double>(r.total_jumper_length_nm) / 1e6, r.unrouted_net_count);
    for (const auto& why : r.rejection_reasons) std::printf("    rejected: %s\n", why.c_str());
    for (const auto& n : r.unrouted_net_names) std::printf("    unrouted: %s\n", n.c_str());

    CHECK(!r.planar_success && r.used_jumper_pass);  // deadlocked on 1 layer (Phase 4A)
    for (const WireJumper& j : r.jumpers) check_jumper(j, cfg, lab);
    check_raw_paths(r);
    std::int64_t sum = 0;
    for (std::size_t i = 0; i < r.jumpers.size(); ++i) {
        CHECK(r.jumpers[i].ref == "JMP" + std::to_string(i + 1));
        sum += r.jumpers[i].length_nm;
    }
    CHECK(sum == r.total_jumper_length_nm);
    CHECK(r.success && r.unrouted_net_count == 0 && r.rejected_jumpers.empty());
    CHECK(!r.jumpers.empty() && r.jumpers.size() <= 8);
    CHECK(r.routing.iterations <= 10 && r.routing.conflict_cells == 0);
    // B.Cu copper reaches every jumper hole: each hole lies ON a B.Cu track
    // of its net — at an end, a corner, or mid-segment where the jumper
    // branches off a straight track (collinear merging hides that vertex).
    for (const WireJumper& j : r.jumpers)
        for (const Point h : {j.pad1, j.pad2}) {
            bool touched = false;
            for (const auto& p : r.raw_paths)
                if (p.net_name == j.net_name)
                    for (const auto& t : p.tracks)
                        if (t.layer.index() == pcb::router::kJumperCopper)
                            for (std::size_t i = 1; i < t.points.size(); ++i) touched |= on_segment(h, t.points[i - 1], t.points[i]);
            // A hole may also join two jumpers directly (no copper needed there).
            bool shared = false;
            for (const WireJumper& k : r.jumpers)
                if (&k != &j && k.net_name == j.net_name && (k.pad1 == h || k.pad2 == h)) shared = true;
            CHECK(touched || shared);
        }
}

}  // namespace

int main() {
    test_mounting_hole_drills();
    test_forced_cross();
    test_amplifier_jumpers();
    if (failures != 0) {
        std::printf("%d check(s) failed\n", failures);
        return 1;
    }
    std::printf("wire_jumper_test: all checks passed\n");
    return 0;
}
