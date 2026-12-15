// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file placer_test.cpp
// @brief Phase 3 tests.
//        3A: grid snapping and rotations, perimeter anchoring, corner M3
//        keepouts, overlap-freedom on a realistic design, HPWL, board sizing /
//        manual override, too-small-board errors.
//        3B: simulated annealing HPWL reduction, post-annealing invariants,
//        deterministic reproducibility, seed sensitivity, AutoPlacer facade.
//        6C: decoupling capacitors (detection, balanced pairing, distance
//        after placement, routing + DRC of the result), connector spreading
//        over the four edges, degenerate designs.
//
// The realistic design is the dual op-amp amplifier used by
// component_mapper_test (TL072 split into U1A/U1B, four resistors, two
// capacitors, NPN emitter follower, clamp diode, two supply headers and a
// generated I/O header), run through the real Phase 1 parser and Phase 2B
// mapper, under both LabDIY and FabHouse rules.
#include "asc_builder.hpp"
#include "footprint/component_mapper.hpp"
#include "footprint/design_rules.hpp"
#include "footprint/footprint_db.hpp"
#include "placer/auto_placer.hpp"
#include "placer/board_sizer.hpp"
#include "placer/decoupling.hpp"
#include "placer/initial_placer.hpp"
#include "placer/placer_types.hpp"
#include "placer/sa_optimizer.hpp"
#include "router/board_bridge.hpp"
#include "router/drc_checker.hpp"
#include "spice/asc_parser.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>
#include <map>
#include <string>
#include <string_view>
#include <tuple>
#include <vector>

using pcb::Circle;
using pcb::Point2D;
using pcb::Rect;
using pcb::footprint::ComponentMapper;
using pcb::footprint::DesignRules;
using pcb::footprint::MappedComponent;
using pcb::footprint::MappedDesign;
using pcb::footprint::RulePreset;
using pcb::placer::AutoPlacer;
using pcb::placer::BoardEdge;
using pcb::placer::BoardSize;
using pcb::placer::BoardSizer;
using pcb::placer::InitialPlacer;
using pcb::placer::kMinBoardSideNm;
using pcb::placer::kPlacementPitch;
using pcb::placer::PlacedBoard;
using pcb::placer::PlacedComponent;
using pcb::placer::PlacerConfig;
using pcb::placer::PlacerError;
using pcb::placer::Rotation90;
using pcb::placer::SimulatedAnnealingPlacer;

static int failures = 0;
#define CHECK(cond)                                                                                \
    do {                                                                                           \
        if (!(cond)) { std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); ++failures; }   \
    } while (0)

namespace {

constexpr std::int64_t P = kPlacementPitch;

// Same schematic as component_mapper_test.cpp (see its comment).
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

MappedDesign amp_design() { return ComponentMapper{}.map(pcb::spice::parse_asc(kAmp)); }

/// Synthetic design of `n` copies of one library footprint (no nets).
MappedDesign synthetic(const char* footprint_id, int n, bool anchored = false) {
    MappedDesign d;
    const auto* fp = pcb::footprint::find_footprint(footprint_id);
    for (int i = 0; i < n; ++i) {
        MappedComponent m;
        m.ref = "X" + std::to_string(i + 1);
        m.footprint_id = footprint_id;
        m.footprint = *fp;
        m.is_perimeter_anchored = anchored;
        d.components.push_back(m);
    }
    return d;
}

struct Placed {
    DesignRules  rules;
    PlacerConfig config;
    PlacedBoard  board;
};

Placed place_amp(RulePreset preset, bool holes = true) {
    const DesignRules rules = DesignRules::for_preset(preset);
    PlacerConfig cfg = PlacerConfig::for_rules(rules);
    cfg.enable_mounting_holes = holes;
    const MappedDesign d = amp_design();
    const BoardSize size = BoardSizer{cfg}.compute(d, rules);
    return {rules, cfg, InitialPlacer{rules, cfg}.place(d, size)};
}

bool on_grid(std::int64_t v) { return v % P == 0; }

// ---------------------------------------------------------------------------
// 1. Grid snapping & rotation
// ---------------------------------------------------------------------------
void test_grid_and_rotation() {
    for (const RulePreset preset : {RulePreset::LabDIY, RulePreset::FabHouse}) {
        const Placed p = place_amp(preset);
        CHECK(p.board.components.size() == 12);
        CHECK(on_grid(p.board.width_nm) && on_grid(p.board.height_nm));
        std::size_t pads = 0;
        for (const PlacedComponent& c : p.board.components) {
            CHECK(on_grid(c.origin.x) && on_grid(c.origin.y));
            CHECK(c.rotation == Rotation90::Deg0 || c.rotation == Rotation90::Deg90);
            CHECK(pcb::footprint::is_auto_placement_rotation(pcb::placer::to_footprint_rotation(c.rotation)));
            const auto pos = c.absolute_pad_positions();
            CHECK(pos.size() == c.footprint().pads.size());
            CHECK(pos.front() == c.origin);  // pad 1 is the origin
            for (const auto& q : pos) {
                CHECK(on_grid(q.x) && on_grid(q.y));
                CHECK(c.bounding_box().contains(q));
                ++pads;
            }
        }
        CHECK(pads > 30);
    }

    // Rotation geometry: a 1x3 header at Deg90 runs along +x from pad 1.
    PlacedComponent h;
    h.component.ref = "J9";
    h.component.footprint = pcb::footprint::make_pin_header_1xN(3);
    h.origin = {10 * P, 10 * P};
    h.rotation = Rotation90::Deg0;
    CHECK((h.absolute_pad_positions() ==
           std::vector<Point2D<std::int64_t>>{{10 * P, 10 * P}, {10 * P, 9 * P}, {10 * P, 8 * P}}));
    h.rotation = Rotation90::Deg90;
    CHECK((h.absolute_pad_positions() ==
           std::vector<Point2D<std::int64_t>>{{10 * P, 10 * P}, {11 * P, 10 * P}, {12 * P, 10 * P}}));
    CHECK(h.bounding_box().width() > h.bounding_box().height());
}

// ---------------------------------------------------------------------------
// 2. Perimeter anchoring
// ---------------------------------------------------------------------------
void test_perimeter_anchoring() {
    for (const RulePreset preset : {RulePreset::LabDIY, RulePreset::FabHouse}) {
        const Placed p = place_amp(preset);
        const PlacedBoard& b = p.board;
        const std::int64_t e = p.config.edge_clearance_nm;
        CHECK(e == (preset == RulePreset::LabDIY ? 1'000'000 : 500'000));

        int anchored = 0;
        for (const PlacedComponent& c : b.components) {
            CHECK(c.component.is_perimeter_anchored == c.edge.has_value());
            if (!c.edge) continue;
            ++anchored;
            const auto bb = c.bounding_box();
            // Distance from the extent to its edge: at least the clearance, and
            // less than one grid step more (it cannot move closer on the grid).
            std::int64_t gap = 0;
            switch (*c.edge) {
                case BoardEdge::West:  gap = bb.min.x; break;
                case BoardEdge::East:  gap = b.width_nm - bb.max.x; break;
                case BoardEdge::South: gap = bb.min.y; break;
                case BoardEdge::North: gap = b.height_nm - bb.max.y; break;
            }
            CHECK(gap >= e && gap < e + P);

            // Pad row parallel to the edge.
            const auto pos = c.absolute_pad_positions();
            const bool horizontal = *c.edge == BoardEdge::North || *c.edge == BoardEdge::South;
            for (const auto& q : pos) CHECK(horizontal ? q.y == pos.front().y : q.x == pos.front().x);
        }
        // V1, V2 supply headers + generated I/O header J1.
        CHECK(anchored == 3);
        for (const char* ref : {"V1", "V2", "J1"}) {
            const PlacedComponent* c = b.find(ref);
            CHECK(c != nullptr && c->edge.has_value());
        }
        // Spread over different edges (least-populated edge first).
        CHECK(b.find("V1")->edge != b.find("V2")->edge);
        CHECK(b.find("V2")->edge != b.find("J1")->edge);
    }

    // Screw terminals follow the Deg0-on-N/S, Deg90-on-E/W rule (row along x).
    const DesignRules rules = DesignRules::for_preset(RulePreset::FabHouse);
    const PlacerConfig cfg = PlacerConfig::for_rules(rules);
    const MappedDesign d = synthetic("ScrewTerminal_1x02_P5.08mm", 4, true);
    const PlacedBoard b = InitialPlacer{rules, cfg}.place(d, BoardSize{20 * P, 20 * P});
    int edges[4] = {};
    for (const PlacedComponent& c : b.components) {
        CHECK(c.edge.has_value());
        ++edges[static_cast<int>(*c.edge)];
        const bool horizontal = *c.edge == BoardEdge::North || *c.edge == BoardEdge::South;
        CHECK(c.rotation == (horizontal ? Rotation90::Deg0 : Rotation90::Deg90));
    }
    CHECK(edges[0] == 1 && edges[1] == 1 && edges[2] == 1 && edges[3] == 1);
    CHECK(!b.has_overlaps());
}

// ---------------------------------------------------------------------------
// 3. Corner keepouts
// ---------------------------------------------------------------------------
void test_corner_keepouts() {
    for (const RulePreset preset : {RulePreset::LabDIY, RulePreset::FabHouse}) {
        const Placed p = place_amp(preset);
        const PlacedBoard& b = p.board;
        const std::int64_t W = b.width_nm, H = b.height_nm;
        const std::int64_t r = 3'000'000 + p.config.edge_clearance_nm;
        CHECK(b.keepouts.size() == 4);
        const std::vector<Point2D<std::int64_t>> centres{{r, r}, {W - r, r}, {r, H - r}, {W - r, H - r}};
        for (std::size_t i = 0; i < b.keepouts.size() && i < 4; ++i) {
            CHECK(b.keepouts[i].center == centres[i]);
            CHECK(b.keepouts[i].radius == 3'000'000);  // 6.00 mm diameter
        }
        for (const PlacedComponent& c : b.components) {
            const auto& pads = c.footprint().pads;
            const auto pos = c.absolute_pad_positions();
            for (const auto& k : b.keepouts) {
                CHECK(!pcb::placer::rect_enters_circle(c.bounding_box(), k));
                // Pad copper discs stay outside the keepout: distance ≥ R + r_pad.
                for (std::size_t i = 0; i < pos.size(); ++i) {
                    const std::int64_t rr = k.radius + (pads[i].diameter + 1) / 2;
                    CHECK(pcb::dist2(pos[i], k.center) >= rr * rr);
                }
            }
        }
    }
    // Disabled: no keepouts at all.
    CHECK(place_amp(RulePreset::FabHouse, false).board.keepouts.empty());

    // User keepouts are honoured and reported.
    const DesignRules rules = DesignRules::for_preset(RulePreset::FabHouse);
    PlacerConfig cfg = PlacerConfig::for_rules(rules);
    const Circle<std::int64_t> user{{10 * P, 10 * P}, 4 * P};
    cfg.user_keepouts.push_back(user);
    const PlacedBoard b = InitialPlacer{rules, cfg}.place(amp_design(), BoardSize{20 * P, 20 * P});
    CHECK(b.keepouts.size() == 5 && b.keepouts.back() == user);
    for (const PlacedComponent& c : b.components) CHECK(!pcb::placer::rect_enters_circle(c.bounding_box(), user));
    CHECK(!b.has_overlaps());
}

// ---------------------------------------------------------------------------
// 4. Overlaps, legality, HPWL, determinism
// ---------------------------------------------------------------------------
void test_overlaps() {
    for (const RulePreset preset : {RulePreset::LabDIY, RulePreset::FabHouse}) {
        const Placed p = place_amp(preset);
        const PlacedBoard& b = p.board;
        CHECK(!b.has_overlaps());
        CHECK(b.all_within(p.config.edge_clearance_nm));

        // Every pair keeps at least one routing channel between extents.
        const std::int64_t gap = pcb::placer::min_component_gap_nm(p.rules);
        for (std::size_t i = 0; i < b.components.size(); ++i)
            for (std::size_t j = i + 1; j < b.components.size(); ++j)
                CHECK(!pcb::placer::interiors_overlap(b.components[i].bounding_box().inflated(gap),
                                                      b.components[j].bounding_box()));

        // HPWL: positive, and every net with ≥ 2 pads contributes ≥ one pitch.
        const std::int64_t hpwl = b.calculate_hpwl_nm();
        CHECK(hpwl >= 8 * P);
        CHECK(hpwl < 10 * (b.width_nm + b.height_nm));

        // Determinism: a second run (and a different seed) gives the same layout.
        PlacerConfig cfg2 = p.config;
        cfg2.random_seed = 7;
        const PlacedBoard again =
            InitialPlacer{p.rules, cfg2}.place(amp_design(), BoardSize{b.width_nm, b.height_nm});
        CHECK(again.components.size() == b.components.size());
        for (std::size_t i = 0; i < b.components.size() && i < again.components.size(); ++i) {
            CHECK(again.components[i].component.ref == b.components[i].component.ref);
            CHECK(again.components[i].origin == b.components[i].origin);
            CHECK(again.components[i].rotation == b.components[i].rotation);
        }
        CHECK(again.calculate_hpwl_nm() == hpwl);
    }

    // The checkers themselves detect violations.
    Placed p = place_amp(RulePreset::FabHouse);
    PlacedBoard bad = p.board;
    bad.components[1].origin = bad.components[0].origin;
    bad.components[1].rotation = bad.components[0].rotation;
    CHECK(bad.has_overlaps());
    PlacedBoard in_hole = p.board;
    in_hole.keepouts.push_back({in_hole.components[0].origin, P});
    CHECK(in_hole.has_overlaps());
    PlacedBoard touching;  // shared courtyard border only: legal
    touching.width_nm = touching.height_nm = 40 * P;
    PlacedComponent a;
    a.component.ref = "A";
    a.component.footprint = *pcb::footprint::find_footprint("PinHeader_1x01_P2.54mm");
    a.origin = {10 * P, 10 * P};
    PlacedComponent c = a;
    c.component.ref = "C";
    c.origin = {11 * P, 10 * P};  // header body is exactly 2.54 mm wide
    touching.components = {a, c};
    CHECK(!touching.has_overlaps());
    CHECK(touching.find("c") != nullptr && touching.find("Z") == nullptr);
}

// ---------------------------------------------------------------------------
// 5. Board sizer & manual override
// ---------------------------------------------------------------------------
void test_board_sizer() {
    const DesignRules lab = DesignRules::for_preset(RulePreset::LabDIY);
    const DesignRules fab = DesignRules::for_preset(RulePreset::FabHouse);

    CHECK(kMinBoardSideNm == 30'480'000);
    CHECK(BoardSizer::snap_up_to_pitch(1) == P);
    CHECK(BoardSizer::snap_up_to_pitch(P) == P);
    CHECK(BoardSizer::snap_up_to_pitch(P + 1) == 2 * P);
    CHECK(BoardSizer::area_multiplier_tenths(RulePreset::LabDIY) == 30);
    CHECK(BoardSizer::area_multiplier_tenths(RulePreset::FabHouse) == 25);

    // Tiny design: clamped to the 30.48 mm minimum.
    const MappedDesign one = synthetic("Resistor_Axial_P7.62mm", 1);
    CHECK((BoardSizer{}.suggest(one, fab) == BoardSize{kMinBoardSideNm, kMinBoardSideNm}));

    // Large design: area-driven, snapped up, LabDIY ≥ FabHouse.
    const MappedDesign big = synthetic("DIP-14", 20);
    const BoardSize sl = BoardSizer{PlacerConfig::for_rules(lab)}.suggest(big, lab);
    const BoardSize sf = BoardSizer{PlacerConfig::for_rules(fab)}.suggest(big, fab);
    for (const auto& [s, rules, mult] : {std::tuple{sl, lab, 30}, std::tuple{sf, fab, 25}}) {
        CHECK(on_grid(s.width_nm) && s.width_nm == s.height_nm && s.width_nm > kMinBoardSideNm);
        const auto e = pcb::footprint::find_footprint("DIP-14")->extent();
        const std::int64_t g = pcb::placer::min_component_gap_nm(rules);
        const pcb::Wide need = pcb::Wide{e.width() + g} * (e.height() + g) * 20 * mult / 10;
        CHECK(pcb::Wide{s.width_nm} * s.height_nm >= need);                       // big enough
        CHECK(pcb::Wide{s.width_nm - P} * (s.height_nm - P) < need);              // tight (one step less fails)
    }
    CHECK(sl.width_nm >= sf.width_nm);

    // The suggested size is actually placeable, for both presets.
    CHECK((!InitialPlacer{lab, PlacerConfig::for_rules(lab)}.place(big, sl).has_overlaps()));
    CHECK((!InitialPlacer{fab, PlacerConfig::for_rules(fab)}.place(big, sf).has_overlaps()));

    // Perimeter-driven: many connectors need more edge than area suggests.
    const MappedDesign headers = synthetic("PinHeader_1x08_P2.54mm", 8, true);
    const BoardSize sh = BoardSizer{}.suggest(headers, fab);
    const auto he = pcb::footprint::find_footprint("PinHeader_1x08_P2.54mm")->extent();
    const std::int64_t row = he.height() + pcb::placer::min_component_gap_nm(fab);
    CHECK(4 * (sh.width_nm - 2 * (500'000 + 6'000'000)) >= 8 * row);
    CHECK((!InitialPlacer{fab, PlacerConfig{}}.place(headers, sh).has_overlaps()));

    // Manual override: clamped to the minimum and snapped up to 2.54 mm.
    BoardSizer s;
    s.set_custom_dimensions(10'000'000, 10'000'000);
    CHECK((s.compute(big, fab) == BoardSize{kMinBoardSideNm, kMinBoardSideNm}));
    s.set_custom_dimensions(50'100'000, 40'000'000);
    CHECK((*s.custom_dimensions() == BoardSize{20 * P, 16 * P}));  // 50.80 x 40.64 mm
    CHECK((s.compute(one, fab) == BoardSize{20 * P, 16 * P}));
    s.set_custom_dimensions(-5, 0);
    CHECK((s.compute(one, fab) == BoardSize{kMinBoardSideNm, kMinBoardSideNm}));
    s.clear_custom_dimensions();
    CHECK(!s.custom_dimensions().has_value());
    CHECK((s.compute(one, fab) == BoardSize{kMinBoardSideNm, kMinBoardSideNm}));
}

// ---------------------------------------------------------------------------
// 6. Errors
// ---------------------------------------------------------------------------
template <typename F>
bool throws_placer_error(F f, std::string_view needle) {
    try {
        f();
    } catch (const PlacerError& e) {
        const bool ok = std::string_view{e.what()}.find(needle) != std::string_view::npos;
        if (!ok) std::printf("  unexpected message: %s\n", e.what());
        return ok;
    }
    return false;
}

void test_errors() {
    const DesignRules fab = DesignRules::for_preset(RulePreset::FabHouse);
    const InitialPlacer placer{fab, PlacerConfig::for_rules(fab)};
    const MappedDesign big = synthetic("DIP-14", 20);

    CHECK(throws_placer_error([&] { (void)placer.place(big, BoardSize{12 * P, 12 * P}); }, "too small"));
    CHECK(throws_placer_error([&] { (void)placer.place(big, BoardSize{12 * P + 1, 12 * P}); }, "multiples"));
    CHECK(throws_placer_error([&] { (void)placer.place(big, BoardSize{0, 12 * P}); }, "multiples"));

    MappedDesign unresolved = synthetic("DIP-8", 2);
    unresolved.components[1].footprint.reset();
    CHECK(throws_placer_error([&] { (void)placer.place(unresolved, BoardSize{20 * P, 20 * P}); }, "X2"));
    CHECK(throws_placer_error([&] { (void)BoardSizer{}.suggest(unresolved, fab); }, "X2"));

    // A part longer than the space between the corner keepouts cannot be anchored.
    const MappedDesign terminals = synthetic("PinHeader_1x08_P2.54mm", 12, true);
    CHECK(throws_placer_error([&] { (void)placer.place(terminals, BoardSize{12 * P, 12 * P}); }, "anchor"));
}

// ===========================================================================
// Phase 3B
// ===========================================================================

/// Every hard invariant of a final layout. If `initial` is given, connectors
/// must also keep the edge, rotation and outline distance they had there.
bool check_legal(const PlacedBoard& b, const DesignRules& rules, const PlacerConfig& cfg,
                 const PlacedBoard* initial = nullptr) {
    const int before = failures;
    const std::int64_t e = cfg.edge_clearance_nm;
    const std::int64_t gap = pcb::placer::min_component_gap_nm(rules);
    CHECK(!b.has_overlaps());
    CHECK(b.all_within(e));
    if (cfg.enable_mounting_holes) CHECK(b.keepouts.size() >= 4);
    for (std::size_t i = 0; i < b.components.size(); ++i) {
        const PlacedComponent& c = b.components[i];
        const auto bb = c.bounding_box();
        CHECK(on_grid(c.origin.x) && on_grid(c.origin.y));
        CHECK(c.rotation == Rotation90::Deg0 || c.rotation == Rotation90::Deg90);
        const auto pos = c.absolute_pad_positions();
        for (const auto& q : pos) CHECK(on_grid(q.x) && on_grid(q.y));
        for (const auto& k : b.keepouts) CHECK(!pcb::placer::rect_enters_circle(bb, k));
        for (std::size_t j = i + 1; j < b.components.size(); ++j)
            CHECK(!pcb::placer::interiors_overlap(bb.inflated(gap), b.components[j].bounding_box()));
        CHECK(c.component.is_perimeter_anchored == c.edge.has_value());
        if (c.edge) {
            const bool horizontal = *c.edge == BoardEdge::North || *c.edge == BoardEdge::South;
            for (const auto& q : pos) CHECK(horizontal ? q.y == pos.front().y : q.x == pos.front().x);
            std::int64_t d = 0;
            switch (*c.edge) {
                case BoardEdge::West:  d = bb.min.x; break;
                case BoardEdge::East:  d = b.width_nm - bb.max.x; break;
                case BoardEdge::South: d = bb.min.y; break;
                case BoardEdge::North: d = b.height_nm - bb.max.y; break;
            }
            CHECK(d >= e && d < e + P);
            if (initial != nullptr) {
                const PlacedComponent& c0 = initial->components[i];
                CHECK(c0.edge == c.edge && c0.rotation == c.rotation);
                CHECK(horizontal ? c0.origin.y == c.origin.y : c0.origin.x == c.origin.x);
            }
        }
    }
    return failures == before;
}

bool same_layout(const PlacedBoard& a, const PlacedBoard& b) {
    if (a.width_nm != b.width_nm || a.height_nm != b.height_nm || a.components.size() != b.components.size())
        return false;
    for (std::size_t i = 0; i < a.components.size(); ++i)
        if (a.components[i].component.ref != b.components[i].component.ref ||
            a.components[i].origin != b.components[i].origin || a.components[i].rotation != b.components[i].rotation)
            return false;
    return true;
}

// ---------------------------------------------------------------------------
// 7. HPWL optimisation
// ---------------------------------------------------------------------------
void test_sa_hpwl_reduction() {
    for (const RulePreset preset : {RulePreset::LabDIY, RulePreset::FabHouse}) {
        const DesignRules rules = DesignRules::for_preset(preset);
        const PlacerConfig cfg = PlacerConfig::for_rules(rules);
        const MappedDesign d = amp_design();
        const BoardSize size = BoardSizer{cfg}.compute(d, rules);
        const PlacedBoard init = InitialPlacer{rules, cfg}.place(d, size);
        const PlacedBoard opt = AutoPlacer::place(d, rules, cfg);

        CHECK(opt.width_nm == init.width_nm && opt.height_nm == init.height_nm);
        const std::int64_t h0 = init.calculate_hpwl_nm(), h1 = opt.calculate_hpwl_nm();
        std::printf("  %s: HPWL %.2f mm -> %.2f mm (-%.1f %%)\n", preset == RulePreset::LabDIY ? "LabDIY" : "FabHouse",
                    static_cast<double>(h0) / 1e6, static_cast<double>(h1) / 1e6,
                    100.0 * static_cast<double>(h0 - h1) / static_cast<double>(h0));
        CHECK(h1 * 100 <= h0 * 85);  // >= 15 % shorter

        // Not a lucky seed: every one of several seeds clears the bar too.
        for (const std::uint32_t seed : {1u, 2u, 3u, 4u, 5u}) {
            PlacerConfig c2 = cfg;
            c2.random_seed = seed;
            const std::int64_t h = AutoPlacer::place(d, rules, c2).calculate_hpwl_nm();
            if (h * 100 > h0 * 85) std::printf("  seed %u: only -%.1f %%\n", seed,
                                               100.0 * static_cast<double>(h0 - h) / static_cast<double>(h0));
            CHECK(h * 100 <= h0 * 85);
        }

        // Direct use of the optimiser: statistics are consistent.
        SimulatedAnnealingPlacer sa{init, d, rules, cfg};
        const PlacedBoard viaSa = sa.optimize();
        const auto& st = sa.stats();
        CHECK(same_layout(viaSa, opt));
        CHECK(st.initial_hpwl_nm == h0);
        CHECK(st.best_hpwl_nm == h1);
        CHECK(st.initial_temperature > 0 && st.final_temperature < st.initial_temperature);
        CHECK(st.temperature_levels > 50);
        CHECK(st.accepted > 0 && st.uphill_accepted > 0 && st.infeasible > 0);
        CHECK(st.proposed >= st.accepted + st.infeasible);
    }
}

// ---------------------------------------------------------------------------
// 8. Strict invariants after annealing
// ---------------------------------------------------------------------------
void test_sa_invariants() {
    for (const RulePreset preset : {RulePreset::LabDIY, RulePreset::FabHouse}) {
        const DesignRules rules = DesignRules::for_preset(preset);
        const PlacerConfig cfg = PlacerConfig::for_rules(rules);
        const MappedDesign d = amp_design();
        const PlacedBoard init = InitialPlacer{rules, cfg}.place(d, BoardSizer{cfg}.compute(d, rules));
        const PlacedBoard opt = AutoPlacer::place(d, rules, cfg);
        CHECK(check_legal(opt, rules, cfg, &init));
        CHECK(opt.keepouts == init.keepouts);
        const std::int64_t r = 3'000'000 + cfg.edge_clearance_nm;
        CHECK(opt.keepouts.size() == 4 && opt.keepouts[3].center == (Point2D<std::int64_t>{opt.width_nm - r,
                                                                                         opt.height_nm - r}));
    }

    // Connector-heavy board: slides along edges stay legal.
    const DesignRules fab = DesignRules::for_preset(RulePreset::FabHouse);
    MappedDesign mixed = synthetic("ScrewTerminal_1x02_P5.08mm", 4, true);
    const MappedDesign dips = synthetic("DIP-8", 3);
    for (MappedComponent m : dips.components) {
        m.ref = "U" + m.ref;
        mixed.components.push_back(m);
    }
    PlacerConfig cfg = PlacerConfig::for_rules(fab);
    cfg.user_keepouts.push_back({{12 * P, 12 * P}, P});
    const PlacedBoard b = AutoPlacer::place(mixed, fab, cfg);
    CHECK(check_legal(b, fab, cfg));
    CHECK(b.keepouts.size() == 5);
}

// ---------------------------------------------------------------------------
// 9. Determinism and seed sensitivity
// ---------------------------------------------------------------------------
void test_sa_determinism() {
    const DesignRules rules = DesignRules::for_preset(RulePreset::FabHouse);
    PlacerConfig cfg = PlacerConfig::for_rules(rules);
    const MappedDesign d = amp_design();
    const PlacedBoard a = AutoPlacer::place(d, rules, cfg);
    const PlacedBoard b = AutoPlacer::place(d, rules, cfg);
    CHECK(same_layout(a, b));
    CHECK(a.calculate_hpwl_nm() == b.calculate_hpwl_nm());

    int distinct = 0;
    for (const std::uint32_t seed : {1u, 7u, 1234u}) {
        cfg.random_seed = seed;
        const PlacedBoard c = AutoPlacer::place(d, rules, cfg);
        CHECK(check_legal(c, rules, cfg));
        if (!same_layout(a, c)) ++distinct;
        CHECK(same_layout(c, AutoPlacer::place(d, rules, cfg)));  // each seed reproducible
    }
    CHECK(distinct == 3);
}

// ---------------------------------------------------------------------------
// 10. Facade options and optimiser errors
// ---------------------------------------------------------------------------
void test_auto_placer_options() {
    const DesignRules rules = DesignRules::for_preset(RulePreset::FabHouse);
    const MappedDesign d = amp_design();

    // Annealing off: exactly the initial layout.
    PlacerConfig off = PlacerConfig::for_rules(rules);
    off.enable_annealing = false;
    const PlacedBoard init = InitialPlacer{rules, off}.place(d, BoardSizer{off}.compute(d, rules));
    CHECK(same_layout(AutoPlacer::place(d, rules, off), init));

    // Custom size respected (and snapped up), annealing keeps it legal.
    PlacerConfig custom = PlacerConfig::for_rules(rules);
    custom.custom_width_nm = 60'000'000;
    custom.custom_height_nm = 45'000'000;
    const PlacedBoard big = AutoPlacer::place(d, rules, custom);
    CHECK(big.width_nm == 24 * P && big.height_nm == 18 * P);  // 60.96 x 45.72 mm
    CHECK(check_legal(big, rules, custom));

    // Custom size too small: thrown, never silently grown.
    const MappedDesign many = synthetic("DIP-14", 20);
    PlacerConfig tiny = PlacerConfig::for_rules(rules);
    tiny.custom_width_nm = tiny.custom_height_nm = 12 * P;
    CHECK(throws_placer_error([&] { (void)AutoPlacer::place(many, rules, tiny); }, "too small"));
    // Automatic size for the same design works.
    CHECK(check_legal(AutoPlacer::place(many, rules, PlacerConfig::for_rules(rules)), rules,
                      PlacerConfig::for_rules(rules)));

    // Optimiser preconditions.
    PlacerConfig bad = PlacerConfig::for_rules(rules);
    bad.cooling_rate = 1.0;
    CHECK(throws_placer_error([&] { SimulatedAnnealingPlacer{init, d, rules, bad}; }, "cooling_rate"));
    PlacedBoard overlapping = init;
    overlapping.components[1].origin = overlapping.components[0].origin;
    CHECK(throws_placer_error([&] { SimulatedAnnealingPlacer{overlapping, d, rules, off}; }, "legal"));
    MappedDesign other = d;
    other.components.pop_back();
    CHECK(throws_placer_error([&] { SimulatedAnnealingPlacer{init, other, rules, off}; }, "parts"));

    // Explicit schedule: fixed temperatures are honoured.
    PlacerConfig fixed = PlacerConfig::for_rules(rules);
    fixed.initial_temperature = 5'000'000;
    fixed.min_temperature = 50'000;
    fixed.cooling_rate = 0.9;
    SimulatedAnnealingPlacer sa{init, d, rules, fixed};
    const PlacedBoard r = sa.optimize();
    CHECK(sa.stats().initial_temperature == 5'000'000);
    CHECK(sa.stats().final_temperature < 50'000 && sa.stats().final_temperature >= 50'000 * 0.9);
    CHECK(check_legal(r, rules, fixed, &init));
    CHECK(r.calculate_hpwl_nm() <= init.calculate_hpwl_nm());
}

// ---------------------------------------------------------------------------
// 6C. Decoupling capacitors
// ---------------------------------------------------------------------------
/// Three dual op-amps and an LM393 on ±12 V. The capacitors are listed last
/// and named without any hint of the IC they belong to.
MappedDesign multi_ic_design() {
    test_asc::AscBuilder a;
    a.part("voltage", "V1", "12", {"VCC", "0"}).part("voltage", "V2", "12", {"0", "VEE"});
    std::string in = "IN";
    for (int k = 1; k <= 3; ++k) {
        const std::string n = std::to_string(k);
        a.part("Opamps\\opamp2", "U" + n, "TL072", {"0", "N" + n, "VCC", "VEE", "O" + n});
        a.part("res", "R" + n, "10k", {in, "N" + n}).part("res", "R1" + n, "47k", {"N" + n, "O" + n});
        a.part("cap", "CF" + n, "10p", {"N" + n, "O" + n});  // feedback: not decoupling
        in = "O" + n;
    }
    a.part("Opamps\\opamp2", "U4", "LM393", {in, "TH", "VCC", "0", "OUT"});
    a.part("res", "R21", "10k", {"VCC", "TH"}).part("res", "R22", "10k", {"TH", "0"}).part("res", "R23", "4k7", {"VCC", "OUT"});
    for (int k = 1; k <= 4; ++k) a.part("cap", "C" + std::to_string(k), "100n", {"VCC", "0"});
    for (int k = 5; k <= 7; ++k) a.part("cap", "C" + std::to_string(k), "100n", {"0", "VEE"});
    a.part("polcap", "C8", "47u", {"VCC", "0"}).part("cap", "C9", "1u", {"VCC", "VEE"});
    a.part("cap", "C10", "1u", {"IN", "0"});  // input filter: not decoupling
    return ComponentMapper{}.map(pcb::spice::parse_asc(a.str()));
}

void test_decoupling() {
    using pcb::placer::decoupling_distance_nm;
    using pcb::placer::find_decoupling_pairs;
    using pcb::placer::is_supply_net_name;
    using pcb::placer::is_supply_pin_name;
    for (const char* n : {"VCC", "vdd", "V+", "V-", "VEE", "AVDD", "DVDD", "VSS", "+5V", "-12V", "3V3", "5v", "+15", "VCC_5V"})
        CHECK(is_supply_net_name(n));
    for (const char* n : {"0", "GND", "AGND", "COM", "IN", "OUT", "V1", "VO", "VIN", "N001", "15", "", "+", "-", "VREF"})
        CHECK(!is_supply_net_name(n));
    CHECK(is_supply_pin_name("V+") && is_supply_pin_name("Vcc") && is_supply_pin_name("-VS"));
    CHECK(!is_supply_pin_name("IN+") && !is_supply_pin_name("OUT") && !is_supply_pin_name("5V"));

    const MappedDesign d = multi_ic_design();
    const auto pairs = find_decoupling_pairs(d);
    CHECK(pairs.size() == 9);  // C1..C9, not CF1..3 and C10
    std::map<std::string, int> per_ic, per_pin;
    for (const auto& p : pairs) {
        const std::string cap = d.components[p.cap].ref, ic = d.components[p.ic].ref;
        CHECK(cap.find("CF") == std::string::npos && cap != "C10");
        CHECK(d.components[p.cap].net_of_pad(p.cap_pad) == p.rail && d.components[p.ic].net_of_pad(p.ic_pad) == p.rail);
        ++per_ic[ic];
        if (cap >= "C1" && cap <= "C7") ++per_pin[ic + "." + std::to_string(p.ic_pad)];
    }
    // The seven 100 nF cover the seven supply pins (U4's V- is on ground).
    CHECK(per_ic.size() == 4 && per_pin.size() == 7);
    for (const auto& [pin, n] : per_pin) CHECK(n == 1);

    for (const RulePreset preset : {RulePreset::LabDIY, RulePreset::FabHouse}) {
        const DesignRules rules = DesignRules::for_preset(preset);
        const PlacerConfig cfg = PlacerConfig::for_rules(rules);
        const auto worst_mm = [&](const PlacedBoard& b) {
            std::int64_t w = 0;
            for (const auto& p : pairs) w = std::max(w, decoupling_distance_nm(b, p));
            return static_cast<double>(w) / 1e6;
        };
        const PlacedBoard init = InitialPlacer{rules, cfg}.place(d, BoardSizer{cfg}.compute(d, rules));
        CHECK(find_decoupling_pairs(init) == pairs && !init.has_overlaps());
        SimulatedAnnealingPlacer sa{init, d, rules, cfg};
        const PlacedBoard b = sa.optimize();
        CHECK(!b.has_overlaps() && sa.stats().decoupling_pairs == 9);
        CHECK(sa.stats().best_cost_nm <= sa.stats().initial_cost_nm);
        CHECK(sa.stats().best_hpwl_nm == b.calculate_hpwl_nm());
        CHECK(worst_mm(b) <= 12.7);

        // Without the term the same annealer scatters them: the test above
        // must not pass by accident.
        PlacerConfig off = cfg;
        off.decoupling_weight = 0;
        SimulatedAnnealingPlacer plain{init, d, rules, off};
        const double without = worst_mm(plain.optimize());
        CHECK(plain.stats().decoupling_pairs == 0 && without > worst_mm(b));
        std::printf("  decoupling, %s: farthest of 9 at %.2f mm initially, %.2f mm annealed (%.2f mm without the term)\n",
                    preset == RulePreset::LabDIY ? "LabDIY" : "FabHouse", worst_mm(init), worst_mm(b), without);

        const auto routed = pcb::router::BoardBridge::route(b, rules, 2);
        const auto drc = pcb::router::DrcChecker::verify(b, rules, routed.routed_paths, {}, 2);
        CHECK(drc.passed());
    }
}

// ---------------------------------------------------------------------------
// 6C. Connectors on all four edges; degenerate designs
// ---------------------------------------------------------------------------
void test_perimeter_balance() {
    std::array<std::int64_t, 4> load{};
    const auto edges = pcb::placer::balance_edges({40, 10, 10, 10, 10, 20, 20}, &load);
    CHECK(edges.size() == 7 && std::ranges::max(load) == 40 && std::ranges::min(load) >= 20);
    CHECK(pcb::placer::balance_edges({}).empty());

    for (const RulePreset preset : {RulePreset::LabDIY, RulePreset::FabHouse}) {
        const DesignRules rules = DesignRules::for_preset(preset);
        const PlacerConfig cfg = PlacerConfig::for_rules(rules);
        for (const int n : {1, 2, 3, 5, 9, 13}) {
            const MappedDesign d = synthetic("PinHeader_1x08_P2.54mm", n, true);
            const BoardSize size = BoardSizer{cfg}.compute(d, rules);
            // Placeable at the computed size itself, without growing.
            const PlacedBoard b = InitialPlacer{rules, cfg}.place(d, size);
            int per_edge[4] = {};
            for (const PlacedComponent& c : b.components) ++per_edge[static_cast<int>(*c.edge)];
            const auto [lo, hi] = std::ranges::minmax(per_edge);
            CHECK(hi - lo <= 1 && !b.has_overlaps());
        }
    }
}

void test_degenerate_designs() {
    const DesignRules rules = DesignRules::for_preset(RulePreset::FabHouse);
    const PlacerConfig cfg = PlacerConfig::for_rules(rules);
    for (const MappedDesign& d : {synthetic("DIP-8", 1), synthetic("PinHeader_1x02_P2.54mm", 3, true), MappedDesign{}}) {
        const PlacedBoard b = AutoPlacer::place(d, rules, cfg);
        CHECK(b.components.size() == d.components.size() && !b.has_overlaps());
        CHECK(b.width_nm >= kMinBoardSideNm && b.height_nm >= kMinBoardSideNm);
        CHECK(pcb::placer::find_decoupling_pairs(b).empty());
        const auto routed = pcb::router::BoardBridge::route(b, rules, 2);
        // Not passed(): the synthetic ICs have no nets, which is reported.
        const auto drc = pcb::router::DrcChecker::verify(b, rules, routed.routed_paths, {}, 2);
        CHECK(drc.violations.empty() && drc.unconnected_pins.empty());
    }
    const MappedDesign dense = synthetic("DIP-8", 80);
    CHECK(!InitialPlacer(rules, cfg).place(dense, BoardSizer{cfg}.compute(dense, rules)).has_overlaps());
}

}  // namespace

int main() {
    test_grid_and_rotation();
    test_perimeter_anchoring();
    test_corner_keepouts();
    test_overlaps();
    test_board_sizer();
    test_errors();
    test_sa_hpwl_reduction();
    test_sa_invariants();
    test_sa_determinism();
    test_auto_placer_options();
    test_decoupling();
    test_perimeter_balance();
    test_degenerate_designs();
    if (failures != 0) {
        std::printf("%d check(s) failed\n", failures);
        return 1;
    }
    std::printf("placer_test: all checks passed\n");
    return 0;
}
