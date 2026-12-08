// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file wire_jumper_test.cpp
// @brief Phase 4B tests.
//        4B.1: M3 mounting-hole drills in BoardBridge, a forced single-layer
//        crossing that needs exactly one jumper, straightness / span / grid
//        validation of every extracted jumper.
//        4B.2: physical synthesis — jumper pads, copper flattened onto B.Cu,
//        an independent full-board DRC of the single-sided result, and clean
//        rejection of jumper lands that violate clearance.
#include "footprint/component_mapper.hpp"
#include "footprint/design_rules.hpp"
#include "footprint/footprint_db.hpp"
#include "placer/auto_placer.hpp"
#include "router/board_bridge.hpp"
#include "router/wire_jumper.hpp"
#include "spice/asc_parser.hpp"

#include <algorithm>
#include <cmath>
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
/// The LabDIY amplifier through route_with_jumpers(), computed once (the
/// planning fields are those of plan_jumpers(); the physical step only adds).
const JumperRoutingResult& amp_lab() {
    static const JumperRoutingResult r = [] {
        const DesignRules lab = DesignRules::for_preset(RulePreset::LabDIY);
        const auto design = pcb::footprint::ComponentMapper{}.map(pcb::spice::parse_asc(kAmp));
        const PlacedBoard placed = pcb::placer::AutoPlacer::place(design, lab, PlacerConfig::for_rules(lab));
        return WireJumperSynthesizer::route_with_jumpers(placed, lab);
    }();
    return r;
}

void test_amplifier_jumpers() {
    const DesignRules lab = DesignRules::for_preset(RulePreset::LabDIY);
    const JumperConfig cfg;
    const JumperRoutingResult& r = amp_lab();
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

// ===========================================================================
// Phase 4B.2: physical synthesis
// ===========================================================================

double point_seg(Point p, Point a, Point b) {
    const double ax = static_cast<double>(a.x), ay = static_cast<double>(a.y);
    const double dx = static_cast<double>(b.x) - ax, dy = static_cast<double>(b.y) - ay;
    const double px = static_cast<double>(p.x) - ax, py = static_cast<double>(p.y) - ay;
    const double l2 = dx * dx + dy * dy;
    const double t = l2 == 0 ? 0 : std::clamp((px * dx + py * dy) / l2, 0.0, 1.0);
    return std::hypot(px - t * dx, py - t * dy);
}

int orient(Point a, Point b, Point c) {
    const pcb::Wide v = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
    return (v > 0) - (v < 0);
}

double seg_seg(Point a, Point b, Point c, Point d) {
    if (orient(a, b, c) * orient(a, b, d) < 0 && orient(c, d, a) * orient(c, d, b) < 0) return 0;
    return std::min({point_seg(a, c, d), point_seg(b, c, d), point_seg(c, a, b), point_seg(d, a, b)});
}

double radius_of(const pcb::Pad& p) { return static_cast<double>(std::get<pcb::Disk>(p.shape).radius); }

/// Minimum margins (actual − required, nm) of the physical single-sided board.
struct Margins {
    double track_track = 1e18, track_pad = 1e18, pad_pad = 1e18, keepout = 1e18, edge = 1e18;
    int    violations = 0;
    void take(double& slot, double margin) {
        slot = std::min(slot, margin);
        if (margin < 0) ++violations;
    }
};

/// Exact DRC of `r.physical_board` + `r.bottom_layer_paths`, independent of
/// the router: copper of different nets, keepouts, board edge.
Margins physical_drc(const JumperRoutingResult& r) {
    const pcb::Board& b = r.physical_board;
    const auto& ru = b.rules();
    const double w2 = static_cast<double>(ru.track_width) / 2, c = static_cast<double>(ru.clearance);
    struct S { pcb::NetId net; Point a, q; };
    std::vector<S> segs;
    for (const auto& p : r.bottom_layer_paths)
        for (const auto& t : p.tracks)
            for (std::size_t i = 1; i < t.points.size(); ++i) segs.push_back({p.net, t.points[i - 1], t.points[i]});
    const auto keep = [](const pcb::Pad& p) { return p.pin.component.starts_with("KEEPOUT"); };
    const pcb::Box& o = b.outline();
    const auto edge = [&](Point p) {
        return static_cast<double>(std::min({p.x - o.min.x, o.max.x - p.x, p.y - o.min.y, o.max.y - p.y}));
    };

    Margins m;
    for (std::size_t i = 0; i < segs.size(); ++i) {
        m.take(m.edge, std::min(edge(segs[i].a), edge(segs[i].q)) - w2 - static_cast<double>(ru.edge_clearance));
        for (std::size_t j = i + 1; j < segs.size(); ++j)
            if (segs[j].net != segs[i].net)
                m.take(m.track_track, seg_seg(segs[i].a, segs[i].q, segs[j].a, segs[j].q) - 2 * w2 - c);
        for (const pcb::Pad& p : b.pads()) {
            if (p.net.valid() && p.net == segs[i].net) continue;
            m.take(keep(p) ? m.keepout : m.track_pad, point_seg(p.position, segs[i].a, segs[i].q) - radius_of(p) - w2 - c);
        }
    }
    const auto pads = b.pads();
    for (std::size_t i = 0; i < pads.size(); ++i)
        for (std::size_t j = i + 1; j < pads.size(); ++j) {
            const pcb::Pad &p = pads[i], &q = pads[j];
            if (keep(p) && keep(q)) continue;
            if (p.net.valid() && p.net == q.net) continue;
            const double d = std::sqrt(static_cast<double>(pcb::dist2(p.position, q.position))) - radius_of(p) - radius_of(q);
            if (keep(p) || keep(q)) m.take(m.keepout, d);  // mechanical zone: no overlap
            else m.take(m.pad_pad, d - c);
        }
    return m;
}

/// Every B.Cu track ends at a pad centre of its net or on another track of
/// its net (a branch point) — no floating ends; all tracks on the one layer.
void check_flattened(const JumperRoutingResult& r) {
    const pcb::Board& b = r.physical_board;
    CHECK(b.layer_count() == 1 && b.layer(LayerId{0}).name == "B.Cu");
    for (const auto& p : r.bottom_layer_paths) {
        CHECK(p.vias.empty());
        CHECK(p.net.valid() && b.net(p.net).name() == p.net_name);
        for (const auto& t : p.tracks) {
            CHECK(t.layer == LayerId{0} && t.points.size() >= 2);
            for (const Point e : {t.points.front(), t.points.back()}) {
                bool ok = false;
                for (const pcb::Pad& pad : b.pads_of(p.net)) ok |= pad.position == e;
                for (const auto& u : p.tracks)
                    for (std::size_t i = 1; i < u.points.size() && !ok; ++i)
                        if (&u != &t || (i != 1 && i != u.points.size() - 1)) ok |= on_segment(e, u.points[i - 1], u.points[i]);
                if (!ok) std::printf("  floating end (%.3f, %.3f) on %s\n", static_cast<double>(e.x) / 1e6,
                                     static_cast<double>(e.y) / 1e6, p.net_name.c_str());
                CHECK(ok);
            }
        }
    }
}

/// Jumper pads: present, plated, drilled 0.8 mm, positive annular ring, on the net.
void check_jumper_pads(const JumperRoutingResult& r, const DesignRules& rules) {
    const pcb::Board& b = r.physical_board;
    std::size_t found = 0;
    for (const WireJumper& j : r.jumpers) {
        const auto net = b.find_net(j.net_name);
        CHECK(net.has_value());
        for (const Point h : {j.pad1, j.pad2}) {
            const pcb::Pad* land = nullptr;
            for (const pcb::Pad& p : b.pads())
                if (p.position == h && p.pin.component.starts_with("JMP")) land = &p;
            CHECK(land != nullptr);
            if (land == nullptr) continue;
            CHECK(land->plated && land->drill == 800'000 && land->net == *net);
            CHECK(2 * std::get<pcb::Disk>(land->shape).radius == rules.min_pad_diameter);
            CHECK(rules.min_pad_diameter - land->drill >= 2 * 400'000);  // annular ring ≥ 0.4 mm
        }
    }
    for (const pcb::Pad& p : b.pads()) found += p.pin.component.starts_with("JMP") ? 1 : 0;
    CHECK(found == r.jumper_pad_count);
    CHECK(found <= 2 * r.jumpers.size());
}

// ---------------------------------------------------------------------------
// 4. Forced cross, physically
// ---------------------------------------------------------------------------
void test_physical_forced_cross() {
    const DesignRules lab = DesignRules::for_preset(RulePreset::LabDIY);
    const JumperRoutingResult r = WireJumperSynthesizer::route_with_jumpers(forced_cross(), lab);
    CHECK(r.physical && r.success && r.unrouted_net_count == 0);
    CHECK(r.jumpers.size() == 1 && r.jumper_pad_count == 2);
    check_flattened(r);
    check_jumper_pads(r, lab);
    if (r.jumpers.size() != 1) return;
    const WireJumper& j = r.jumpers.front();

    // The two pads, by name, at the expected coordinates.
    const pcb::Board& b = r.physical_board;
    const auto p1 = b.find_pad("JMP1", "1"), p2 = b.find_pad("JMP1", "2");
    CHECK(p1 && p2);
    if (!p1 || !p2) return;
    CHECK(b.pad(*p1).position == j.pad1 && b.pad(*p2).position == j.pad2);
    CHECK((j.pad1 == Point{5 * P, 6 * P} && j.pad2 == Point{7 * P, 6 * P}) ||
          (j.pad1 == Point{6 * P, 5 * P} && j.pad2 == Point{6 * P, 7 * P}));

    // DRC against the crossed net's track (the one passing between the holes).
    const std::string other = j.net_name == "A" ? "B" : "A";
    double margin = 1e18;
    for (const auto& p : r.bottom_layer_paths)
        if (p.net_name == other)
            for (const auto& t : p.tracks)
                for (std::size_t i = 1; i < t.points.size(); ++i)
                    for (const auto id : {*p1, *p2})
                        margin = std::min(margin, point_seg(b.pad(id).position, t.points[i - 1], t.points[i]) -
                                                      radius_of(b.pad(id)) - static_cast<double>(lab.track_width) / 2 -
                                                      static_cast<double>(lab.clearance));
    std::printf("  forced cross physical: JMP1 lands, margin to crossed net %.3f mm\n", margin / 1e6);
    CHECK(margin > 0 && margin < 1e17);
    const Margins m = physical_drc(r);
    CHECK(m.violations == 0);

    // A clean planar board returns no jumpers but is still flattened.
    const DesignRules fab = DesignRules::for_preset(RulePreset::FabHouse);
    const JumperRoutingResult f = WireJumperSynthesizer::route_with_jumpers(forced_cross(), fab);
    if (f.planar_success) {
        CHECK(f.success && f.jumpers.empty() && f.jumper_pad_count == 0);
        check_flattened(f);
        CHECK(physical_drc(f).violations == 0);
    }
}

// ---------------------------------------------------------------------------
// 5. LabDIY amplifier: complete single-sided board
// ---------------------------------------------------------------------------
void test_physical_amplifier() {
    const DesignRules lab = DesignRules::for_preset(RulePreset::LabDIY);
    const JumperRoutingResult& r = amp_lab();
    const Margins m = physical_drc(r);
    std::printf("  LabDIY amplifier physical: %s, %zu jumpers, %zu jumper pads, %.2f mm B.Cu, margins (mm): "
                "track-track %.3f track-pad %.3f pad-pad %.3f keepout %.3f edge %.3f\n",
                r.success ? "complete" : "INCOMPLETE", r.jumpers.size(), r.jumper_pad_count,
                static_cast<double>(r.total_wirelength_nm) / 1e6, m.track_track / 1e6, m.track_pad / 1e6,
                m.pad_pad / 1e6, m.keepout / 1e6, m.edge / 1e6);
    for (const auto& why : r.rejection_reasons) std::printf("    rejected: %s\n", why.c_str());

    CHECK(!r.planar_success && r.used_jumper_pass && r.physical);
    CHECK(r.success && r.unrouted_net_count == 0 && r.rejected_jumpers.empty());
    CHECK(r.routing.conflict_cells == 0);
    CHECK(r.bottom_layer_paths.size() == r.routing.routable_nets);  // 100 % of nets have copper
    check_flattened(r);
    check_jumper_pads(r, lab);
    CHECK(m.violations == 0);
    CHECK(m.track_track > 0 && m.track_pad > 0 && m.pad_pad > 0 && m.keepout >= 0 && m.edge >= 0);
    // Metrics match the paths.
    std::int64_t len = 0, wire = 0;
    for (const auto& p : r.bottom_layer_paths) len += p.length_nm;
    for (const auto& j : r.jumpers) wire += j.length_nm;
    CHECK(len == r.total_wirelength_nm && wire == r.total_jumper_length_nm);
    // Mounting holes are on the physical board with their drills.
    int mh = 0;
    for (const pcb::Pad& p : r.physical_board.pads()) mh += (p.drill == 3'200'000 && !p.plated) ? 1 : 0;
    CHECK(mh == 4);
}

// ---------------------------------------------------------------------------
// 6. Clearance rejection
// ---------------------------------------------------------------------------
void test_clearance_rejection() {
    const DesignRules lab = DesignRules::for_preset(RulePreset::LabDIY);
    const JumperConfig cfg;
    const PlacedBoard cross = forced_cross();
    const JumperRoutingResult plan = WireJumperSynthesizer::plan_jumpers(cross, lab, cfg);
    CHECK(plan.jumpers.size() == 1);
    if (plan.jumpers.size() != 1) return;
    const WireJumper j = plan.jumpers.front();

    // (a) A mounting keepout added after planning, 2.2 mm from JMP1-1:
    //     land radius 0.9 + keepout radius 1.5 = 2.4 mm > 2.2 mm.
    PlacedBoard with_hole = cross;
    with_hole.keepouts.push_back({{j.pad1.x, j.pad1.y - 2'200'000}, 1'500'000});
    const JumperRoutingResult a = WireJumperSynthesizer::insert_jumper_pads(with_hole, lab, cfg, plan);
    CHECK(!a.success && a.jumpers.empty() && a.rejected_jumpers.size() == 1);
    CHECK(a.jumper_pad_count == 0 && !a.physical_board.find_pad("JMP1", "1").has_value());
    CHECK(a.unrouted_net_count == 1 && a.unrouted_net_names.front() == j.net_name);
    CHECK(a.rejection_reasons.size() == 1 && a.rejection_reasons.front().find("enters keepout") != std::string::npos);
    std::printf("  rejection (keepout): %s\n", a.rejection_reasons.empty() ? "-" : a.rejection_reasons.front().c_str());

    // (b) A foreign-net track squeezed 1.2 mm from JMP1-2's centre:
    //     needs 0.9 (land) + 0.4 (half track) + 0.4 (clearance) = 1.7 mm.
    JumperRoutingResult crowded = plan;
    const std::string other = j.net_name == "A" ? "B" : "A";
    for (auto& p : crowded.raw_paths)
        if (p.net_name == other) {
            const Point c = j.pad2;
            const Point off = j.is_horizontal ? Point{0, 1'200'000} : Point{1'200'000, 0};
            // Short (±1.27 mm along the jumper): crowds JMP1-2 only, not JMP1-1 5.08 mm away.
            const Point dir = j.is_horizontal ? Point{P / 2, 0} : Point{0, P / 2};
            p.tracks.push_back({LayerId{pcb::router::kJumperCopper}, {c + off - dir, c + off + dir}});
        }
    const JumperRoutingResult b = WireJumperSynthesizer::insert_jumper_pads(cross, lab, cfg, crowded);
    CHECK(!b.success && b.jumpers.empty() && b.rejected_jumpers.size() == 1);
    CHECK(b.unrouted_net_count == 1 && b.unrouted_net_names.front() == j.net_name);
    CHECK(b.rejection_reasons.size() == 1 &&
          b.rejection_reasons.front().find("JMP1-2 clearance to net " + other + " track") != std::string::npos);
    std::printf("  rejection (track): %s\n", b.rejection_reasons.empty() ? "-" : b.rejection_reasons.front().c_str());

    // The untouched plan still synthesises cleanly (control).
    const JumperRoutingResult ok = WireJumperSynthesizer::insert_jumper_pads(cross, lab, cfg, plan);
    CHECK(ok.success && ok.jumpers.size() == 1 && ok.jumper_pad_count == 2);
}

}  // namespace

int main() {
    test_mounting_hole_drills();
    test_forced_cross();
    test_amplifier_jumpers();
    test_physical_forced_cross();
    test_physical_amplifier();
    test_clearance_rejection();
    if (failures != 0) {
        std::printf("%d check(s) failed\n", failures);
        return 1;
    }
    std::printf("wire_jumper_test: all checks passed\n");
    return 0;
}
