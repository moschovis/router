// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file router_bridge_test.cpp
// @brief Phase 4A integration tests: LTspice .asc -> mapper -> AutoPlacer ->
//        BoardBridge -> grid router, on the dual op-amp reference amplifier.
//
//   1. Board conversion: pads, drills, diameters, nets and keepouts match the
//      PlacedBoard exactly (zero rounding drift).
//   2. M3 keepout rasterisation: every grid node inside a keepout is an
//      obstacle on every layer, and no routed copper comes near it.
//   3. 2-layer end-to-end routing (LabDIY and FabHouse): 100 % completion,
//      zero geometric DRC violations, bounded vias and iterations.
//   4. 1-layer routing and deadlock diagnostics: terminates, and failures are
//      reported with exact net names; a forced dead end names its net.
//
// The DRC here is deliberately independent of the router: it measures the
// output polylines and vias against pads, keepouts, other nets and the board
// edge with exact Euclidean geometry, not the router's grid halos.
#include "footprint/component_mapper.hpp"
#include "footprint/design_rules.hpp"
#include "footprint/footprint_db.hpp"
#include "grid/grid_builder.hpp"
#include "placer/auto_placer.hpp"
#include "router/board_bridge.hpp"
#include "spice/asc_parser.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <set>
#include <string>
#include <string_view>
#include <vector>

using pcb::Board;
using pcb::Coord;
using pcb::Disk;
using pcb::LayerId;
using pcb::Point;
using pcb::footprint::DesignRules;
using pcb::footprint::MappedDesign;
using pcb::footprint::RulePreset;
using pcb::placer::AutoPlacer;
using pcb::placer::PlacedBoard;
using pcb::placer::PlacerConfig;
using pcb::router::BoardBridge;
using pcb::router::RoutingConfig;
using pcb::router::RoutingResult;

static int failures = 0;
#define CHECK(cond)                                                                                \
    do {                                                                                           \
        if (!(cond)) { std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); ++failures; }   \
    } while (0)

namespace {

// Dual op-amp amplifier (same schematic as component_mapper_test / placer_test).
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

MappedDesign amp_design() { return pcb::footprint::ComponentMapper{}.map(pcb::spice::parse_asc(kAmp)); }

PlacedBoard placed_amp(RulePreset preset) {
    const DesignRules rules = DesignRules::for_preset(preset);
    return AutoPlacer::place(amp_design(), rules, PlacerConfig::for_rules(rules));
}

const char* name(RulePreset p) { return p == RulePreset::LabDIY ? "LabDIY" : "FabHouse"; }

// ---------------------------------------------------------------------------
// Independent geometric DRC
// ---------------------------------------------------------------------------

/// Distance from point p to segment [a, b] (nm, double).
double point_seg(Point p, Point a, Point b) {
    const double ax = static_cast<double>(a.x), ay = static_cast<double>(a.y);
    const double dx = static_cast<double>(b.x) - ax, dy = static_cast<double>(b.y) - ay;
    const double px = static_cast<double>(p.x) - ax, py = static_cast<double>(p.y) - ay;
    const double l2 = dx * dx + dy * dy;
    const double t = l2 == 0 ? 0 : std::clamp((px * dx + py * dy) / l2, 0.0, 1.0);
    return std::hypot(px - t * dx, py - t * dy);
}

/// Orientation sign of (a, b, c) in exact integer arithmetic (values < 2^31 nm² per factor).
int orient(Point a, Point b, Point c) {
    const pcb::Wide v = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
    return (v > 0) - (v < 0);
}

/// Distance between segments [a, b] and [c, d]: 0 if they properly cross.
double seg_seg(Point a, Point b, Point c, Point d) {
    const int o1 = orient(a, b, c), o2 = orient(a, b, d), o3 = orient(c, d, a), o4 = orient(c, d, b);
    if (o1 * o2 < 0 && o3 * o4 < 0) return 0;
    return std::min({point_seg(a, c, d), point_seg(b, c, d), point_seg(c, a, b), point_seg(d, a, b)});
}

struct Seg {
    pcb::NetId net;
    LayerId    layer;
    Point      a, b;
};

struct Drc {
    int    violations = 0;
    double worst_slack_nm = 1e18;  ///< min(actual − required) over all checks
    void need(double actual, double required, const char* what) {
        worst_slack_nm = std::min(worst_slack_nm, actual - required);
        if (actual < required) {
            if (violations < 10) std::printf("  DRC %s: %.0f nm < %.0f nm\n", what, actual, required);
            ++violations;
        }
    }
};

/// Exact clearance check of a routing result (same-layer copper of different
/// nets, netless keepouts, board edge).
Drc run_drc(const RoutingResult& r) {
    const Board& b = r.board;
    const auto& rules = b.rules();
    const double w2 = static_cast<double>(rules.track_width) / 2.0;
    const double vr = static_cast<double>(rules.via_diameter) / 2.0;
    const double c = static_cast<double>(rules.clearance);
    const double e = static_cast<double>(rules.edge_clearance);
    const pcb::Box& o = b.outline();

    std::vector<Seg> segs;
    std::vector<std::pair<pcb::NetId, Point>> vias;
    for (const auto& p : r.routed_paths) {
        for (const auto& t : p.tracks)
            for (std::size_t i = 1; i < t.points.size(); ++i) segs.push_back({p.net, t.layer, t.points[i - 1], t.points[i]});
        for (const Point& v : p.vias) vias.push_back({p.net, v});
    }
    const auto edge_dist = [&](Point p) {
        return static_cast<double>(std::min({p.x - o.min.x, o.max.x - p.x, p.y - o.min.y, o.max.y - p.y}));
    };

    Drc d;
    for (std::size_t i = 0; i < segs.size(); ++i) {
        const Seg& s = segs[i];
        d.need(std::min(edge_dist(s.a), edge_dist(s.b)), e + w2, "track-edge");
        for (std::size_t j = i + 1; j < segs.size(); ++j)
            if (segs[j].layer == s.layer && segs[j].net != s.net)
                d.need(seg_seg(s.a, s.b, segs[j].a, segs[j].b), 2 * w2 + c, "track-track");
        for (const pcb::Pad& p : b.pads()) {
            if (!p.on_layer(s.layer) || (p.net.valid() && p.net == s.net)) continue;
            const Disk& disk = std::get<Disk>(p.shape);
            d.need(point_seg(disk.center, s.a, s.b), static_cast<double>(disk.radius) + w2 + c, "track-pad");
        }
        for (const auto& [vn, v] : vias)
            if (vn != s.net) d.need(point_seg(v, s.a, s.b), vr + w2 + c, "track-via");
    }
    for (std::size_t i = 0; i < vias.size(); ++i) {
        const auto& [n, v] = vias[i];
        d.need(edge_dist(v), e + vr, "via-edge");
        for (const pcb::Pad& p : b.pads()) {
            if (p.net.valid() && p.net == n) continue;
            const Disk& disk = std::get<Disk>(p.shape);
            d.need(std::sqrt(static_cast<double>(pcb::dist2(v, disk.center))),
                   static_cast<double>(disk.radius) + vr + c, "via-pad");
        }
        for (std::size_t j = i + 1; j < vias.size(); ++j)
            if (vias[j].first != n)
                d.need(std::sqrt(static_cast<double>(pcb::dist2(v, vias[j].second))), 2 * vr + c, "via-via");
    }
    return d;
}

// ---------------------------------------------------------------------------
// 1. Board conversion & coordinate integrity
// ---------------------------------------------------------------------------
void test_conversion() {
    for (const RulePreset preset : {RulePreset::LabDIY, RulePreset::FabHouse}) {
        const DesignRules rules = DesignRules::for_preset(preset);
        const PlacedBoard placed = placed_amp(preset);
        const Board b = BoardBridge::to_board(placed, rules);

        CHECK((b.outline() == pcb::Box{{0, 0}, {placed.width_nm, placed.height_nm}}));
        CHECK(b.rules() == rules.to_board_rules(pcb::router::kDefaultRoutingGridStepNm));
        CHECK(b.layer_count() == 2);
        CHECK(b.layer(LayerId{0}).name == "F.Cu" && b.layer(LayerId{0}).preferred == pcb::Direction::Horizontal);
        CHECK(b.layer(LayerId{1}).name == "B.Cu" && b.layer(LayerId{1}).preferred == pcb::Direction::Vertical);

        std::size_t pads = 0;
        std::set<std::string> nets;
        for (const auto& c : placed.components) {
            const auto& fp = c.footprint();
            const auto pos = c.absolute_pad_positions();
            for (std::size_t i = 0; i < fp.pads.size(); ++i) {
                const auto id = b.find_pad(c.component.ref, std::to_string(fp.pads[i].pin));
                CHECK(id.has_value());
                if (!id) continue;
                const pcb::Pad& p = b.pad(*id);
                ++pads;
                CHECK(p.position == pos[i]);  // zero drift
                CHECK(p.drill == fp.pads[i].drill);
                const Disk& disk = std::get<Disk>(p.shape);
                CHECK(disk.center == pos[i]);
                CHECK(2 * disk.radius == pcb::footprint::effective_pad_diameter(fp.pads[i], rules));
                CHECK(p.is_through_hole() && p.layers.count() == 2);
                const auto sn = c.component.net_of_pad(fp.pads[i].pin);
                CHECK(sn.valid() == p.net.valid());
                if (sn.valid() && p.net.valid()) {
                    CHECK(b.net(p.net).name() == placed.net_name(sn));
                    nets.insert(placed.net_name(sn));
                }
            }
        }
        CHECK(pads > 30);
        CHECK(b.net_count() == nets.size());
        for (const char* n : {"VCC", "VEE", "0", "IN", "OUT", "FB", "MID", "BUF", "BASE"}) CHECK(nets.count(n) == 1);
        // Each net lists exactly its pads.
        std::size_t listed = 0;
        for (const pcb::Net& n : b.nets()) {
            for (const pcb::Pad& p : b.pads_of(n.id())) CHECK(p.net == n.id());
            listed += n.pad_count();
        }
        std::size_t connected = 0;
        for (const pcb::Pad& p : b.pads()) connected += p.net.valid() ? 1 : 0;
        CHECK(listed == connected);
        // GND (net "0") joins both supply headers, the op-amp feedback divider, ...
        CHECK(b.net(*b.find_net("0")).pad_count() >= 5);

        // Keepouts: four netless round obstacles on every layer.
        CHECK(placed.keepouts.size() == 4);
        for (std::size_t k = 0; k < placed.keepouts.size(); ++k) {
            const auto id = b.find_pad("KEEPOUT" + std::to_string(k + 1), "1");
            CHECK(id.has_value());
            if (!id) continue;
            const pcb::Pad& p = b.pad(*id);
            CHECK(!p.net.valid() && p.layers.count() == 2);
            CHECK(std::get<Disk>(p.shape) == placed.keepouts[k]);
        }
        CHECK(b.pad_count() == pads + placed.keepouts.size());
    }

    // Layer variants and argument checks.
    const DesignRules fab = DesignRules::for_preset(RulePreset::FabHouse);
    const PlacedBoard placed = placed_amp(RulePreset::FabHouse);
    const Board one = BoardBridge::to_board(placed, fab, 1);
    CHECK(one.layer_count() == 1 && one.layer(LayerId{0}).name == "B.Cu");
    CHECK(one.pads()[0].layers.count() == 1);
    const Board four = BoardBridge::to_board(placed, fab, 4);
    CHECK(four.layer_count() == 4 && four.layer(LayerId{1}).name == "In1.Cu" && four.layer(LayerId{3}).name == "B.Cu");
    bool threw = false;
    try { (void)BoardBridge::to_board(placed, fab, 0); } catch (const std::invalid_argument&) { threw = true; }
    CHECK(threw);
}

// ---------------------------------------------------------------------------
// 2. M3 keepout rasterisation
// ---------------------------------------------------------------------------
void test_keepout_rasterisation() {
    const DesignRules rules = DesignRules::for_preset(RulePreset::FabHouse);
    const PlacedBoard placed = placed_amp(RulePreset::FabHouse);
    const Board b = BoardBridge::to_board(placed, rules);
    pcb::grid::GridOptions go;
    go.step = 100'000;
    const pcb::grid::RoutingGrid rg = pcb::grid::GridBuilder{b, go}.build();
    CHECK(BoardBridge::verify_obstacles(b, rg));

    // Count directly: every node inside each 6 mm keepout, on both layers.
    std::size_t inside = 0, blocked = 0;
    for (const auto& ko : placed.keepouts)
        for (std::uint32_t y = 0; y < rg.grid.height(); ++y)
            for (std::uint32_t x = 0; x < rg.grid.width(); ++x) {
                const Point c{rg.xf.to_nm_x(x), rg.xf.to_nm_y(y)};
                if (!ko.contains(c)) continue;
                for (std::uint8_t z = 0; z < 2; ++z) {
                    ++inside;
                    const pcb::grid::GridPos gp{static_cast<std::int32_t>(x), static_cast<std::int32_t>(y), LayerId{z}};
                    blocked += rg.grid.at(gp).has(pcb::grid::CellFlag::Obstacle) ? 1 : 0;
                }
            }
    // π · 30² nodes per keepout disk (radius 30 steps), 4 disks, 2 layers.
    CHECK(inside > 4 * 2 * 2700);
    CHECK(blocked == inside);

    // Negative control: removing the obstacle flag inside a keepout is detected.
    pcb::grid::RoutingGrid broken = rg;
    const auto& k0 = placed.keepouts[0];
    const pcb::grid::GridPos centre{static_cast<std::int32_t>(rg.xf.round_x(k0.center.x)),
                                    static_cast<std::int32_t>(rg.xf.round_y(k0.center.y)), LayerId{1}};
    broken.grid.at(centre).clear(pcb::grid::CellFlag::Obstacle);
    CHECK(!BoardBridge::verify_obstacles(b, broken));

    // After routing, no copper is within clearance of a keepout (checked by DRC
    // against the netless keepout pads) and no route node lies inside one.
    const RoutingResult r = BoardBridge::route(placed, rules);
    CHECK(r.obstacles_verified);
    for (const auto& p : r.routed_paths)
        for (const auto& t : p.tracks)
            for (std::size_t i = 1; i < t.points.size(); ++i)
                for (const auto& ko : placed.keepouts)
                    CHECK(point_seg(ko.center, t.points[i - 1], t.points[i]) >=
                          static_cast<double>(ko.radius + rules.track_width / 2 + rules.clearance));
}

// ---------------------------------------------------------------------------
// 3. 2-layer end-to-end
// ---------------------------------------------------------------------------
void test_two_layer_route() {
    for (const RulePreset preset : {RulePreset::LabDIY, RulePreset::FabHouse}) {
        const DesignRules rules = DesignRules::for_preset(preset);
        const PlacedBoard placed = placed_amp(preset);
        const RoutingResult r = BoardBridge::route(placed, rules, 2);
        const Drc drc = run_drc(r);
        std::printf("  %s 2-layer: %s, %d iterations, %zu/%zu nets, %.2f mm, %zu vias, DRC slack %.0f nm, "
                    "%.1f ms (grid %.1f, route %.1f, opt %.1f)\n",
                    name(preset), r.success ? "complete" : "INCOMPLETE", r.iterations, r.routed_paths.size(),
                    r.routable_nets, static_cast<double>(r.total_wirelength_nm) / 1e6, r.via_count,
                    drc.worst_slack_nm, r.timing.total_ms(), r.timing.grid_build_ms, r.timing.routing_ms,
                    r.timing.optimization_ms);
        for (const auto& n : r.unrouted_net_names) std::printf("    unrouted: %s\n", n.c_str());

        CHECK(r.success);
        CHECK(r.unrouted_net_count == 0 && r.unrouted_net_names.empty() && r.conflicted_net_names.empty());
        CHECK(r.conflict_cells == 0);
        CHECK(r.routable_nets == 9);  // VCC VEE 0 IN OUT FB MID BUF BASE
        CHECK(r.routed_paths.size() == r.routable_nets);
        CHECK(r.iterations >= 1 && r.iterations <= 10);
        CHECK(drc.violations == 0);
        CHECK(r.via_count <= 2 * r.routable_nets);

        // Metrics are consistent with the paths.
        std::int64_t len = 0;
        std::size_t vias = 0;
        for (const auto& p : r.routed_paths) {
            CHECK(!p.conflicted && !p.tracks.empty());
            len += p.length_nm;
            vias += p.vias.size();
            for (const auto& t : p.tracks) CHECK(t.points.size() >= 2);
        }
        CHECK(len == r.total_wirelength_nm && vias == r.via_count);
        // Routed length is bounded below by the placement's HPWL estimate
        // (HPWL is a lower bound for 2- and 3-pin nets, close for the rest).
        CHECK(static_cast<double>(r.total_wirelength_nm) >= 0.8 * static_cast<double>(placed.calculate_hpwl_nm()));
        CHECK(r.timing.grid_build_ms >= 0 && r.timing.routing_ms > 0 && r.timing.optimization_ms >= 0);
    }
}

// ---------------------------------------------------------------------------
// 4. 1-layer routing & deadlock diagnostics
// ---------------------------------------------------------------------------
void test_one_layer_and_deadlock() {
    for (const RulePreset preset : {RulePreset::LabDIY, RulePreset::FabHouse}) {
        const DesignRules rules = DesignRules::for_preset(preset);
        const PlacedBoard placed = placed_amp(preset);
        RoutingConfig cfg;
        cfg.max_iterations = 30;
        const RoutingResult r = BoardBridge::route(placed, rules, 1, cfg);
        std::printf("  %s 1-layer: %s after %d iterations, %zu conflict cells, %d unrouted",
                    name(preset), r.success ? "complete" : "deadlocked", r.iterations, r.conflict_cells,
                    r.unrouted_net_count);
        for (const auto& n : r.unrouted_net_names) std::printf(" %s", n.c_str());
        std::printf("\n");

        CHECK(r.board.layer_count() == 1);
        CHECK(r.iterations >= 1 && r.iterations <= cfg.max_iterations);  // terminated
        CHECK(r.via_count == 0);                                         // nowhere to go
        CHECK(r.success == (r.unrouted_net_count == 0));
        CHECK(r.unrouted_net_count == static_cast<int>(r.unrouted_net_names.size()));
        // Names are exact, existing net names; conflicted ⊆ unrouted.
        for (const auto& n : r.unrouted_net_names) CHECK(r.board.find_net(n).has_value());
        for (const auto& n : r.conflicted_net_names)
            CHECK(std::ranges::binary_search(r.unrouted_net_names, n));
        if (r.success) {
            CHECK(r.conflict_cells == 0 && run_drc(r).violations == 0);
        } else {
            // Failure is consistent: either a net has no path, or conflicts remain.
            CHECK(!r.routes.unroutable.empty() || r.conflict_cells > 0);
            // Every net NOT reported is genuinely clean.
            for (const auto& p : r.routed_paths)
                CHECK(p.conflicted == std::ranges::binary_search(r.conflicted_net_names, p.net_name));
        }
    }

    // Forced dead end: a keepout dropped onto C1's pad 1 walls it in, so its
    // net has no path at all. The bridge must name exactly that net and
    // still route everything else — on 1 and on 2 layers.
    const DesignRules rules = DesignRules::for_preset(RulePreset::FabHouse);
    PlacedBoard placed = placed_amp(RulePreset::FabHouse);
    const auto* c1 = placed.find("C1");
    CHECK(c1 != nullptr);
    if (c1 == nullptr) return;
    const Point pad1 = c1->absolute_pad_positions().front();
    const std::string walled = placed.net_name(c1->component.net_of_pad(1));
    placed.keepouts.push_back({pad1, 1'500'000});
    for (const int layers : {1, 2}) {
        RoutingConfig cfg;
        cfg.max_iterations = 20;
        const RoutingResult r = BoardBridge::route(placed, rules, layers, cfg);
        CHECK(!r.success);
        CHECK(std::ranges::binary_search(r.unrouted_net_names, walled));
        CHECK(std::ranges::find(r.routes.unroutable, *r.board.find_net(walled)) != r.routes.unroutable.end());
        if (layers == 2) {
            CHECK(r.unrouted_net_count == 1 && r.unrouted_net_names.front() == walled);
            CHECK(run_drc(r).violations == 0);
        }
    }
}

}  // namespace

int main() {
    test_conversion();
    test_keepout_rasterisation();
    test_two_layer_route();
    test_one_layer_and_deadlock();
    if (failures != 0) {
        std::printf("%d check(s) failed\n", failures);
        return 1;
    }
    std::printf("router_bridge_test: all checks passed\n");
    return 0;
}
