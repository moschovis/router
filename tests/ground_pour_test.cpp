// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file ground_pour_test.cpp
// @brief Phase 4C.1 tests of GroundPourEngine: thermal-relief geometry,
//        clearance isolation around foreign copper and M3 keepouts, floating
//        island pruning, and the routed single-sided LabDIY amplifier.
//
// Every clearance is re-verified here independently of the engine: for each
// filled raster square the exact distance from its centre to the obstacle,
// minus the square's half diagonal, must exceed the required keep-away.
// Units: nm throughout, board frame (y up).
#include "footprint/component_mapper.hpp"
#include "footprint/design_rules.hpp"
#include "placer/auto_placer.hpp"
#include "plane/ground_pour.hpp"
#include "router/wire_jumper.hpp"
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
using pcb::Box;
using pcb::Coord;
using pcb::Disk;
using pcb::LayerId;
using pcb::LayerMask;
using pcb::Pad;
using pcb::Point;
using pcb::footprint::DesignRules;
using pcb::footprint::RulePreset;
using pcb::plane::CutoutKind;
using pcb::plane::GroundPourEngine;
using pcb::plane::GroundPourResult;
using pcb::plane::PourConfig;
using pcb::plane::PourCutout;
using pcb::router::RoutePath;

static int failures = 0;
#define CHECK(cond)                                                                                \
    do {                                                                                           \
        if (!(cond)) { std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); ++failures; }   \
    } while (0)

namespace {

constexpr Coord MM = 1'000'000;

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

const DesignRules kLab = DesignRules::for_preset(RulePreset::LabDIY);

/// A 1-layer LabDIY board of w × h mm.
Board make_board(Coord w, Coord h) {
    Board b{Box{{0, 0}, {w * MM, h * MM}}, kLab.to_board_rules(127'000)};
    b.add_layer("B.Cu");
    return b;
}

/// Round THT pad (LabDIY land 1.8 mm, drill 0.8 mm) on `net` (invalid = netless).
void add_round(Board& b, std::string ref, Point c, pcb::NetId net, Coord radius = 900'000, Coord drill = 800'000,
               bool plated = true) {
    Pad p;
    p.pin = {std::move(ref), "1"};
    p.position = c;
    p.shape = Disk{c, radius};
    p.layers = LayerMask::first_n(b.layer_count());
    p.drill = drill;
    p.plated = plated;
    p.net = net;
    b.add_pad(std::move(p));
}

RoutePath track(std::string net, std::vector<Point> pts) {
    RoutePath r;
    r.net_name = std::move(net);
    r.tracks.push_back({LayerId{0}, std::move(pts)});
    return r;
}

double half_diag(const GroundPourResult& r) { return static_cast<double>(r.raster.step) * std::sqrt(0.5); }

/// Smallest (distance − half diagonal − keep) over all filled squares, for one
/// exact obstacle; +inf if the raster is empty.
double fill_margin(const GroundPourResult& r, const PourCutout& c, Coord keep) {
    double m = 1e18;
    for (int j = 0; j < r.raster.ny; ++j)
        for (int i = 0; i < r.raster.nx; ++i)
            if (r.raster.at(i, j))
                m = std::min(m, c.distance(r.raster.node(i, j)) - half_diag(r) - static_cast<double>(keep));
    return m;
}

PourCutout capsule(Point a, Point b, Coord radius) {
    PourCutout c;
    c.a = a;
    c.b = b;
    c.radius_nm = radius;
    return c;
}

/// Every filled square lies inside the inset boundary.
bool inside_boundary(const GroundPourResult& r) {
    const Coord h = (r.raster.step + 1) / 2;
    for (int j = 0; j < r.raster.ny; ++j)
        for (int i = 0; i < r.raster.nx; ++i)
            if (r.raster.at(i, j)) {
                const Point n = r.raster.node(i, j);
                if (!r.boundary_nm.contains({n.x - h, n.y - h}) || !r.boundary_nm.contains({n.x + h, n.y + h})) return false;
            }
    return true;
}

bool filled_at(const GroundPourResult& r, Point p) {
    return r.raster.at(static_cast<int>((p.x - r.raster.origin.x) / r.raster.step),
                       static_cast<int>((p.y - r.raster.origin.y) / r.raster.step));
}

// ---------------------------------------------------------------------------
// 1. Thermal relief geometry
// ---------------------------------------------------------------------------
void test_thermal_geometry() {
    // No ground net: clean early return.
    {
        Board b = make_board(20, 20);
        add_round(b, "J1", {10 * MM, 10 * MM}, b.add_net("SIG"));
        const GroundPourResult r = GroundPourEngine::generate(b, kLab);
        CHECK(!r.has_ground_net && r.ground_net_id == -1 && r.thermal_pads.empty() && r.raster.fill.empty());
    }
    // A lone GND pad; the net is spelled "gnd" (case-insensitive match).
    Board b = make_board(20, 20);
    const Point c{10'160'000, 10'160'000};  // on the 2.54 mm lattice, hence a raster node
    add_round(b, "J1", c, b.add_net("gnd"));
    const GroundPourResult r = GroundPourEngine::generate(b, kLab);
    CHECK(r.has_ground_net && r.ground_net_id == 0 && r.ground_net_name == "gnd");
    CHECK(r.thermal_pads.size() == 1 && r.thermal_pad_count == 1 && r.disconnected_gnd_pad_count == 0);
    CHECK(r.isolated_islands_removed == 0 && r.small_regions_removed == 0);
    if (r.thermal_pads.size() != 1) return;
    const auto& t = r.thermal_pads.front();
    CHECK(t.component_ref == "J1" && t.pin_number == 1 && t.center_nm == c);
    CHECK(t.drill_diameter_nm == 800'000 && t.pad_diameter_nm == 1'800'000);
    CHECK(t.gap_nm == kLab.thermal_gap && t.spoke_width_nm == kLab.thermal_spoke_width);
    CHECK(t.spokes.size() == 4);
    std::set<int> angles;
    for (const auto& sp : t.spokes) {
        angles.insert(sp.angle_deg);
        CHECK(sp.width_nm == kLab.thermal_spoke_width);
        // Orthogonal: start on the pad edge, end beyond the gap, on the cardinal axis.
        const double rad = sp.angle_deg * std::acos(-1.0) / 180.0;
        const Coord ux = std::llround(std::cos(rad)), uy = std::llround(std::sin(rad));
        CHECK((sp.start_nm == Point{c.x + ux * 900'000, c.y + uy * 900'000}));
        const Coord reach = ux * (sp.end_nm.x - c.x) + uy * (sp.end_nm.y - c.y);
        CHECK((ux == 0 ? sp.end_nm.x == c.x : sp.end_nm.y == c.y));
        CHECK(reach >= 900'000 + kLab.thermal_gap && reach <= 900'000 + kLab.thermal_gap + 3 * r.raster.step);
        CHECK(filled_at(r, sp.end_nm));  // ends inside the pour
    }
    CHECK((angles == std::set<int>{0, 90, 180, 270}));
    // The gap: pour ≥ thermal_gap from the pad copper, and not wider than needed.
    const PourCutout pad = capsule(c, c, 900'000);
    const double gap_margin = fill_margin(r, pad, kLab.thermal_gap);
    std::printf("  thermal: 4 spokes %.2f mm, gap margin %.3f mm\n", static_cast<double>(t.spoke_width_nm) / 1e6, gap_margin / 1e6);
    CHECK(gap_margin > 0 && gap_margin < 2.0 * static_cast<double>(r.raster.step));
    CHECK(inside_boundary(r));
    const double side = 20e6 - 2.0 * static_cast<double>(kLab.edge_clearance);  // inset boundary
    const double board_area = side * side - std::acos(-1.0) * 1.4e6 * 1.4e6;       // minus pad + gap
    CHECK(static_cast<double>(r.total_pour_area_nm2) > 0.95 * board_area &&
          static_cast<double>(r.total_pour_area_nm2) <= board_area);

    // A foreign pad 2.54 mm to the right blocks the +x spoke only.
    Board b2 = make_board(20, 20);
    add_round(b2, "J1", c, b2.add_net("GND"));
    add_round(b2, "R1", {c.x + 2'540'000, c.y}, b2.add_net("SIG"));
    const GroundPourResult r2 = GroundPourEngine::generate(b2, kLab);
    CHECK(r2.thermal_pads.size() == 1 && r2.disconnected_gnd_pad_count == 0);
    if (r2.thermal_pads.size() == 1) {
        std::set<int> a2;
        for (const auto& sp : r2.thermal_pads.front().spokes) a2.insert(sp.angle_deg);
        CHECK((a2 == std::set<int>{90, 180, 270}));
    }

    // Foreign pads on three sides leave one spoke, which is too few: the pad
    // is joined solidly on the open side, and the others keep their clearance.
    Board b4 = make_board(20, 20);
    add_round(b4, "J1", c, b4.add_net("GND"));
    const auto sig = b4.add_net("SIG");
    const std::vector<Point> fence{{c.x + 2'540'000, c.y}, {c.x - 2'540'000, c.y}, {c.x, c.y + 2'540'000}};
    for (std::size_t i = 0; i < fence.size(); ++i) add_round(b4, "R" + std::to_string(i + 1), fence[i], sig);
    const GroundPourResult r4 = GroundPourEngine::generate(b4, kLab);
    CHECK(r4.thermal_pads.size() == 1 && r4.disconnected_gnd_pad_count == 0 && r4.thermal_pad_count == 0);
    CHECK(!r4.thermal_pads.empty() && r4.thermal_pads.front().solid && r4.thermal_pads.front().spokes.empty());
    CHECK(filled_at(r4, c) && filled_at(r4, {c.x, c.y - 1'270'000}));  // pad centre and its former gap
    for (const Point p : fence) CHECK(fill_margin(r4, capsule(p, p, 900'000), kLab.pour_clearance) > 0);
    CHECK(!r2.thermal_pads.empty() && !r2.thermal_pads.front().solid);

    // Reliefs disabled: no spokes, the pad still connects solidly.
    PourConfig solid;
    solid.generate_thermal_reliefs = false;
    const GroundPourResult r3 = GroundPourEngine::generate(b, kLab, solid);
    CHECK(r3.thermal_pads.empty() && r3.disconnected_gnd_pad_count == 0 && filled_at(r3, c));
}

// ---------------------------------------------------------------------------
// 2. Clearance isolation
// ---------------------------------------------------------------------------
void test_clearance_isolation() {
    Board b = make_board(30, 30);
    const auto gnd = b.add_net("0");
    const auto sig = b.add_net("SIG");
    add_round(b, "J1", {5'080'000, 5'080'000}, gnd);
    add_round(b, "R1", {15'240'000, 15'240'000}, sig);
    add_round(b, "R2", {25'400'000, 15'240'000}, sig);
    add_round(b, "KEEPOUT1", {3'500'000, 26'500'000}, pcb::NetId::invalid(), 1'600'000, 3'200'000, false);
    const std::vector<RoutePath> tracks{track("SIG", {{15'240'000, 15'240'000}, {20'320'000, 20'320'000}, {25'400'000, 15'240'000}}),
                                        track("0", {{5'080'000, 5'080'000}, {5'080'000, 10'160'000}})};
    const GroundPourResult r = GroundPourEngine::generate(b, tracks, kLab);
    CHECK(r.has_ground_net && r.ground_net_name == "0" && r.disconnected_gnd_pad_count == 0);
    int kinds[4] = {};
    for (const auto& c : r.cutouts) ++kinds[static_cast<int>(c.kind)];
    CHECK(kinds[0] == 2 && kinds[1] == 2 && kinds[2] == 1 && kinds[3] == 1);  // track, pad, keepout, gap
    for (const auto& c : r.cutouts)
        if (c.kind != CutoutKind::ThermalGap) CHECK(c.keep_away_nm == kLab.pour_clearance);

    const Coord hw = kLab.track_width / 2;
    const struct { const char* what; PourCutout shape; } obstacles[] = {
        {"R1 pad", capsule({15'240'000, 15'240'000}, {15'240'000, 15'240'000}, 900'000)},
        {"R2 pad", capsule({25'400'000, 15'240'000}, {25'400'000, 15'240'000}, 900'000)},
        {"SIG track 1", capsule({15'240'000, 15'240'000}, {20'320'000, 20'320'000}, hw)},
        {"SIG track 2", capsule({20'320'000, 20'320'000}, {25'400'000, 15'240'000}, hw)},
        {"M3 keepout", capsule({3'500'000, 26'500'000}, {3'500'000, 26'500'000}, 1'600'000)},
    };
    for (const auto& o : obstacles) {
        const double m = fill_margin(r, o.shape, kLab.pour_clearance);
        std::printf("  isolation: %-11s margin %.3f mm\n", o.what, m / 1e6);
        CHECK(m > 0);                                         // never closer than pour_clearance
        CHECK(m < 2.0 * static_cast<double>(r.raster.step));  // ... and the zone is tight
    }
    CHECK(inside_boundary(r));
    // GND copper is not a cutout: the pour flows over the GND track.
    CHECK(filled_at(r, {5'080'000, 8'890'000}));
}

// ---------------------------------------------------------------------------
// 3. Floating island elimination
// ---------------------------------------------------------------------------
void test_island_pruning() {
    // A closed SIG loop (16 mm square ring) fences a pocket with no GND pad.
    const auto build = [](bool gnd_inside) {
        Board b = make_board(40, 40);
        const auto gnd = b.add_net("GND");
        b.add_net("SIG");
        add_round(b, "J1", {5'080'000, 5'080'000}, gnd);
        if (gnd_inside) add_round(b, "J2", {20'320'000, 20'320'000}, gnd);
        return b;
    };
    const std::vector<RoutePath> loop{track("SIG", {{12 * MM, 12 * MM}, {28 * MM, 12 * MM}, {28 * MM, 28 * MM},
                                                     {12 * MM, 28 * MM}, {12 * MM, 12 * MM}})};
    const Point pocket{20 * MM, 17 * MM};

    const Board b = build(false);
    const GroundPourResult pruned = GroundPourEngine::generate(b, loop, kLab);
    PourConfig keep;
    keep.remove_isolated_islands = false;
    const GroundPourResult kept = GroundPourEngine::generate(b, loop, kLab, keep);
    const double pocket_mm2 = static_cast<double>(kept.total_pour_area_nm2 - pruned.total_pour_area_nm2) / 1e12;
    std::printf("  islands: pruned %d, pocket %.1f mm2\n", pruned.isolated_islands_removed, pocket_mm2);
    CHECK(pruned.isolated_islands_removed == 1 && !filled_at(pruned, pocket));
    CHECK(pruned.disconnected_gnd_pad_count == 0);
    CHECK(kept.isolated_islands_removed == 0 && filled_at(kept, pocket));
    // Pocket ≈ (16 − 0.8 − 2·0.5)² mm² minus raster erosion.
    CHECK(pocket_mm2 > 180 && pocket_mm2 < 202);

    // A GND pad inside the pocket makes it a legitimate plane, not an island.
    const GroundPourResult inner = GroundPourEngine::generate(build(true), loop, kLab);
    CHECK(inner.isolated_islands_removed == 0 && filled_at(inner, pocket) && inner.disconnected_gnd_pad_count == 0);
    CHECK(inner.thermal_pad_count == 2);

    // A fragment below min_island_area: an island of < 4 mm² with GND? Use a
    // high threshold to remove even the main plane, which disconnects J1.
    PourConfig strict;
    strict.min_island_area_nm2 = 1'000'000LL * 1'000'000LL * 2000;  // 2000 mm² > the plane
    const GroundPourResult tiny = GroundPourEngine::generate(b, loop, kLab, strict);
    CHECK(tiny.small_regions_removed >= 1 && tiny.total_pour_area_nm2 == 0);
    CHECK(tiny.disconnected_gnd_pad_count == 1 && tiny.disconnected_gnd_pad_names.front() == "J1-1");
    CHECK(tiny.thermal_pad_count == 0);
}

// ---------------------------------------------------------------------------
// 4. LabDIY amplifier (routed single-sided board of Phase 4B.2)
// ---------------------------------------------------------------------------
void test_amplifier() {
    const auto design = pcb::footprint::ComponentMapper{}.map(pcb::spice::parse_asc(kAmp));
    const auto placed = pcb::placer::AutoPlacer::place(design, kLab, pcb::placer::PlacerConfig::for_rules(kLab));
    const auto routed = pcb::router::WireJumperSynthesizer::route_with_jumpers(placed, kLab);
    CHECK(routed.success);
    const Board& b = routed.physical_board;
    const GroundPourResult r = GroundPourEngine::generate(b, routed.bottom_layer_paths, kLab);
    CHECK(r.has_ground_net && r.ground_net_name == "0");

    std::size_t gnd_pads = 0;
    for (const Pad& p : b.pads()) gnd_pads += (p.net.valid() && static_cast<std::int64_t>(p.net.index()) == r.ground_net_id) ? 1 : 0;
    int spokes = 0;
    for (const auto& t : r.thermal_pads) {
        spokes += static_cast<int>(t.spokes.size());
        std::string dirs;
        for (const auto& sp : t.spokes) dirs += std::to_string(sp.angle_deg) + " ";
        std::printf("    %s-%d: %zu spoke(s) [%s]\n", t.component_ref.c_str(), t.pin_number, t.spokes.size(), dirs.c_str());
    }
    std::printf("  amplifier: %zu GND pads, %d with reliefs, %d spokes, pour %.1f mm2, islands removed %d, "
                "small %d, disconnected %d\n",
                gnd_pads, r.thermal_pad_count, spokes, static_cast<double>(r.total_pour_area_nm2) / 1e12,
                r.isolated_islands_removed, r.small_regions_removed, r.disconnected_gnd_pad_count);
    for (const auto& n : r.disconnected_gnd_pad_names) std::printf("    disconnected: %s\n", n.c_str());
    CHECK(gnd_pads >= 4 && r.thermal_pads.size() == gnd_pads);  // every GND pin gets a relief (gap)
    CHECK(r.disconnected_gnd_pad_count == 0);
    CHECK(r.thermal_pad_count >= static_cast<int>(gnd_pads) - 2);
    // No starved relief: two spokes at least, or a solid joint.
    for (const auto& t : r.thermal_pads) CHECK(t.solid ? t.spokes.empty() : std::ranges::count_if(t.spokes, &pcb::plane::ThermalSpoke::firm) >= 2);
    // Every relief is geometrically valid, and every missing spoke is
    // justified: no pour square on that axis within the spoke's reach (the
    // pad is fenced in by signal copper, e.g. C2-2 enclosed by VCC tracks;
    // such a pad is tied to ground by its routed GND track instead).
    const PourConfig def;
    for (const auto& t : r.thermal_pads) {
        CHECK(t.gap_nm == kLab.thermal_gap && t.spoke_width_nm == kLab.thermal_spoke_width);
        CHECK(t.drill_diameter_nm > 0 && t.pad_diameter_nm > t.drill_diameter_nm);  // annular ring
        const Coord rad = t.pad_diameter_nm / 2;
        for (const int ang : {0, 90, 180, 270}) {
            const bool present = std::ranges::any_of(t.spokes, [&](const auto& sp) { return sp.angle_deg == ang; });
            const Coord ux = ang == 0 ? 1 : ang == 180 ? -1 : 0, uy = ang == 90 ? 1 : ang == 270 ? -1 : 0;
            bool pour_on_axis = false;
            for (Coord d = rad + kLab.thermal_gap; d <= rad + kLab.thermal_gap + def.max_spoke_reach_nm; d += r.raster.step / 2)
                pour_on_axis |= filled_at(r, {t.center_nm.x + ux * d, t.center_nm.y + uy * d});
            if (!present && pour_on_axis)  // omitted although pour is there: must be a clearance conflict
                std::printf("    %s-%d %d deg: omitted for clearance\n", t.component_ref.c_str(), t.pin_number, ang);
            if (present) CHECK(pour_on_axis);
        }
    }
    CHECK(r.total_pour_area_nm2 > 0);

    // Positive margins from all signal copper, keepouts and the edge.
    const Coord hw = (kLab.track_width + 1) / 2;
    double sig = 1e18, ko = 1e18, gap = 1e18, spoke = 1e18;
    for (const Pad& p : b.pads()) {
        const Disk d = std::get<Disk>(p.shape);
        const PourCutout shape = capsule(d.center, d.center, d.radius);
        const bool is_gnd = p.net.valid() && static_cast<std::int64_t>(p.net.index()) == r.ground_net_id;
        const bool solid = std::ranges::any_of(r.thermal_pads, [&](const auto& t) { return t.solid && t.center_nm == d.center; });
        if (is_gnd && solid) continue;  // no gap to measure
        if (is_gnd) gap = std::min(gap, fill_margin(r, shape, kLab.thermal_gap));
        else if (!p.net.valid()) ko = std::min(ko, fill_margin(r, shape, kLab.pour_clearance));
        else {
            sig = std::min(sig, fill_margin(r, shape, kLab.pour_clearance));
            for (const auto& t : r.thermal_pads)
                for (const auto& sp : t.spokes) {
                    // Spoke rectangle vs foreign pad: distance of the centre line.
                    const PourCutout line = capsule(sp.start_nm, sp.end_nm, 0);
                    double dmin = 1e18;
                    for (int k = 0; k <= 100; ++k) {  // sample the pad's circle
                        const double a = 2 * std::acos(-1.0) * k / 100;
                        const Point q{d.center.x + std::llround(d.radius * std::cos(a)), d.center.y + std::llround(d.radius * std::sin(a))};
                        dmin = std::min(dmin, line.distance(q));
                    }
                    spoke = std::min(spoke, dmin - static_cast<double>(sp.width_nm) / 2 - static_cast<double>(kLab.pour_clearance));
                }
        }
    }
    for (const auto& path : routed.bottom_layer_paths) {
        if (path.net_name == r.ground_net_name) continue;
        for (const auto& t : path.tracks)
            for (std::size_t i = 1; i < t.points.size(); ++i) {
                sig = std::min(sig, fill_margin(r, capsule(t.points[i - 1], t.points[i], hw), kLab.pour_clearance));
                for (const auto& tp : r.thermal_pads)
                    for (const auto& sp : tp.spokes) {
                        const double dd = std::min({capsule(t.points[i - 1], t.points[i], 0).distance(sp.start_nm),
                                                    capsule(t.points[i - 1], t.points[i], 0).distance(sp.end_nm),
                                                    capsule(sp.start_nm, sp.end_nm, 0).distance(t.points[i - 1]),
                                                    capsule(sp.start_nm, sp.end_nm, 0).distance(t.points[i])});
                        spoke = std::min(spoke, dd - static_cast<double>(hw) - static_cast<double>(sp.width_nm) / 2 -
                                                    static_cast<double>(kLab.pour_clearance));
                    }
            }
    }
    std::printf("  amplifier margins (mm): signal copper %.3f, keepouts %.3f, thermal gaps %.3f, spokes %.3f\n",
                sig / 1e6, ko / 1e6, gap / 1e6, spoke / 1e6);
    CHECK(sig > 0 && ko > 0 && gap > 0 && spoke >= 0);
    CHECK(inside_boundary(r));
}

}  // namespace

int main() {
    test_thermal_geometry();
    test_clearance_isolation();
    test_island_pruning();
    test_amplifier();
    if (failures == 0) std::printf("ground_pour_test: all checks passed\n");
    else std::printf("%d check(s) failed\n", failures);
    return failures == 0 ? 0 : 1;
}
