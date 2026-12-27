// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file board_bridge.cpp
// @brief PlacedBoard -> Board conversion, obstacle verification and the
//        grid -> PathFinder -> optimiser orchestration (see board_bridge.hpp).
#include "router/board_bridge.hpp"

#include "footprint/footprint_db.hpp"
#include "router/pathfinder.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <unordered_map>
#include <utility>

namespace pcb::router {

namespace {

using Clock = std::chrono::steady_clock;

[[nodiscard]] double ms_since(Clock::time_point t0) {
    return std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
}

/// @brief ⌈d/2⌉: a radius that never under-states the copper.
[[nodiscard]] constexpr Coord half_up(Coord d) noexcept { return (d + 1) / 2; }

/// @return true if the part's placement turns its lands by 90° (x <-> y).
[[nodiscard]] bool placed_swaps_axes(const placer::PlacedComponent& c) noexcept {
    return footprint::swaps_axes(placer::to_footprint_rotation(c.rotation));
}

/// @brief Layer names/directions: 1 -> B.Cu; n -> F.Cu, In1.Cu.., B.Cu.
void add_layers(Board& b, int n) {
    if (n == 1) {
        b.add_layer("B.Cu", Direction::Any);
        return;
    }
    for (int i = 0; i < n; ++i) {
        std::string name = i == 0 ? "F.Cu" : i == n - 1 ? "B.Cu" : "In" + std::to_string(i) + ".Cu";
        b.add_layer(std::move(name), i % 2 == 0 ? Direction::Horizontal : Direction::Vertical);
    }
}

/// @brief Cell chain -> corner-only polylines + via centres. Consecutive steps
///        in the same direction are merged; a layer change ends the polyline
///        and is a via unless it happens inside a through-hole pin of the net
///        (the plated hole already connects the layers). O(route cells).
RoutePath to_path(const grid::RoutingGrid& rg, const NetRoute& r) {
    const grid::Grid3D& g = rg.grid;
    RoutePath out;
    out.net = r.net;
    double length = 0;
    for (const auto& seg : r.segments) {
        if (seg.empty()) continue;
        TrackPolyline cur{g.pos(seg[0]).layer, {rg.xf.to_nm(g.pos(seg[0]))}};
        int dir_x = 0, dir_y = 0;
        const auto flush = [&] {
            if (cur.points.size() >= 2) {
                for (std::size_t i = 1; i < cur.points.size(); ++i)
                    length += std::sqrt(static_cast<double>(dist2(cur.points[i - 1], cur.points[i])));
                out.tracks.push_back(std::move(cur));
            }
            cur = TrackPolyline{};
        };
        for (std::size_t k = 1; k < seg.size(); ++k) {
            const grid::GridPos p = g.pos(seg[k - 1]), q = g.pos(seg[k]);
            const Point qn = rg.xf.to_nm(q);
            if (p.layer != q.layer) {
                if (!through_pin_hop(g, seg[k - 1], seg[k], r.net)) out.vias.push_back(qn);
                flush();
                cur = TrackPolyline{q.layer, {qn}};
                dir_x = dir_y = 0;
                continue;
            }
            const int dx = q.x - p.x, dy = q.y - p.y;
            if (dx == dir_x && dy == dir_y && cur.points.size() >= 2) cur.points.back() = qn;  // collinear: extend
            else cur.points.push_back(qn);
            dir_x = dx;
            dir_y = dy;
        }
        flush();
    }
    std::ranges::sort(out.vias);
    out.vias.erase(std::unique(out.vias.begin(), out.vias.end()), out.vias.end());
    out.length_nm = std::llround(length);
    return out;
}

}  // namespace

// ---------------------------------------------------------------------------
// Conversion
// ---------------------------------------------------------------------------

Board BoardBridge::to_board(const placer::PlacedBoard& placed, const footprint::DesignRules& rules,
                            int layer_count, std::int64_t grid_step_nm) {
    if (layer_count < 1 || static_cast<std::size_t>(layer_count) > LayerMask::kMaxLayers)
        throw std::invalid_argument("BoardBridge: layer_count must be 1.." + std::to_string(LayerMask::kMaxLayers));
    if (grid_step_nm <= 0) throw std::invalid_argument("BoardBridge: grid step must be positive");

    // Same frame, same unit: the outline is the placer's board rectangle as is.
    Board b{Box{{0, 0}, {placed.width_nm, placed.height_nm}}, rules.to_board_rules(grid_step_nm)};
    add_layers(b, layer_count);
    const LayerMask all = LayerMask::first_n(static_cast<std::size_t>(layer_count));

    std::size_t pad_total = placed.keepouts.size();
    for (const auto& c : placed.components) pad_total += c.footprint().pads.size();
    b.reserve(placed.net_names.size(), pad_total);

    // spice net -> board net, created on first use (deterministic order).
    std::unordered_map<spice::NetId, NetId> net_map;
    const auto board_net = [&](spice::NetId sn) {
        auto it = net_map.find(sn);
        if (it == net_map.end()) it = net_map.emplace(sn, b.add_net(placed.net_name(sn))).first;
        return it->second;
    };

    // SMD mount layer: index 0 in both stacks — F.Cu of a 2-layer board,
    // B.Cu (the only copper) of a 1-layer board; see add_layers().
    const LayerMask smd_layer = LayerMask::single(LayerId::from_index(0));

    for (const placer::PlacedComponent& c : placed.components) {
        const footprint::FootprintDef& fp = c.footprint();
        const std::vector<Point> pos = c.absolute_pad_positions();
        const bool swap_wh = placed_swaps_axes(c);
        for (std::size_t i = 0; i < fp.pads.size(); ++i) {
            const footprint::PadDef& pd = fp.pads[i];
            Pad pad;
            pad.pin = {c.component.ref, std::to_string(pd.pin)};
            pad.position = pos[i];  // verbatim: no rounding between placer and router
            pad.layers = all;
            pad.drill = pd.drill;
            if (pd.is_smd()) {
                // Rectangular land on one layer, no hole: never inflated by
                // min_pad_diameter (a THT annular-ring rule).
                const Coord w = swap_wh ? pd.height_nm : pd.width_nm;
                const Coord h = swap_wh ? pd.width_nm : pd.height_nm;
                pad.shape = Box::centered(pos[i], w, h);
                pad.layers = smd_layer;
                pad.drill = 0;
                const spice::NetId sn = c.component.net_of_pad(pd.pin);
                if (sn.valid()) pad.net = board_net(sn);
            } else if (pd.plated) {
                // The copper actually manufactured (pads grow under LabDIY).
                pad.shape = Disk{pos[i], half_up(footprint::effective_pad_diameter(pd, rules))};
                const spice::NetId sn = c.component.net_of_pad(pd.pin);
                if (sn.valid()) pad.net = board_net(sn);
            } else {
                pad.shape = Disk{pos[i], half_up(pd.drill)};  // NPTH: obstacle, no net
                pad.plated = false;
            }
            b.add_pad(std::move(pad));
        }
    }

    // Keepouts: netless round pads on every layer -> Obstacle in the grid.
    // The first mounting_hole_count are M3 corner holes: they also carry the
    // real 3.20 mm non-plated drill, so fabrication outputs get drill hits.
    // The keepout disk (6.00 mm) stays the obstacle shape: it covers the
    // screw head / washer, not just the hole.
    for (std::size_t k = 0; k < placed.keepouts.size(); ++k) {
        const Circle<std::int64_t>& ko = placed.keepouts[k];
        Pad pad;
        pad.pin = {"KEEPOUT" + std::to_string(k + 1), "1"};
        pad.position = ko.center;
        pad.shape = Disk{ko.center, ko.radius};
        pad.layers = all;
        pad.plated = false;
        pad.drill = k < placed.mounting_hole_count ? placer::kMountingHoleDrillNm : 0;
        b.add_pad(std::move(pad));
    }
    return b;
}

// ---------------------------------------------------------------------------
// Verification
// ---------------------------------------------------------------------------

bool BoardBridge::verify_obstacles(const Board& board, const grid::RoutingGrid& rg) {
    const grid::Grid3D& g = rg.grid;
    const auto blocked_all_layers = [&](Wide x, Wide y, LayerMask layers) {
        for (std::uint32_t z = 0; z < g.layers(); ++z) {
            const LayerId l = LayerId::from_index(z);
            if (!layers.test(l)) continue;
            const grid::GridCell& c =
                g.at(grid::GridPos{static_cast<std::int32_t>(x), static_cast<std::int32_t>(y), l});
            // Exemption: the access node of a CONNECTED pad is always left open
            // by the grid builder (it is the pad's own copper, the place where
            // its net's route starts), even if a keepout overlaps the pad.
            // Such a pin is then walled in and its net reported unroutable.
            const bool pin_access = c.has(grid::CellFlag::Pin) && c.owner.valid();
            if (!c.has(grid::CellFlag::Obstacle) && !pin_access) return false;
        }
        return true;
    };

    // 1. Netless round pads (keepouts, unconnected pads): every node centre
    //    inside the disk. Scan only the disk's bounding cell range.
    for (const Pad& p : board.pads()) {
        if (p.net.valid()) continue;
        const Disk* d = std::get_if<Disk>(&p.shape);
        if (d == nullptr) continue;
        const grid::CellRange cr = grid::GridBuilder::cover(rg.xf, g, d->bbox(), 0);
        for (Wide y = cr.y0; y <= cr.y1; ++y)
            for (Wide x = cr.x0; x <= cr.x1; ++x) {
                const Point c{rg.xf.to_nm_x(x), rg.xf.to_nm_y(y)};
                if (d->contains(c) && !blocked_all_layers(x, y, p.layers)) return false;
            }
    }

    // 2. Edge band: nodes strictly closer than the track margin to the
    //    (rectangular) outline. Only rectangles are produced by the bridge.
    const Coord m = grid::GridBuilder::edge_track_margin(board.rules(), rg.xf.step());
    const Box& o = board.outline();
    const LayerMask all = LayerMask::first_n(g.layers());
    for (Wide y = 0; y < g.height(); ++y)
        for (Wide x = 0; x < g.width(); ++x) {
            const Coord nx = rg.xf.to_nm_x(x), ny = rg.xf.to_nm_y(y);
            const Coord d = std::min({nx - o.min.x, o.max.x - nx, ny - o.min.y, o.max.y - ny});
            if (d < m && !blocked_all_layers(x, y, all)) return false;
        }
    return true;
}

// ---------------------------------------------------------------------------
// Routing pipeline
// ---------------------------------------------------------------------------

RoutingResult BoardBridge::route(const placer::PlacedBoard& placed, const footprint::DesignRules& rules,
                                 int layer_count, const RoutingConfig& config) {
    // 1. Board.
    const auto t0 = Clock::now();
    Board board = to_board(placed, rules, layer_count, config.grid_step_nm);
    const double board_ms = ms_since(t0);
    RoutingResult res = route_board(std::move(board), config);
    res.timing.board_ms = board_ms;
    return res;
}

RoutingResult BoardBridge::route_board(Board board_in, const RoutingConfig& config) {
    if (config.grid_step_nm <= 0) throw std::invalid_argument("BoardBridge: grid step must be positive");
    RoutingResult res;
    res.board = std::move(board_in);
    const Board& board = res.board;

    // 2. Grid (+ 3. verification of the rasterised obstacles).
    auto t0 = Clock::now();
    grid::GridOptions gopt;
    gopt.step = config.grid_step_nm;
    res.grid = grid::GridBuilder{board, gopt}.build();
    res.obstacles_verified = verify_obstacles(board, res.grid);
    if (!res.obstacles_verified)
        throw std::logic_error("BoardBridge: keepouts / edge margin not fully rasterised as obstacles");

    // Via lattice: forbid via centres on every node that is not a multiple of
    // the lattice pitch from the outline origin. Nodes are compared in nm, so
    // this is exact whenever the lattice is a multiple of the grid step
    // (2.54 mm = 20 × 0.127 mm); otherwise only coinciding nodes stay open.
    if (config.via_lattice_nm > 0) {
        grid::Grid3D& g = res.grid.grid;
        const Point o = res.grid.xf.origin();
        for (std::uint32_t y = 0; y < g.height(); ++y)
            for (std::uint32_t x = 0; x < g.width(); ++x) {
                const bool on = (res.grid.xf.to_nm_x(x) - o.x) % config.via_lattice_nm == 0 &&
                                (res.grid.xf.to_nm_y(y) - o.y) % config.via_lattice_nm == 0;
                if (on) continue;
                for (std::uint32_t z = 0; z < g.layers(); ++z)
                    g.at(grid::GridPos{static_cast<std::int32_t>(x), static_cast<std::int32_t>(y),
                                       LayerId::from_index(z)})
                        .set(grid::CellFlag::ViaForbidden);
            }
    }
    res.timing.grid_build_ms = ms_since(t0);

    // 4. Negotiated-congestion routing. PathFinder is bounded by
    //    max_iterations, so a deadlocked topology (typical on 1 layer) ends
    //    with conflicts instead of looping.
    t0 = Clock::now();
    PathFinderOptions popt;
    popt.max_iterations = config.max_iterations;
    popt.costs.wrong_way = config.wrong_way;
    popt.costs.via = config.via_cost;
    popt.costs.escape_radius = config.escape_radius;
    popt.costs.forbid_wrong_way = config.forbid_wrong_way;
    PathFinder pf{board, res.grid, popt};
    res.routes = pf.run();
    res.timing.routing_ms = ms_since(t0);

    // 5. Optimiser: every change is checked against the occupancy, so it
    //    never adds conflicts; it removes detours and miters corners.
    t0 = Clock::now();
    if (config.optimize) {
        OptimizerOptions oopt;
        oopt.costs = pf.costs();  // same layer directions as the A*
        res.optimizer = optimize_routes(res.grid, pf.occupancy(), res.routes, oopt);
    }
    res.timing.optimization_ms = ms_since(t0);

    // 6. Results. A net is "not done" if it has no path, is unrouted, or its
    //    final route still overlaps another net's clearance halo.
    res.iterations = res.routes.iterations;
    res.conflict_cells = res.routes.conflicts;
    res.routable_nets = res.routes.routes.size();
    for (const NetId n : res.routes.unroutable) res.unrouted_net_names.push_back(board.net(n).name());
    for (const NetRoute& r : res.routes.routes) {
        const std::string& name = board.net(r.net).name();
        if (!r.routed) {
            res.unrouted_net_names.push_back(name);
            continue;
        }
        RoutePath path = to_path(res.grid, r);
        path.net_name = name;
        path.conflicted = pf.occupancy().conflicts(r) > 0;
        if (path.conflicted) {
            res.conflicted_net_names.push_back(name);
            res.unrouted_net_names.push_back(name);
        }
        res.total_wirelength_nm += path.length_nm;
        res.via_count += path.vias.size();
        res.routed_paths.push_back(std::move(path));
    }
    for (auto* v : {&res.unrouted_net_names, &res.conflicted_net_names}) {
        std::ranges::sort(*v);
        v->erase(std::unique(v->begin(), v->end()), v->end());
    }
    res.unrouted_net_count = static_cast<int>(res.unrouted_net_names.size());
    res.success = res.routes.success() && res.unrouted_net_count == 0;
    return res;
}

}  // namespace pcb::router
