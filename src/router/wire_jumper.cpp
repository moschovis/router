// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file wire_jumper.cpp
// @brief Virtual jumper-plane board construction, the two routing passes and
//        jumper extraction / validation (see wire_jumper.hpp).
#include "router/wire_jumper.hpp"

#include <algorithm>
#include <array>
#include <cstdio>
#include <cmath>
#include <cstdlib>
#include <stdexcept>
#include <utility>

namespace pcb::router {

namespace {

/// Router grid for snapped jumpers: 2.54 mm / 20, so the 2.54 mm lattice is
/// a subset of the router's nodes and jumper holes land on it exactly.
constexpr std::int64_t kSnappedGridStepNm = 127'000;

[[nodiscard]] bool is_keepout(const Pad& p) { return p.pin.component.starts_with("KEEPOUT"); }

[[nodiscard]] std::int64_t copper_length(const RoutePath& p, LayerId copper) {
    double len = 0;
    for (const TrackPolyline& t : p.tracks) {
        if (t.layer != copper) continue;
        for (std::size_t i = 1; i < t.points.size(); ++i)
            len += std::sqrt(static_cast<double>(dist2(t.points[i - 1], t.points[i])));
    }
    return std::llround(len);
}

/// @brief Fills the common result fields from a routing run.
void take_routing(JumperRoutingResult& out, RoutingResult r, LayerId copper) {
    out.unrouted_net_names = r.unrouted_net_names;
    out.raw_paths = r.routed_paths;
    for (const RoutePath& p : r.routed_paths) out.total_wirelength_nm += copper_length(p, copper);
    out.routing = std::move(r);
}

}  // namespace

Board WireJumperSynthesizer::make_jumper_board(const placer::PlacedBoard& placed, const footprint::DesignRules& rules,
                                               const JumperConfig& config, std::int64_t grid_step_nm) {
    // Start from the canonical 1-layer conversion: same nets (same order and
    // ids), same pads, same keepouts and drills — only the layer stack differs.
    const Board src = BoardBridge::to_board(placed, rules, 1, grid_step_nm);

    DesignRules r = src.rules();
    r.via_diameter = rules.min_pad_diameter;  // a jumper hole gets a normal THT land
    r.via_drill = config.drill_diameter_nm;
    Board b{src.outline(), r};
    b.add_layer("JMP.H", Direction::Horizontal);  // kJumperPlaneH
    b.add_layer("B.Cu", Direction::Any);          // kJumperCopper
    b.add_layer("JMP.V", Direction::Vertical);    // kJumperPlaneV
    for (const Net& n : src.nets()) (void)b.add_net(n.name());

    const LayerMask copper = LayerMask::single(LayerId{kJumperCopper});
    LayerMask planes;
    planes.set(LayerId{kJumperPlaneH});
    planes.set(LayerId{kJumperPlaneV});
    const LayerMask all = LayerMask::first_n(3);

    b.reserve(src.net_count(), 2 * src.pad_count() + placed.components.size());
    for (const Pad& sp : src.pads()) {
        Pad p = sp;
        if (is_keepout(sp)) {
            p.layers = all;  // mechanical keepouts block wires and copper alike
            b.add_pad(std::move(p));
            continue;
        }
        p.layers = copper;  // real pads: B.Cu only, so jumpers never start in a lead hole
        b.add_pad(std::move(p));
        // ... but a lead sticks out of every hole on the component side: a
        // bare jumper wire must not touch it.
        Pad block;
        block.pin = {"~JMPBLOCK~" + sp.pin.component, sp.pin.name};
        block.position = sp.position;
        block.shape = sp.shape;
        block.layers = planes;
        block.plated = false;
        b.add_pad(std::move(block));
    }
    // Optional: component bodies block jumper wires too (see header).
    for (const placer::PlacedComponent& c : placed.components) {
        if (!config.block_component_bodies) break;
        const auto& fp = c.footprint();
        const Box local = placer::rotate_box(fp.body, placer::to_footprint_rotation(c.rotation));
        Pad body;
        body.pin = {"~JMPBODY~" + c.component.ref, "1"};
        body.position = c.origin;
        body.shape = Box{local.min + c.origin, local.max + c.origin};
        body.layers = planes;
        body.plated = false;
        b.add_pad(std::move(body));
    }
    return b;
}

JumperRoutingResult WireJumperSynthesizer::plan_jumpers(const placer::PlacedBoard& placed,
                                                        const footprint::DesignRules& rules,
                                                        const JumperConfig& config) {
    if (config.min_span_nm <= 0 || config.max_span_nm < config.min_span_nm)
        throw std::invalid_argument("WireJumperSynthesizer: need 0 < min_span_nm <= max_span_nm");
    if (config.drill_diameter_nm <= 0) throw std::invalid_argument("WireJumperSynthesizer: drill must be positive");
    if (config.planar_max_iterations < 1 || config.max_iterations < 1)
        throw std::invalid_argument("WireJumperSynthesizer: iteration caps must be >= 1");

    JumperRoutingResult out;

    // -- 1. Planar attempt ---------------------------------------------------------
    RoutingConfig planar_cfg;
    planar_cfg.max_iterations = config.planar_max_iterations;
    RoutingResult planar = BoardBridge::route(placed, rules, 1, planar_cfg);
    if (planar.success) {
        out.success = out.planar_success = true;
        take_routing(out, std::move(planar), LayerId{0});
        return out;
    }

    // -- 2. Virtual jumper planes ------------------------------------------------------
    out.used_jumper_pass = true;
    RoutingConfig cfg;
    cfg.max_iterations = config.max_iterations;
    cfg.grid_step_nm = config.snap_to_grid ? kSnappedGridStepNm : kDefaultRoutingGridStepNm;
    cfg.via_lattice_nm = config.snap_to_grid ? placer::kPlacementPitch : 0;
    cfg.via_cost = config.jumper_cost;
    cfg.forbid_wrong_way = true;  // jumper planes: straight runs only (infinite turn cost)
    cfg.escape_radius = 0;        // ... including next to pins, where the bias is normally waived
    RoutingResult routed = BoardBridge::route_board(make_jumper_board(placed, rules, config, cfg.grid_step_nm), cfg);

    // -- 3. Extract and validate jumper spans ------------------------------------------
    int next_ref = 1;
    for (const RoutePath& p : routed.routed_paths) {
        for (const TrackPolyline& t : p.tracks) {
            const std::uint8_t z = static_cast<std::uint8_t>(t.layer.index());
            if (z != kJumperPlaneH && z != kJumperPlaneV) continue;
            WireJumper j;
            j.net_name = p.net_name;
            j.net_id = static_cast<std::int64_t>(p.net.index());
            j.pad1 = t.points.front();
            j.pad2 = t.points.back();
            const std::int64_t dx = std::llabs(j.pad2.x - j.pad1.x), dy = std::llabs(j.pad2.y - j.pad1.y);
            j.is_horizontal = dy == 0;
            j.length_nm = dx + dy;
            j.drill_diameter_nm = config.drill_diameter_nm;
            j.pad_diameter_nm = rules.min_pad_diameter;

            std::string why;
            if (t.points.size() != 2) why = "has " + std::to_string(t.points.size() - 2) + " turn(s)";
            else if (dx != 0 && dy != 0) why = "not axis-aligned";
            else if (j.is_horizontal != (z == kJumperPlaneH)) why = "runs against its plane's direction";
            else if (j.length_nm < config.min_span_nm) why = "span below minimum";
            else if (j.length_nm > config.max_span_nm) why = "span above maximum";
            else if (config.snap_to_grid && (j.pad1.x % placer::kPlacementPitch != 0 ||
                                             j.pad1.y % placer::kPlacementPitch != 0 ||
                                             j.pad2.x % placer::kPlacementPitch != 0 ||
                                             j.pad2.y % placer::kPlacementPitch != 0))
                why = "hole off the 2.54 mm grid";

            if (why.empty()) {
                j.ref = "JMP" + std::to_string(next_ref++);
                out.total_jumper_length_nm += j.length_nm;
                out.jumpers.push_back(std::move(j));
            } else {
                out.rejection_reasons.push_back(j.net_name + ": " + why);
                out.rejected_jumpers.push_back(std::move(j));
            }
        }
    }

    const bool routed_ok = routed.success;
    take_routing(out, std::move(routed), LayerId{kJumperCopper});
    for (const WireJumper& j : out.rejected_jumpers) out.unrouted_net_names.push_back(j.net_name);
    std::ranges::sort(out.unrouted_net_names);
    out.unrouted_net_names.erase(std::unique(out.unrouted_net_names.begin(), out.unrouted_net_names.end()),
                                 out.unrouted_net_names.end());
    out.unrouted_net_count = static_cast<int>(out.unrouted_net_names.size());
    out.success = routed_ok && out.rejected_jumpers.empty();
    return out;
}

// ---------------------------------------------------------------------------
// Physical synthesis
// ---------------------------------------------------------------------------

namespace {

/// @brief Euclidean distance from p to segment [a, b] (nm, double).
[[nodiscard]] double point_segment(Point p, Point a, Point b) {
    const double ax = static_cast<double>(a.x), ay = static_cast<double>(a.y);
    const double dx = static_cast<double>(b.x) - ax, dy = static_cast<double>(b.y) - ay;
    const double px = static_cast<double>(p.x) - ax, py = static_cast<double>(p.y) - ay;
    const double l2 = dx * dx + dy * dy;
    const double t = l2 == 0 ? 0.0 : std::clamp((px * dx + py * dy) / l2, 0.0, 1.0);
    return std::hypot(px - t * dx, py - t * dy);
}

[[nodiscard]] double pad_radius(const Pad& p) {
    if (const Disk* d = std::get_if<Disk>(&p.shape)) return static_cast<double>(d->radius);
    const Box bb = p.bbox();  // conservative for rectangles: half diagonal
    return 0.5 * std::hypot(static_cast<double>(bb.width()), static_cast<double>(bb.height()));
}

[[nodiscard]] std::string mm(double nm) {
    char buf[32];
    std::snprintf(buf, sizeof buf, "%.3f", nm / 1e6);
    return buf;
}

/// @brief B.Cu tracks of `src` (layer `from`) relabelled onto the physical
///        board's single layer, with net ids re-resolved by name and track
///        ends inside a same-net pad pulled to its centre (see header c).
[[nodiscard]] std::vector<RoutePath> flatten(const std::vector<RoutePath>& src, LayerId from, const Board& phys) {
    std::vector<RoutePath> out;
    out.reserve(src.size());
    for (const RoutePath& p : src) {
        RoutePath q;
        q.net_name = p.net_name;
        q.net = phys.find_net(p.net_name).value_or(NetId::invalid());
        q.conflicted = p.conflicted;
        double len = 0;
        for (const TrackPolyline& t : p.tracks) {
            if (t.layer != from) continue;  // JMP.H / JMP.V: wires, not copper
            TrackPolyline c{LayerId{0}, t.points};
            for (const bool front : {true, false}) {
                const Point end = front ? c.points.front() : c.points.back();
                for (const Pad& pad : phys.pads_of(q.net)) {
                    const Disk* d = std::get_if<Disk>(&pad.shape);
                    if (d == nullptr || pad.position == end || !d->contains(end)) continue;
                    if (front) c.points.insert(c.points.begin(), pad.position);
                    else c.points.push_back(pad.position);
                    break;
                }
            }
            for (std::size_t i = 1; i < c.points.size(); ++i)
                len += std::sqrt(static_cast<double>(dist2(c.points[i - 1], c.points[i])));
            q.tracks.push_back(std::move(c));
        }
        q.length_nm = std::llround(len);
        out.push_back(std::move(q));
    }
    return out;
}

/// @brief Clearance check of one prospective jumper land (see header d).
/// @return Empty if legal, otherwise the first violation, human-readable.
[[nodiscard]] std::string check_land(Point c, Coord radius, NetId net, const Board& phys,
                                     const std::vector<RoutePath>& bottom) {
    const DesignRules& r = phys.rules();
    const double rad = static_cast<double>(radius), cl = static_cast<double>(r.clearance);
    const double w2 = static_cast<double>(r.track_width) / 2.0;
    const Box& o = phys.outline();
    const double edge = static_cast<double>(std::min({c.x - o.min.x, o.max.x - c.x, c.y - o.min.y, o.max.y - c.y}));
    if (edge < rad + static_cast<double>(r.edge_clearance))
        return "land " + mm(rad - edge) + " mm too close to the board edge";

    for (const Pad& p : phys.pads()) {
        if (p.net.valid() && p.net == net) continue;
        const double d = std::sqrt(static_cast<double>(dist2(c, p.position)));
        const bool keepout = is_keepout(p);
        // Keepouts are mechanical: no overlap. Copper pads: full clearance.
        const double need = rad + pad_radius(p) + (keepout ? 0.0 : cl);
        if (d < need)
            return (keepout ? "enters keepout " : "clearance to pad ") + p.pin.component + "-" + p.pin.name + ": " +
                   mm(d - rad - pad_radius(p)) + " mm < " + mm(keepout ? 0.0 : cl) + " mm";
    }
    for (const RoutePath& t : bottom) {
        if (t.net == net) continue;
        for (const TrackPolyline& pl : t.tracks)
            for (std::size_t i = 1; i < pl.points.size(); ++i) {
                const double d = point_segment(c, pl.points[i - 1], pl.points[i]);
                if (d < rad + w2 + cl)
                    return "clearance to net " + t.net_name + " track: " + mm(d - rad - w2) + " mm < " + mm(cl) + " mm";
            }
    }
    return {};
}

}  // namespace

JumperRoutingResult WireJumperSynthesizer::insert_jumper_pads(const placer::PlacedBoard& placed,
                                                              const footprint::DesignRules& rules,
                                                              const JumperConfig& config, JumperRoutingResult plan) {
    JumperRoutingResult out = std::move(plan);
    // a) The real single-sided board.
    out.physical_board = BoardBridge::to_board(placed, rules, 1);
    Board& phys = out.physical_board;
    // c) Copper flattening (before the DRC, which checks lands against it).
    const LayerId copper{out.used_jumper_pass ? kJumperCopper : std::uint8_t{0}};
    out.bottom_layer_paths = flatten(out.raw_paths, copper, phys);

    // b) + d) Lands, checked one jumper at a time against everything already
    //         on the board (component pads, keepouts, accepted jumper lands).
    const Coord radius = (rules.min_pad_diameter + 1) / 2;
    const LayerMask all = LayerMask::first_n(phys.layer_count());
    std::vector<WireJumper> accepted;
    for (WireJumper& j : out.jumpers) {
        const NetId net = phys.find_net(j.net_name).value_or(NetId::invalid());
        std::string why;
        std::array<bool, 2> exists{};  // a same-net land already at this hole (shared)
        const std::array<Point, 2> ends{j.pad1, j.pad2};
        for (int e = 0; e < 2 && why.empty(); ++e) {
            for (const Pad& p : phys.pads_of(net))
                if (p.position == ends[e] && p.pin.component.starts_with("JMP")) exists[e] = true;
            if (exists[e]) continue;
            if (std::string v = check_land(ends[e], radius, net, phys, out.bottom_layer_paths); !v.empty())
                why = j.ref + "-" + std::to_string(e + 1) + " " + v;
        }
        if (!net.valid()) why = j.ref + ": net " + j.net_name + " not on the board";
        if (!why.empty()) {
            out.rejection_reasons.push_back(j.net_name + ": " + why);
            out.rejected_jumpers.push_back(std::move(j));
            continue;
        }
        for (int e = 0; e < 2; ++e) {
            if (exists[e]) continue;
            Pad pad;
            pad.pin = {j.ref, std::to_string(e + 1)};
            pad.position = ends[e];
            pad.shape = Disk{ends[e], radius};
            pad.layers = all;
            pad.drill = config.drill_diameter_nm;
            pad.plated = true;  // standard THT eyelet, soldered from B.Cu
            pad.net = net;
            phys.add_pad(std::move(pad));
            ++out.jumper_pad_count;
        }
        accepted.push_back(std::move(j));
    }
    out.jumpers = std::move(accepted);

    // e) Metrics.
    out.total_wirelength_nm = 0;
    for (const RoutePath& p : out.bottom_layer_paths) out.total_wirelength_nm += p.length_nm;
    out.total_jumper_length_nm = 0;
    for (const WireJumper& j : out.jumpers) out.total_jumper_length_nm += j.length_nm;
    for (const WireJumper& j : out.rejected_jumpers) out.unrouted_net_names.push_back(j.net_name);
    std::ranges::sort(out.unrouted_net_names);
    out.unrouted_net_names.erase(std::unique(out.unrouted_net_names.begin(), out.unrouted_net_names.end()),
                                 out.unrouted_net_names.end());
    out.unrouted_net_count = static_cast<int>(out.unrouted_net_names.size());
    out.success = out.routing.success && out.rejected_jumpers.empty();
    out.physical = true;
    return out;
}

JumperRoutingResult WireJumperSynthesizer::route_with_jumpers(const placer::PlacedBoard& placed,
                                                              const footprint::DesignRules& rules,
                                                              const JumperConfig& config) {
    return insert_jumper_pads(placed, rules, config, plan_jumpers(placed, rules, config));
}

}  // namespace pcb::router
