// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file wire_jumper.cpp
// @brief Virtual jumper-plane board construction, the two routing passes and
//        jumper extraction / validation (see wire_jumper.hpp).
#include "router/wire_jumper.hpp"

#include <algorithm>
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

}  // namespace pcb::router
