// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file board_bridge.hpp
// @brief Bridge from the auto-placer's PlacedBoard to the grid router
//        (Phase 4A): board conversion + one-call routing pipeline.
//
// Problem solved
//   The LTspice pipeline (Phases 1–3) ends in a placer::PlacedBoard; the
//   router (pre-existing, built for KiCad DSN files) consumes a pcb::Board.
//   This file converts one into the other without loss and runs grid build ->
//   PathFinder -> optimiser, returning routes as nm polylines plus metrics.
//
// Coordinate mapping (exact — no rounding anywhere in the conversion)
//   * Both sides use integer nm with y UP. The placer's board frame (origin at
//     the lower-left corner, [0, W] × [0, H]) becomes the Board outline
//     Box{(0, 0), (W, H)} unchanged; pad centres are copied verbatim from
//     PlacedComponent::absolute_pad_positions().
//   * The router then rasterises onto its own grid, origin at the outline's
//     lower-left corner, default step 0.127 mm (Phase 6B; 0.1 mm before).
//     0.127 mm = 2.54 mm / 20 = 1.27 mm / 10, so every THT pad and every
//     SOIC land along its pin row sits EXACTLY on a node, and so does the
//     midpoint between two neighbours (1.27 / 2 = 0.635 mm = 5 steps): the
//     one track that fits between two lands runs on a node line. The SOIC
//     row span (5.40 mm = 42.52 steps) is off-grid; there the access node
//     (the nearest node) is ≤ 0.0635 mm from the centre, well inside the
//     1.55 mm long land.
//
// Element mapping
//   * Layers: 1 -> "B.Cu" (single-sided THT: copper on the solder side, no
//     preferred direction). n ≥ 2 -> "F.Cu", "In1.Cu", ..., "B.Cu", with
//     alternating preferred directions (F.Cu horizontal), like the DSN parser.
//   * Pads: one pcb::Pad per footprint pad, keyed "<ref>-<pad number>",
//     round (Disk) with the *effective* (manufactured) diameter —
//     footprint::effective_pad_diameter(), e.g. 1.6 mm pads grow to 1.8 mm
//     under LabDIY — drilled, on ALL layers (through-hole), assigned to the
//     pad's net. Unconnected pads get no net: the grid builder turns them
//     into obstacles. Non-plated holes become netless obstacles of the drill
//     size.
//   * SMD pads (Phase 6B): a Box land of the rotated width × height (90°
//     swaps them), drill 0, on ONE layer — F.Cu (layer 0) on a 2-layer
//     board, B.Cu (layer 0, the only copper) on a 1-layer board. The grid
//     builder then marks core + clearance only on that layer, so tracks on
//     the other layer pass under the part, and a layer change on the land is
//     a real via (route.cpp's through_pin_hop needs ThroughHole on BOTH layers).
//     Access: the land's nearest node gets the pad's net and loses Obstacle.
//     It never lies in a neighbour's clearance zone: with lands 1.27 mm
//     apart and 0.30 mm half-height, a neighbour's zone reaches 0.30 +
//     clearance + ⌈w/2⌉ = 0.625 mm (FabHouse) or 1.10 mm (LabDIY) from its
//     centre, short of 1.27 − 0.0635 mm, so opening the access node never
//     clears foreign clearance.
//   * Nets: one pcb::Net per distinct connected spice net, named from
//     PlacedBoard::net_names, in order of first appearance (deterministic).
//   * Keepouts (M3 corner + user circles): netless, non-plated round "pads"
//     on all layers ("KEEPOUT<n>-1"); the M3 corner ones carry the real
//     3.20 mm drill (PlacedBoard::mounting_hole_count). The grid builder rasterises netless pads as
//     Obstacle, dilated by clearance + ½ track width, on every layer — exactly
//     the semantics of a mechanical keepout — with no change to the router.
//
// Callers / dependencies
//   tests/router_bridge_test, future pipeline (LTspice -> SES) and GUI.
//   Depends on placer/placer_types, footprint/*, model/board, grid/*,
//   router/pathfinder, router/optimizer.
#pragma once

#include "footprint/design_rules.hpp"
#include "grid/grid_builder.hpp"
#include "model/board.hpp"
#include "placer/placer_types.hpp"
#include "router/optimizer.hpp"
#include "router/route.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace pcb::router {

/// Default router grid step: 0.127 mm = 0.1" / 20 (divides 2.54 and 1.27 mm).
inline constexpr std::int64_t kDefaultRoutingGridStepNm = 127'000;

/// @brief Router settings for BoardBridge::route().
struct RoutingConfig {
    int          max_iterations = 50;     ///< PathFinder iteration cap (terminates on deadlock)
    float        wrong_way      = 1.25f;  ///< layer direction bias (1 = none)
    float        via_cost       = 20.0f;  ///< via cost in grid steps of track
    bool         optimize       = true;   ///< shortcut + miter post-pass
    std::int64_t grid_step_nm   = kDefaultRoutingGridStepNm;
    /// Pin-escape radius in cells (SearchCosts::escape_radius): near a pin
    /// the direction bias is waived. 0 disables it (needed when the bias is
    /// used as a hard constraint, e.g. straight-only jumper planes).
    std::int32_t escape_radius  = 4;
    /// If > 0, vias may only be centred on nodes at multiples of this pitch
    /// (nm) from the outline origin, e.g. 2.54 mm for hand-drilled jumper
    /// holes on the THT grid. 0 = anywhere the grid builder allows.
    std::int64_t via_lattice_nm = 0;
    /// Hard layer-direction constraint (SearchCosts::forbid_wrong_way).
    bool         forbid_wrong_way = false;
};

/// @brief One straight-segment polyline of track on one layer (nm, corners only).
struct TrackPolyline {
    LayerId            layer{};
    std::vector<Point> points;  ///< ≥ 2 points, board frame (nm)
};

/// @brief The physical route of one net.
struct RoutePath {
    NetId                      net{};          ///< board-level net id
    std::string                net_name;
    std::vector<TrackPolyline> tracks;
    std::vector<Point>         vias;           ///< unique via centres (nm)
    std::int64_t               length_nm = 0;  ///< total track length (rounded)
    bool                       conflicted = false;  ///< still violates clearance
};

/// @brief Wall time per stage (ms).
struct RoutingTimes {
    double board_ms        = 0;  ///< PlacedBoard -> Board
    double grid_build_ms   = 0;
    double routing_ms      = 0;
    double optimization_ms = 0;
    [[nodiscard]] double total_ms() const noexcept {
        return board_ms + grid_build_ms + routing_ms + optimization_ms;
    }
};

/// @brief Everything a routing run produced.
struct RoutingResult {
    bool                     success = false;      ///< all nets routed, 0 conflicts
    int                      unrouted_net_count = 0;  ///< nets unroutable, unrouted or conflicted
    std::vector<std::string> unrouted_net_names;   ///< sorted; all of the above
    std::vector<std::string> conflicted_net_names; ///< sorted; routed but violating clearance
    std::vector<RoutePath>   routed_paths;         ///< nets with a route (incl. conflicted)
    RoutingTimes             timing;
    std::int64_t             total_wirelength_nm = 0;
    std::size_t              via_count = 0;
    int                      iterations = 0;       ///< PathFinder iterations used
    std::size_t              conflict_cells = 0;   ///< grid nodes in conflict at the end
    std::size_t              routable_nets = 0;    ///< nets with ≥ 2 pads
    bool                     obstacles_verified = false;  ///< see verify_obstacles()

    // Raw artefacts, for DRC, SES export (Phase 4B) and the GUI.
    Board              board;
    grid::RoutingGrid  grid;
    RouteResult        routes;
    OptimizerStats     optimizer;
};

/// @brief Stateless PlacedBoard -> Board converter and routing orchestrator.
class BoardBridge {
public:
    /// @brief Converts a placed board into the router's board model (see the
    ///        file header for the exact mapping). O(pads + keepouts).
    /// @param placed       Placed parts, keepouts and net names.
    /// @param rules        Manufacturing preset -> pcb::DesignRules via
    ///                     rules.to_board_rules(grid_step_nm).
    /// @param layer_count  Copper layers, 1..LayerMask::kMaxLayers.
    /// @param grid_step_nm Router grid step stored in the board rules.
    /// @throws std::invalid_argument for a bad layer count or grid step;
    ///         placer::PlacerError for a part without footprint.
    [[nodiscard]] static Board to_board(const placer::PlacedBoard& placed, const footprint::DesignRules& rules,
                                        int layer_count = 2,
                                        std::int64_t grid_step_nm = kDefaultRoutingGridStepNm);

    /// @brief Full pipeline: to_board -> GridBuilder -> obstacle verification
    ///        -> PathFinder -> optimiser -> polylines and metrics.
    /// @return The result; never throws for unroutable designs (they are
    ///         reported in unrouted_net_names). PathFinder stops after
    ///         config.max_iterations, so deadlocks terminate.
    /// @throws std::invalid_argument / placer::PlacerError as to_board();
    ///         std::logic_error if the grid fails obstacle verification
    ///         (an internal invariant, never expected).
    [[nodiscard]] static RoutingResult route(const placer::PlacedBoard& placed, const footprint::DesignRules& rules,
                                             int layer_count = 2, const RoutingConfig& config = RoutingConfig{});

    /// @brief Routing pipeline on an already-built Board (custom layer stacks,
    ///        e.g. the jumper planes of WireJumperSynthesizer): grid build ->
    ///        obstacle verification -> via lattice -> PathFinder -> optimiser.
    ///        route() is to_board() followed by this. timing.board_ms is 0.
    /// @throws std::invalid_argument for a non-positive grid step;
    ///         std::logic_error as route().
    [[nodiscard]] static RoutingResult route_board(Board board, const RoutingConfig& config = RoutingConfig{});

    /// @brief Checks that the grid blocks what it must, on every layer:
    ///        every node whose centre lies inside a netless round pad
    ///        (keepouts, unconnected pads) and every node closer to the
    ///        outline than GridBuilder::edge_track_margin() is an Obstacle.
    ///        Exempt: access nodes of connected pads (Pin + owner), which the
    ///        grid builder keeps open as route start points even when a
    ///        keepout overlaps the pad.
    /// @return true if all such nodes are blocked. O(keepout area / step² + W·H·L).
    [[nodiscard]] static bool verify_obstacles(const Board& board, const grid::RoutingGrid& rg);
};

}  // namespace pcb::router
