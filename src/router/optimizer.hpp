// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file optimizer.hpp
// @brief Post-route optimizer: cleans up PathFinder's routes without changing
//        the topology of the nets.
//
// Problem solved
//   Grid A* paths are cost-optimal but look "digital": staircases, needless
//   via pairs and sharp 90° corners. This pass straightens and chamfers them,
//   strictly within the clearance rules.
//
// ─── Passes (per route segment, in grid cells) ───────────────────────────────
//   1. Shortcut: for nodes i < j on the same layer, if the canonical octile
//      line i -> j (diagonal + straight, in whichever order fits) is free and
//      cheaper, or of equal cost with fewer bends, it replaces i..j.
//      This removes:
//        • zig-zags / staircases (→↑→↑ becomes ↗↗)
//        • needless vias: an unnecessary pair of layer changes (via cost 20)
//          is bypassed by a line on the original layer, and loops
//          z0 -> z1 -> z0 at the same (x, y) disappear
//   2. Miter: every 90° corner with orthogonal legs becomes two 45° bends with
//      the largest chamfer (≤ max_chamfer cells) the clearance allows.
// Collinear steps are merged at export time (ses::simplify_route).
//
// ─── Safety ──────────────────────────────────────────────────────────────────
// The net is removed from Occupancy before optimisation and re-added after.
// Every new node must be passable (pads/obstacles) and outside other nets'
// halos, and diagonals never cut corners. So the optimizer can never create a
// new clearance violation. The joints of the segments (the start of each
// segment) never move, so the tree stays connected.
//
// Callers / dependencies
//   app/pipeline. Uses Occupancy, SearchCosts, RoutingGrid.
#pragma once

#include "grid/grid_builder.hpp"
#include "router/astar.hpp"
#include "router/occupancy.hpp"
#include "router/route.hpp"

#include <cstddef>

namespace pcb::router {

/// @brief Optimizer tuning.
struct OptimizerOptions {
    int         max_passes  = 3;   ///< shortcut+miter repetitions per segment
    int         window      = 96;  ///< max distance (in nodes) for a shortcut
    int         max_chamfer = 8;   ///< max chamfer length in cells
    SearchCosts costs{};           ///< base costs (ortho/diag/via) for comparisons
};

/// @brief What the optimizer changed.
struct OptimizerStats {
    std::size_t nets            = 0;
    std::size_t shortcuts       = 0;  ///< sub-path replacements
    std::size_t corners_mitered = 0;
    std::size_t vias_before     = 0;
    std::size_t vias_after      = 0;
    double      cost_before     = 0;  ///< sum of base cost (ortho/diag/via)
    double      cost_after      = 0;
};

/// @brief Optimizes every routed net in place.
/// @param rg     Routing grid (passability).
/// @param occ    Occupancy holding all routes of `result` (as left by PathFinder::run()).
/// @param result Routes to improve; updated in place (segments, cells, vias).
/// @param opt    Options.
/// @return Statistics.
/// @note O(passes · segment_len · window · line_len) per segment in the worst case.
OptimizerStats optimize_routes(const grid::RoutingGrid& rg, Occupancy& occ, RouteResult& result,
                               const OptimizerOptions& opt = {});

}  // namespace pcb::router
