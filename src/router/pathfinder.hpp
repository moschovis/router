// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file pathfinder.hpp
// @brief PathFinder: negotiated-congestion routing (McMurchie & Ebeling 1995).
//
// Problem solved
//   Routing nets one after another is order-dependent: an early net can wall
//   off a later one. PathFinder instead lets nets share resources at first
//   and then makes contested cells progressively more expensive, so nets
//   "negotiate" until every cell (with its clearance halo) has one owner.
//
// ─── Loop ────────────────────────────────────────────────────────────────────
//   iteration 1: route all nets; conflicts are allowed, priced by present
//                congestion.
//   while conflicts remain and iteration < max:
//     • history_cost <- history_cost · history_growth + history_increment on
//       the conflicting nodes (geometric accumulation: nodes that stay in
//       conflict get expensive quickly, so two nets do not swap the same
//       conflict back and forth in consecutive iterations)
//     • present_factor *= present_growth
//     • rip up the conflicting nets and reroute them
// A net without any path is not tried again: other nets only make cells
// expensive, never impassable, so what blocks it are pads and the outline, and
// those do not change. (Each such attempt floods the whole reachable grid, the
// slowest search there is.)
//
// ─── Conflict ────────────────────────────────────────────────────────────────
// Conflict = a node of one net inside another net's clearance halo (see
// Occupancy): track–track, track–via and via–via distances are all checked.
// Clearance to pads is already guaranteed by GridBuilder (owner / ViaForbidden).
//
// Units & conventions: grid cells; costs as in astar.hpp.
//
// Callers / dependencies
//   app/pipeline, tests. Uses AStar, Occupancy, RoutingGrid, Board.
#pragma once

#include "grid/grid_builder.hpp"
#include "model/board.hpp"
#include "router/astar.hpp"
#include "router/occupancy.hpp"
#include "router/route.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace pcb::router {

/// @brief Tuning of the negotiation schedule.
struct PathFinderOptions {
    int           max_iterations    = 50;
    /// present_factor in iteration 1. High (4): already in the first pass nets
    /// avoid the halos of earlier ones, so iteration 1 has few conflicts
    /// (sample.dsn: 2 instead of 5–6 iterations). Sharing cells stays allowed,
    /// so the negotiation works as before.
    float         present_initial   = 4.0f;
    float         present_growth    = 1.6f;   ///< multiplier per iteration
    std::uint16_t history_increment = 1;      ///< history added per conflicting node
    float         history_growth    = 1.4f;   ///< multiplier of existing history (1 = linear)
    SearchCosts   costs{};                    ///< A* move costs
    /// Give up at once if a net cannot be routed at all. For callers that will
    /// retry with other rules and only need a complete result.
    bool          stop_if_unroutable = false;

    /// @brief A slow negotiation for boards on which the default one ends with
    ///        conflicts. The default prices grow about 2.2 times per iteration:
    ///        good for speed, but after some 20 iterations they dwarf the
    ///        length of any detour, and two nets at a bottleneck keep choosing
    ///        the same least bad overlap. Here the present price rises by 5 %
    ///        and the history linearly, so nets that only pass through the
    ///        bottleneck have time to move away. No direction bias and cheap
    ///        vias open more ways round.
    /// @return These options with that schedule and four times the iterations.
    [[nodiscard]] PathFinderOptions patient() const {
        PathFinderOptions o = *this;
        o.max_iterations = 4 * max_iterations;
        o.present_initial = 0.5f;
        o.present_growth = 1.05f;
        o.history_increment = 3;
        o.history_growth = 1.0f;
        o.costs.wrong_way = std::min(o.costs.wrong_way, 1.0f);
        o.costs.via = std::min(o.costs.via, 10.0f);
        return o;
    }
};

/// @brief Negotiated-congestion router over a RoutingGrid.
class PathFinder {
public:
    /// @param board Board (nets, pads, rules, layer directions).
    /// @param rg    Routing grid; its present/history costs are modified,
    ///              owner/flags are kept.
    /// @param opt   Options.
    PathFinder(const Board& board, grid::RoutingGrid& rg, PathFinderOptions opt = {});

    /// @brief Routes every routable net.
    /// @return Routes, per-iteration trace, remaining conflicts, unroutable nets.
    /// @note Each iteration is O(Σ A* cost of rerouted nets) plus O(route
    ///       nodes · stencil) for occupancy updates; there are no full-grid passes.
    [[nodiscard]] RouteResult run();

    /// @return How many nets have a centreline through the cell (after run()).
    [[nodiscard]] std::uint16_t usage(CellIndex c) const noexcept { return occ_.usage(c); }

    /// @brief Clearance state after run(); the optimizer needs it.
    [[nodiscard]] Occupancy&       occupancy() noexcept { return occ_; }
    [[nodiscard]] const Occupancy& occupancy() const noexcept { return occ_; }

    /// @brief Costs used by A* (with the board's layer directions); the
    ///        optimizer must use the same ones.
    [[nodiscard]] const SearchCosts& costs() const noexcept { return opt_.costs; }

private:
    /// @brief Work item: one net and the access cells of each of its pads.
    struct NetTask {
        NetId                               net;
        std::vector<std::vector<CellIndex>> pins;  ///< per pad: access cells (all layers for TH)
    };

    /// @brief Routes one net as a growing tree: repeated multi-source A* from
    ///        the tree to the remaining pins. @return false if a pin is unreachable.
    bool route_net(const NetTask& task, NetRoute& out);

    const Board&              board_;
    grid::RoutingGrid&        rg_;
    PathFinderOptions         opt_;
    AStar                     astar_;
    Occupancy                 occ_;

    // Scratch buffers, reused for every net (no per-net allocation in steady state).
    std::vector<CellIndex>    sources_;
    std::vector<CellIndex>    targets_;
    std::vector<CellIndex>    terminals_;     ///< all pins of the net (pin-escape zones)
    std::size_t               expanded_ = 0;  ///< A* expansions in the current iteration
    std::vector<CellIndex>    path_;
    std::vector<CellIndex>    conflict_cells_;
    std::vector<std::uint8_t> pin_done_;
};

}  // namespace pcb::router
