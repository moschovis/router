// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file route.hpp
// @brief Routing result of one net and of the whole board — the shared
//        vocabulary of PathFinder, Occupancy, the optimizer and the SES exporter.
//
// Conventions
//   Routes are sequences of grid CellIndex values (see grid3d.hpp); converting
//   them to nm wires and vias is the exporter's job. A layer change between
//   two consecutive cells is a via, except inside a through-hole pin of the
//   same net, where the plated hole already connects the layers.
//
// Callers / dependencies
//   router/*, export/ses_exporter, app/pipeline. Depends on grid/grid3d.hpp.
#pragma once

#include "grid/grid3d.hpp"
#include "model/types.hpp"

#include <cstddef>
#include <vector>

namespace pcb::router {

using grid::CellIndex;
using grid::Grid3D;

/// @brief The route of one net: one or more segments (one per pin joined to
///        the tree). Each segment starts at a cell of the already-built tree,
///        so the segments together form a Steiner-like tree over the pins.
struct NetRoute {
    NetId                               net{};
    bool                                routed = false;
    std::vector<std::vector<CellIndex>> segments;
    std::vector<CellIndex>              cells;      ///< unique nodes of all segments (sorted)
    std::vector<CellIndex>              via_cells;  ///< nodes that are vias (on both layers), sorted
    std::size_t                         vias = 0;   ///< number of layer changes that are vias
};

/// @brief Statistics of one PathFinder iteration (convergence diagnostics).
struct IterationStats {
    std::size_t rerouted  = 0;   ///< nets routed in this iteration
    std::size_t conflicts = 0;   ///< nodes in conflict at its end
    std::size_t expanded  = 0;   ///< nodes expanded by A*
    double      ms        = 0;   ///< wall time in milliseconds
};

/// @brief Result of routing the whole board.
struct RouteResult {
    std::vector<NetRoute> routes;          ///< one per routable net
    std::vector<IterationStats> trace;     ///< one per iteration
    int                   iterations = 0;
    std::size_t           conflicts  = 0;  ///< nodes in clearance conflict at the end
    std::vector<NetId>    unroutable;      ///< nets with no path at all
    /// @return true if the board is fully routed with no clearance conflict.
    [[nodiscard]] bool success() const noexcept { return conflicts == 0 && unroutable.empty(); }
};

/// @brief Is the layer change a→b inside a through-hole pin of `net`? Then the
///        plated hole makes the connection and no via is needed. O(1).
[[nodiscard]] bool through_pin_hop(const Grid3D& g, CellIndex a, CellIndex b, NetId net) noexcept;

/// @brief Recomputes cells, via_cells and vias from r.segments.
/// @note O(n log n) in the number of segment cells (sort + unique).
void finalize_route(const Grid3D& g, NetRoute& r);

}  // namespace pcb::router
