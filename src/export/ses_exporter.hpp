// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file ses_exporter.hpp
// @brief Writes the routing result as a Specctra Session (.ses) file for
//        KiCad's "File -> Import -> Specctra Session".
//
// Problem solved
//   Closes the round trip KiCad -> DSN -> router -> SES -> KiCad: grid cell
//   chains become polyline wires and vias in KiCad's coordinate system.
//
// ─── Format ──────────────────────────────────────────────────────────────────
//   (session NAME
//     (base_design DESIGN)
//     (placement (resolution um 10))
//     (was_is)
//     (routes
//       (resolution um 10)
//       (parser (string_quote ") (space_in_quoted_tokens on) (host_cad ..) (host_version ..))
//       (library_out (padstack VIA (shape (circle LAYER D 0 0)) .. (attach off)))
//       (network_out
//         (net NAME
//           (wire (path LAYER WIDTH x1 y1 x2 y2 ...))
//           (via VIA x y)))))
//
// KiCad (specctra_import) reads routes from (network_out ..), not
// (network ..), and finds via padstacks in (library_out ..): so both are
// written.
//
// Units & coordinate conventions
//   Coordinates are integers in the unit of (resolution um 10) = 0.1 µm =
//   100 nm, in DSN space (y axis UP, as the parser keeps it), so KiCad places
//   them exactly where it gave them.
//
// ─── Simplification ──────────────────────────────────────────────────────────
// The router's route is a chain of cells. Consecutive steps in the same
// direction (orthogonal or diagonal) are merged into one straight segment, so
// every (path ..) holds only its corners. A layer change ends the path and
// emits a via at the (x, y) of the change, unless it happens inside a
// through-hole pin of the same net (the pad's hole already is the connection).
//
// Callers / dependencies
//   app/pipeline, main.cpp, tests. Depends on grid_builder, board, pathfinder.
#pragma once

#include "grid/grid_builder.hpp"
#include "model/board.hpp"
#include "router/pathfinder.hpp"

#include <cstddef>
#include <iosfwd>
#include <string>
#include <string_view>
#include <vector>

namespace pcb::ses {

/// @brief One (path ..): a polyline on one layer, corners only.
struct WirePath {
    LayerId            layer{};
    std::vector<Point> points;  ///< in nm, ≥ 2 points
};

/// @brief Physical geometry of one routed net.
struct NetGeometry {
    NetId                 net{};
    std::vector<WirePath> wires;
    std::vector<Point>    vias;           ///< unique positions, in nm
    double                length_nm = 0;  ///< total wire length
};

/// @brief Cells -> wires + vias, merging collinear steps.
/// @param rg Routing grid (cell -> nm). @param route One net's route.
/// @return Its geometry. O(route cells).
[[nodiscard]] NetGeometry simplify_route(const grid::RoutingGrid& rg, const router::NetRoute& route);

/// @brief Header fields of the session file.
struct SesOptions {
    std::string session_name = "routed";  ///< usually the .ses file name
    std::string design_name  = "design";  ///< the DSN it came from
    std::string via_padstack;             ///< empty -> default_via_padstack(rules)
    std::string host_cad     = "pcb_autorouter";
    std::string host_version = "0.1";
};

/// @brief Counts of what was written.
struct SesStats {
    std::size_t nets      = 0;  ///< nets with at least one wire or via
    std::size_t wires     = 0;  ///< number of (wire ..)
    std::size_t segments  = 0;  ///< straight segments inside the paths
    std::size_t vias      = 0;
    double      length_nm = 0;
};

/// @brief KiCad-style via padstack name, e.g. "Via[0-1]_600:300_um".
[[nodiscard]] std::string default_via_padstack(const Board& board);

/// @brief Quotes a name if it is empty or contains spaces or parentheses.
[[nodiscard]] std::string quote(std::string_view name);

/// @brief Writes the .ses. Only nets with routed == true are included.
/// @param out Stream. @param board Board (net names, layers, rules).
/// @param rg Routing grid. @param result Routes. @param opt Header options.
/// @return What was written. O(total route cells).
SesStats write_ses(std::ostream& out, const Board& board, const grid::RoutingGrid& rg,
                   const router::RouteResult& result, const SesOptions& opt = {});

}  // namespace pcb::ses
