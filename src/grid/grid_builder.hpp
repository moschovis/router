// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file grid_builder.hpp
// @brief GridBuilder: Board -> RoutingGrid. Rasterises pads with their
//        clearance zones and the keepout margin along the board outline.
//
// Problem solved
//   Design-rule geometry (round/rectangular pads, track width, clearance,
//   edge clearance, via size) is converted ONCE into per-node ownership and
//   flags, so the router never evaluates geometry during the search.
//
// Units & conventions
//   Integer nm, DSN board space (y up). Grid node (x, y) sits at
//   origin + (x·step, y·step); step defaults to 0.1 mm = 100'000 nm.
//
// ─── What a "blocked node" means: clearance dilation ─────────────────────────
// A node is a position for the CENTRELINE of a track of width w. A track of a
// foreign net at node n is legal only if  dist(n, pad) ≥ clearance + w/2.
// So around every pad we reserve the Minkowski sum (dilation)
//
//     pad ⊕ e,   e = clearance + ⌈w/2⌉   (+ a small margin for circles, see below)
//
// i.e. the pad grown by e in every direction: a rectangle grows into a larger
// rectangle, a circle of radius R into a circle of radius R + e. Every
// rounding goes to the safe side: the zone grows (ceil), never shrinks. Cell
// bounds are computed in int64 and clamped to the grid, so pads at or beyond
// the board edge cannot cause underflow.
//
// ─── Marking rules (per layer of the pad) ────────────────────────────────────
//   core (nodes on the copper):          flag Pin, owner = pad's net; plus
//     ThroughHole if the pad is on several layers. Only there may a route
//     change layer without a via: two SMD pads of one net on opposite sides
//     have Pin on both layers, but no hole between them.
//   clearance (pad ⊕ e, outside core):   owner = pad's net
//   same node claimed by different nets: Obstacle (nobody may pass)
//   pad without a net:                   core and clearance = Obstacle
//   access node (nearest to the pad centre): always owner = net, never
//     Obstacle, so every pad stays reachable even at fine pitch. If the
//     centre of an SMD pad is an Obstacle, the nearest free node of its
//     copper is taken instead (solder jumpers, arrow-shaped pads).
//   pads with a Pad::outline are dilated from that polygon, not from the box.
//   keepouts: Obstacle on their layers inside area ⊕ ⌈w/2⌉, ViaForbidden on all
//     layers inside area ⊕ ⌈via_d/2⌉; around a hole both also keep the clearance.
//   via: ViaForbidden on all layers inside  pad ⊕ (via_d/2 + clearance).
//
// ─── Board outline (edge keepout) ────────────────────────────────────────────
// The outline is a polygon (Board::outline_polygon, or the outline rectangle).
// Obstacle:      nodes outside the polygon or closer than m_t to any edge,
//                m_t = ⌈√((edge + ⌈w/2⌉)² + step²/2)⌉ (see edge_track_margin)
// ViaForbidden:  the same with m_v = edge + ⌈via_d/2⌉ (a via is a circle at the node)
// The step²/2 term covers segments between nodes near vertices (e.g. the inner
// corner of an L-shaped board), as with net-to-net clearance.
//
// ─── Diagonal moves ──────────────────────────────────────────────────────────
// A straight segment between two free nodes must not cut into a zone. For
// axis-aligned rectangles (side > step) this holds for orthogonal moves, and
// for diagonal ones as long as the router does no corner cutting (it checks
// both orthogonal neighbours). For circles a chord can dip slightly inside
// (the sagitta), so the radius grows by ⌈R − √(R² − step²/2)⌉, the sagitta of
// a diagonal chord (≈ 5.6 µm with the defaults).
//
// Callers / dependencies
//   app/pipeline, tests. Depends on grid3d.hpp and model/board.hpp.
#pragma once

#include "grid/grid3d.hpp"
#include "model/board.hpp"

#include <optional>
#include <vector>

namespace pcb::grid {

/// @brief Options for GridBuilder.
struct GridOptions {
    /// Grid step in nm. nullopt -> board.rules().grid_step (default 0.1 mm).
    std::optional<Coord> step;
};

/// @brief A rectangle of grid indices, closed [x0, x1] × [y0, y1]. Empty if
///        x0 > x1 or y0 > y1. Bounds are int64 so nothing underflows before
///        clamping to the grid.
struct CellRange {
    Wide x0 = 0, y0 = 0, x1 = -1, y1 = -1;
    [[nodiscard]] constexpr bool empty() const noexcept { return x0 > x1 || y0 > y1; }
};

/// @brief Everything the router needs: transform, populated grid, pad access nodes.
struct RoutingGrid {
    GridTransform          xf;
    Grid3D                 grid;
    /// For every pad (index = PadId): its access node on the pad's first layer.
    std::vector<CellIndex> pad_access;
};

/// @brief Rasterises a Board into a RoutingGrid (see file header for the rules).
class GridBuilder {
public:
    /// @param board Board to rasterise; must outlive the builder.
    /// @param opt   Options (grid step).
    explicit GridBuilder(const Board& board, GridOptions opt = {});

    /// @brief Builds the grid.
    /// @return The populated RoutingGrid.
    /// @throws std::invalid_argument for step ≤ 0, std::length_error if the grid is too large.
    /// @note O(W·H·L + Σ pad zone areas / step² + W·H·E) for E outline edges.
    [[nodiscard]] RoutingGrid build() const;

    // -- Helpers, public for the tests ----------------------------------------

    /// @brief Nodes whose centre lies inside box ⊕ e (closed), clamped to the grid.
    /// @return The covered index range (possibly empty). O(1).
    [[nodiscard]] static CellRange cover(const GridTransform& xf, const Grid3D& g,
                                         const Box& box, Coord e) noexcept;

    /// @brief Safety growth of a circle's radius R: the sagitta of a diagonal
    ///        chord, ⌈R − √(R² − step²/2)⌉. Exact integer maths.
    [[nodiscard]] static Coord chord_margin(Coord radius, Coord step) noexcept;

    /// @brief Minimum distance of a track node from the outline (see file header).
    [[nodiscard]] static Coord edge_track_margin(const DesignRules& r, Coord step) noexcept;
    /// @brief Minimum distance of a via centre from the outline: edge + ⌈via_d/2⌉.
    [[nodiscard]] static Coord edge_via_margin(const DesignRules& r) noexcept;
    /// @return The outline vertices: the board polygon, or the 4 corners of the outline box.
    [[nodiscard]] static std::vector<Point> outline_vertices(const Board& b);

    /// @brief ⌊√n⌋ for n ≥ 0, exact over the whole int64 range. O(1).
    [[nodiscard]] static Wide isqrt(Wide n) noexcept;

private:
    const Board& board_;
    Coord        step_;
};

}  // namespace pcb::grid
