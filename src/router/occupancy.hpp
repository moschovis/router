// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file occupancy.hpp
// @brief Occupancy: which cells the routed nets "occupy", including clearance.
//
// Problem solved
//   PathFinder lets nets overlap temporarily and resolves the overlaps by
//   negotiated congestion. That needs a fast answer to "how many OTHER nets
//   forbid a track (or via) centred on this node?" — kept here as counters.
//
// ─── Why not simply "one net per cell" ───────────────────────────────────────
// Two tracks of different nets on adjacent cells (0.1 mm) are far closer than
// the  w + clearance = 0.45 mm  required. So every node of a net spreads a
// halo: the cells where ANOTHER net's centreline is not allowed.
//
// Required centre distance between nodes of different nets:
//     track–track   w + c
//     track–via     w/2 + c + v/2
//     via–via       v + c
// Two counters per cell:
//     halo_track[n] = how many nets forbid a track node here
//     halo_via[n]   = how many nets forbid a via node here
// Each net counts once per cell (de-duplicated with a stamp), so a node of net
// X always has a contribution of 1 from X itself, and conflict means count > 1.
//
// ─── Segments, not only nodes ────────────────────────────────────────────────
// Checks are done on nodes, but tracks are straight segments of length
// ≤ step·√2 between nodes. If a point is ≥ R from both ends of such a
// segment, it is ≥ √(R² − step²/2) from the whole segment. So with halo
// radius  R = ⌈√(D² + step²/2)⌉  we get dist ≥ D for segment–segment too
// (the minimum distance of two non-crossing segments is reached at an
// endpoint of one of them).
//
// Units & conventions
//   Distances in integer nm; halos are precomputed stencils of grid offsets.
//
// Callers / dependencies
//   router/pathfinder (add/remove routes, conflicts), router/astar (halo
//   spans feed the present-congestion cost). Depends on grid3d and board.
#pragma once

#include "grid/grid3d.hpp"
#include "model/board.hpp"
#include "router/route.hpp"

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace pcb::router {

/// @brief Per-cell usage and halo counters for negotiated congestion.
///        Memory: 3 × uint16 + 2 × uint32 per grid cell.
class Occupancy {
public:
    /// @param board Board (design rules for the radii).
    /// @param grid  Routing grid; not modified — A* derives the present cost
    ///              from track_halo().
    /// @param step  Grid step in nm (RoutingGrid::xf.step()).
    Occupancy(const Board& board, grid::Grid3D& grid, Coord step);

    /// @brief Clears all counters (once per routing run, not per net). O(cells).
    void clear() noexcept;

    /// @brief Adds (delta = +1) or removes (delta = -1) a route's halos.
    /// @note O(route nodes · stencil size), independent of the grid size.
    void add(const NetRoute& r, int delta);

    /// @brief Sets the PathFinder present-congestion multiplier p_fac. O(1):
    ///        the present cost is not stored per cell but computed on the fly
    ///        as halo × factor.
    void set_present_factor(float f) noexcept { present_ = f; }
    [[nodiscard]] float present_factor() const noexcept { return present_; }

    /// @brief Number of the route's nodes inside another net's halo.
    /// @pre The route has been add()-ed (committed).
    [[nodiscard]] std::size_t conflicts(const NetRoute& r) const noexcept;
    /// @brief Appends the conflicting nodes to `out` (they get history cost).
    void conflict_cells(const NetRoute& r, std::vector<CellIndex>& out) const;

    /// @brief Free for a track / via node (no other net)? For a route that is
    ///        NOT committed. O(1).
    [[nodiscard]] bool track_clear(CellIndex c) const noexcept { return halo_track_[c.index()] == 0; }
    [[nodiscard]] bool via_clear(CellIndex c) const noexcept { return halo_via_[c.index()] == 0; }

    [[nodiscard]] std::span<const std::uint16_t> track_halo() const noexcept { return halo_track_; }
    [[nodiscard]] std::span<const std::uint16_t> via_halo() const noexcept { return halo_via_; }
    /// @return How many nets have a centreline through this cell.
    [[nodiscard]] std::uint16_t usage(CellIndex c) const noexcept { return usage_[c.index()]; }

    /// @brief Minimum centre distances (nm) between nodes of different nets.
    struct Radii { Coord track_track, track_via, via_via; };
    [[nodiscard]] const Radii& radii() const noexcept { return radii_; }

private:
    struct Offset { std::int32_t dx, dy; };
    /// Grid offsets within a halo radius, precomputed once per radius.
    using Stencil = std::vector<Offset>;

    static Stencil make_stencil(Coord min_dist, Coord step);
    void stamp(CellIndex c, const Stencil& st, std::vector<std::uint16_t>& halo,
               std::vector<std::uint32_t>& stamps, int delta);
    void next_token() noexcept;

    grid::Grid3D&              grid_;
    Radii                      radii_{};
    Stencil                    tt_, tv_, vv_;  ///< track→track, track↔via, via→via
    std::vector<std::uint16_t> usage_, halo_track_, halo_via_;
    std::vector<std::uint32_t> stamp_track_, stamp_via_;
    std::uint32_t              token_ = 0;
    float                      present_ = 0.0f;
};

}  // namespace pcb::router
