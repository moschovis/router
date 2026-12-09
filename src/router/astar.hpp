// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file astar.hpp
// @brief A* shortest-path search on the 3-D routing grid, with the
//        negotiated-congestion cost function of PathFinder.
//
// Problem solved
//   Connect one more pin of a net to the net's existing copper tree at
//   minimum cost, where cost encodes wire length, vias, layer direction
//   preference and congestion with other nets.
//
// Units & conventions
//   Grid cells (see grid3d.hpp); costs are dimensionless floats in units of
//   one orthogonal grid step (0.127 mm for the LTspice pipeline, 0.1 mm for
//   DSN boards without a grid).
//
// ─── Moves and turn/via penalties ────────────────────────────────────────────
//   orthogonal (±x, ±y) on the same layer    cost ortho  (1)
//   diagonal on the same layer               cost diag   (√2)
//     no corner cutting: both orthogonal neighbours must be passable for the net.
//   via (±z) at the same (x, y)              cost via    (20)
//     allowed only if neither cell is ViaForbidden, unless both are
//     through-hole pin cells of the same net (the hole already is a via).
// There is no explicit per-turn penalty: bends are shaped indirectly by the
// direction bias below (wrong-way runs are expensive) and by diagonal moves,
// which let a route change direction in 45° steps (a corner cut by one
// diagonal costs √2 instead of 2 orthogonal steps).
//
// Direction bias (SearchCosts::wrong_way, preferred): on a layer with a
// preferred direction (F.Cu horizontal, B.Cu vertical on boards from the DSN
// parser), moving against it costs ×wrong_way (1.25) and a diagonal
// ×(1 + wrong_way)/2. Together with the via cost this yields the classic
// 2-layer Manhattan style and keeps the via count low.
//
// Cost of entering cell n (PathFinder, McMurchie & Ebeling 1995):
//     (base_move + history_factor · history(n)) · (1 + present(n))
// with present(n) = present_factor · track_halo(n) (Occupancy's clearance
// halo), computed during expansion. A via additionally pays
//     · (1 + present_factor · (via_halo(from) + via_halo(to)))
// so it avoids cells where a via would violate another net's clearance.
//   * history(n) grows every iteration n stays congested: a long-term memory
//     that makes contested cells progressively more expensive;
//   * present(n) reflects current sharing and grows with present_factor each
//     iteration, forcing nets to negotiate who keeps a resource.
//
// ─── Heuristic ───────────────────────────────────────────────────────────────
// Layer-aware: from a node on layer z the path either stays on z (and ends at
// a target on z) or takes ≥ 1 via. So
//     h = min( P_z(distance to z's targets),  via + P_min(distance to all) )
// where P_z = exact obstacle-free cost with z's move costs (and bias), and
// P_min uses the cheapest move costs of any layer. Each term is consistent
// (a sub-additive lower bound, multipliers ≥ 1) and a via costs ≥ via, so the
// min is too. Without the via term an SMD target on F.Cu "looked" equally
// close from B.Cu and A* flooded both layers before finding the path.
//
// Pin escape: within r cells of the pins the bias does not apply. For targets
// the stay-on-layer term accounts for it exactly: P_z((g − r)⁺) + P_min(min(g, r)).
// Zones around source pins that the path will cross again are not accounted
// for: there the heuristic may overestimate by ≤ (wrong_way − 1) · ortho · 2r
// per zone, i.e. the path is at most that much more expensive than optimal.
//
// ─── Reset between searches / nets: O(1) ─────────────────────────────────────
// No pass over the whole grid: visited/g/parent use an epoch token
// (SearchState::begin_search = ++token), targets have their own token, the
// heap's clear() keeps its capacity, present cost is derived from the halo.
//
// ─── Memory ──────────────────────────────────────────────────────────────────
// g/parent/visited live in grid::SearchState (O(1) token reset). Targets are
// marked with the same mechanism (own token). The binary heap is a flat
// std::vector whose capacity is kept between searches: in steady state the
// search loop performs no allocation. Each search is O(E log E) for E
// expanded cells.
//
// Multi-source: all sources enter with g = 0, so the search finds the cheapest
// connection from any cell of the already-routed tree to the nearest target
// (Steiner-like growth for nets with > 2 pins).
//
// Callers / dependencies
//   router/pathfinder. Depends on grid3d, model/board.
#pragma once

#include "grid/grid3d.hpp"
#include "model/board.hpp"
#include "model/types.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <vector>

namespace pcb::router {

using grid::CellIndex;
using grid::Grid3D;

/// @brief Tunable move costs of the A* search (see file header).
struct SearchCosts {
    float ortho          = 1.0f;        ///< orthogonal step
    float diag           = 1.41421356f; ///< diagonal step (√2)
    /// Base via cost in track steps: 20 -> a via only pays off if it saves
    /// > 2 mm of planar route (0.1 mm grid; 2.54 mm on the 0.127 mm grid), or
    /// 4× that against the layer bias.
    float via            = 20.0f;
    float history_factor = 1.0f;   ///< weight of GridCell::history_cost

    /// Layer direction bias (2-layer Manhattan style): on a layer with a
    /// preferred direction an orthogonal move against it costs ortho · wrong_way,
    /// and a diagonal (half "right", half "wrong") diag · (1 + wrong_way) / 2.
    /// wrong_way = 1 or preferred = Any -> no preference.
    float wrong_way = 1.25f;
    std::array<Direction, LayerMask::kMaxLayers> preferred{};  ///< per layer; default Any
    /// Pin escape: within Manhattan distance ≤ escape_radius cells of a pin of
    /// the net (AStar::set_terminals) the bias is not applied, so leaving a pad
    /// is not penalised or pushed into a via. 0 = disabled.
    std::int32_t escape_radius = 4;
    bool  allow_diagonal = true;   ///< enable 45° moves
    /// Hard direction constraint ("infinite wrong-way cost"): on a layer
    /// with a preferred direction only moves ALONG it are generated — no
    /// wrong-way orthogonal and no diagonal moves — outside pin-escape zones.
    /// Paths on such a layer are therefore straight, axis-aligned runs
    /// (used for the virtual jumper planes of router/wire_jumper). Removing
    /// edges keeps the heuristic admissible and consistent. An infinite
    /// wrong_way cannot be used instead: the heuristic would compute ∞·0 = NaN.
    bool  forbid_wrong_way = false;

    /// @brief Move costs on layer z: horizontal, vertical, diagonal.
    struct Moves { float h, v, d; };
    [[nodiscard]] Moves moves(std::size_t z) const noexcept {
        const Direction pref = z < preferred.size() ? preferred[z] : Direction::Any;
        if (pref == Direction::Any) return {ortho, ortho, diag};
        const float d = diag * 0.5f * (1.0f + wrong_way);
        return pref == Direction::Horizontal ? Moves{ortho, ortho * wrong_way, d}
                                             : Moves{ortho * wrong_way, ortho, d};
    }
    /// @brief Copies the preferred directions from the board's layers.
    void set_preferred(const Board& b) noexcept {
        preferred.fill(Direction::Any);
        for (const Layer& l : b.layers())
            if (l.id.index() < preferred.size()) preferred[l.id.index()] = l.preferred;
    }
};

/// @brief Reusable A* searcher bound to one grid. Not thread-safe; use one
///        instance per thread. Memory O(cells) for state, targets and escape marks.
class AStar {
public:
    /// @param grid Routing grid (must outlive the searcher). @param costs Move costs.
    explicit AStar(const Grid3D& grid, SearchCosts costs = {});

    /// @brief Congestion from Occupancy: a cell's present cost = present_factor ·
    ///        track_halo[cell], computed at expansion time. Changing
    ///        present_factor between iterations is therefore O(1), with no pass
    ///        over the grid. Empty track_halo -> GridCell::present_cost is used.
    void set_congestion(std::span<const std::uint16_t> track_halo, std::span<const std::uint16_t> via_halo,
                        float present_factor) noexcept {
        track_halo_ = track_halo;
        via_halo_ = via_halo;
        present_factor_ = present_factor;
    }

    /// @brief Pins of the net being routed (sources and targets): around them a
    ///        pin-escape zone without direction bias. O(pins · r²), once per
    ///        net; no grid pass (token). clear_terminals() = no zones.
    void set_terminals(std::span<const CellIndex> pins) noexcept;
    void clear_terminals() noexcept { escape_active_ = false; }

    [[nodiscard]] const SearchCosts& costs() const noexcept { return costs_; }
    void set_costs(const SearchCosts& c) noexcept { costs_ = c; }

    /// @brief Searches from any source to any target for `net`.
    /// @param net     Net being routed (passability and ownership).
    /// @param sources Start cells (g = 0), e.g. the net's existing tree.
    /// @param targets Goal cells; the nearest reachable one ends the search.
    /// @param path    Output source -> target (cleared first; capacity reused).
    /// @return The target reached, or invalid() if there is no path.
    /// @note O(E log E) for E expanded cells; O(1) setup (epoch tokens).
    CellIndex search(NetId net, std::span<const CellIndex> sources,
                     std::span<const CellIndex> targets, std::vector<CellIndex>& path);

    /// @return Cells expanded by the last search (statistics/tests).
    [[nodiscard]] std::size_t last_expanded() const noexcept { return expanded_; }

    /// @return Heap capacity: constant after warm-up (zero-allocation check).
    [[nodiscard]] std::size_t heap_capacity() const noexcept { return heap_.capacity(); }

    /// @brief Cost of entering cell `to` with a move of base cost `base`:
    ///        (base + history_factor·history) · (1 + present).
    [[nodiscard]] float step_cost(CellIndex to, float base) const noexcept;

private:
    /// Binary-heap entry, ordered by f = g + h.
    struct HeapNode {
        float     f;
        float     g;
        CellIndex cell;
    };

    void  heap_push(HeapNode n) noexcept;
    HeapNode heap_pop() noexcept;

    [[nodiscard]] float heuristic(std::int32_t x, std::int32_t y, std::size_t z) const noexcept;
    [[nodiscard]] bool  is_target(CellIndex c) const noexcept {
        return target_mark_[c.index()] == target_token_;
    }
    [[nodiscard]] float via_penalty(CellIndex a, CellIndex b) const noexcept {
        if (via_halo_.empty()) return 1.0f;
        return 1.0f + present_factor_ * static_cast<float>(via_halo_[a.index()] + via_halo_[b.index()]);
    }
    /// @brief Relaxes edge from -> to. (x, y) are the coordinates of `to`,
    ///        already known from the move, so the inner loop does no divisions
    ///        (Grid3D::pos) for the heuristic.
    void relax(CellIndex from, float g_from, CellIndex to, std::int32_t x, std::int32_t y, std::size_t z,
               float base, float mult = 1.0f) noexcept;

    const Grid3D&                  grid_;
    SearchCosts                    costs_;
    grid::SearchState              state_;
    std::vector<HeapNode>          heap_;
    std::vector<std::uint32_t>     target_mark_;
    std::uint32_t                  target_token_ = 0;
    std::span<const std::uint16_t> track_halo_{};
    std::span<const std::uint16_t> via_halo_{};
    float                          present_factor_ = 0.0f;
    std::size_t                    expanded_ = 0;

    // Bounding box of the current search's targets, and heuristic costs.
    std::int32_t tx0_ = 0, ty0_ = 0, tx1_ = 0, ty1_ = 0;
    float        h_ortho_ = 1.0f, h_diag_ = 1.41421356f, h_via_ = 0.0f;
    struct LayerHeuristic {  ///< one layer's targets and that layer's move costs
        bool         any = false;
        std::int32_t x0 = std::numeric_limits<std::int32_t>::max(), y0 = x0;
        std::int32_t x1 = std::numeric_limits<std::int32_t>::min(), y1 = x1;
        float        h = 1.0f, v = 1.0f, d = 1.41421356f;
    };
    std::array<LayerHeuristic, LayerMask::kMaxLayers> lh_{};

    // Pin-escape zones: 2-D (x, y) marks with a token, like the targets.
    std::vector<std::uint32_t> escape_mark_;
    std::uint32_t              escape_token_ = 0;
    bool                       escape_active_ = false;
    std::int32_t               h_escape_ = 0;  ///< radius the heuristic accounts for
};

}  // namespace pcb::router
