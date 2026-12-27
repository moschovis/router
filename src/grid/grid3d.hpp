// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file grid3d.hpp
// @brief 3-D routing grid: W × H nodes per layer, L layers (v1: L = 2), plus
//        the per-search A* scratch state and the nm <-> grid transform.
//
// Problem solved
//   A grid router replaces continuous copper geometry by a lattice of points
//   a track centreline may pass through. Clearance rules are baked into the
//   lattice once (see grid_builder.hpp), so the search itself only asks "is
//   this node free for my net?" — an O(1) array lookup.
//
// ─── Model ───────────────────────────────────────────────────────────────────
// Every "cell" is one grid node: a point a track centreline may pass through.
// Node (x, y) on layer z sits at  origin + (x·step, y·step)  in nm (see
// GridTransform). Board space is DSN space: y axis UP, integer nm
// (e.g. step = 100'000 nm = 0.1 mm).
//
// ─── Indexing: flat 1-D memory layout for cache locality ─────────────────────
// One flat vector, layer-major:
//
//     index = z · (W·H) + y · W + x
//
//     layer 0: [ y=0: x=0..W-1 ][ y=1: x=0..W-1 ] ... [ y=H-1 ]
//     layer 1: [ y=0: x=0..W-1 ] ...
//
// So a node's neighbours lie at constant memory distances:
//     ±x -> ±1,   ±y -> ±W,   ±z (via) -> ±W·H
// Neighbour expansion is pointer arithmetic, with no 3-level vector
// indirection, and moves on the same layer stay in nearby cache lines (±x is
// usually the same 64-byte line, holding 5 GridCells). W·H·L must fit in
// uint32_t (checked in the constructor): 100×100 mm at a 0.1 mm step gives
// 1001×1001×2 ≈ 2M nodes ≈ 24 MB of GridCells.
//
// Callers / dependencies
//   Filled by grid_builder; searched by router/astar; costs updated by
//   router/pathfinder and router/occupancy. Depends on model/types.hpp.
#pragma once

#include "model/types.hpp"

#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <vector>

namespace pcb::grid {

// ---------------------------------------------------------------------------
// Types
// ---------------------------------------------------------------------------

struct CellTag {};
/// @brief Index of a node in the flat vector. A distinct type so it cannot be
///        confused with x/y coordinates or with NetId/PadId.
using CellIndex = StrongId<CellTag>;

/// @brief Node position in integer grid coordinates (not nm).
struct GridPos {
    std::int32_t x = 0;
    std::int32_t y = 0;
    LayerId      layer{0};

    friend constexpr bool operator==(const GridPos&, const GridPos&) noexcept = default;
};

/// @brief Per-node bit flags.
enum class CellFlag : std::uint8_t {
    None         = 0,
    Obstacle     = 1u << 0,  ///< no track may pass (edge margin, conflicting nets, pad without net)
    Pin          = 1u << 1,  ///< the node lies on the copper of a pad
    ViaForbidden = 1u << 2,  ///< no via may be centred here
    ThroughHole  = 1u << 3,  ///< Pin node of a pad with copper on several layers: its hole joins them
};
/// @brief Combines flags.
[[nodiscard]] constexpr CellFlag operator|(CellFlag a, CellFlag b) noexcept {
    return static_cast<CellFlag>(static_cast<std::uint8_t>(a) | static_cast<std::uint8_t>(b));
}

/// @brief Persistent per-node data (lives for the whole PathFinder run).
///
/// Layout (12 bytes, align 4): fields are ordered by size so no padding is
/// inserted between them. A 16-bit fixed-point present_cost would give
/// 4+2+2+1 = 9 -> still 12 bytes because of NetId's 4-byte alignment, so the
/// float costs nothing extra and is simpler.
struct GridCell {
    float         present_cost = 0.0f;   ///< PathFinder: congestion penalty of the current iteration
    NetId         owner{};               ///< static reservation by a pad/clearance; invalid() = free
    std::uint16_t history_cost = 0;      ///< PathFinder: accumulated historical penalty
    std::uint8_t  flags = 0;             ///< CellFlag bits

    [[nodiscard]] constexpr bool has(CellFlag f) const noexcept {
        return (flags & static_cast<std::uint8_t>(f)) != 0;
    }
    constexpr void set(CellFlag f) noexcept { flags = static_cast<std::uint8_t>(flags | static_cast<std::uint8_t>(f)); }
    constexpr void clear(CellFlag f) noexcept { flags = static_cast<std::uint8_t>(flags & ~static_cast<std::uint8_t>(f)); }

    /// @brief Can a track of `net` pass through this node? O(1).
    /// @return false for obstacles and for nodes reserved by another net.
    [[nodiscard]] constexpr bool passable_for(NetId net) const noexcept {
        return !has(CellFlag::Obstacle) && (!owner.valid() || owner == net);
    }
};
static_assert(sizeof(GridCell) == 12, "GridCell πρέπει να μείνει 12 bytes");

// ---------------------------------------------------------------------------
// Grid3D
// ---------------------------------------------------------------------------

/// @brief The node lattice: W×H×L GridCells in one flat vector (see file header).
///        Memory O(W·H·L); every accessor is O(1).
class Grid3D {
public:
    Grid3D() = default;
    /// @param width,height Nodes per axis. @param layers Copper layers.
    /// @throws std::length_error if W·H·L does not fit in uint32_t (or is 0).
    Grid3D(std::uint32_t width, std::uint32_t height, std::uint32_t layers);

    [[nodiscard]] std::uint32_t width() const noexcept { return w_; }
    [[nodiscard]] std::uint32_t height() const noexcept { return h_; }
    [[nodiscard]] std::uint32_t layers() const noexcept { return l_; }
    [[nodiscard]] std::size_t   size() const noexcept { return cells_.size(); }

    /// @brief Memory distance (in cells) of one step along each axis.
    [[nodiscard]] std::uint32_t stride_x() const noexcept { return 1; }
    [[nodiscard]] std::uint32_t stride_y() const noexcept { return w_; }
    [[nodiscard]] std::uint32_t stride_z() const noexcept { return w_ * h_; }

    /// @brief Bounds check. Takes wide integers so negative or oversized
    ///        results of neighbour arithmetic are checked without underflow.
    [[nodiscard]] bool in_bounds(std::int64_t x, std::int64_t y, std::int64_t z) const noexcept {
        return x >= 0 && y >= 0 && z >= 0 && x < w_ && y < h_ && z < l_;
    }
    [[nodiscard]] bool in_bounds(const GridPos& p) const noexcept {
        return in_bounds(p.x, p.y, static_cast<std::int64_t>(p.layer.index()));
    }

    /// @brief index = z·(W·H) + y·W + x. @pre in_bounds(p).
    [[nodiscard]] CellIndex index(const GridPos& p) const noexcept;
    /// @brief Inverse of index(): z = i / (W·H), y = (i mod W·H) / W, x = i mod W.
    [[nodiscard]] GridPos   pos(CellIndex i) const noexcept;

    [[nodiscard]] GridCell&       at(CellIndex i) noexcept { return cells_[i.index()]; }
    [[nodiscard]] const GridCell& at(CellIndex i) const noexcept { return cells_[i.index()]; }
    [[nodiscard]] GridCell&       at(const GridPos& p) noexcept { return at(index(p)); }
    [[nodiscard]] const GridCell& at(const GridPos& p) const noexcept { return at(index(p)); }

    [[nodiscard]] std::span<GridCell>       cells() noexcept { return cells_; }
    [[nodiscard]] std::span<const GridCell> cells() const noexcept { return cells_; }
    /// @return The W·H nodes of one layer, contiguous in memory.
    [[nodiscard]] std::span<const GridCell> layer_cells(LayerId z) const noexcept {
        return std::span<const GridCell>{cells_}.subspan(z.index() * stride_z(), stride_z());
    }

    /// @brief Zeroes present/history costs for a new routing run; owner and
    ///        flags (the static obstacle map) are kept. O(W·H·L).
    void reset_costs() noexcept;

private:
    std::uint32_t         w_ = 0, h_ = 0, l_ = 0;
    std::vector<GridCell> cells_;
};

// ---------------------------------------------------------------------------
// SearchState: transient A* data with an O(1) epoch reset
// ---------------------------------------------------------------------------
//
// Every A* run needs g-cost, parent and "visited" per node. Instead of
// clearing them (a memset of ~2M nodes, i.e. ~24 MB of memory traffic) before
// each of the thousands of searches a PathFinder run performs, every entry
// stores the token (epoch) of the search that wrote it. An entry is valid only if
//     entry.token == current_token
// so begin_search() just increments the token: O(1). Stale entries from older
// searches are simply ignored, never cleaned.
//
// When the token wraps (after 2³²-1 searches) one full clear is done, so old
// entries can never be mistaken for valid ones.
//
// Kept separate from Grid3D so that (a) GridCell stays 12 bytes and (b) each
// thread of a portfolio search can own its own SearchState.
/// @brief Per-search A* scratch (g, parent, visited) with O(1) reset.
///        Memory O(W·H·L) × 12 bytes.
class SearchState {
public:
    /// @brief One node's search record.
    struct Entry {
        std::uint32_t token = 0;   ///< epoch that wrote it; 0 = never
        float         g = 0.0f;    ///< cost from the start
        CellIndex     parent{};    ///< previous node on the path
    };
    static_assert(sizeof(Entry) == 12);

    SearchState() = default;
    explicit SearchState(std::size_t cells) : entries_(cells) {}

    /// @brief Re-allocates for a grid of `cells` nodes and resets the epoch. O(cells).
    void resize(std::size_t cells) { entries_.assign(cells, Entry{}); token_ = 1; }
    [[nodiscard]] std::size_t size() const noexcept { return entries_.size(); }

    /// @brief Starts a new search: every node becomes "unvisited" in O(1)
    ///        (amortised; O(cells) once every 2³²-1 calls on wrap-around).
    void begin_search() noexcept;
    [[nodiscard]] std::uint32_t current_token() const noexcept { return token_; }

    /// @return true if node i was reached in the current search.
    [[nodiscard]] bool visited(CellIndex i) const noexcept {
        return entries_[i.index()].token == token_;
    }
    /// @brief g-cost in the current search, or +∞ if not visited. Inline: it
    ///        runs on every A* relax/pop and is one load + one epoch compare.
    [[nodiscard]] float g(CellIndex i) const noexcept {
        const Entry& e = entries_[i.index()];
        return e.token == token_ ? e.g : std::numeric_limits<float>::infinity();
    }
    /// @return Predecessor of i in the current search, or invalid().
    [[nodiscard]] CellIndex parent(CellIndex i) const noexcept {
        return visited(i) ? entries_[i.index()].parent : CellIndex::invalid();
    }
    /// @brief Records (g, parent) for node i in the current epoch. O(1).
    void visit(CellIndex i, float g, CellIndex parent) noexcept {
        entries_[i.index()] = Entry{token_, g, parent};
    }

    /// @brief Tests only: sets the token, e.g. just before wrap-around.
    void debug_set_token(std::uint32_t t) noexcept { token_ = t; }

private:
    std::vector<Entry> entries_;
    std::uint32_t      token_ = 1;  ///< ≠ 0, so fresh entries (token 0) read as unvisited
};

// ---------------------------------------------------------------------------
// GridTransform: nm <-> grid, integer arithmetic only
// ---------------------------------------------------------------------------
//
// Node i <-> coordinate origin + i·step. nm -> grid conversion:
//   floor(p) = ⌊(p - origin) / step⌋              last node  ≤ p
//   ceil(p)  = ⌈(p - origin) / step⌉              first node ≥ p
//   round(p) = ⌊(2(p - origin) + step) / 2step⌋   nearest (half -> up)
// floor_div/ceil_div (types.hpp) are used because C++ `/` truncates towards
// 0, which is wrong for negative differences (points outside the board).
/// @brief Exact, drift-free mapping between nm and grid indices. All O(1).
class GridTransform {
public:
    GridTransform() = default;
    /// @param origin nm position of node (0, 0). @param step Node pitch in nm.
    GridTransform(Point origin, Coord step) : origin_{origin}, step_{step} {}

    [[nodiscard]] Point origin() const noexcept { return origin_; }
    [[nodiscard]] Coord step() const noexcept { return step_; }

    [[nodiscard]] Wide floor_x(Coord x) const noexcept { return floor_div(x - origin_.x, step_); }
    [[nodiscard]] Wide floor_y(Coord y) const noexcept { return floor_div(y - origin_.y, step_); }
    [[nodiscard]] Wide ceil_x(Coord x) const noexcept { return ceil_div(x - origin_.x, step_); }
    [[nodiscard]] Wide ceil_y(Coord y) const noexcept { return ceil_div(y - origin_.y, step_); }
    [[nodiscard]] Wide round_x(Coord x) const noexcept { return floor_div(2 * (x - origin_.x) + step_, 2 * step_); }
    [[nodiscard]] Wide round_y(Coord y) const noexcept { return floor_div(2 * (y - origin_.y) + step_, 2 * step_); }

    [[nodiscard]] Coord to_nm_x(Wide gx) const noexcept { return origin_.x + gx * step_; }
    [[nodiscard]] Coord to_nm_y(Wide gy) const noexcept { return origin_.y + gy * step_; }
    [[nodiscard]] Point to_nm(const GridPos& p) const noexcept { return {to_nm_x(p.x), to_nm_y(p.y)}; }

private:
    Point origin_{};
    Coord step_ = mm(0.1);
};

}  // namespace pcb::grid
