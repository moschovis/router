// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file astar.cpp
// @brief A* implementation: flat binary heap, PathFinder step cost,
//        layer-aware heuristic and the neighbour-expansion inner loop.
//        See astar.hpp for the cost model and its admissibility argument.
#include "router/astar.hpp"

#include <algorithm>
#include <cassert>
#include <limits>

namespace pcb::router {

using grid::CellFlag;
using grid::GridCell;
using grid::GridPos;

AStar::AStar(const Grid3D& grid, SearchCosts costs)
    : grid_{grid}, costs_{costs}, state_{grid.size()}, target_mark_(grid.size(), 0u),
      escape_mark_(std::size_t{grid.width()} * grid.height(), 0u) {
    // Αρχική χωρητικότητα: αρκετή για τις περισσότερες αναζητήσεις, ώστε το
    // heap να μη μεγαλώνει καν στο warm-up. Αν χρειαστεί, μεγαλώνει μία φορά
    // και η χωρητικότητα κρατιέται για τις επόμενες αναζητήσεις.
    heap_.reserve(std::min<std::size_t>(grid.size(), std::size_t{1} << 16));
}

// ---------------------------------------------------------------------------
// Flat binary min-heap (key f; ties -> larger g, i.e. closer to the target).
// std::priority_queue is not used so that clear() keeps the capacity and all
// memory traffic is under our control. push/pop are O(log n).
// ---------------------------------------------------------------------------

namespace {
inline bool before(float fa, float ga, float fb, float gb) noexcept {
    return fa < fb || (fa == fb && ga > gb);
}
}  // namespace

/// @brief Sift-up insertion. O(log n), no allocation once warmed up.
void AStar::heap_push(HeapNode n) noexcept {
    heap_.push_back(n);  // χωρίς realloc όταν size < capacity
    std::size_t i = heap_.size() - 1;
    while (i > 0) {
        const std::size_t p = (i - 1) / 2;
        if (!before(n.f, n.g, heap_[p].f, heap_[p].g)) break;
        heap_[i] = heap_[p];
        i = p;
    }
    heap_[i] = n;
}

/// @brief Removes and returns the minimum-f node. O(log n).
AStar::HeapNode AStar::heap_pop() noexcept {
    assert(!heap_.empty());
    const HeapNode top  = heap_.front();
    const HeapNode last = heap_.back();
    heap_.pop_back();
    const std::size_t n = heap_.size();
    if (n == 0) return top;
    std::size_t i = 0;
    for (;;) {
        std::size_t c = 2 * i + 1;
        if (c >= n) break;
        if (c + 1 < n && before(heap_[c + 1].f, heap_[c + 1].g, heap_[c].f, heap_[c].g)) ++c;
        if (!before(heap_[c].f, heap_[c].g, last.f, last.g)) break;
        heap_[i] = heap_[c];
        i = c;
    }
    heap_[i] = last;
    return top;
}

void AStar::set_terminals(std::span<const CellIndex> pins) noexcept {
    const std::int32_t r = costs_.escape_radius;
    escape_active_ = r > 0 && !pins.empty();
    if (!escape_active_) return;
    if (++escape_token_ == 0) {
        std::fill(escape_mark_.begin(), escape_mark_.end(), 0u);
        escape_token_ = 1;
    }
    const auto W = static_cast<std::int32_t>(grid_.width()), H = static_cast<std::int32_t>(grid_.height());
    for (const CellIndex c : pins) {
        const GridPos p = grid_.pos(c);
        for (std::int32_t dy = -r; dy <= r; ++dy) {
            const std::int32_t y = p.y + dy;
            if (y < 0 || y >= H) continue;
            const std::int32_t w = r - (dy < 0 ? -dy : dy);  // ρόμβος Manhattan
            const std::int32_t x0 = std::max(0, p.x - w), x1 = std::min(W - 1, p.x + w);
            std::uint32_t* row = escape_mark_.data() + static_cast<std::size_t>(y) * static_cast<std::size_t>(W);
            for (std::int32_t x = x0; x <= x1; ++x) row[x] = escape_token_;
        }
    }
}

// ---------------------------------------------------------------------------
// Costs
// ---------------------------------------------------------------------------

// step_cost / heuristic / relax are defined here, in the same translation
// unit as search(), so the compiler can inline them into the inner loop.
// Negotiated congestion (PathFinder): history accumulates across iterations,
// present = p_fac · (number of other nets' halos covering this cell).
float AStar::step_cost(CellIndex to, float base) const noexcept {
    const GridCell& c = grid_.at(to);
    const float present = track_halo_.empty()
                              ? c.present_cost
                              : present_factor_ * static_cast<float>(track_halo_[to.index()]);
    return (base + costs_.history_factor * static_cast<float>(c.history_cost)) * (1.0f + present);
}

namespace {

/// @brief Lower bound of the cost of a displacement (dx, dy) ≥ 0 with move
///        costs a (horizontal), b (vertical), d (diagonal): the value of the LP
///            min a·h + b·v + d·k   with   h + k ≥ dx,  v + k ≥ dy
///        at its vertices. Monotone and sub-additive, hence a consistent heuristic.
inline float planar_lb(std::int32_t dx, std::int32_t dy, float a, float b, float d, bool diag) noexcept {
    const float fx = static_cast<float>(dx), fy = static_cast<float>(dy);
    const float straight = a * fx + b * fy;
    if (!diag) return straight;
    const float lo = std::min(fx, fy);
    const float mixed = d * lo + a * (fx - lo) + b * (fy - lo);
    return std::min(straight, std::min(mixed, d * std::max(fx, fy)));
}

/// @brief Distance of v from the interval [lo, hi] (0 inside).
inline std::int32_t gap(std::int32_t v, std::int32_t lo, std::int32_t hi) noexcept {
    return v < lo ? lo - v : (v > hi ? v - hi : 0);
}

}  // namespace

/// @brief Layer-aware consistent heuristic (see astar.hpp). O(1): uses the
///        targets' bounding boxes, not the individual targets.
float AStar::heuristic(std::int32_t x, std::int32_t y, std::size_t z) const noexcept {
    const bool diag = costs_.allow_diagonal;
    // Αλλαγή layer: ≥ 1 via + φθηνότερη επίπεδη απόσταση ως οποιοδήποτε target.
    const float leave = h_via_ + planar_lb(gap(x, tx0_, tx1_), gap(y, ty0_, ty1_), h_ortho_, h_ortho_, h_diag_, diag);
    const LayerHeuristic& l = lh_[z];
    if (!l.any) return leave;  // κανένα target σε αυτό το layer: via σίγουρα
    // Παραμονή στο layer: κόστη με το direction bias του, ως τα targets του layer.
    // Τα τελευταία ≤ r κελιά ανά άξονα είναι ζώνη escape: εκεί τα φθηνότερα κόστη.
    const std::int32_t gx = gap(x, l.x0, l.x1), gy = gap(y, l.y0, l.y1), r = h_escape_;
    const std::int32_t ox = std::max(0, gx - r), oy = std::max(0, gy - r);
    float stay = planar_lb(ox, oy, l.h, l.v, l.d, diag);
    if (r > 0) stay += planar_lb(gx - ox, gy - oy, h_ortho_, h_ortho_, h_diag_, diag);
    return std::min(stay, leave);
}

// Standard A* relaxation with lazy deletion: a better g simply pushes a new
// heap entry; stale entries are skipped when popped.
inline void AStar::relax(CellIndex from, float g_from, CellIndex to, std::int32_t x, std::int32_t y,
                         std::size_t z, float base, float mult) noexcept {
    const float ng = g_from + step_cost(to, base) * mult;
    if (ng < state_.g(to)) {
        state_.visit(to, ng, from);
        heap_push({ng + heuristic(x, y, z), ng, to});
    }
}

// ---------------------------------------------------------------------------
// Search
// ---------------------------------------------------------------------------

CellIndex AStar::search(NetId net, std::span<const CellIndex> sources,
                        std::span<const CellIndex> targets, std::vector<CellIndex>& path) {
    path.clear();
    heap_.clear();
    expanded_ = 0;
    if (sources.empty() || targets.empty()) return CellIndex::invalid();

    state_.begin_search();
    if (++target_token_ == 0) {  // wrap: όπως στο SearchState
        std::fill(target_mark_.begin(), target_mark_.end(), 0u);
        target_token_ = 1;
    }

    // Heuristic (layer-aware, βλ. astar.hpp): για την αλλαγή layer τα
    // φθηνότερα κόστη κίνησης οποιουδήποτε layer, για την παραμονή τα κόστη του
    // layer με το direction bias του. Admissible και αν wrong_way < 1.
    const float f = costs_.wrong_way;
    h_ortho_ = costs_.ortho * std::min(1.0f, f);
    h_diag_ = std::min(costs_.diag * std::min(1.0f, 0.5f * (1.0f + f)), 2.0f * h_ortho_);
    const std::size_t nl = std::min<std::size_t>(grid_.layers(), lh_.size());
    h_via_ = nl > 1 ? std::max(0.0f, costs_.via) : std::numeric_limits<float>::infinity();
    h_escape_ = escape_active_ ? costs_.escape_radius : 0;
    for (std::size_t z = 0; z < nl; ++z) {
        const SearchCosts::Moves mv = costs_.moves(z);
        lh_[z] = LayerHeuristic{};
        lh_[z].h = mv.h; lh_[z].v = mv.v; lh_[z].d = mv.d;
    }

    tx0_ = ty0_ = std::numeric_limits<std::int32_t>::max();
    tx1_ = ty1_ = std::numeric_limits<std::int32_t>::min();
    for (const CellIndex t : targets) {
        target_mark_[t.index()] = target_token_;
        const GridPos p = grid_.pos(t);
        tx0_ = std::min(tx0_, p.x); tx1_ = std::max(tx1_, p.x);
        ty0_ = std::min(ty0_, p.y); ty1_ = std::max(ty1_, p.y);
        LayerHeuristic& l = lh_[p.layer.index()];
        l.any = true;
        l.x0 = std::min(l.x0, p.x); l.x1 = std::max(l.x1, p.x);
        l.y0 = std::min(l.y0, p.y); l.y1 = std::max(l.y1, p.y);
    }
    for (const CellIndex s : sources) {
        if (state_.visited(s)) continue;
        state_.visit(s, 0.0f, CellIndex::invalid());
        const GridPos p = grid_.pos(s);
        heap_push({heuristic(p.x, p.y, p.layer.index()), 0.0f, s});
    }

    const std::int32_t W = static_cast<std::int32_t>(grid_.width());
    const std::int32_t H = static_cast<std::int32_t>(grid_.height());
    const std::size_t  L = grid_.layers();
    const std::uint32_t sy = grid_.stride_y(), sz = grid_.stride_z();

    CellIndex found = CellIndex::invalid();
    while (!heap_.empty()) {
        const HeapNode cur = heap_pop();
        if (cur.g > state_.g(cur.cell)) continue;  // παλιά εγγραφή (lazy deletion)
        ++expanded_;
        if (is_target(cur.cell)) { found = cur.cell; break; }

        const GridPos p = grid_.pos(cur.cell);
        const std::uint32_t ci = cur.cell.value();
        const std::size_t z = p.layer.index();
        // Direction bias του layer, εκτός από τη ζώνη pin escape (κόστη χωρίς bias).
        const LayerHeuristic& lz = lh_[z];
        const bool escape = escape_active_ &&
                            escape_mark_[static_cast<std::size_t>(p.y) * static_cast<std::size_t>(W) +
                                         static_cast<std::size_t>(p.x)] == escape_token_;
        const SearchCosts::Moves mv = escape ? SearchCosts::Moves{costs_.ortho, costs_.ortho, costs_.diag}
                                             : SearchCosts::Moves{lz.h, lz.v, lz.d};

        // Flat-index neighbours (grid3d.hpp layout): ±x = ±1, ±y = ±stride_y,
        // ±z = ±stride_z — pure additions, no (x, y, z) -> index multiply.
        // Orthogonal moves. Passable neighbours are remembered for the
        // diagonals' corner-cutting check.
        // Hard direction constraint (SearchCosts::forbid_wrong_way): on a
        // biased layer outside escape zones only moves along the preferred
        // direction exist. Default off: one predictable branch per expansion.
        const Direction pref = z < costs_.preferred.size() ? costs_.preferred[z] : Direction::Any;
        const bool hard = costs_.forbid_wrong_way && !escape && pref != Direction::Any;
        const bool h_ok = !hard || pref == Direction::Horizontal;
        const bool v_ok = !hard || pref == Direction::Vertical;

        bool open_xm = false, open_xp = false, open_ym = false, open_yp = false;
        const CellIndex xm{ci - 1}, xp{ci + 1}, ym{ci - sy}, yp{ci + sy};
        if (h_ok && p.x > 0 && grid_.at(xm).passable_for(net))     { open_xm = true; relax(cur.cell, cur.g, xm, p.x - 1, p.y, z, mv.h); }
        if (h_ok && p.x + 1 < W && grid_.at(xp).passable_for(net)) { open_xp = true; relax(cur.cell, cur.g, xp, p.x + 1, p.y, z, mv.h); }
        if (v_ok && p.y > 0 && grid_.at(ym).passable_for(net))     { open_ym = true; relax(cur.cell, cur.g, ym, p.x, p.y - 1, z, mv.v); }
        if (v_ok && p.y + 1 < H && grid_.at(yp).passable_for(net)) { open_yp = true; relax(cur.cell, cur.g, yp, p.x, p.y + 1, z, mv.v); }

        // Διαγώνιες: μόνο αν και οι δύο ορθογώνιοι γείτονες είναι ανοιχτοί (no
        // corner cutting). Η απόσταση από tracks άλλων nets ελέγχεται από το halo.
        // Under the hard constraint at most one axis is open, so none qualify.
        if (costs_.allow_diagonal && !hard) {
            const auto diag = [&](bool oa, bool ob, CellIndex to, std::int32_t x, std::int32_t y) {
                if (!oa || !ob) return;
                if (!grid_.at(to).passable_for(net)) return;
                relax(cur.cell, cur.g, to, x, y, z, mv.d);
            };
            diag(open_xm, open_ym, CellIndex{ci - 1 - sy}, p.x - 1, p.y - 1);
            diag(open_xp, open_ym, CellIndex{ci + 1 - sy}, p.x + 1, p.y - 1);
            diag(open_xm, open_yp, CellIndex{ci - 1 + sy}, p.x - 1, p.y + 1);
            diag(open_xp, open_yp, CellIndex{ci + 1 + sy}, p.x + 1, p.y + 1);
        }

        // Vias: z ± 1 at the same (x, y). The via cost ignores the direction bias;
        // it is scaled by the via-halo congestion of both cells (via_penalty).
        const GridCell& here = grid_.at(cur.cell);
        const auto via = [&](CellIndex to, std::size_t tz) {
            const GridCell& there = grid_.at(to);
            if (!there.passable_for(net)) return;
            const bool own_pin = here.has(CellFlag::ThroughHole) && there.has(CellFlag::ThroughHole) &&
                                 here.owner == net && there.owner == net;
            if (own_pin) { relax(cur.cell, cur.g, to, p.x, p.y, tz, costs_.via); return; }  // μέσα από την οπή
            if (here.has(CellFlag::ViaForbidden) || there.has(CellFlag::ViaForbidden)) return;
            relax(cur.cell, cur.g, to, p.x, p.y, tz, costs_.via, via_penalty(cur.cell, to));
        };
        if (z > 0) via(CellIndex{ci - sz}, z - 1);
        if (z + 1 < L) via(CellIndex{ci + sz}, z + 1);
    }

    if (!found) return found;
    for (CellIndex c = found; c.valid(); c = state_.parent(c)) path.push_back(c);
    std::reverse(path.begin(), path.end());
    return found;
}

}  // namespace pcb::router
