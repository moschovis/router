// SPDX-License-Identifier: TBD (MIT ή Apache-2.0, βλ. spec §3.1)
#include "router/astar.hpp"

#include <algorithm>
#include <cassert>
#include <limits>

namespace pcb::router {

using grid::CellFlag;
using grid::GridCell;
using grid::GridPos;

AStar::AStar(const Grid3D& grid, SearchCosts costs)
    : grid_{grid}, costs_{costs}, state_{grid.size()}, target_mark_(grid.size(), 0u) {
    // Αρχική χωρητικότητα: αρκετή για τις περισσότερες αναζητήσεις, ώστε το
    // heap να μη μεγαλώνει καν στο warm-up. Αν χρειαστεί, μεγαλώνει μία φορά
    // και η χωρητικότητα κρατιέται για τις επόμενες αναζητήσεις.
    heap_.reserve(std::min<std::size_t>(grid.size(), std::size_t{1} << 16));
}

// ---------------------------------------------------------------------------
// Flat binary min-heap (κλειδί f, ισοβαθμία → μεγαλύτερο g, δηλ. πιο κοντά
// στο target). Δεν χρησιμοποιεί std::priority_queue ώστε το clear() να κρατά
// τη χωρητικότητα και να ελέγχουμε πλήρως τις κινήσεις μνήμης.
// ---------------------------------------------------------------------------

namespace {
inline bool before(float fa, float ga, float fb, float gb) noexcept {
    return fa < fb || (fa == fb && ga > gb);
}
}  // namespace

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

// ---------------------------------------------------------------------------
// Κόστη
// ---------------------------------------------------------------------------

// Τα step_cost / heuristic / relax ορίζονται εδώ, στο ίδιο translation unit με
// το search(), ώστε ο compiler να τα κάνει inline στο inner loop.
float AStar::step_cost(CellIndex to, float base) const noexcept {
    const GridCell& c = grid_.at(to);
    const float present = track_halo_.empty()
                              ? c.present_cost
                              : present_factor_ * static_cast<float>(track_halo_[to.index()]);
    return (base + costs_.history_factor * static_cast<float>(c.history_cost)) * (1.0f + present);
}

float AStar::heuristic(std::int32_t x, std::int32_t y) const noexcept {
    const std::int32_t dx = x < tx0_ ? tx0_ - x : (x > tx1_ ? x - tx1_ : 0);
    const std::int32_t dy = y < ty0_ ? ty0_ - y : (y > ty1_ ? y - ty1_ : 0);
    if (!costs_.allow_diagonal) return h_ortho_ * static_cast<float>(dx + dy);
    const std::int32_t lo = std::min(dx, dy), hi = std::max(dx, dy);
    return h_ortho_ * static_cast<float>(hi - lo) + h_diag_ * static_cast<float>(lo);
}

inline void AStar::relax(CellIndex from, float g_from, CellIndex to, std::int32_t x, std::int32_t y,
                         float base, float mult) noexcept {
    const float ng = g_from + step_cost(to, base) * mult;
    if (ng < state_.g(to)) {
        state_.visit(to, ng, from);
        heap_push({ng + heuristic(x, y), ng, to});
    }
}

// ---------------------------------------------------------------------------
// Αναζήτηση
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

    // Heuristic: τα φθηνότερα κόστη κίνησης σε οποιοδήποτε layer, ώστε να μένει
    // admissible και με direction bias (και αν wrong_way < 1).
    const float f = costs_.wrong_way;
    h_ortho_ = costs_.ortho * std::min(1.0f, f);
    h_diag_ = std::min(costs_.diag * std::min(1.0f, 0.5f * (1.0f + f)), 2.0f * h_ortho_);

    tx0_ = ty0_ = std::numeric_limits<std::int32_t>::max();
    tx1_ = ty1_ = std::numeric_limits<std::int32_t>::min();
    for (const CellIndex t : targets) {
        target_mark_[t.index()] = target_token_;
        const GridPos p = grid_.pos(t);
        tx0_ = std::min(tx0_, p.x); tx1_ = std::max(tx1_, p.x);
        ty0_ = std::min(ty0_, p.y); ty1_ = std::max(ty1_, p.y);
    }
    for (const CellIndex s : sources) {
        if (state_.visited(s)) continue;
        state_.visit(s, 0.0f, CellIndex::invalid());
        const GridPos p = grid_.pos(s);
        heap_push({heuristic(p.x, p.y), 0.0f, s});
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
        const SearchCosts::Moves mv = costs_.moves(z);  // direction bias του layer

        // Ορθογώνιες κινήσεις. Οι περάσιμοι γείτονες κρατιούνται για τον
        // έλεγχο corner cutting των διαγωνίων.
        bool open_xm = false, open_xp = false, open_ym = false, open_yp = false;
        const CellIndex xm{ci - 1}, xp{ci + 1}, ym{ci - sy}, yp{ci + sy};
        if (p.x > 0 && grid_.at(xm).passable_for(net))     { open_xm = true; relax(cur.cell, cur.g, xm, p.x - 1, p.y, mv.h); }
        if (p.x + 1 < W && grid_.at(xp).passable_for(net)) { open_xp = true; relax(cur.cell, cur.g, xp, p.x + 1, p.y, mv.h); }
        if (p.y > 0 && grid_.at(ym).passable_for(net))     { open_ym = true; relax(cur.cell, cur.g, ym, p.x, p.y - 1, mv.v); }
        if (p.y + 1 < H && grid_.at(yp).passable_for(net)) { open_yp = true; relax(cur.cell, cur.g, yp, p.x, p.y + 1, mv.v); }

        // Διαγώνιες: μόνο αν και οι δύο ορθογώνιοι γείτονες είναι ανοιχτοί (no
        // corner cutting). Η απόσταση από tracks άλλων nets ελέγχεται από το halo.
        if (costs_.allow_diagonal) {
            const auto diag = [&](bool oa, bool ob, CellIndex to, std::int32_t x, std::int32_t y) {
                if (!oa || !ob) return;
                if (!grid_.at(to).passable_for(net)) return;
                relax(cur.cell, cur.g, to, x, y, mv.d);
            };
            diag(open_xm, open_ym, CellIndex{ci - 1 - sy}, p.x - 1, p.y - 1);
            diag(open_xp, open_ym, CellIndex{ci + 1 - sy}, p.x + 1, p.y - 1);
            diag(open_xm, open_yp, CellIndex{ci - 1 + sy}, p.x - 1, p.y + 1);
            diag(open_xp, open_yp, CellIndex{ci + 1 + sy}, p.x + 1, p.y + 1);
        }

        // Vias: z ± 1 στο ίδιο (x, y). Το κόστος via δεν εξαρτάται από το bias.
        const GridCell& here = grid_.at(cur.cell);
        const auto via = [&](CellIndex to) {
            const GridCell& there = grid_.at(to);
            if (!there.passable_for(net)) return;
            const bool own_pin = here.has(CellFlag::Pin) && there.has(CellFlag::Pin) &&
                                 here.owner == net && there.owner == net;
            if (own_pin) { relax(cur.cell, cur.g, to, p.x, p.y, costs_.via); return; }  // μέσα από την οπή
            if (here.has(CellFlag::ViaForbidden) || there.has(CellFlag::ViaForbidden)) return;
            relax(cur.cell, cur.g, to, p.x, p.y, costs_.via, via_penalty(cur.cell, to));
        };
        if (z > 0) via(CellIndex{ci - sz});
        if (z + 1 < L) via(CellIndex{ci + sz});
    }

    if (!found) return found;
    for (CellIndex c = found; c.valid(); c = state_.parent(c)) path.push_back(c);
    std::reverse(path.begin(), path.end());
    return found;
}

}  // namespace pcb::router
