// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file optimizer.cpp
// @brief Shortcut and miter passes over routed segments (see optimizer.hpp).
#include "router/optimizer.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace pcb::router {

using grid::GridPos;

namespace {

constexpr double kEps = 1e-4;

struct Dir {
    int dx = 0, dy = 0, dz = 0;
    friend bool operator==(Dir, Dir) = default;
};

/// @brief Optimizes the segments of one net, which has been removed from the
///        Occupancy so its own halo does not block it. `anchors` are cells
///        that must not move (segment joints, pins).
class NetOptimizer {
public:
    NetOptimizer(const grid::RoutingGrid& rg, const Occupancy& occ, const OptimizerOptions& opt,
                 OptimizerStats& st, NetId net, std::vector<CellIndex> anchors)
        : g_{rg.grid}, occ_{occ}, opt_{opt}, st_{st}, net_{net}, anchors_{std::move(anchors)} {}

    /// @brief Alternates shortcut and miter until neither changes p (≤ max_passes).
    void optimize(std::vector<CellIndex>& p) {
        for (int pass = 0; pass < opt_.max_passes; ++pass) {
            const bool a = shortcut(p);
            const bool b = miter(p);
            if (!a && !b) break;
        }
    }

    /// @return Sum of base step costs along p (no congestion terms).
    [[nodiscard]] double path_cost(const std::vector<CellIndex>& p) const {
        double c = 0;
        for (std::size_t k = 1; k < p.size(); ++k) c += step_cost(p[k - 1], p[k]);
        return c;
    }

private:
    // -- Helpers -------------------------------------------------------------
    [[nodiscard]] Dir dir(CellIndex a, CellIndex b) const {
        const GridPos p = g_.pos(a), q = g_.pos(b);
        return {q.x - p.x, q.y - p.y,
                static_cast<int>(q.layer.index()) - static_cast<int>(p.layer.index())};
    }
    /// @brief Base cost of step a -> b with the layer's direction bias (same as A*).
    [[nodiscard]] double step_cost(CellIndex a, CellIndex b) const {
        const Dir d = dir(a, b);
        if (d.dz != 0) return opt_.costs.via;
        const SearchCosts::Moves mv = opt_.costs.moves(g_.pos(a).layer.index());
        if (d.dx != 0 && d.dy != 0) return mv.d;
        return d.dx != 0 ? mv.h : mv.v;
    }
    [[nodiscard]] bool is_anchor(CellIndex c) const {
        return std::binary_search(anchors_.begin(), anchors_.end(), c);
    }
    /// @brief Can this node become a track node of this net (passable, no foreign halo)?
    [[nodiscard]] bool node_ok(CellIndex c) const {
        return g_.at(c).passable_for(net_) && occ_.track_clear(c);
    }

    void rebuild_prefix(const std::vector<CellIndex>& p) {
        const std::size_t n = p.size();
        cost_.assign(n, 0.0);
        bends_.assign(n, 0);
        anch_.assign(n, 0);
        for (std::size_t k = 0; k < n; ++k) {
            if (k > 0) cost_[k] = cost_[k - 1] + step_cost(p[k - 1], p[k]);
            const int bend = (k > 0 && k + 1 < n && !(dir(p[k - 1], p[k]) == dir(p[k], p[k + 1]))) ? 1 : 0;
            bends_[k] = (k > 0 ? bends_[k - 1] : 0) + bend;
            anch_[k] = (k > 0 ? anch_[k - 1] : 0) + (is_anchor(p[k]) ? 1 : 0);
        }
    }
    /// @return 1 if node k is a bend (given its current neighbours).
    [[nodiscard]] int bend_at(const std::vector<CellIndex>& p, std::size_t k) const {
        return (k > 0 && k + 1 < p.size() && !(dir(p[k - 1], p[k]) == dir(p[k], p[k + 1]))) ? 1 : 0;
    }
    /// @brief Bends if p[i..j] became an octile line (m diagonal, s straight
    ///        steps), including the joints at nodes i and j.
    [[nodiscard]] int line_bends(const std::vector<CellIndex>& p, std::size_t i, std::size_t j, int m, int s,
                                 bool diag_first) const {
        if (m == 0 && s == 0) {  // loop: τα p[i-1] → p[i] → p[j+1] ενώνονται απευθείας
            return (i > 0 && j + 1 < p.size() && !(dir(p[i - 1], p[i]) == dir(p[j], p[j + 1]))) ? 1 : 0;
        }
        const GridPos a = g_.pos(p[i]), b = g_.pos(p[j]);
        const int dx = b.x - a.x, dy = b.y - a.y;
        const int sx = (dx > 0) - (dx < 0), sy = (dy > 0) - (dy < 0);
        const Dir dd{sx, sy, 0}, ds = std::abs(dx) > std::abs(dy) ? Dir{sx, 0, 0} : Dir{0, sy, 0};
        const Dir first = (diag_first ? m : s) > 0 ? (diag_first ? dd : ds) : (diag_first ? ds : dd);
        const Dir last  = (diag_first ? s : m) > 0 ? (diag_first ? ds : dd) : (diag_first ? dd : ds);
        int n = (m > 0 && s > 0) ? 1 : 0;
        if (i > 0 && !(dir(p[i - 1], p[i]) == first)) ++n;
        if (j + 1 < p.size() && !(last == dir(p[j], p[j + 1]))) ++n;
        return n;
    }

    /// @brief Count over the open interval (i, j) of a prefix-sum array. O(1).
    [[nodiscard]] static int between(const std::vector<int>& pre, std::size_t i, std::size_t j) {
        return j > i + 1 ? pre[j - 1] - pre[i] : 0;
    }

    /// @brief Canonical octile line from `a` to `b` on one layer: m diagonal and
    ///        s straight steps. Writes the nodes after a, up to and including b,
    ///        into line_. @return false if any node or corner is not allowed.
    bool make_line(CellIndex a, CellIndex b, bool diag_first) {
        line_.clear();
        const GridPos pa = g_.pos(a), pb = g_.pos(b);
        const int dx = pb.x - pa.x, dy = pb.y - pa.y;
        const int ax = std::abs(dx), ay = std::abs(dy);
        const int sx = (dx > 0) - (dx < 0), sy = (dy > 0) - (dy < 0);
        const int m = std::min(ax, ay), s = std::max(ax, ay) - m;
        const Dir dd{sx, sy, 0}, ds = ax > ay ? Dir{sx, 0, 0} : Dir{0, sy, 0};

        GridPos cur = pa;
        const auto step = [&](Dir d) {
            const GridPos nxt{cur.x + d.dx, cur.y + d.dy, cur.layer};
            const CellIndex c = g_.index(nxt);
            if (d.dx != 0 && d.dy != 0) {  // no corner cutting
                if (!g_.at(g_.index({cur.x + d.dx, cur.y, cur.layer})).passable_for(net_)) return false;
                if (!g_.at(g_.index({cur.x, cur.y + d.dy, cur.layer})).passable_for(net_)) return false;
            }
            if (c != b && !node_ok(c)) return false;
            line_.push_back(c);
            cur = nxt;
            return true;
        };
        for (int k = 0; k < (diag_first ? m : s); ++k) if (!step(diag_first ? dd : ds)) return false;
        for (int k = 0; k < (diag_first ? s : m); ++k) if (!step(diag_first ? ds : dd)) return false;
        return true;
    }

    /// @brief p[i+1 .. j-1] <- line_ without its last node (= p[j]).
    void splice(std::vector<CellIndex>& p, std::size_t i, std::size_t j) {
        std::vector<CellIndex> out;
        out.reserve(p.size());
        out.insert(out.end(), p.begin(), p.begin() + static_cast<std::ptrdiff_t>(i) + 1);
        if (!line_.empty()) out.insert(out.end(), line_.begin(), line_.end() - 1);
        out.insert(out.end(), p.begin() + static_cast<std::ptrdiff_t>(j), p.end());
        p.swap(out);
    }

    // -- 1. Shortcut ----------------------------------------------------------
    /// @brief Replaces sub-paths by octile lines when (cost, bends) strictly
    ///        decreases. Prefix sums make each candidate O(line length).
    /// @return true if p changed.
    bool shortcut(std::vector<CellIndex>& p) {
        bool changed = false;
        rebuild_prefix(p);
        for (std::size_t i = 0; i + 2 < p.size(); ++i) {
            const GridPos pi = g_.pos(p[i]);
            const std::size_t jmax = std::min(p.size() - 1, i + static_cast<std::size_t>(opt_.window));
            for (std::size_t j = jmax; j >= i + 2; --j) {
                const GridPos pj = g_.pos(p[j]);
                if (pj.layer != pi.layer || between(anch_, i, j) > 0) continue;
                const int ax = std::abs(pj.x - pi.x), ay = std::abs(pj.y - pi.y);
                const int m = std::min(ax, ay), s = std::max(ax, ay) - m;
                // Ίδια κόστη με το A*: το ευθύ κομμάτι είναι οριζόντιο αν |dx| > |dy|.
                const SearchCosts::Moves mv = opt_.costs.moves(pi.layer.index());
                const double straight = ax > ay ? double{mv.h} : double{mv.v};
                const double new_cost = m * double{mv.d} + s * straight;
                const double old_cost = cost_[j] - cost_[i];
                // Στροφές: εσωτερικές του i..j και στους κόμβους i, j (συνδέσεις με
                // τα p[i-1], p[j+1]), ώστε κάθε αλλαγή να μειώνει αυστηρά το
                // (κόστος, στροφές) και τα περάσματα να μην ανακυκλώνουν.
                const int old_bends = between(bends_, i, j) + bend_at(p, i) + bend_at(p, j);
                if (new_cost > old_cost + kEps) continue;
                const bool cheaper = new_cost < old_cost - kEps;
                bool done = false;
                for (const bool diag_first : {true, false}) {
                    if (!cheaper && line_bends(p, i, j, m, s, diag_first) >= old_bends) continue;
                    if (!make_line(p[i], p[j], diag_first)) continue;
                    done = true;
                    break;
                }
                if (!done) continue;
                splice(p, i, j);
                rebuild_prefix(p);
                ++st_.shortcuts;
                changed = true;
                break;
            }
        }
        return changed;
    }

    // -- 2. Miter 90° corners ---------------------------------------------------
    /// @brief Chamfers 90° corners with the longest legal 45° segment.
    /// @return true if p changed.
    bool miter(std::vector<CellIndex>& p) {
        bool changed = false;
        rebuild_prefix(p);
        for (std::size_t k = 1; k + 1 < p.size(); ++k) {
            const Dir d1 = dir(p[k - 1], p[k]), d2 = dir(p[k], p[k + 1]);
            if (d1.dz != 0 || d2.dz != 0) continue;
            if (std::abs(d1.dx) + std::abs(d1.dy) != 1 || std::abs(d2.dx) + std::abs(d2.dy) != 1) continue;
            if (d1.dx * d2.dx + d1.dy * d2.dy != 0) continue;  // όχι κάθετες

            std::size_t la = 1, lb = 1;  // μήκη των ευθύγραμμων σκελών
            while (la < k && dir(p[k - la - 1], p[k - la]) == d1) ++la;
            while (k + lb + 1 < p.size() && dir(p[k + lb], p[k + lb + 1]) == d2) ++lb;
            const std::size_t mmax = std::min({la, lb, static_cast<std::size_t>(opt_.max_chamfer)});

            for (std::size_t m = mmax; m >= 1; --m) {
                const std::size_t i = k - m, j = k + m;
                if (between(anch_, i, j) > 0) continue;
                if (!make_line(p[i], p[j], true)) continue;
                splice(p, i, j);
                rebuild_prefix(p);
                ++st_.corners_mitered;
                changed = true;
                k = i;  // συνέχεια μετά το νέο chamfer
                break;
            }
        }
        return changed;
    }

    const Grid3D&           g_;
    const Occupancy&        occ_;
    const OptimizerOptions& opt_;
    OptimizerStats&         st_;
    NetId                   net_;
    std::vector<CellIndex>  anchors_;
    std::vector<CellIndex>  line_;
    std::vector<double>     cost_;
    std::vector<int>        bends_, anch_;
};

}  // namespace

OptimizerStats optimize_routes(const grid::RoutingGrid& rg, Occupancy& occ, RouteResult& result,
                               const OptimizerOptions& opt) {
    OptimizerStats st;
    for (NetRoute& r : result.routes) {
        if (!r.routed) continue;
        ++st.nets;
        st.vias_before += r.vias;

        // Σημεία σύνδεσης: η αρχή κάθε τμήματος βρίσκεται σε άλλο τμήμα (ή σε pad)
        // και δεν πρέπει να εξαφανιστεί από αυτό.
        std::vector<CellIndex> anchors;
        for (const auto& seg : r.segments)
            if (!seg.empty()) anchors.push_back(seg.front());
        std::sort(anchors.begin(), anchors.end());

        occ.add(r, -1);
        NetOptimizer o{rg, occ, opt, st, r.net, std::move(anchors)};
        for (auto& seg : r.segments) {
            st.cost_before += o.path_cost(seg);
            o.optimize(seg);
            st.cost_after += o.path_cost(seg);
        }
        finalize_route(rg.grid, r);
        occ.add(r, +1);
        st.vias_after += r.vias;
    }
    return st;
}

}  // namespace pcb::router
