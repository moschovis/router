// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file pathfinder.cpp
// @brief Negotiated-congestion loop and per-net tree growth (see pathfinder.hpp).
#include "router/pathfinder.hpp"

#include <algorithm>
#include <chrono>
#include <limits>

namespace pcb::router {

using grid::CellFlag;
using grid::GridCell;
using grid::GridPos;

PathFinder::PathFinder(const Board& board, grid::RoutingGrid& rg, PathFinderOptions opt)
    : board_{board},
      rg_{rg},
      opt_{opt},
      astar_{rg.grid, opt.costs},
      occ_{board, rg.grid, rg.xf.step()} {
    // Direction bias: οι προτιμώμενες κατευθύνσεις έρχονται από τα layers του board.
    opt_.costs.set_preferred(board);
    astar_.set_costs(opt_.costs);
}

// ---------------------------------------------------------------------------
// Routing one net: a tree grown by multi-source A*.
// Sources = every cell already in the tree, targets = cells of unconnected
// pins; each search attaches the cheapest-to-reach pin (Prim-like Steiner
// approximation).
// ---------------------------------------------------------------------------

bool PathFinder::route_net(const NetTask& task, NetRoute& out) {
    out.net = task.net;
    out.routed = false;
    out.segments.clear();

    const std::size_t n = task.pins.size();
    pin_done_.assign(n, 0);
    sources_.assign(task.pins[0].begin(), task.pins[0].end());
    pin_done_[0] = 1;

    terminals_.clear();
    for (const auto& pc : task.pins) terminals_.insert(terminals_.end(), pc.begin(), pc.end());
    astar_.set_terminals(terminals_);

    for (std::size_t remaining = n - 1; remaining > 0; --remaining) {
        targets_.clear();
        for (std::size_t i = 0; i < n; ++i)
            if (!pin_done_[i]) targets_.insert(targets_.end(), task.pins[i].begin(), task.pins[i].end());

        const CellIndex hit = astar_.search(task.net, sources_, targets_, path_);
        expanded_ += astar_.last_expanded();
        if (!hit) {
            finalize_route(rg_.grid, out);
            return false;
        }

        // Ποιο pin συνδέθηκε; Όλα τα κελιά του (π.χ. και τα δύο layers ενός TH
        // pad) γίνονται μέρος του δέντρου.
        for (std::size_t i = 0; i < n; ++i) {
            if (pin_done_[i]) continue;
            const auto& pc = task.pins[i];
            if (std::find(pc.begin(), pc.end(), hit) == pc.end()) continue;
            pin_done_[i] = 1;
            sources_.insert(sources_.end(), pc.begin(), pc.end());
            break;
        }
        sources_.insert(sources_.end(), path_.begin() + 1, path_.end());  // path_[0] ήδη στο δέντρο
        out.segments.push_back(path_);
    }

    finalize_route(rg_.grid, out);
    out.routed = true;
    return true;
}

// ---------------------------------------------------------------------------
// Negotiated congestion loop
// Present cost: p_fac grows geometrically per iteration (present_growth), so
// sharing becomes ever less acceptable. History cost: permanent, compounding
// penalty on cells that remain contested. Only conflicting nets are ripped up.
// ---------------------------------------------------------------------------

RouteResult PathFinder::run() {
    const grid::Grid3D& g = rg_.grid;

    // Εργασίες: για κάθε routable net, τα κελιά πρόσβασης κάθε pad. Για TH pads
    // όλα τα layers του pad στο ίδιο (x, y), ώστε το δέντρο να αλλάζει layer
    // μέσα από την οπή χωρίς επιπλέον via.
    std::vector<NetTask> tasks;
    for (const Net& net : board_.nets()) {
        if (!net.routable()) continue;
        NetTask t{net.id(), {}};
        for (const PadId pid : net.pads()) {
            const CellIndex acc = rg_.pad_access[pid.index()];
            if (!acc) continue;
            const Pad&    pad = board_.pad(pid);
            const GridPos ap  = g.pos(acc);
            std::vector<CellIndex> cells{acc};
            for (std::size_t z = 0; z < g.layers(); ++z) {
                const LayerId l = LayerId::from_index(z);
                if (l == ap.layer || !pad.on_layer(l)) continue;
                const CellIndex c = g.index({ap.x, ap.y, l});
                const GridCell& gc = g.at(c);
                if (gc.has(CellFlag::Pin) && gc.owner == net.id()) cells.push_back(c);
            }
            t.pins.push_back(std::move(cells));
        }
        if (t.pins.size() >= 2) tasks.push_back(std::move(t));
    }

    RouteResult res;
    res.routes.resize(tasks.size());
    rg_.grid.reset_costs();
    occ_.clear();
    float present = opt_.present_initial;
    occ_.set_present_factor(present);
    astar_.set_congestion(occ_.track_halo(), occ_.via_halo(), present);

    using Clock = std::chrono::steady_clock;
    auto t_iter = Clock::now();
    IterationStats it{};
    expanded_ = 0;

    // Iteration 1: όλα τα nets.
    for (std::size_t i = 0; i < tasks.size(); ++i)
        if (route_net(tasks[i], res.routes[i])) occ_.add(res.routes[i], +1);
        else if (opt_.stop_if_unroutable) break;
    it.rerouted = tasks.size();
    res.iterations = 1;

    for (;;) {
        res.conflicts = 0;
        conflict_cells_.clear();
        for (const NetRoute& r : res.routes)
            if (r.routed) occ_.conflict_cells(r, conflict_cells_);
        res.conflicts = conflict_cells_.size();
        it.conflicts = res.conflicts;
        it.expanded = expanded_;
        it.ms = std::chrono::duration<double, std::milli>(Clock::now() - t_iter).count();
        res.trace.push_back(it);
        const bool hopeless = opt_.stop_if_unroutable &&
                              std::ranges::any_of(res.routes, [](const NetRoute& r) { return !r.routed; });
        if (res.conflicts == 0 || hopeless || res.iterations >= opt_.max_iterations) break;
        t_iter = Clock::now();
        it = IterationStats{};
        expanded_ = 0;

        // History: μόνιμη ποινή στους κόμβους που παραμένουν σε conflict.
        for (const CellIndex c : conflict_cells_) {
            GridCell& cell = rg_.grid.at(c);
            const float h = static_cast<float>(cell.history_cost) * opt_.history_growth +
                            static_cast<float>(opt_.history_increment);
            cell.history_cost = static_cast<std::uint16_t>(
                std::min(h + 0.5f, static_cast<float>(std::numeric_limits<std::uint16_t>::max())));
        }
        present *= opt_.present_growth;
        occ_.set_present_factor(present);  // O(1): κανένα πέρασμα σε όλο το grid
        astar_.set_congestion(occ_.track_halo(), occ_.via_halo(), present);
        ++res.iterations;

        // Rip-up & reroute μόνο των nets με conflict. Όσα δεν βρήκαν διαδρομή
        // δεν θα βρουν ούτε τώρα (βλ. header).
        for (std::size_t i = 0; i < tasks.size(); ++i) {
            NetRoute& r = res.routes[i];
            if (!r.routed || occ_.conflicts(r) == 0) continue;
            occ_.add(r, -1);
            if (route_net(tasks[i], r)) occ_.add(r, +1);
            ++it.rerouted;
        }
    }

    for (const NetRoute& r : res.routes)
        if (!r.routed) res.unroutable.push_back(r.net);
    return res;
}

}  // namespace pcb::router
