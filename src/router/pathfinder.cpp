// SPDX-License-Identifier: TBD (MIT ή Apache-2.0, βλ. spec §3.1)
#include "router/pathfinder.hpp"

#include <algorithm>
#include <limits>

namespace pcb::router {

using grid::CellFlag;
using grid::GridCell;
using grid::GridPos;

PathFinder::PathFinder(const Board& board, grid::RoutingGrid& rg, PathFinderOptions opt)
    : board_{board}, rg_{rg}, opt_{opt}, astar_{rg.grid, opt.costs}, usage_(rg.grid.size(), 0) {
    astar_.set_occupancy(usage_);
}

// ---------------------------------------------------------------------------
// Κατάληψη κελιών και present cost
// ---------------------------------------------------------------------------

void PathFinder::add_usage(const NetRoute& r, int delta) noexcept {
    for (const CellIndex c : r.cells) {
        std::uint16_t& u = usage_[c.index()];
        u = static_cast<std::uint16_t>(static_cast<int>(u) + delta);
        rg_.grid.at(c).present_cost = present_factor_ * static_cast<float>(u);
    }
}

void PathFinder::refresh_present() noexcept {
    auto cells = rg_.grid.cells();
    for (std::size_t i = 0; i < cells.size(); ++i)
        cells[i].present_cost = present_factor_ * static_cast<float>(usage_[i]);
}

std::size_t PathFinder::count_overused() const noexcept {
    return static_cast<std::size_t>(
        std::count_if(usage_.begin(), usage_.end(), [](std::uint16_t u) { return u > 1; }));
}

bool PathFinder::touches_overuse(const NetRoute& r) const noexcept {
    return std::any_of(r.cells.begin(), r.cells.end(),
                       [&](CellIndex c) { return usage_[c.index()] > 1; });
}

// ---------------------------------------------------------------------------
// Δρομολόγηση ενός net: δέντρο που μεγαλώνει με multi-source A*
// ---------------------------------------------------------------------------

bool PathFinder::route_net(const NetTask& task, NetRoute& out) {
    out.net = task.net;
    out.routed = false;
    out.segments.clear();
    out.cells.clear();
    out.vias = 0;

    const std::size_t n = task.pins.size();
    pin_done_.assign(n, 0);
    sources_.assign(task.pins[0].begin(), task.pins[0].end());
    pin_done_[0] = 1;

    for (std::size_t remaining = n - 1; remaining > 0; --remaining) {
        targets_.clear();
        for (std::size_t i = 0; i < n; ++i)
            if (!pin_done_[i]) targets_.insert(targets_.end(), task.pins[i].begin(), task.pins[i].end());

        const CellIndex hit = astar_.search(task.net, sources_, targets_, path_);
        if (!hit) return false;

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
        // path_[0] ανήκει ήδη στο δέντρο.
        sources_.insert(sources_.end(), path_.begin() + 1, path_.end());
        for (std::size_t k = 1; k < path_.size(); ++k)
            if (rg_.grid.pos(path_[k]).layer != rg_.grid.pos(path_[k - 1]).layer) ++out.vias;
        out.segments.push_back(path_);
    }

    out.cells = sources_;
    std::sort(out.cells.begin(), out.cells.end());
    out.cells.erase(std::unique(out.cells.begin(), out.cells.end()), out.cells.end());
    out.routed = true;
    return true;
}

// ---------------------------------------------------------------------------
// Negotiated congestion loop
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
    std::fill(usage_.begin(), usage_.end(), std::uint16_t{0});
    present_factor_ = opt_.present_initial;

    // Iteration 1: όλα τα nets.
    for (std::size_t i = 0; i < tasks.size(); ++i)
        if (route_net(tasks[i], res.routes[i])) add_usage(res.routes[i], +1);
    res.iterations = 1;

    for (;;) {
        res.conflicts = count_overused();
        if (res.conflicts == 0 || res.iterations >= opt_.max_iterations) break;

        // History: μόνιμη ποινή στα κελιά που παραμένουν συμφορημένα.
        auto cells = rg_.grid.cells();
        for (std::size_t i = 0; i < cells.size(); ++i) {
            if (usage_[i] <= 1) continue;
            const unsigned h = cells[i].history_cost + unsigned{opt_.history_increment};
            cells[i].history_cost = static_cast<std::uint16_t>(
                std::min<unsigned>(h, std::numeric_limits<std::uint16_t>::max()));
        }
        present_factor_ *= opt_.present_growth;
        refresh_present();
        ++res.iterations;

        // Rip-up & reroute μόνο των nets που εμπλέκονται σε conflict.
        for (std::size_t i = 0; i < tasks.size(); ++i) {
            NetRoute& r = res.routes[i];
            if (r.routed && !touches_overuse(r)) continue;
            if (r.routed) add_usage(r, -1);
            if (route_net(tasks[i], r)) add_usage(r, +1);
        }
    }

    for (const NetRoute& r : res.routes)
        if (!r.routed) res.unroutable.push_back(r.net);
    return res;
}

}  // namespace pcb::router
