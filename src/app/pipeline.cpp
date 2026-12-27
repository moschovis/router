// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file pipeline.cpp
// @brief Implementation of run_pipeline(): parse, build grid, route,
//        optimize, export — timing each phase (see pipeline.hpp).
#include "app/pipeline.hpp"

#include "dsn/dsn_parser.hpp"
#include "grid/grid_builder.hpp"
#include "router/optimizer.hpp"
#include "router/pathfinder.hpp"

#include <algorithm>
#include <chrono>
#include <memory>
#include <optional>
#include <utility>

namespace pcb::app {

namespace {
using Clock = std::chrono::steady_clock;
/// @return Milliseconds elapsed since t0 (monotonic clock).
double ms_since(Clock::time_point t0) {
    return std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
}

/// @brief One routing attempt. The grid outlives the router and the routes,
///        which refer to its cells.
struct Attempt {
    Board                                board;
    std::unique_ptr<grid::RoutingGrid>   rg;
    router::RouteResult                  routed;
    router::OptimizerStats               optimizer;

    /// @return Nets left open; a conflict means at least one more bad net.
    [[nodiscard]] std::size_t open() const noexcept {
        return routed.unroutable.size() + (routed.conflicts > 0 ? 1 : 0);
    }
    [[nodiscard]] bool complete() const noexcept { return open() == 0; }
    /// @return true if this result is the better one to export.
    [[nodiscard]] bool better_than(const Attempt& o) const noexcept {
        return std::pair{open(), routed.conflicts} < std::pair{o.open(), o.routed.conflicts};
    }
};

/// Iterations for an attempt that has an easier one to fall back on: enough to
/// settle normal congestion without spending the whole budget on a board whose
/// power tracks simply do not fit between its pins.
constexpr int kStrictIterations = 15;
}  // namespace

PipelineResult run_pipeline(std::string_view dsn_text, std::ostream& ses_out,
                            const PipelineOptions& opt) {
    PipelineResult res;

    // 1. Parse
    auto t0 = Clock::now();
    dsn::ParseResult parsed = dsn::parse_dsn(dsn_text);
    if (opt.edge_clearance) parsed.board.rules().edge_clearance = *opt.edge_clearance;
    res.warnings = std::move(parsed.warnings);
    res.times.parse_ms = ms_since(t0);

    // Rule sets to try, strictest first (see pipeline.hpp).
    std::vector<DesignRules> rule_sets{parsed.board.rules()};
    const auto add_rules = [&](Coord width, Coord clearance) {
        DesignRules r = rule_sets.front();
        r.track_width = std::min(r.track_width, width);
        r.clearance = std::min(r.clearance, clearance);
        if (r != rule_sets.back()) rule_sets.push_back(r);
    };
    add_rules(parsed.default_rules.track_width, rule_sets.front().clearance);
    add_rules(parsed.default_rules.track_width, parsed.default_rules.clearance);

    std::optional<Attempt> best;
    const auto attempt = [&](const DesignRules& rules, const router::PathFinderOptions& popt) {
        // 2. Grid + clearance
        t0 = Clock::now();
        Attempt a{parsed.board, nullptr, {}, {}};
        a.board.rules() = rules;
        grid::GridOptions gopt;
        gopt.step = opt.grid_step;
        a.rg = std::make_unique<grid::RoutingGrid>(grid::GridBuilder{a.board, gopt}.build());
        res.times.grid_ms += ms_since(t0);

        // 3. Routing
        t0 = Clock::now();
        router::PathFinder pf{a.board, *a.rg, popt};
        a.routed = pf.run();
        res.times.route_ms += ms_since(t0);

        // 4. Post-route optimization (δεν αλλάζει conflicts: κάθε αλλαγή ελέγχεται)
        t0 = Clock::now();
        if (opt.optimize) {
            router::OptimizerOptions oopt;
            oopt.costs = pf.costs();  // με τις κατευθύνσεις των layers, όπως στο A*
            a.optimizer = router::optimize_routes(*a.rg, pf.occupancy(), a.routed, oopt);
        }
        res.times.optimize_ms += ms_since(t0);
        if (!best || a.better_than(*best)) best.emplace(std::move(a));
        return best->complete();
    };
    router::PathFinderOptions popt;
    popt.costs.wrong_way = opt.wrong_way;
    popt.costs.via = opt.via_cost;
    for (std::size_t k = 0; k < rule_sets.size(); ++k) {
        const bool last = k + 1 == rule_sets.size();
        popt.max_iterations = last ? opt.max_iterations : std::min(opt.max_iterations, kStrictIterations);
        popt.stop_if_unroutable = !last;
        if (attempt(rule_sets[k], popt)) break;
    }
    // Every net has a path, only not all at once: negotiate again, slowly.
    if (!best->complete() && best->routed.unroutable.empty()) (void)attempt(rule_sets.back(), popt.patient());
    Board& board = best->board;
    const grid::RoutingGrid& rg = *best->rg;
    const router::RouteResult& routed = best->routed;
    res.optimizer = best->optimizer;
    res.grid_w = rg.grid.width();
    res.grid_h = rg.grid.height();
    res.grid_layers = rg.grid.layers();

    // The exported width may not exceed what the winning attempt reserved.
    std::string thinner;
    for (const Net& n : board.nets()) {
        if (!n.routable() || n.track_width() <= board.rules().track_width) continue;
        thinner += (thinner.empty() ? "" : ", ") + n.name();
        board.set_net_track_width(n.id(), board.rules().track_width);
    }
    if (!thinner.empty())
        res.warnings.push_back("no room for the net class track width, drawn " +
                               std::to_string(board.rules().track_width / 1000) + " um wide instead: " + thinner);
    if (board.rules().clearance < rule_sets.front().clearance)
        res.warnings.push_back("no room for the net class clearance, " +
                               std::to_string(board.rules().clearance / 1000) + " um kept instead of " +
                               std::to_string(rule_sets.front().clearance / 1000) + " um");

    res.nets_total = routed.routes.size();
    for (const auto& r : routed.routes) res.nets_routed += r.routed ? 1 : 0;
    res.iterations = routed.iterations;
    res.conflicts = routed.conflicts;
    for (const NetId n : routed.unroutable) res.unroutable.push_back(board.net(n).name());

    // 5. Export
    t0 = Clock::now();
    ses::SesOptions sopt;
    sopt.session_name = opt.session_name;
    sopt.design_name = !opt.design_name.empty()     ? opt.design_name
                       : !parsed.design_name.empty() ? parsed.design_name
                                                     : std::string{"design"};
    sopt.via_padstack = parsed.via_padstack;
    res.ses = ses::write_ses(ses_out, board, rg, routed, sopt);
    res.times.export_ms = ms_since(t0);
    return res;
}

}  // namespace pcb::app
