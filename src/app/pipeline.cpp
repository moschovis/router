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

#include <chrono>

namespace pcb::app {

namespace {
using Clock = std::chrono::steady_clock;
/// @return Milliseconds elapsed since t0 (monotonic clock).
double ms_since(Clock::time_point t0) {
    return std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
}
}  // namespace

PipelineResult run_pipeline(std::string_view dsn_text, std::ostream& ses_out,
                            const PipelineOptions& opt) {
    PipelineResult res;

    // 1. Parse
    auto t0 = Clock::now();
    dsn::ParseResult parsed = dsn::parse_dsn(dsn_text);
    if (opt.edge_clearance) parsed.board.rules().edge_clearance = *opt.edge_clearance;
    const Board& board = parsed.board;
    res.warnings = std::move(parsed.warnings);
    res.times.parse_ms = ms_since(t0);

    // 2. Grid + clearance
    t0 = Clock::now();
    grid::GridOptions gopt;
    gopt.step = opt.grid_step;
    grid::RoutingGrid rg = grid::GridBuilder{board, gopt}.build();
    res.grid_w = rg.grid.width();
    res.grid_h = rg.grid.height();
    res.grid_layers = rg.grid.layers();
    res.times.grid_ms = ms_since(t0);

    // 3. Routing
    t0 = Clock::now();
    router::PathFinderOptions popt;
    popt.max_iterations = opt.max_iterations;
    popt.costs.wrong_way = opt.wrong_way;
    popt.costs.via = opt.via_cost;
    router::PathFinder pf{board, rg, popt};
    router::RouteResult routed = pf.run();
    res.times.route_ms = ms_since(t0);

    // 4. Post-route optimization (δεν αλλάζει conflicts: κάθε αλλαγή ελέγχεται)
    t0 = Clock::now();
    if (opt.optimize) {
        router::OptimizerOptions oopt;
        oopt.costs = pf.costs();  // με τις κατευθύνσεις των layers, όπως στο A*
        res.optimizer = router::optimize_routes(rg, pf.occupancy(), routed, oopt);
    }
    res.times.optimize_ms = ms_since(t0);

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
