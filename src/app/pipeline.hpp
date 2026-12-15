// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file pipeline.hpp
// @brief End-to-end routing pipeline:
//        DSN -> Board -> 3-D grid -> PathFinder -> optimizer -> SES.
//
// Problem solved
//   One entry point that both the CLI (main.cpp) and the e2e test call, so the
//   test exercises exactly the same code as the executable.
//
// Units: integer nm (Board), grid steps (router), 0.1 µm (SES output).
//
// Callers / dependencies
//   main.cpp, tests/e2e_test.cpp. Uses every routing module.
#pragma once

#include "export/ses_exporter.hpp"
#include "router/optimizer.hpp"
#include "model/types.hpp"

#include <cstddef>
#include <cstdint>
#include <iosfwd>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace pcb::app {

/// @brief User-tunable pipeline settings (mirrors the CLI flags).
struct PipelineOptions {
    std::optional<Coord> grid_step;        ///< nullopt -> from the DSN / default 0.1 mm
    std::optional<Coord> edge_clearance;   ///< nullopt -> DesignRules (default 0.5 mm)
    int                  max_iterations = 50;
    float                wrong_way      = 1.25f; ///< layer direction bias (1 = no preference)
    float                via_cost       = 20.0f; ///< base via cost (in grid steps)
    bool                 optimize       = true;  ///< post-route smoothing / via removal
    std::string          session_name   = "routed.ses";
    std::string          design_name;      ///< empty -> the (pcb ..) name in the DSN
};

/// @brief Wall time per phase, in milliseconds.
struct PhaseTimes {
    double parse_ms  = 0;
    double grid_ms   = 0;
    double route_ms    = 0;
    double optimize_ms = 0;
    double export_ms   = 0;
    [[nodiscard]] double total_ms() const noexcept {
        return parse_ms + grid_ms + route_ms + optimize_ms + export_ms;
    }
};

/// @brief Summary of one pipeline run.
struct PipelineResult {
    PhaseTimes               times;
    std::size_t              nets_total     = 0;  ///< routable nets
    std::size_t              nets_routed    = 0;
    int                      iterations     = 0;
    std::size_t              conflicts      = 0;  ///< overused cells at the end
    std::vector<std::string> unroutable;          ///< net names
    std::vector<std::string> warnings;            ///< from the DSN parser
    std::uint32_t            grid_w = 0, grid_h = 0, grid_layers = 0;
    router::OptimizerStats   optimizer;
    ses::SesStats            ses;

    /// @return true if every net is routed without conflicts.
    [[nodiscard]] bool complete() const noexcept { return conflicts == 0 && unroutable.empty(); }
};

/// @brief Runs the whole pipeline and writes the SES to `ses_out`.
///        Net classes: the first attempt keeps the width and clearance of the
///        strictest class around every track, which satisfies all classes. If
///        that does not route completely (or cannot, within a short run), the
///        next attempts use the default class width, then also its clearance;
///        the best attempt is exported, and a warning names every net drawn
///        thinner than its class asks for. If conflicts remain although every
///        net has a path, a last attempt negotiates slowly
///        (PathFinderOptions::patient(); minutes on a dense board).
/// @param dsn_text DSN file contents. @param ses_out Output stream. @param opt Options.
/// @return Statistics and timings.
/// @throws DsnError, std::invalid_argument, std::length_error on bad input.
PipelineResult run_pipeline(std::string_view dsn_text, std::ostream& ses_out,
                            const PipelineOptions& opt = {});

}  // namespace pcb::app
