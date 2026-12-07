// SPDX-License-Identifier: TBD (MIT ή Apache-2.0, βλ. spec §3.1)
//
// End-to-end pipeline: DSN → Board → 3D grid → PathFinder → optimizer → SES.
// Το χρησιμοποιούν και το CLI (main.cpp) και το e2e test, ώστε το test να
// τρέχει ακριβώς τον ίδιο κώδικα με το εκτελέσιμο.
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

struct PipelineOptions {
    std::optional<Coord> grid_step;        ///< nullopt → από το DSN / προεπιλογή 0.1 mm
    std::optional<Coord> edge_clearance;   ///< nullopt → DesignRules (προεπιλογή 0.5 mm)
    int                  max_iterations = 50;
    float                wrong_way      = 1.25f; ///< layer direction bias (1 = καμία προτίμηση)
    float                via_cost       = 20.0f; ///< base κόστος via (σε βήματα grid)
    bool                 optimize       = true;  ///< post-route smoothing / via removal
    std::string          session_name   = "routed.ses";
    std::string          design_name;      ///< κενό → το όνομα του (pcb ..) στο DSN
};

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

struct PipelineResult {
    PhaseTimes               times;
    std::size_t              nets_total     = 0;  ///< routable nets
    std::size_t              nets_routed    = 0;
    int                      iterations     = 0;
    std::size_t              conflicts      = 0;  ///< overused κελιά στο τέλος
    std::vector<std::string> unroutable;          ///< ονόματα nets
    std::vector<std::string> warnings;            ///< από τον DSN parser
    std::uint32_t            grid_w = 0, grid_h = 0, grid_layers = 0;
    router::OptimizerStats   optimizer;
    ses::SesStats            ses;

    [[nodiscard]] bool complete() const noexcept { return conflicts == 0 && unroutable.empty(); }
};

/// Τρέχει όλο το pipeline και γράφει το SES στο `ses_out`. Ρίχνει για λάθη
/// εισόδου (DsnError, std::invalid_argument, std::length_error).
PipelineResult run_pipeline(std::string_view dsn_text, std::ostream& ses_out,
                            const PipelineOptions& opt = {});

}  // namespace pcb::app
