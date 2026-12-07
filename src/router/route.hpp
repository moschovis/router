// SPDX-License-Identifier: TBD (MIT ή Apache-2.0, βλ. spec §3.1)
//
// Αποτέλεσμα routing ενός net και όλου του board (κοινό για PathFinder,
// Occupancy, optimizer και SES exporter).
#pragma once

#include "grid/grid3d.hpp"
#include "model/types.hpp"

#include <cstddef>
#include <vector>

namespace pcb::router {

using grid::CellIndex;
using grid::Grid3D;

/// Η διαδρομή ενός net: ένα ή περισσότερα τμήματα (ένα ανά σύνδεση pin στο
/// δέντρο). Κάθε τμήμα ξεκινά από κελί του ήδη υπάρχοντος δέντρου.
struct NetRoute {
    NetId                               net{};
    bool                                routed = false;
    std::vector<std::vector<CellIndex>> segments;
    std::vector<CellIndex>              cells;      ///< μοναδικοί κόμβοι όλων των τμημάτων (ταξινομημένοι)
    std::vector<CellIndex>              via_cells;  ///< κόμβοι που είναι via (και στα δύο layers), ταξινομημένοι
    std::size_t                         vias = 0;   ///< πλήθος αλλαγών layer που είναι via
};

/// Στατιστικά ενός PathFinder iteration (διάγνωση σύγκλισης).
struct IterationStats {
    std::size_t rerouted  = 0;   ///< nets που δρομολογήθηκαν σε αυτό το iteration
    std::size_t conflicts = 0;   ///< κόμβοι σε conflict στο τέλος του
    std::size_t expanded  = 0;   ///< κόμβοι που επέκτεινε το A*
    double      ms        = 0;
};

struct RouteResult {
    std::vector<NetRoute> routes;          ///< ένα ανά routable net
    std::vector<IterationStats> trace;     ///< ένα ανά iteration
    int                   iterations = 0;
    std::size_t           conflicts  = 0;  ///< κόμβοι σε clearance conflict στο τέλος
    std::vector<NetId>    unroutable;      ///< nets χωρίς καμία διαδρομή
    [[nodiscard]] bool success() const noexcept { return conflicts == 0 && unroutable.empty(); }
};

/// Αλλαγή layer μέσα σε through-hole pin του ίδιου net: η οπή κάνει τη σύνδεση, όχι via.
[[nodiscard]] bool through_pin_hop(const Grid3D& g, CellIndex a, CellIndex b, NetId net) noexcept;

/// Ξαναϋπολογίζει cells, via_cells και vias από τα segments.
void finalize_route(const Grid3D& g, NetRoute& r);

}  // namespace pcb::router
