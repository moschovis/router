// SPDX-License-Identifier: TBD (MIT ή Apache-2.0, βλ. spec §3.1)
//
// Post-route optimizer: καθαρίζει τις διαδρομές του PathFinder χωρίς να
// αλλάζει την τοπολογία των nets.
//
// ─── Περάσματα (ανά τμήμα διαδρομής, σε κελιά του grid) ──────────────────────
//   1. Shortcut: για κόμβους i < j στο ίδιο layer, αν η κανονική octile γραμμή
//      i → j (διαγώνιο + ευθύ, με όποια σειρά χωρά) είναι ελεύθερη και
//      φθηνότερη ή ίσου κόστους με λιγότερες στροφές, αντικαθιστά το i..j.
//      Αυτό αφαιρεί:
//        • zig-zag / staircase (→↑→↑ γίνεται ↗↗)
//        • περιττά vias: ένα ζεύγος αλλαγών layer που δεν χρειάζεται (κόστος
//          via 10) παρακάμπτεται με γραμμή στο αρχικό layer, και τα loops
//          z0 → z1 → z0 στο ίδιο (x, y) εξαφανίζονται
//   2. Miter: κάθε 90° γωνία με ορθογώνια σκέλη γίνεται δύο στροφές 45° με το
//      μεγαλύτερο chamfer (≤ max_chamfer κελιά) που επιτρέπει το clearance.
// Τα συγγραμμικά βήματα ενώνονται στην εξαγωγή (ses::simplify_route).
//
// ─── Ασφάλεια ────────────────────────────────────────────────────────────────
// Το net αφαιρείται από την Occupancy πριν τη βελτιστοποίηση και ξαναμπαίνει
// μετά. Κάθε νέος κόμβος πρέπει να είναι περάσιμος (pads/obstacles) και εκτός
// halo άλλων nets, και οι διαγώνιες δεν κόβουν γωνίες. Άρα ο optimizer δεν
// δημιουργεί ποτέ νέα παραβίαση clearance. Τα σημεία σύνδεσης των τμημάτων
// (αρχή κάθε τμήματος) δεν μετακινούνται, οπότε το δέντρο μένει συνδεδεμένο.
#pragma once

#include "grid/grid_builder.hpp"
#include "router/astar.hpp"
#include "router/occupancy.hpp"
#include "router/route.hpp"

#include <cstddef>

namespace pcb::router {

struct OptimizerOptions {
    int         max_passes  = 3;   ///< επαναλήψεις shortcut+miter ανά τμήμα
    int         window      = 96;  ///< μέγιστη απόσταση (σε κόμβους) για shortcut
    int         max_chamfer = 8;   ///< μέγιστο μήκος chamfer σε κελιά
    SearchCosts costs{};           ///< base κόστη (ortho/diag/via) για τη σύγκριση
};

struct OptimizerStats {
    std::size_t nets            = 0;
    std::size_t shortcuts       = 0;  ///< αντικαταστάσεις υπο-διαδρομών
    std::size_t corners_mitered = 0;
    std::size_t vias_before     = 0;
    std::size_t vias_after      = 0;
    double      cost_before     = 0;  ///< άθροισμα base κόστους (ortho/diag/via)
    double      cost_after      = 0;
};

/// Βελτιστοποιεί όλα τα routed nets. Η `occ` πρέπει να περιέχει όλα τα routes
/// του `result` (όπως την αφήνει το PathFinder::run()).
OptimizerStats optimize_routes(const grid::RoutingGrid& rg, Occupancy& occ, RouteResult& result,
                               const OptimizerOptions& opt = {});

}  // namespace pcb::router
