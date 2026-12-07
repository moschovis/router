// SPDX-License-Identifier: TBD (MIT ή Apache-2.0, βλ. spec §3.1)
//
// PathFinder: negotiated congestion routing (McMurchie & Ebeling 1995).
//
// ─── Βρόχος ──────────────────────────────────────────────────────────────────
//   iteration 1: δρομολόγηση όλων των nets· επιτρέπονται conflicts, με κόστος
//                present congestion.
//   όσο υπάρχουν conflicts και iteration < max:
//     • history_cost ← history_cost · history_growth + history_increment στους
//       κόμβους σε conflict (γεωμετρική συσσώρευση: κόμβοι που μένουν σε
//       conflict ακριβαίνουν γρήγορα, ώστε δύο nets να μην ανταλλάσσουν το ίδιο
//       conflict σε διαδοχικά iterations)
//     • present_factor *= present_growth
//     • rip-up των nets με conflict και reroute τους
//
// ─── Conflict ────────────────────────────────────────────────────────────────
// Conflict = κόμβος ενός net μέσα στο clearance halo άλλου net (βλ. Occupancy):
// track–track, track–via και via–via αποστάσεις ελέγχονται όλες. Η απόσταση
// από pads την εξασφαλίζει ήδη το GridBuilder (owner / ViaForbidden).
#pragma once

#include "grid/grid_builder.hpp"
#include "model/board.hpp"
#include "router/astar.hpp"
#include "router/occupancy.hpp"
#include "router/route.hpp"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace pcb::router {

struct PathFinderOptions {
    int           max_iterations    = 50;
    /// present_factor στο 1ο iteration. Υψηλό (4): ήδη από την 1η δρομολόγηση τα
    /// nets αποφεύγουν τα halos των προηγούμενων, οπότε τα conflicts του 1ου
    /// iteration είναι λίγα (sample.dsn: 2 αντί 5–6 iterations). Η κοινή χρήση
    /// κελιών μένει επιτρεπτή, άρα η διαπραγμάτευση λειτουργεί όπως πριν.
    float         present_initial   = 4.0f;
    float         present_growth    = 1.6f;   ///< πολλαπλασιαστής ανά iteration
    std::uint16_t history_increment = 1;      ///< αύξηση history ανά κόμβο σε conflict
    float         history_growth    = 1.4f;   ///< πολλαπλασιαστής του υπάρχοντος history (1 = γραμμικό)
    SearchCosts   costs{};
};

class PathFinder {
public:
    /// Το grid τροποποιείται (present/history costs). Τα owner/flags μένουν.
    PathFinder(const Board& board, grid::RoutingGrid& rg, PathFinderOptions opt = {});

    [[nodiscard]] RouteResult run();

    /// Πόσα nets έχουν άξονα στο κελί (μετά το run()).
    [[nodiscard]] std::uint16_t usage(CellIndex c) const noexcept { return occ_.usage(c); }

    /// Κατάσταση clearance μετά το run(): τη χρειάζεται ο optimizer.
    [[nodiscard]] Occupancy&       occupancy() noexcept { return occ_; }
    [[nodiscard]] const Occupancy& occupancy() const noexcept { return occ_; }

    /// Τα κόστη που χρησιμοποιεί το A* (με τις κατευθύνσεις των layers του board):
    /// τα ίδια πρέπει να πάρει και ο optimizer.
    [[nodiscard]] const SearchCosts& costs() const noexcept { return opt_.costs; }

private:
    struct NetTask {
        NetId                               net;
        std::vector<std::vector<CellIndex>> pins;  ///< ανά pad: κελιά πρόσβασης (όλα τα layers για TH)
    };

    bool route_net(const NetTask& task, NetRoute& out);

    const Board&              board_;
    grid::RoutingGrid&        rg_;
    PathFinderOptions         opt_;
    AStar                     astar_;
    Occupancy                 occ_;

    // Scratch buffers, επαναχρησιμοποιούνται σε κάθε net.
    std::vector<CellIndex>    sources_;
    std::vector<CellIndex>    targets_;
    std::vector<CellIndex>    terminals_;
    std::size_t               expanded_ = 0;  ///< A* expansions στο τρέχον iteration  ///< όλα τα pins του net (ζώνες pin escape)
    std::vector<CellIndex>    path_;
    std::vector<CellIndex>    conflict_cells_;
    std::vector<std::uint8_t> pin_done_;
};

}  // namespace pcb::router
