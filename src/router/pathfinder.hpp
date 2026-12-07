// SPDX-License-Identifier: TBD (MIT ή Apache-2.0, βλ. spec §3.1)
//
// PathFinder: negotiated congestion routing (McMurchie & Ebeling 1995).
//
// ─── Βρόχος ──────────────────────────────────────────────────────────────────
//   iteration 1: δρομολόγηση όλων των nets· τα nets επιτρέπεται να μοιράζονται
//                κελιά, πληρώνοντας present congestion cost.
//   όσο υπάρχουν conflicts (κελί με usage > 1) και iteration < max:
//     • history_cost += history_increment σε κάθε overused κελί
//     • present_factor *= present_growth
//     • rip-up των nets που περνούν από overused κελί και reroute τους
//
// Το present cost ενός κελιού είναι  present_factor · usage(κελί), όπου usage
// μετρά τα nets (πλην του τρέχοντος, που έχει γίνει rip-up) που περνούν από
// εκεί. Το A* πληρώνει (base + history) · (1 + present) για κάθε κελί.
//
// ─── Περιορισμός v1 ──────────────────────────────────────────────────────────
// Conflict = δύο nets στο ίδιο κελί (ή διασταύρωση διαγωνίων, που το A*
// απαγορεύει απευθείας). Η απόσταση track–track (clearance + πλάτος) και το
// μέγεθος του via ανάμεσα σε routed nets δεν ελέγχονται ακόμη: αυτό είναι
// δουλειά επόμενης φάσης (inflation της κατάληψης ή DRC pass).
#pragma once

#include "grid/grid_builder.hpp"
#include "model/board.hpp"
#include "router/astar.hpp"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace pcb::router {

struct PathFinderOptions {
    int           max_iterations    = 50;
    float         present_initial   = 0.5f;   ///< present_factor στο 1ο reroute
    float         present_growth    = 1.6f;   ///< πολλαπλασιαστής ανά iteration
    std::uint16_t history_increment = 1;      ///< αύξηση history ανά overused κελί
    SearchCosts   costs{};
};

/// Η διαδρομή ενός net: ένα ή περισσότερα τμήματα (ένα ανά σύνδεση pin στο
/// δέντρο). Κάθε τμήμα ξεκινά από κελί του ήδη υπάρχοντος δέντρου.
struct NetRoute {
    NetId                               net{};
    bool                                routed = false;
    std::vector<std::vector<CellIndex>> segments;
    std::vector<CellIndex>              cells;   ///< μοναδικά κελιά του δέντρου
    std::size_t                         vias = 0;
};

struct RouteResult {
    std::vector<NetRoute> routes;          ///< ένα ανά routable net
    int                   iterations = 0;
    std::size_t           conflicts  = 0;  ///< overused κελιά στο τέλος
    std::vector<NetId>    unroutable;      ///< nets χωρίς καμία διαδρομή
    [[nodiscard]] bool success() const noexcept { return conflicts == 0 && unroutable.empty(); }
};

class PathFinder {
public:
    /// Το grid τροποποιείται (present/history costs). Τα owner/flags μένουν.
    PathFinder(const Board& board, grid::RoutingGrid& rg, PathFinderOptions opt = {});

    [[nodiscard]] RouteResult run();

    /// Πόσα nets περνούν από το κελί (μετά το run()).
    [[nodiscard]] std::uint16_t usage(CellIndex c) const noexcept { return usage_[c.index()]; }

private:
    struct NetTask {
        NetId                                net;
        std::vector<std::vector<CellIndex>>  pins;  ///< ανά pad: κελιά πρόσβασης (όλα τα layers για TH)
    };

    bool route_net(const NetTask& task, NetRoute& out);
    void add_usage(const NetRoute& r, int delta) noexcept;
    void refresh_present() noexcept;
    [[nodiscard]] std::size_t count_overused() const noexcept;
    [[nodiscard]] bool touches_overuse(const NetRoute& r) const noexcept;

    const Board&               board_;
    grid::RoutingGrid&         rg_;
    PathFinderOptions          opt_;
    AStar                      astar_;
    std::vector<std::uint16_t> usage_;
    float                      present_factor_ = 0.0f;

    // Scratch buffers, επαναχρησιμοποιούνται σε κάθε net.
    std::vector<CellIndex>     sources_;
    std::vector<CellIndex>     targets_;
    std::vector<CellIndex>     path_;
    std::vector<std::uint8_t>  pin_done_;
};

}  // namespace pcb::router
