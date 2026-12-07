// SPDX-License-Identifier: TBD (MIT ή Apache-2.0, βλ. spec §3.1)
//
// A* πάνω στο 3D routing grid.
//
// ─── Κινήσεις ────────────────────────────────────────────────────────────────
//   ορθογώνιες (±x, ±y) στο ίδιο layer       κόστος ortho  (1)
//   διαγώνιες στο ίδιο layer                 κόστος diag   (√2)
//     χωρίς corner cutting: και οι δύο ορθογώνιοι γείτονες πρέπει να είναι
//     περάσιμοι για το net.
//   via (±z) στο ίδιο (x, y)                 κόστος via    (10)
//     επιτρέπεται μόνο αν κανένα από τα δύο κελιά δεν είναι ViaForbidden, εκτός
//     αν είναι κελιά through-hole pin του ίδιου net (η οπή είναι ήδη via).
//
// Κόστος εισόδου σε κελί n (PathFinder, McMurchie & Ebeling 1995):
//     (base_move + history_factor · history(n)) · (1 + present(n))
// Το present(n) το διατηρεί η Occupancy στο GridCell::present_cost (clearance
// halo για κόμβους track). Ένα via πληρώνει επιπλέον
//     · (1 + present_factor · (via_halo(from) + via_halo(to)))
// ώστε να αποφεύγει τα κελιά όπου via θα παραβίαζε clearance άλλου net.
//
// ─── Heuristic ───────────────────────────────────────────────────────────────
// Octile απόσταση (x/y) μέχρι το bounding box των targets. Είναι admissible και
// consistent, γιατί κάθε κίνηση κοστίζει τουλάχιστον το base κόστος της
// (πολλαπλασιαστές ≥ 1) και αγνοεί τα vias (κόστος ≥ 0).
//
// ─── Μνήμη ───────────────────────────────────────────────────────────────────
// g/parent/visited ζουν στο grid::SearchState (O(1) reset με token). Τα targets
// μαρκάρονται με τον ίδιο μηχανισμό (δικό τους token). Το binary heap είναι
// ένα flat std::vector του οποίου η χωρητικότητα διατηρείται ανάμεσα στις
// αναζητήσεις: σε steady state το search loop δεν κάνει καμία δέσμευση μνήμης.
//
// Multi-source: όλες οι πηγές μπαίνουν με g = 0, οπότε η αναζήτηση βρίσκει τη
// φθηνότερη σύνδεση από οποιοδήποτε κελί του ήδη δρομολογημένου δέντρου προς
// το πλησιέστερο target (Steiner-like επέκταση για nets με > 2 pins).
#pragma once

#include "grid/grid3d.hpp"
#include "model/types.hpp"

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace pcb::router {

using grid::CellIndex;
using grid::Grid3D;

struct SearchCosts {
    float ortho          = 1.0f;
    float diag           = 1.41421356f;
    float via            = 10.0f;
    float history_factor = 1.0f;   ///< βάρος του GridCell::history_cost
    bool  allow_diagonal = true;
};

class AStar {
public:
    explicit AStar(const Grid3D& grid, SearchCosts costs = {});

    /// Clearance halo για vias (Occupancy::via_halo) και present factor. Κενό
    /// span = καμία ποινή για vias.
    void set_congestion(std::span<const std::uint16_t> via_halo, float present_factor) noexcept {
        via_halo_ = via_halo;
        present_factor_ = present_factor;
    }

    [[nodiscard]] const SearchCosts& costs() const noexcept { return costs_; }
    void set_costs(const SearchCosts& c) noexcept { costs_ = c; }

    /// Αναζήτηση από οποιαδήποτε πηγή προς οποιοδήποτε target για το `net`.
    /// Επιστρέφει το target που βρέθηκε (invalid() αν δεν υπάρχει διαδρομή) και
    /// γράφει στο `path` τη διαδρομή πηγή → target (το `path` καθαρίζεται πρώτα,
    /// η χωρητικότητά του επαναχρησιμοποιείται).
    CellIndex search(NetId net, std::span<const CellIndex> sources,
                     std::span<const CellIndex> targets, std::vector<CellIndex>& path);

    /// Κελιά που επεκτάθηκαν στην τελευταία αναζήτηση (για στατιστικά/tests).
    [[nodiscard]] std::size_t last_expanded() const noexcept { return expanded_; }

    /// Χωρητικότητα του heap: σταθερή μετά το warm-up (έλεγχος zero-allocation).
    [[nodiscard]] std::size_t heap_capacity() const noexcept { return heap_.capacity(); }

    /// Κόστος εισόδου στο κελί `to` με κίνηση βασικού κόστους `base`.
    [[nodiscard]] float step_cost(CellIndex to, float base) const noexcept;

private:
    struct HeapNode {
        float     f;
        float     g;
        CellIndex cell;
    };

    void  heap_push(HeapNode n) noexcept;
    HeapNode heap_pop() noexcept;

    [[nodiscard]] float heuristic(std::int32_t x, std::int32_t y) const noexcept;
    [[nodiscard]] bool  is_target(CellIndex c) const noexcept {
        return target_mark_[c.index()] == target_token_;
    }
    [[nodiscard]] float via_penalty(CellIndex a, CellIndex b) const noexcept {
        if (via_halo_.empty()) return 1.0f;
        return 1.0f + present_factor_ * static_cast<float>(via_halo_[a.index()] + via_halo_[b.index()]);
    }
    /// (x, y) = συντεταγμένες του `to`, γνωστές από την κίνηση: έτσι το inner
    /// loop δεν κάνει διαιρέσεις (Grid3D::pos) για το heuristic.
    void relax(CellIndex from, float g_from, CellIndex to, std::int32_t x, std::int32_t y, float base,
               float mult = 1.0f) noexcept;

    const Grid3D&                  grid_;
    SearchCosts                    costs_;
    grid::SearchState              state_;
    std::vector<HeapNode>          heap_;
    std::vector<std::uint32_t>     target_mark_;
    std::uint32_t                  target_token_ = 0;
    std::span<const std::uint16_t> via_halo_{};
    float                          present_factor_ = 0.0f;
    std::size_t                    expanded_ = 0;

    // Bounding box των targets της τρέχουσας αναζήτησης (heuristic).
    std::int32_t tx0_ = 0, ty0_ = 0, tx1_ = 0, ty1_ = 0;
};

}  // namespace pcb::router
