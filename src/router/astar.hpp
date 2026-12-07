// SPDX-License-Identifier: TBD (MIT ή Apache-2.0, βλ. spec §3.1)
//
// A* πάνω στο 3D routing grid.
//
// ─── Κινήσεις ────────────────────────────────────────────────────────────────
//   ορθογώνιες (±x, ±y) στο ίδιο layer       κόστος ortho  (1)
//   διαγώνιες στο ίδιο layer                 κόστος diag   (√2)
//     χωρίς corner cutting: και οι δύο ορθογώνιοι γείτονες πρέπει να είναι
//     περάσιμοι για το net.
//   via (±z) στο ίδιο (x, y)                 κόστος via    (20)
//     επιτρέπεται μόνο αν κανένα από τα δύο κελιά δεν είναι ViaForbidden, εκτός
//     αν είναι κελιά through-hole pin του ίδιου net (η οπή είναι ήδη via).
//
// Direction bias (SearchCosts::wrong_way, preferred): σε layer με προτιμώμενη
// κατεύθυνση (F.Cu οριζόντια, B.Cu κάθετη στα boards του DSN parser), η κίνηση
// κόντρα σε αυτήν κοστίζει ×wrong_way (1.25) και η διαγώνια ×(1 + wrong_way)/2.
//
// Κόστος εισόδου σε κελί n (PathFinder, McMurchie & Ebeling 1995):
//     (base_move + history_factor · history(n)) · (1 + present(n))
// με present(n) = present_factor · track_halo(n) (clearance halo της Occupancy),
// υπολογισμένο κατά την επέκταση. Ένα via πληρώνει επιπλέον
//     · (1 + present_factor · (via_halo(from) + via_halo(to)))
// ώστε να αποφεύγει τα κελιά όπου via θα παραβίαζε clearance άλλου net.
//
// ─── Heuristic ───────────────────────────────────────────────────────────────
// Layer-aware: από κόμβο στο layer z η διαδρομή είτε μένει στο z (και καταλήγει
// σε target του z), είτε κάνει ≥ 1 via. Άρα
//     h = min( P_z(απόσταση ως τα targets του z),  via + P_min(απόσταση ως όλα) )
// όπου P_z = ακριβές κόστος χωρίς εμπόδια με τα κόστη (και το bias) του z, και
// P_min με τα φθηνότερα κόστη κίνησης οποιουδήποτε layer. Κάθε όρος είναι
// consistent (υποπροσθετικό κάτω φράγμα, πολλαπλασιαστές ≥ 1) και ένα via
// κοστίζει ≥ via, άρα και το min. Χωρίς τον όρο του via, ένα SMD target στο
// F.Cu "φαινόταν" εξίσου κοντά από το B.Cu και το A* πλημμύριζε και τα δύο
// layers πριν βρει τη διαδρομή.
//
// Pin escape: μέσα σε r κελιά από τα pins το bias δεν ισχύει. Για τα targets ο
// όρος παραμονής το λαμβάνει υπόψη ακριβώς: P_z((g − r)⁺) + P_min(min(g, r)).
// Ζώνες γύρω από pins-πηγές που η διαδρομή θα ξαναπεράσει δεν λαμβάνονται υπόψη:
// το heuristic μπορεί εκεί να υπερεκτιμά κατά ≤ (wrong_way − 1) · ortho · 2r ανά
// ζώνη, δηλ. η διαδρομή είναι το πολύ τόσο ακριβότερη από τη βέλτιστη.
//
// ─── Reset ανάμεσα σε αναζητήσεις / nets: O(1) ──────────────────────────────
// Κανένα πέρασμα σε όλο το grid: visited/g/parent με epoch token
// (SearchState::begin_search = ++token), targets με δικό τους token, heap με
// clear() που κρατά τη χωρητικότητα, present cost υπολογισμένο από το halo.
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
#include "model/board.hpp"
#include "model/types.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <vector>

namespace pcb::router {

using grid::CellIndex;
using grid::Grid3D;

struct SearchCosts {
    float ortho          = 1.0f;
    float diag           = 1.41421356f;
    /// Base κόστος via σε βήματα track: 20 → ένα via αξίζει μόνο αν γλιτώνει
    /// > 2 mm επίπεδης διαδρομής (grid 0.1 mm), ή > 8 mm κόντρα στο bias του layer.
    float via            = 20.0f;
    float history_factor = 1.0f;   ///< βάρος του GridCell::history_cost

    /// Layer direction bias (2-layer Manhattan στυλ): σε layer με προτιμώμενη
    /// κατεύθυνση, η ορθογώνια κίνηση κόντρα σε αυτήν κοστίζει ortho · wrong_way,
    /// και η διαγώνια (μισή "σωστή", μισή "λάθος") diag · (1 + wrong_way) / 2.
    /// wrong_way = 1 ή preferred = Any → καμία προτίμηση.
    float wrong_way = 1.25f;
    std::array<Direction, LayerMask::kMaxLayers> preferred{};  ///< ανά layer· προεπιλογή Any
    /// Pin escape: σε απόσταση Manhattan ≤ escape_radius κελιών από pin του net
    /// (AStar::set_terminals) δεν εφαρμόζεται το bias, ώστε η έξοδος από το pad
    /// να μην πληρώνει ποινή ή να σπρώχνεται σε via. 0 = απενεργοποιημένο.
    std::int32_t escape_radius = 4;
    bool  allow_diagonal = true;

    /// Κόστη κινήσεων στο layer z: οριζόντια, κάθετη, διαγώνια.
    struct Moves { float h, v, d; };
    [[nodiscard]] Moves moves(std::size_t z) const noexcept {
        const Direction pref = z < preferred.size() ? preferred[z] : Direction::Any;
        if (pref == Direction::Any) return {ortho, ortho, diag};
        const float d = diag * 0.5f * (1.0f + wrong_way);
        return pref == Direction::Horizontal ? Moves{ortho, ortho * wrong_way, d}
                                             : Moves{ortho * wrong_way, ortho, d};
    }
    /// Παίρνει τις προτιμώμενες κατευθύνσεις από τα layers του board.
    void set_preferred(const Board& b) noexcept {
        preferred.fill(Direction::Any);
        for (const Layer& l : b.layers())
            if (l.id.index() < preferred.size()) preferred[l.id.index()] = l.preferred;
    }
};

class AStar {
public:
    explicit AStar(const Grid3D& grid, SearchCosts costs = {});

    /// Congestion από την Occupancy: present cost κελιού = present_factor ·
    /// track_halo[κελί], υπολογισμένο τη στιγμή της επέκτασης. Έτσι η αλλαγή
    /// του present_factor ανάμεσα σε iterations είναι O(1), χωρίς πέρασμα σε
    /// όλο το grid. Κενό track_halo → χρησιμοποιείται το GridCell::present_cost.
    void set_congestion(std::span<const std::uint16_t> track_halo, std::span<const std::uint16_t> via_halo,
                        float present_factor) noexcept {
        track_halo_ = track_halo;
        via_halo_ = via_halo;
        present_factor_ = present_factor;
    }

    /// Pins του net που δρομολογείται (πηγές και targets): γύρω τους ζώνη pin
    /// escape χωρίς direction bias. O(pins · r²), μία φορά ανά net· κανένα
    /// πέρασμα στο grid (token). clear_terminals() = καμία ζώνη.
    void set_terminals(std::span<const CellIndex> pins) noexcept;
    void clear_terminals() noexcept { escape_active_ = false; }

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

    [[nodiscard]] float heuristic(std::int32_t x, std::int32_t y, std::size_t z) const noexcept;
    [[nodiscard]] bool  is_target(CellIndex c) const noexcept {
        return target_mark_[c.index()] == target_token_;
    }
    [[nodiscard]] float via_penalty(CellIndex a, CellIndex b) const noexcept {
        if (via_halo_.empty()) return 1.0f;
        return 1.0f + present_factor_ * static_cast<float>(via_halo_[a.index()] + via_halo_[b.index()]);
    }
    /// (x, y) = συντεταγμένες του `to`, γνωστές από την κίνηση: έτσι το inner
    /// loop δεν κάνει διαιρέσεις (Grid3D::pos) για το heuristic.
    void relax(CellIndex from, float g_from, CellIndex to, std::int32_t x, std::int32_t y, std::size_t z,
               float base, float mult = 1.0f) noexcept;

    const Grid3D&                  grid_;
    SearchCosts                    costs_;
    grid::SearchState              state_;
    std::vector<HeapNode>          heap_;
    std::vector<std::uint32_t>     target_mark_;
    std::uint32_t                  target_token_ = 0;
    std::span<const std::uint16_t> track_halo_{};
    std::span<const std::uint16_t> via_halo_{};
    float                          present_factor_ = 0.0f;
    std::size_t                    expanded_ = 0;

    // Bounding box των targets της τρέχουσας αναζήτησης και κόστη του heuristic.
    std::int32_t tx0_ = 0, ty0_ = 0, tx1_ = 0, ty1_ = 0;
    float        h_ortho_ = 1.0f, h_diag_ = 1.41421356f, h_via_ = 0.0f;
    struct LayerHeuristic {  ///< targets ενός layer και τα κόστη κίνησης του layer
        bool         any = false;
        std::int32_t x0 = std::numeric_limits<std::int32_t>::max(), y0 = x0;
        std::int32_t x1 = std::numeric_limits<std::int32_t>::min(), y1 = x1;
        float        h = 1.0f, v = 1.0f, d = 1.41421356f;
    };
    std::array<LayerHeuristic, LayerMask::kMaxLayers> lh_{};

    // Ζώνες pin escape: 2D mark (x, y) με token, όπως τα targets.
    std::vector<std::uint32_t> escape_mark_;
    std::uint32_t              escape_token_ = 0;
    bool                       escape_active_ = false;
    std::int32_t               h_escape_ = 0;  ///< ακτίνα που λαμβάνει υπόψη το heuristic
};

}  // namespace pcb::router
