// SPDX-License-Identifier: TBD (MIT ή Apache-2.0, βλ. spec §3.1)
//
// GridBuilder: Board → RoutingGrid. Rasterizes pads με clearance και το
// περιθώριο από το περίγραμμα.
//
// ─── Τι σημαίνει "μπλοκαρισμένος κόμβος" ─────────────────────────────────────
// Ο κόμβος είναι θέση για τον ΑΞΟΝΑ ενός track πλάτους w. Ένα track ξένου net
// σε κόμβο n είναι νόμιμο μόνο αν  dist(n, pad) ≥ clearance + w/2. Άρα γύρω από
// κάθε pad κρατάμε την περιοχή
//
//     pad ⊕ e,   e = clearance + ⌈w/2⌉   (+ μικρό περιθώριο για κύκλους, βλ. κάτω)
//
// Σε όλους τους υπολογισμούς η στρογγύλευση γίνεται προς την ασφαλή πλευρά:
// η περιοχή μεγαλώνει (ceil), ποτέ δεν μικραίνει. Τα όρια κελιών υπολογίζονται
// σε int64 και κόβονται (clamp) στο grid, άρα pads στην άκρη ή έξω από το board
// δεν προκαλούν underflow.
//
// ─── Κανόνες σήμανσης (ανά layer του pad) ────────────────────────────────────
//   core (κόμβοι πάνω στο χαλκό):    flag Pin, owner = net του pad
//   clearance (pad ⊕ e, εκτός core): owner = net του pad
//   ίδιος κόμβος, διαφορετικά nets:  Obstacle (κανείς δεν περνά)
//   pad χωρίς net:                   core και clearance = Obstacle
//   access κόμβος (πλησιέστερος στο κέντρο του pad): πάντα owner = net, χωρίς
//     Obstacle, ώστε κάθε pad να είναι προσβάσιμο ακόμη και σε fine pitch.
//   via: ViaForbidden σε όλα τα layers μέσα σε  pad ⊕ (via_d/2 + clearance).
//
// ─── Περίγραμμα (edge keepout) ───────────────────────────────────────────────
// Το περίγραμμα είναι πολύγωνο (Board::outline_polygon, ή το ορθογώνιο outline).
// Obstacle:      κόμβοι εκτός πολυγώνου ή σε απόσταση < m_t από κάποια πλευρά,
//                m_t = ⌈√((edge + ⌈w/2⌉)² + step²/2)⌉ (βλ. edge_track_margin)
// ViaForbidden:  το ίδιο με m_v = edge + ⌈via_d/2⌉ (το via είναι κύκλος στον κόμβο)
// Το step²/2 καλύπτει τα τμήματα ανάμεσα σε κόμβους κοντά σε κορυφές (π.χ.
// εσωτερική γωνία ενός L-shaped board), όπως και στο clearance μεταξύ nets.
//
// ─── Διαγώνιες κινήσεις ──────────────────────────────────────────────────────
// Ένα ευθύγραμμο τμήμα ανάμεσα σε δύο ελεύθερους κόμβους δεν πρέπει να "κόβει"
// την περιοχή. Για ορθογώνια (axis-aligned, πλευρά > step) αυτό ισχύει για
// ορθογώνιες κινήσεις, και για διαγώνιες εφόσον ο router δεν κάνει corner
// cutting (ελέγχει και τους δύο ορθογώνιους γείτονες). Για κύκλους μια χορδή
// μπορεί να μπει ελάχιστα μέσα (sagitta)· γι' αυτό η ακτίνα μεγαλώνει κατά
// ⌈R − √(R² − step²/2)⌉, το βέλος της διαγώνιας χορδής (≈ 5.6 µm στις προεπιλογές).
#pragma once

#include "grid/grid3d.hpp"
#include "model/board.hpp"

#include <optional>
#include <vector>

namespace pcb::grid {

struct GridOptions {
    /// Βήμα grid σε nm. nullopt → board.rules().grid_step (προεπιλογή 0.1 mm).
    std::optional<Coord> step;
};

/// Ένα ορθογώνιο σε δείκτες grid, κλειστό [x0, x1] × [y0, y1]. Κενό αν x0 > x1
/// ή y0 > y1. Τα όρια είναι int64 ώστε να μην υπάρχει underflow πριν το clamp.
struct CellRange {
    Wide x0 = 0, y0 = 0, x1 = -1, y1 = -1;
    [[nodiscard]] constexpr bool empty() const noexcept { return x0 > x1 || y0 > y1; }
};

struct RoutingGrid {
    GridTransform          xf;
    Grid3D                 grid;
    /// Για κάθε pad (index = PadId): ο access κόμβος στο πρώτο layer του pad.
    std::vector<CellIndex> pad_access;
};

class GridBuilder {
public:
    explicit GridBuilder(const Board& board, GridOptions opt = {});

    /// Χτίζει το grid. Ρίχνει std::invalid_argument για step ≤ 0 και
    /// std::length_error αν το grid είναι πολύ μεγάλο.
    [[nodiscard]] RoutingGrid build() const;

    // -- Βοηθητικά, δημόσια για τα tests --------------------------------------

    /// Κόμβοι με κέντρο μέσα στο box ⊕ e (κλειστό), κομμένο στο grid.
    [[nodiscard]] static CellRange cover(const GridTransform& xf, const Grid3D& g,
                                         const Box& box, Coord e) noexcept;

    /// Επέκταση ασφαλείας ακτίνας για κύκλο ακτίνας R (sagitta διαγώνιας χορδής).
    [[nodiscard]] static Coord chord_margin(Coord radius, Coord step) noexcept;

    /// Ελάχιστη απόσταση κόμβου track από το περίγραμμα (βλ. σχόλιο στην αρχή).
    [[nodiscard]] static Coord edge_track_margin(const DesignRules& r, Coord step) noexcept;
    /// Ελάχιστη απόσταση κέντρου via από το περίγραμμα.
    [[nodiscard]] static Coord edge_via_margin(const DesignRules& r) noexcept;
    /// Οι κορυφές του περιγράμματος: το πολύγωνο του board ή οι 4 γωνίες του outline.
    [[nodiscard]] static std::vector<Point> outline_vertices(const Board& b);

    /// ⌊√n⌋ για n ≥ 0, ακριβές σε όλο το εύρος int64.
    [[nodiscard]] static Wide isqrt(Wide n) noexcept;

private:
    const Board& board_;
    Coord        step_;
};

}  // namespace pcb::grid
