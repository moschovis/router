// SPDX-License-Identifier: TBD (MIT ή Apache-2.0, βλ. spec §3.1)
//
// Occupancy: ποια κελιά "πιάνουν" τα routed nets, με clearance.
//
// ─── Γιατί όχι απλώς "ένα net ανά κελί" ──────────────────────────────────────
// Δύο tracks διαφορετικών nets σε γειτονικά κελιά (0.1 mm) απέχουν πολύ λιγότερο
// από το  w + clearance = 0.45 mm  που χρειάζεται. Γι' αυτό κάθε κόμβος ενός net
// "απλώνει" ένα halo: τα κελιά όπου ο άξονας ΑΛΛΟΥ net δεν επιτρέπεται.
//
// Απαιτούμενη απόσταση κέντρων ανάμεσα σε κόμβους διαφορετικών nets:
//     track–track   w + c
//     track–via     w/2 + c + v/2
//     via–via       v + c
// Κρατάμε δύο μετρητές ανά κελί:
//     halo_track[n] = πόσα nets απαγορεύουν εδώ κόμβο track
//     halo_via[n]   = πόσα nets απαγορεύουν εδώ κόμβο via
// Κάθε net μετρά μία φορά ανά κελί (dedup με stamp), άρα ένας κόμβος του net X
// έχει πάντα συνεισφορά 1 από το ίδιο το X, και conflict σημαίνει μετρητής > 1.
//
// ─── Τμήματα, όχι μόνο κόμβοι ────────────────────────────────────────────────
// Ο έλεγχος γίνεται σε κόμβους, αλλά τα tracks είναι ευθύγραμμα τμήματα μήκους
// ≤ step·√2 ανάμεσα σε κόμβους. Αν ένα σημείο απέχει ≥ R από τα δύο άκρα ενός
// τέτοιου τμήματος, απέχει ≥ √(R² − step²/2) από όλο το τμήμα. Άρα με ακτίνα
// halo  R = ⌈√(D² + step²/2)⌉  ισχύει dist ≥ D και για τμήμα–τμήμα (η ελάχιστη
// απόσταση δύο τμημάτων που δεν τέμνονται πιάνεται σε άκρο του ενός).
#pragma once

#include "grid/grid3d.hpp"
#include "model/board.hpp"
#include "router/route.hpp"

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace pcb::router {

class Occupancy {
public:
    /// `step` = βήμα του grid σε nm (RoutingGrid::xf.step()). Το grid δεν
    /// τροποποιείται: το A* υπολογίζει το present cost από το track_halo().
    Occupancy(const Board& board, grid::Grid3D& grid, Coord step);

    /// Καθαρίζει όλους τους μετρητές (μία φορά ανά routing run, όχι ανά net).
    void clear() noexcept;

    /// Προσθέτει (delta = +1) ή αφαιρεί (delta = -1) τα halos ενός route.
    /// Κοστίζει O(κόμβοι · stencil), ανεξάρτητα από το μέγεθος του grid.
    void add(const NetRoute& r, int delta);

    /// O(1): το present cost δεν αποθηκεύεται ανά κελί.
    void set_present_factor(float f) noexcept { present_ = f; }
    [[nodiscard]] float present_factor() const noexcept { return present_; }

    /// Κόμβοι του route σε halo άλλου net. Προϋπόθεση: το route είναι committed.
    [[nodiscard]] std::size_t conflicts(const NetRoute& r) const noexcept;
    /// Γράφει στο `out` τους κόμβους σε conflict (για history cost).
    void conflict_cells(const NetRoute& r, std::vector<CellIndex>& out) const;

    /// Ελεύθερο για κόμβο track / via (κανένα άλλο net). Για route που ΔΕΝ είναι committed.
    [[nodiscard]] bool track_clear(CellIndex c) const noexcept { return halo_track_[c.index()] == 0; }
    [[nodiscard]] bool via_clear(CellIndex c) const noexcept { return halo_via_[c.index()] == 0; }

    [[nodiscard]] std::span<const std::uint16_t> track_halo() const noexcept { return halo_track_; }
    [[nodiscard]] std::span<const std::uint16_t> via_halo() const noexcept { return halo_via_; }
    /// Πόσα nets έχουν άξονα σε αυτό το κελί.
    [[nodiscard]] std::uint16_t usage(CellIndex c) const noexcept { return usage_[c.index()]; }

    /// Ελάχιστες αποστάσεις κέντρων (nm) ανάμεσα σε κόμβους διαφορετικών nets.
    struct Radii { Coord track_track, track_via, via_via; };
    [[nodiscard]] const Radii& radii() const noexcept { return radii_; }

private:
    struct Offset { std::int32_t dx, dy; };
    using Stencil = std::vector<Offset>;

    static Stencil make_stencil(Coord min_dist, Coord step);
    void stamp(CellIndex c, const Stencil& st, std::vector<std::uint16_t>& halo,
               std::vector<std::uint32_t>& stamps, int delta);
    void next_token() noexcept;

    grid::Grid3D&              grid_;
    Radii                      radii_{};
    Stencil                    tt_, tv_, vv_;  ///< track→track, track↔via, via→via
    std::vector<std::uint16_t> usage_, halo_track_, halo_via_;
    std::vector<std::uint32_t> stamp_track_, stamp_via_;
    std::uint32_t              token_ = 0;
    float                      present_ = 0.0f;
};

}  // namespace pcb::router
