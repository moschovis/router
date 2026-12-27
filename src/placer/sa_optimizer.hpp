// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file sa_optimizer.hpp
// @brief Simulated annealing placement optimiser (Phase 3B): minimises total
//        HPWL while keeping every intermediate layout 100 % legal.
//
// Problem solved
//   The InitialPlacer's layout is legal but ignores connectivity, so related
//   parts can end up far apart and the router faces long, crossing nets.
//   Placement is NP-hard; simulated annealing is the classic EDA answer
//   (TimberWolf, VPR): random local moves, always accepting improvements and
//   sometimes accepting worse layouts while "hot", so the search can climb out
//   of local minima before it "freezes" into a good one.
//
// Algorithm
//   Cost: total Half-Perimeter Wire Length (PlacedBoard::calculate_hpwl_nm)
//   plus, for every decoupling capacitor paired with an IC (decoupling.hpp),
//       w · d + 4w · max(0, d − d0)
//   with d the Manhattan distance from its rail pad to the IC supply pin,
//   w = PlacerConfig::decoupling_weight and d0 = decoupling_target_nm
//   (12.7 mm). The first part keeps pulling at any distance; the second makes
//   leaving the target radius dearer than any wire length it could save. The
//   term only ranks legal layouts: legality is the hard filter below, so a
//   capacitor never blocks a routing channel to get closer. Designs without
//   such a pair are optimised for pure HPWL, exactly as before Phase 6C.
//   Moves (picked at random, weights 45 / 15 / 20 / 20 %):
//     a) translate an interior part by ±1..3 grid steps along x or y;
//     b) rotate an interior part Deg0 <-> Deg90 about its (grid-snapped)
//        extent centre;
//     c) swap the (grid-snapped) extent centres of two interior parts;
//     d) slide a perimeter connector ±1 grid step ALONG its edge (its
//        distance to the outline, edge and rotation never change).
//   With decoupling pairs, one move in five is instead one of
//     e) translate an IC together with its capacitors (alone, the IC would be
//        chained to its place by the proximity term);
//     f) re-seat one capacitor at a random pose around its supply pin.
//   Every move is a multiple of 2.54 mm, so the grid invariant holds forever.
//   Hard feasibility filter: a candidate is checked BEFORE Metropolis —
//   inside the edge clearance, ≥ one routing channel from every other part,
//   outside all keepouts. Infeasible candidates are discarded at once and do
//   not count as a step of the current temperature (the schedule only ever
//   sees legal layouts); an attempt cap keeps cramped boards from looping.
//   Metropolis: ΔC ≤ 0 accepted; ΔC > 0 accepted with probability e^(−ΔC/T).
//   Schedule: T0 (given, or σ of HPWL over a random legal walk), T ← α·T per
//   level, steps_per_component · N feasible moves per level, stop at T_min.
//   The best layout ever seen is kept and returned, so the cost of the
//   result is never above that of the input (for pure HPWL: its wire length).
//
// Complexity
//   Per move: legality O(n) (n parts) + incremental HPWL over only the nets
//   touching the moved part(s), O(pins of those nets). Total
//   O(levels · steps_per_component · n · (n + p̄)); with the defaults
//   (≈ 135 levels × 100·n feasible moves) ≈ 1.6·10⁵ evaluated moves and
//   ~0.1 s for the 12-part reference amplifier.
//
// Determinism
//   One std::mt19937 seeded with PlacerConfig::random_seed. Random integers
//   and reals are derived from its raw 32-bit output with fixed arithmetic
//   instead of std::uniform_*_distribution, whose algorithms differ between
//   standard libraries: the same seed gives the same layout with GCC, Clang
//   and MSVC.
//
// Units & coordinate conventions
//   Integer nm, board frame (origin lower-left, y up); temperatures and cost
//   deltas in nm of HPWL. See placer_types.hpp.
//
// Callers / dependencies
//   placer/auto_placer, tests/placer_test. Depends on placer_types.hpp.
#pragma once

#include "footprint/component_mapper.hpp"
#include "footprint/design_rules.hpp"
#include "placer/placer_types.hpp"

#include <cstddef>
#include <cstdint>

namespace pcb::placer {

/// @brief Counters of one annealing run (for logs, tests and GUI progress).
struct AnnealingStats {
    double        initial_temperature = 0;  ///< nm of HPWL
    double        final_temperature   = 0;  ///< nm of HPWL
    int           temperature_levels  = 0;
    std::uint64_t proposed            = 0;  ///< all candidate moves
    std::uint64_t infeasible          = 0;  ///< rejected by the hard filter
    std::uint64_t accepted            = 0;  ///< accepted by Metropolis (incl. downhill)
    std::uint64_t uphill_accepted     = 0;  ///< accepted with ΔC > 0
    std::int64_t  initial_hpwl_nm     = 0;
    std::int64_t  best_hpwl_nm        = 0;  ///< HPWL of the returned layout
    std::int64_t  initial_cost_nm     = 0;  ///< HPWL + decoupling term of the input
    std::int64_t  best_cost_nm        = 0;  ///< HPWL + decoupling term of the result
    std::size_t   decoupling_pairs    = 0;  ///< capacitors tied to an IC supply pin
};

/// @brief Simulated annealing over a legal PlacedBoard.
class SimulatedAnnealingPlacer {
public:
    /// @param initial A legal layout (e.g. from InitialPlacer) of `design`.
    /// @param design  The mapped design it was placed from (consistency check).
    /// @param rules   Preset: sets the routing-channel gap between parts.
    /// @param config  Schedule, seed, edge clearance.
    /// @throws PlacerError if the board does not match the design, the
    ///         initial layout is illegal, or the schedule is invalid.
    SimulatedAnnealingPlacer(PlacedBoard initial, const footprint::MappedDesign& design,
                             footprint::DesignRules rules, PlacerConfig config);

    /// @brief Runs the full schedule.
    /// @return The lowest-cost legal layout seen (never worse than the input).
    ///         Deterministic for equal inputs and seed.
    [[nodiscard]] PlacedBoard optimize();

    /// @return Statistics of the last optimize() call.
    [[nodiscard]] const AnnealingStats& stats() const noexcept { return stats_; }

private:
    PlacedBoard            initial_;
    footprint::DesignRules rules_;
    PlacerConfig           config_;
    AnnealingStats         stats_;
};

}  // namespace pcb::placer
