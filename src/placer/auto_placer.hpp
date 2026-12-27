// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file auto_placer.hpp
// @brief One-call placement facade (Phase 3): size the board, build a legal
//        initial layout, optimise it with simulated annealing.
//
// Problem solved
//   Callers (CLI pipeline, GUI "Auto-place" button, tests) should not need to
//   know the three-stage structure or its failure modes. AutoPlacer::place()
//   is the single entry point from a MappedDesign to a PlacedBoard.
//
// Pipeline
//   1. BoardSizer: automatic size, or PlacerConfig::custom_width/height_nm
//      when both are > 0 (clamped to ≥ 30.48 mm, snapped up to 2.54 mm).
//   2. InitialPlacer: legal layout. The sizer's area estimate is a heuristic,
//      so for an AUTOMATIC size a "board too small" failure retries with the
//      board grown by one grid step per side, up to kMaxGrowSteps times
//      (deterministic). A custom size is never changed: its failure is thrown.
//   3. SimulatedAnnealingPlacer (unless enable_annealing is false).
//
// Units & coordinate conventions: integer nm, board frame (see placer_types.hpp).
//
// Callers / dependencies
//   tests/placer_test, future pipeline (Phase 4) and GUI (Phase 5). Depends on
//   board_sizer, initial_placer, sa_optimizer.
#pragma once

#include "footprint/component_mapper.hpp"
#include "footprint/design_rules.hpp"
#include "placer/placer_types.hpp"

namespace pcb::placer {

/// @brief Stateless facade over BoardSizer -> InitialPlacer -> annealer.
class AutoPlacer {
public:
    /// Automatic-size retries when the initial placement does not fit.
    static constexpr int kMaxGrowSteps = 40;

    /// @brief Places a mapped design end to end.
    /// @param design Mapped parts; all must have resolved footprints.
    /// @param rules  Manufacturing preset (routing-channel gap, sizing factor).
    /// @param config Edge clearance, holes, keepouts, size override, schedule, seed.
    /// @return A legal, HPWL-optimised layout; deterministic for a given seed.
    /// @throws PlacerError if the parts cannot be placed (custom size too
    ///         small, or still too small after kMaxGrowSteps growth steps) or
    ///         a footprint is missing.
    [[nodiscard]] static PlacedBoard place(const footprint::MappedDesign& design,
                                           const footprint::DesignRules& rules,
                                           const PlacerConfig& config = PlacerConfig{});
};

}  // namespace pcb::placer
