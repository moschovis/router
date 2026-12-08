// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file auto_placer.cpp
// @brief Size -> legal initial layout (with automatic growth) -> annealing
//        (see auto_placer.hpp).
#include "placer/auto_placer.hpp"

#include "placer/board_sizer.hpp"
#include "placer/initial_placer.hpp"
#include "placer/sa_optimizer.hpp"

#include <optional>
#include <utility>

namespace pcb::placer {

PlacedBoard AutoPlacer::place(const footprint::MappedDesign& design, const footprint::DesignRules& rules,
                              const PlacerConfig& config) {
    // 1. Board size.
    BoardSizer sizer{config};
    const bool custom = config.custom_width_nm > 0 && config.custom_height_nm > 0;
    if (custom) sizer.set_custom_dimensions(config.custom_width_nm, config.custom_height_nm);
    BoardSize size = sizer.compute(design, rules);

    // 2. Legal initial layout; grow an automatic board one pitch at a time
    //    if the greedy placer cannot fit everything.
    const InitialPlacer initial{rules, config};
    std::optional<PlacedBoard> board;
    for (int attempt = 0;; ++attempt) {
        try {
            board = initial.place(design, size);
            break;
        } catch (const PlacerError&) {
            if (custom || attempt >= kMaxGrowSteps) throw;
            size.width_nm += kPlacementPitch;
            size.height_nm += kPlacementPitch;
        }
    }

    // 3. Optimise.
    if (!config.enable_annealing) return std::move(*board);
    SimulatedAnnealingPlacer sa{std::move(*board), design, rules, config};
    return sa.optimize();
}

}  // namespace pcb::placer
