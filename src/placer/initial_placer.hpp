// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file initial_placer.hpp
// @brief Deterministic, fully legal initial placement on the 2.54 mm grid
//        (Phase 3A). The Phase 3B optimiser starts from this layout.
//
// Problem solved
//   Produce a starting layout with ZERO overlaps and ZERO keepout violations
//   — a guaranteed-legal state that later optimisation only has to keep
//   legal — or a clear error if the board is too small.
//
// Algorithm
//   0. Keepouts: four 6 mm M3 corner keepouts (if enabled) + user keepouts.
//   1. Perimeter anchoring (connectors, power headers, screw terminals),
//      longest first. Each part is rotated so its pad row runs PARALLEL to
//      the edge (a 1×N header along the edge, not poking into the board):
//        * parts whose row runs along local x (screw terminals): Deg0 on
//          North/South edges, Deg90 on East/West edges;
//        * parts whose row runs along local y (KiCad 1×N pin headers): the
//          reverse (Deg90 on North/South, Deg0 on East/West).
//      The part is pushed against the edge: its extent ends at the grid
//      position closest to the outline that still respects edge clearance
//      (distance ∈ [edge, edge + 2.54 mm)). It then slides along the edge,
//      from its low end (south / west corner) upwards, to the first legal
//      grid position: first-fit packing, so long headers share an edge.
//      balance_edges() deals the connectors to the four edges (least used
//      length first; ties: W, E, S, N), which spreads them evenly; the other
//      edges are tried, emptiest first, only if the chosen one is blocked.
//   2. ICs with decoupling capacitors (decoupling.hpp), largest first: the IC
//      is placed like any interior part, then at once its capacitors, each on
//      the legal grid pose whose rail pad is closest to the supply pin it
//      serves. Placing all ICs before any capacitor would let a neighbouring
//      IC take the space next to the pin.
//   3. Remaining interior parts, largest extent area first (hardest to fit). Candidate
//      grid points are visited in order of distance from the board centre, so
//      the circuit clusters in the middle, leaving a routing ring towards the
//      perimeter connectors. At each point Deg0 then Deg90 is tried with the
//      part's extent centred on the point; the first legal pose wins.
//   Legality of a pose: extent inside the board shrunk by the edge
//   clearance, at least one routing channel (min_component_gap_nm) away from
//   every placed extent, and not entering any keepout circle.
//
// Complexity: O(n_caps · 1250 · n) for the capacitors, plus O(n_int · G · n) for G = (W/2.54 mm + 1)(H/2.54 mm + 1) grid
// points, plus O(n_anch · (W + H)/2.54 mm · n) — milliseconds for hobby boards.
//
// Units & coordinate conventions
//   Integer nm, board frame with origin at the lower-left corner, y up (see
//   placer_types.hpp). Every origin is a multiple of 2.54 mm.
//
// Callers / dependencies
//   tests/placer_test, future pipeline/GUI and Phase 3B. Depends on
//   placer_types.hpp, board_sizer.hpp, footprint/*.
#pragma once

#include "footprint/component_mapper.hpp"
#include "footprint/design_rules.hpp"
#include "placer/board_sizer.hpp"
#include "placer/placer_types.hpp"

#include <cstdint>

namespace pcb::placer {

/// @brief Builds the first legal PlacedBoard for a mapped design.
class InitialPlacer {
public:
    /// @param rules  Manufacturing preset (sets the routing-channel gap).
    /// @param config Edge clearance, mounting holes, user keepouts.
    InitialPlacer(footprint::DesignRules rules, PlacerConfig config);

    /// @brief Places every component of `design` on a width × height board.
    /// @param design Mapped parts; all must have resolved footprints.
    /// @param size   Board size; both sides positive multiples of 2.54 mm.
    /// @return A layout with has_overlaps() == false, all parts inside the
    ///         edge clearance, every origin on the 2.54 mm grid and every
    ///         rotation Deg0/Deg90. Deterministic for equal inputs.
    /// @throws PlacerError if a part has no footprint, the size is malformed,
    ///         or the board is too small (the message names the part).
    [[nodiscard]] PlacedBoard place(const footprint::MappedDesign& design, BoardSize size) const;

    /// @return The minimum gap kept between part extents (nm).
    [[nodiscard]] std::int64_t component_gap_nm() const noexcept { return gap_; }
    /// @return The configuration in use.
    [[nodiscard]] const PlacerConfig& config() const noexcept { return config_; }

private:
    footprint::DesignRules rules_;
    PlacerConfig           config_;
    std::int64_t           gap_ = 0;
};

}  // namespace pcb::placer
