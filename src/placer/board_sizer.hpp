// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file board_sizer.hpp
// @brief Suggests a board outline large enough to place and route a mapped
//        design, or applies a user-chosen size (Phase 3A).
//
// Problem solved
//   An LTspice schematic says nothing about board size. Before placing, we
//   need a rectangle that (a) holds every part with routing room between
//   them, (b) has enough perimeter for the edge-anchored connectors, and
//   (c) leaves the four corners free for M3 mounting holes.
//
// Algorithm (O(n) for n parts)
//   1. Courtyard area: each part's extent grown by one routing channel
//      (min_component_gap_nm), summed.
//   2. Routing expansion: area × 3.0 for LabDIY (wide tracks, no tracks
//      between DIP pins) or × 2.5 for FabHouse. Empirically a 2-layer THT
//      board needs 2.5–3× its component area to route without congestion.
//   3. Square side = ⌈√area⌉, then raised to fit:
//        - the connectors along the four edges between the corner reserves
//          (each connector's length + one channel + one grid step of
//          snapping slack). The connectors are dealt to the edges exactly as
//          the InitialPlacer will do it (balance_edges()), and the fullest
//          edge sets the size: an average over the edges would promise room
//          that four uneven headers cannot use. The corner reserve covers the
//          M3 keepout and the depth of a connector on the adjacent edge, so
//          two connectors can never collide in a corner;
//        - the largest single part;
//        - the 30.48 mm (12 × 2.54 mm) minimum, which is the smallest board
//          where two 6 mm corner keepouts and a header still fit per edge.
//   4. Snap UP to a multiple of 2.54 mm, so the outline lies on the same grid
//      as every pad and the placer's edge-snapping is exact.
//
// Units & coordinate conventions
//   Integer nm. Sizes are board extents along x (width) and y (height).
//   Overflow bound: areas are accumulated in int64 (nm²); designs up to
//   ~1 m² of courtyard are safe.
//
// Callers / dependencies
//   tests/placer_test, future pipeline and GUI (board-size dialog). Depends on
//   placer_types.hpp.
#pragma once

#include "footprint/component_mapper.hpp"
#include "footprint/design_rules.hpp"
#include "placer/placer_types.hpp"

#include <array>
#include <cstdint>
#include <optional>
#include <vector>

namespace pcb::placer {

/// Smallest board side: 12 grid units = 30.48 mm (see file header).
inline constexpr std::int64_t kMinBoardSideNm = 12 * kPlacementPitch;

/// @brief Board outline dimensions (nm), both multiples of 2.54 mm when
///        produced by BoardSizer.
struct BoardSize {
    std::int64_t width_nm  = 0;
    std::int64_t height_nm = 0;

    friend constexpr bool operator==(const BoardSize&, const BoardSize&) noexcept = default;
};

/// @brief Deals connectors to the four board edges: longest first, each to the
///        edge with the least length in use (ties: W, E, S, N). This is the
///        classic LPT rule, which keeps the fullest edge within 4/3 of the
///        optimum. Shared by BoardSizer and InitialPlacer so that the size
///        one computes is the packing the other performs.
/// @param lengths Edge length each connector needs (nm).
/// @param[out] load If not null: total length per edge, by BoardEdge value.
/// @return The edge of each connector, by input index. O(n log n).
[[nodiscard]] std::vector<BoardEdge> balance_edges(const std::vector<std::int64_t>& lengths,
                                                   std::array<std::int64_t, 4>* load = nullptr);

/// @return Edge length a connector occupies: its longest side, one routing
///         channel and one grid step of snapping slack (nm). O(pads).
[[nodiscard]] std::int64_t edge_length_needed(const footprint::FootprintDef& fp,
                                              const footprint::DesignRules& rules);

/// @brief Computes the board size for a design: automatic or user override.
class BoardSizer {
public:
    /// @param config Placer configuration (edge clearance, mounting holes).
    explicit BoardSizer(PlacerConfig config = {});

    /// @brief Automatic size (ignores any custom override).
    /// @param design Mapped parts; every part must have a footprint.
    /// @param rules  Preset (selects the area multiplier and channel width).
    /// @return A square board, side a multiple of 2.54 mm, ≥ 30.48 mm. O(n).
    /// @throws PlacerError if a part has no resolved footprint.
    [[nodiscard]] BoardSize suggest(const footprint::MappedDesign& design,
                                    const footprint::DesignRules& rules) const;

    /// @brief The custom size if one is set, otherwise suggest().
    [[nodiscard]] BoardSize compute(const footprint::MappedDesign& design,
                                    const footprint::DesignRules& rules) const;

    /// @brief Manual override. Each dimension is clamped to ≥ 30.48 mm and
    ///        snapped UP to a multiple of 2.54 mm (see clamp_and_snap()).
    ///        Whether the parts fit is only checked by the placer.
    void set_custom_dimensions(std::int64_t width_nm, std::int64_t height_nm) noexcept;
    /// @brief Returns to automatic sizing.
    void clear_custom_dimensions() noexcept;
    /// @return The stored (already clamped) override, if any.
    [[nodiscard]] const std::optional<BoardSize>& custom_dimensions() const noexcept { return custom_; }

    /// @brief max(v, 30.48 mm) rounded up to a multiple of 2.54 mm, per axis.
    [[nodiscard]] static BoardSize clamp_and_snap(std::int64_t width_nm, std::int64_t height_nm) noexcept;
    /// @return The smallest multiple of 2.54 mm that is ≥ v (v ≤ 0 gives 0).
    [[nodiscard]] static std::int64_t snap_up_to_pitch(std::int64_t v) noexcept;
    /// @return Routing expansion as an integer in tenths: 30 (LabDIY) or 25 (FabHouse).
    [[nodiscard]] static int area_multiplier_tenths(footprint::RulePreset preset) noexcept;

private:
    PlacerConfig             config_;
    std::optional<BoardSize> custom_;
};

}  // namespace pcb::placer
