// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file board_sizer.cpp
// @brief Area-based board sizing with perimeter and corner constraints
//        (see board_sizer.hpp for the algorithm).
#include "placer/board_sizer.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace pcb::placer {

namespace {

/// @brief ⌈√a⌉ for a ≥ 0, exact: start from the floating-point estimate and
///        correct by ±1 in integers (doubles lose precision above 2^53 nm²).
[[nodiscard]] std::int64_t isqrt_ceil(std::int64_t a) {
    if (a <= 0) return 0;
    auto s = static_cast<std::int64_t>(std::sqrt(static_cast<double>(a)));
    while (s > 0 && (s - 1) * (s - 1) >= a) --s;
    while (s * s < a) ++s;
    return s;
}

}  // namespace

BoardSizer::BoardSizer(PlacerConfig config) : config_{std::move(config)} {}

std::int64_t BoardSizer::snap_up_to_pitch(std::int64_t v) noexcept {
    return v <= 0 ? 0 : ceil_div(v, kPlacementPitch) * kPlacementPitch;
}

BoardSize BoardSizer::clamp_and_snap(std::int64_t w, std::int64_t h) noexcept {
    return {snap_up_to_pitch(std::max(w, kMinBoardSideNm)), snap_up_to_pitch(std::max(h, kMinBoardSideNm))};
}

int BoardSizer::area_multiplier_tenths(footprint::RulePreset preset) noexcept {
    // LabDIY routes no track between 2.54 mm pads (see design_rules.hpp), so
    // every connection has to go around parts: more empty board is needed.
    return preset == footprint::RulePreset::LabDIY ? 30 : 25;
}

void BoardSizer::set_custom_dimensions(std::int64_t w, std::int64_t h) noexcept { custom_ = clamp_and_snap(w, h); }

void BoardSizer::clear_custom_dimensions() noexcept { custom_.reset(); }

BoardSize BoardSizer::compute(const footprint::MappedDesign& design, const footprint::DesignRules& rules) const {
    return custom_ ? *custom_ : suggest(design, rules);
}

BoardSize BoardSizer::suggest(const footprint::MappedDesign& design, const footprint::DesignRules& rules) const {
    const std::int64_t gap  = min_component_gap_nm(rules);
    const std::int64_t edge = config_.edge_clearance_nm;
    // Length of edge lost at each corner: the keepout circle spans from `edge`
    // to `edge + 6 mm` from the corner along both adjacent edges.
    const std::int64_t corner = config_.enable_mounting_holes ? edge + kMountingKeepoutDiameterNm : edge;

    Wide         area          = 0;  // courtyard area incl. one channel, nm²
    std::int64_t perimeter_len = 0;  // edge length needed by anchored parts
    std::int64_t need_interior = 0;  // longest interior part (+ edges)
    std::int64_t need_anchored = 0;  // longest anchored part (+ corners)

    for (const footprint::MappedComponent& m : design.components) {
        if (!m.footprint) throw PlacerError("cannot size board: component " + m.ref + " has no footprint");
        const Rect<std::int64_t> e = m.footprint->extent();
        // Half a channel on every side == one full channel between neighbours.
        area += Wide{e.width() + gap} * (e.height() + gap);
        const std::int64_t longest = std::max(e.width(), e.height());
        if (m.is_perimeter_anchored) {
            // Anchored parts lie with their pad row along the edge, so their
            // longest side consumes edge length.
            // + one pitch: snapping each connector to the 2.54 mm grid can
            // waste up to one grid step of edge length.
            perimeter_len += longest + gap + kPlacementPitch;
            need_anchored = std::max(need_anchored, longest + 2 * corner);
        } else {
            need_interior = std::max(need_interior, longest + 2 * edge);
        }
    }

    const Wide expanded = area * area_multiplier_tenths(rules.preset) / 10;

    // All four edges share the connectors; each loses `corner` at both ends.
    const std::int64_t need_perimeter = perimeter_len == 0 ? 0 : ceil_div(perimeter_len, 4) + 2 * corner;

    const std::int64_t side = std::max({kMinBoardSideNm, isqrt_ceil(expanded), need_perimeter, need_interior,
                                        need_anchored});
    const std::int64_t snapped = snap_up_to_pitch(side);
    return {snapped, snapped};
}

}  // namespace pcb::placer
