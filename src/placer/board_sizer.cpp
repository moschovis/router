// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file board_sizer.cpp
// @brief Area-based board sizing with perimeter and corner constraints
//        (see board_sizer.hpp for the algorithm).
#include "placer/board_sizer.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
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

std::int64_t edge_length_needed(const footprint::FootprintDef& fp, const footprint::DesignRules& rules) {
    // Anchored parts lie with their pad row along the edge, so their longest
    // side consumes edge length; snapping each one to the 2.54 mm grid can
    // waste up to one grid step more.
    const Rect<std::int64_t> e = fp.extent();
    return std::max(e.width(), e.height()) + min_component_gap_nm(rules) + kPlacementPitch;
}

std::vector<BoardEdge> balance_edges(const std::vector<std::int64_t>& lengths, std::array<std::int64_t, 4>* load) {
    std::vector<std::size_t> order(lengths.size());
    std::iota(order.begin(), order.end(), std::size_t{0});
    std::ranges::stable_sort(order, [&](std::size_t a, std::size_t b) { return lengths[a] > lengths[b]; });
    std::array<std::int64_t, 4> used{};
    std::vector<BoardEdge> edge(lengths.size(), BoardEdge::West);
    for (const std::size_t i : order) {
        const auto least = static_cast<std::size_t>(std::ranges::min_element(used) - used.begin());  // first on ties
        used[least] += lengths[i];
        edge[i] = static_cast<BoardEdge>(least);
    }
    if (load != nullptr) *load = used;
    return edge;
}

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
    std::int64_t connector_depth = 0;  // how far the deepest connector reaches into the board
    std::vector<std::int64_t> connectors;  // edge length needed by each anchored part
    std::int64_t need_interior = 0;  // longest interior part (+ edges)
    std::int64_t need_anchored = 0;  // longest anchored part (+ corners)

    for (const footprint::MappedComponent& m : design.components) {
        if (!m.footprint) throw PlacerError("cannot size board: component " + m.ref + " has no footprint");
        const Rect<std::int64_t> e = m.footprint->extent();
        // Half a channel on every side == one full channel between neighbours.
        area += Wide{e.width() + gap} * (e.height() + gap);
        const std::int64_t longest = std::max(e.width(), e.height());
        if (m.is_perimeter_anchored) {
            connectors.push_back(edge_length_needed(*m.footprint, rules));
            connector_depth = std::max(connector_depth, std::min(e.width(), e.height()));
            need_anchored = std::max(need_anchored, longest + 2 * corner);
        } else {
            need_interior = std::max(need_interior, longest + 2 * edge);
        }
    }

    const Wide expanded = area * area_multiplier_tenths(rules.preset) / 10;

    // The fullest edge must hold its connectors between the two corners. A
    // corner is lost to the M3 keepout or to a connector of the adjacent edge
    // (its depth, snapped by up to one grid step, plus a channel).
    std::int64_t need_perimeter = 0;
    if (!connectors.empty()) {
        std::array<std::int64_t, 4> load{};
        (void)balance_edges(connectors, &load);
        const std::int64_t reserve =
            connectors.size() < 2 ? corner : std::max(corner, edge + connector_depth + kPlacementPitch + gap);
        need_perimeter = std::ranges::max(load) + 2 * reserve;
    }

    const std::int64_t side = std::max({kMinBoardSideNm, isqrt_ceil(expanded), need_perimeter, need_interior,
                                        need_anchored});
    const std::int64_t snapped = snap_up_to_pitch(side);
    return {snapped, snapped};
}

}  // namespace pcb::placer
