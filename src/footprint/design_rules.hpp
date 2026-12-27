// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file design_rules.hpp
// @brief Manufacturing presets for the LTspice-to-PCB pipeline (Phase 2A),
//        clearance arithmetic and exact nm <-> grid snapping.
//
//  * LabDIY:   home/school etching (toner transfer, UV film): wide tracks, big
//              clearances, big pads that survive hand drilling.
//  * FabHouse: a typical low-cost PCB fab (2-layer, 6/6 mil class).
//
// Everything is integer nanometers (pcb::Coord). Halving a diameter rounds
// *up* (towards the safe side), so no helper here can under-estimate a
// clearance by 1 nm, and no floating point is ever involved.
//
// ─── Lab DIY vs Fab House clearance math ─────────────────────────────────────
// For round pads of diameter d at centre distance p, and tracks of width w
// with copper clearance c:
//   track ↔ track centres      ≥ w + c                (w/2 + c + w/2)
//   track ↔ pad centres        ≥ ⌈(d + w)/2⌉ + c      (d/2 + c + w/2)
//   one track between 2 pads   ⇔ p − d ≥ 2c + w       (gap minus both clearances)
// On a 0.1" (2.54 mm) pitch with 1.6 mm pads the gap is 0.94 mm:
//   LabDIY   (w 0.80, c 0.40): needs 1.60 mm -> no track between DIP pins;
//   FabHouse (w 0.25, c 0.20): needs 0.65 mm -> one track fits.
// The auto-placer therefore has to leave routing channels between ICs for
// LabDIY boards, while FabHouse boards can route under them.
//
// ─── Metric vs imperial pitch snapping ───────────────────────────────────────
// THT parts live on the imperial 0.1" = 2'540'000 nm grid, while routing
// grids are usually metric (0.1 mm = 100'000 nm). 2.54 mm is NOT a multiple
// of 0.1 mm (25.4 cells), so pad positions fall between grid nodes. The
// helpers below snap with floor on the low side and ceil on the high side,
// so blocked regions always cover the real copper, and they compute every
// cell index directly from the nm coordinate (never by accumulating steps),
// so pin 100 of a header is exactly as accurate as pin 1. Choosing a step
// that divides 2.54 mm (e.g. 0.127 mm = 0.1"/20) puts every pad on a node.
//
// Callers / dependencies
//   footprint_db (effective pad diameters), future auto-placer and router
//   setup (to_board_rules). Depends on model/board.hpp and model/types.hpp.
#pragma once

#include "model/board.hpp"
#include "model/types.hpp"

#include <cstdint>
#include <string_view>

namespace pcb::footprint {

/// @brief Manufacturing process the board is designed for.
enum class RulePreset : std::uint8_t { LabDIY, FabHouse };

/// @return "LabDIY" or "FabHouse".
[[nodiscard]] std::string_view to_string(RulePreset p) noexcept;

/// The standard 0.1" grid every built-in footprint is aligned to.
inline constexpr Coord kGridPitch = nm(2'540'000);

/// @brief Complete rule set of one preset (all lengths in nm).
struct DesignRules {
    RulePreset preset            = RulePreset::FabHouse;
    Coord track_width            = 0;
    Coord clearance              = 0;  ///< copper-copper (track/pad/via)
    Coord via_diameter           = 0;
    Coord via_drill              = 0;
    Coord min_pad_diameter       = 0;  ///< THT pads are grown to at least this (see effective_pad_diameter)
    Coord edge_clearance         = 0;  ///< copper <-> board edge
    Coord pour_clearance         = 0;  ///< copper pour <-> foreign copper
    Coord thermal_spoke_width    = 0;
    Coord thermal_gap            = 0;

    /// @brief The canonical values of a preset (see design_rules.cpp).
    [[nodiscard]] static DesignRules for_preset(RulePreset p) noexcept;

    /// @brief Centre-to-centre distance of two parallel tracks: w/2 + c + w/2.
    /// @return w + c in nm. O(1).
    [[nodiscard]] Coord min_trace_to_trace_center_nm() const noexcept;

    /// @brief Centre of a track to centre of a round pad of diameter pad_d:
    ///        pad_d/2 + clearance + w/2 (the halves rounded up together).
    /// @param pad_d Pad diameter (nm). @return Minimum distance in nm. O(1).
    [[nodiscard]] Coord min_trace_to_pad_center_nm(Coord pad_d) const noexcept;

    /// @brief Can one track pass between two round pads of diameter pad_d whose
    ///        centres are `pitch` apart?  pitch - pad_d >= 2*clearance + track.
    /// @return true if it fits (boundary inclusive, exact to the nm). O(1).
    [[nodiscard]] bool can_route_between_pads(Coord pitch, Coord pad_d) const noexcept;

    /// @brief The router's board-level rule set (pcb::DesignRules) for this preset.
    /// @param grid_step Routing grid step in nm.
    [[nodiscard]] pcb::DesignRules to_board_rules(Coord grid_step) const noexcept;

    friend bool operator==(const DesignRules&, const DesignRules&) = default;
};

// ---------------------------------------------------------------------------
// nm <-> grid (exact integer arithmetic; correct for negative coordinates)
// ---------------------------------------------------------------------------

/// Largest cell index whose origin is <= v.  step > 0.
[[nodiscard]] constexpr Wide nm_to_grid_floor(Coord v, Coord step) noexcept { return floor_div(v, step); }

/// Smallest cell index whose origin is >= v.  step > 0.
[[nodiscard]] constexpr Wide nm_to_grid_ceil(Coord v, Coord step) noexcept { return ceil_div(v, step); }

[[nodiscard]] constexpr Coord grid_to_nm(Wide cell, Coord step) noexcept { return cell * step; }

/// @brief Number of whole cells needed to cover a clearance (never rounds down).
[[nodiscard]] constexpr Wide clearance_cells(Coord clearance, Coord step) noexcept {
    return ceil_div(clearance, step);
}

/// @brief Inclusive cell range covering [lo, hi] (nm): floor on the low side,
///        ceil on the high side, so the covered area always contains the real one.
struct GridSpan {
    Wide lo = 0;
    Wide hi = 0;
    friend constexpr bool operator==(GridSpan, GridSpan) noexcept = default;
};
[[nodiscard]] constexpr GridSpan to_grid_span(Coord lo, Coord hi, Coord step) noexcept {
    return {nm_to_grid_floor(lo, step), nm_to_grid_ceil(hi, step)};
}

/// @brief 2-D cell range (x span × y span).
struct GridBox {
    GridSpan x;
    GridSpan y;
    friend constexpr bool operator==(GridBox, GridBox) noexcept = default;
};
/// @brief Grid cells blocked by `b` grown by `clearance` on every side.
/// @param b Copper bbox (nm). @param clearance Margin (nm). @param step Grid step (nm).
[[nodiscard]] constexpr GridBox to_grid_box(const Box& b, Coord clearance, Coord step) noexcept {
    const Box g = b.inflated(clearance);
    return {to_grid_span(g.min.x, g.max.x, step), to_grid_span(g.min.y, g.max.y, step)};
}

}  // namespace pcb::footprint
