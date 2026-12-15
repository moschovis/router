// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file placer_types.hpp
// @brief Core data model of the auto-placer (Phase 3): placed components,
//        placer configuration, the placed board and its quality metrics.
//
// Problem solved
//   Phase 2B produced a list of physical parts (MappedDesign) with footprints
//   and pad-to-net bindings, but no positions. The placer gives every part an
//   origin and a rotation on a rectangular board. These types are the shared
//   vocabulary of the board sizer, the initial (legal) placer, the simulated
//   annealing optimiser (Phase 3B), the AutoPlacer facade and the GUI (Phase 5).
//
// Units & coordinate conventions (invariants)
//   * Integer nanometers everywhere (pcb::Coord == std::int64_t).
//   * Board frame: origin (0, 0) at the LOWER-LEFT board corner, x to the
//     right, y UP (same as the router's Board / Specctra DSN). The board is
//     the closed rectangle [0, width_nm] × [0, height_nm].
//   * A component's `origin` is the absolute position of its pad 1 (the
//     footprint's local origin, see footprint_db.hpp).
//   * Placement grid: every origin produced by the placers is a multiple of
//     kPlacementPitch = 2.54 mm. All built-in pads sit on multiples of 2.54 mm
//     in local coordinates and rotations by 0°/90° only swap/negate, so every
//     absolute pad centre is then on the 2.54 mm grid too — exactly, with no
//     rounding (this is what lets breadboard-style hand assembly and the
//     router's grid line up).
//   * Rotation: only 0° and 90° counter-clockwise (placer::Rotation90). 180°
//     and 270° would only swap pin ends, which the netlist already fixes.
//
// Callers / dependencies
//   placer/board_sizer, placer/initial_placer, placer/sa_optimizer,
//   placer/auto_placer, tests/placer_test, future Phase 5 GUI. Depends on footprint/component_mapper,
//   footprint/footprint_db, footprint/design_rules and model/types.
#pragma once

#include "footprint/component_mapper.hpp"
#include "footprint/design_rules.hpp"
#include "footprint/footprint_db.hpp"
#include "model/types.hpp"

#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace pcb::placer {

// ---------------------------------------------------------------------------
// Constants
// ---------------------------------------------------------------------------

/// Placement grid pitch: 0.1" = 2.54 mm = 2'540'000 nm (THT / breadboard grid).
inline constexpr std::int64_t kPlacementPitch = footprint::kGridPitch;

/// M3 mounting hole: 3.20 mm non-plated drill (clearance hole for an M3 screw).
inline constexpr std::int64_t kMountingHoleDrillNm = 3'200'000;

/// Round keepout around each mounting hole: 6.00 mm diameter (screw head and
/// washer footprint, so no part or copper sits under the washer).
inline constexpr std::int64_t kMountingKeepoutDiameterNm = 6'000'000;

// ---------------------------------------------------------------------------
// Errors
// ---------------------------------------------------------------------------

/// @brief Thrown when no legal placement exists (board too small, unresolved
///        footprints, malformed board dimensions). The message says why.
class PlacerError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

// ---------------------------------------------------------------------------
// Rotation
// ---------------------------------------------------------------------------

/// @brief Placement rotation, counter-clockwise about pad 1 (y up).
///
/// Deliberately a separate type from footprint::Rotation90 (which also has
/// R180/R270): an auto-placed part can only be Deg0 or Deg90, and the type
/// system enforces it — there is no value to range-check.
enum class Rotation90 : std::uint8_t { Deg0, Deg90 };

/// @return The equivalent footprint-library rotation (R0 or R90).
[[nodiscard]] constexpr footprint::Rotation90 to_footprint_rotation(Rotation90 r) noexcept {
    return r == Rotation90::Deg0 ? footprint::Rotation90::R0 : footprint::Rotation90::R90;
}

/// @return 0 or 90.
[[nodiscard]] constexpr int degrees(Rotation90 r) noexcept { return r == Rotation90::Deg0 ? 0 : 90; }

/// @return "Deg0" or "Deg90".
[[nodiscard]] std::string_view to_string(Rotation90 r) noexcept;

/// @brief Rotates an axis-aligned box about the origin. Exact for multiples
///        of 90°: the rotated corners are re-normalised with from_corners().
/// @return The rotated box. O(1).
[[nodiscard]] constexpr Rect<std::int64_t> rotate_box(const Rect<std::int64_t>& b,
                                                      footprint::Rotation90 r) noexcept {
    return Rect<std::int64_t>::from_corners(footprint::rotate(b.min, r), footprint::rotate(b.max, r));
}

/// @brief Board edge a perimeter-anchored part sits on.
enum class BoardEdge : std::uint8_t { West, East, South, North };

/// @return "West", "East", "South" or "North".
[[nodiscard]] std::string_view to_string(BoardEdge e) noexcept;

// ---------------------------------------------------------------------------
// Geometry predicates (shared by the placers and PlacedBoard)
// ---------------------------------------------------------------------------

/// @brief True if the INTERIORS of two closed rectangles overlap. Rectangles
///        that merely touch along an edge or corner do not overlap: a shared
///        courtyard border is legal. O(1).
[[nodiscard]] constexpr bool interiors_overlap(const Rect<std::int64_t>& a,
                                               const Rect<std::int64_t>& b) noexcept {
    return a.min.x < b.max.x && b.min.x < a.max.x && a.min.y < b.max.y && b.min.y < a.max.y;
}

/// @brief True if a rectangle reaches strictly inside a circle (tangency is
///        allowed). Uses the closest point of the rectangle to the centre:
///        clamp the centre into the rectangle, then compare squared distances
///        exactly in integers. O(1).
[[nodiscard]] constexpr bool rect_enters_circle(const Rect<std::int64_t>& r,
                                                const Circle<std::int64_t>& c) noexcept {
    const std::int64_t qx = c.center.x < r.min.x ? r.min.x : (c.center.x > r.max.x ? r.max.x : c.center.x);
    const std::int64_t qy = c.center.y < r.min.y ? r.min.y : (c.center.y > r.max.y ? r.max.y : c.center.y);
    return dist2(c.center, Point2D<std::int64_t>{qx, qy}) < Wide{c.radius} * c.radius;
}

// ---------------------------------------------------------------------------
// Placed component
// ---------------------------------------------------------------------------

/// @brief One mapped part with a position and rotation on the board.
///
/// Holds a COPY of the MappedComponent so a PlacedBoard is self-contained and
/// can outlive the MappedDesign (e.g. undo stacks in the GUI).
struct PlacedComponent {
    footprint::MappedComponent component;              ///< part, footprint and pad nets
    Point2D<std::int64_t>      origin{};               ///< absolute position of pad 1 (nm)
    Rotation90                 rotation = Rotation90::Deg0;
    std::optional<BoardEdge>   edge;                   ///< set for perimeter-anchored parts

    /// @return The footprint definition (unrotated).
    /// @throws PlacerError if the component has no resolved footprint.
    [[nodiscard]] const footprint::FootprintDef& footprint() const;

    /// @return FootprintDef::extent() rotated, relative to the origin (nm). O(pads).
    [[nodiscard]] Rect<std::int64_t> local_extent() const;

    /// @brief Absolute board-frame bounding box: body, pads and keepout,
    ///        rotated and translated (FootprintDef::extent()). O(pads).
    [[nodiscard]] Rect<std::int64_t> bounding_box() const;

    /// @brief Absolute board-frame pad centres, in FootprintDef::pads order
    ///        (so index i pairs with footprint().pads[i]). O(pads).
    [[nodiscard]] std::vector<Point2D<std::int64_t>> absolute_pad_positions() const;
};

// ---------------------------------------------------------------------------
// Configuration
// ---------------------------------------------------------------------------

/// @brief Tunables shared by BoardSizer and InitialPlacer.
struct PlacerConfig {
    /// Reserve four M3 mounting holes (3.20 mm drill, 6.00 mm round keepout)
    /// in the board corners.
    bool enable_mounting_holes = true;

    /// Minimum distance from any part's extent to the board outline (nm):
    /// 1.00 mm for LabDIY (guillotine / hacksaw cut), 0.50 mm for FabHouse
    /// (routed outline). Default = FabHouse; use for_rules() to match a preset.
    std::int64_t edge_clearance_nm = 500'000;

    /// Seed of the std::mt19937 driving the simulated annealing optimiser:
    /// equal inputs + equal seed => bit-identical placement. (The Phase 3A
    /// InitialPlacer is deterministic and does not consume randomness.)
    std::uint32_t random_seed = 42;

    /// Extra round keepouts supplied by the user (board frame, nm).
    std::vector<Circle<std::int64_t>> user_keepouts;

    // -- Board size override (used by AutoPlacer) -------------------------------

    /// Custom board width/height (nm). Both > 0 => BoardSizer::set_custom_dimensions
    /// (clamped to ≥ 30.48 mm, snapped up to 2.54 mm); 0 => automatic sizing.
    std::int64_t custom_width_nm  = 0;
    std::int64_t custom_height_nm = 0;

    // -- Simulated annealing schedule (Phase 3B) ----------------------------------
    // Temperatures are in the unit of the cost, i.e. nm of HPWL: at temperature
    // T an uphill move of +T nm is accepted with probability e^-1 ≈ 37 %.

    /// Starting temperature (nm). 0 => auto-calibrated: the standard deviation
    /// of HPWL over a short random walk of legal moves from the initial layout.
    double initial_temperature = 0.0;

    /// Geometric cooling factor per temperature level, 0 < rate < 1.
    double cooling_rate = 0.95;

    /// Feasible moves evaluated per temperature level = this × component count.
    /// Trade-off measured on the 12-part amplifier (FabHouse, 12 seeds):
    /// 50 -> HPWL −19 % on average but only −11 % for unlucky seeds, ~55 ms;
    /// 100 -> −22 % average, −18 % worst, ~105 ms; 200 -> −24 % / −22 %, ~220 ms.
    /// 100 makes the result robust to the seed at interactive speed.
    int steps_per_component = 100;

    /// Stop once the temperature drops below this (nm). 0 => initial / 1000,
    /// i.e. ≈ 135 levels at the default cooling rate.
    double min_temperature = 0.0;

    /// Largest translate move, in grid units (2.54 mm each).
    int max_translate_grid_steps = 3;

    // -- Decoupling capacitors (Phase 6C, see decoupling.hpp) -----------------------

    /// Weight of the proximity term relative to HPWL: each nm between a
    /// decoupling capacitor and its IC supply pin costs this many nm of wire
    /// length. 2.0 outweighs the pull of the (board-wide) supply and ground
    /// nets without letting the capacitors dictate the rest of the layout.
    /// 0 disables the term.
    double decoupling_weight = 2.0;

    /// Distance (Manhattan, pad to pad) up to which a capacitor counts as
    /// close: 12.70 mm = 5 grid units. Every nm beyond costs 4× as much more.
    std::int64_t decoupling_target_nm = 5 * kPlacementPitch;

    /// Run the annealer in AutoPlacer (false => return the initial layout).
    bool enable_annealing = true;

    /// @brief Configuration matching a manufacturing preset (edge clearance
    ///        taken from rules.edge_clearance: 1.00 mm LabDIY, 0.50 mm FabHouse).
    [[nodiscard]] static PlacerConfig for_rules(const footprint::DesignRules& rules);
};

/// @brief Minimum gap between the extents of two parts: one routing channel,
///        i.e. room for a single track with copper clearance on both sides:
///        gap = track_width + 2·clearance (LabDIY 1.60 mm, FabHouse 0.65 mm).
///        Extents already include pad copper, so the gap is copper-to-copper.
/// @return The gap in nm. O(1).
[[nodiscard]] constexpr std::int64_t min_component_gap_nm(const footprint::DesignRules& rules) noexcept {
    return rules.track_width + 2 * rules.clearance;
}

/// @brief The four corner mounting-hole keepouts of a W×H board.
///
/// Each keepout has radius R = 3.00 mm and its centre at r = R + edge from
/// both adjacent edges, i.e. (r, r), (W−r, r), (r, H−r), (W−r, H−r): the
/// keepout circle then stays exactly `edge_clearance_nm` inside the outline.
/// @return Four circles, in the order SW, SE, NW, NE. O(1).
[[nodiscard]] std::vector<Circle<std::int64_t>> corner_mounting_keepouts(std::int64_t width_nm,
                                                                         std::int64_t height_nm,
                                                                         std::int64_t edge_clearance_nm);

// ---------------------------------------------------------------------------
// Placed board
// ---------------------------------------------------------------------------

/// @brief A board outline with placed parts and keepout zones.
struct PlacedBoard {
    std::int64_t                      width_nm  = 0;  ///< board extent along x (nm)
    std::int64_t                      height_nm = 0;  ///< board extent along y (nm)
    std::vector<PlacedComponent>      components;     ///< in MappedDesign order
    std::vector<Circle<std::int64_t>> keepouts;       ///< M3 corner keepouts + user keepouts
    std::vector<std::string>          net_names;      ///< by spice::NetId index (from MappedDesign)
    /// keepouts[0 .. mounting_hole_count) are M3 corner mounting holes (real
    /// 3.20 mm NPTH drills); the rest are pure keepout zones.
    std::size_t                       mounting_hole_count = 0;

    /// @brief True if any two component bounding boxes overlap (interiors,
    ///        touching is fine) or any bounding box enters a keepout circle.
    /// @return The verdict. O(n² + n·k) for n parts and k keepouts.
    [[nodiscard]] bool has_overlaps() const;

    /// @brief True if every bounding box lies inside the board shrunk by
    ///        `margin_nm` on all sides. O(n).
    [[nodiscard]] bool all_within(std::int64_t margin_nm) const;

    /// @brief Half-Perimeter Wire Length: for every electrical net, the
    ///        width + height of the bounding box of its connected absolute pad
    ///        centres, summed over all nets. The standard fast lower-bound
    ///        estimate of routed length (exact for 2- and 3-pin nets routed
    ///        as rectilinear Steiner trees).
    /// @return Total HPWL in nm. O(total pads).
    [[nodiscard]] std::int64_t calculate_hpwl_nm() const;

    /// @return The net's name, or "N<index>" if no name table is available. O(1).
    [[nodiscard]] std::string net_name(spice::NetId net) const;

    /// @return The part with this designator (case-insensitive), or nullptr. O(n).
    [[nodiscard]] const PlacedComponent* find(std::string_view ref) const noexcept;
};

}  // namespace pcb::placer
