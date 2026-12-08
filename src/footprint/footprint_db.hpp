// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file footprint_db.hpp
// @brief Built-in through-hole (THT) footprint library for the LTspice-to-PCB
// pipeline (Phase 2A).
//
// Conventions (same as the router's Board / Specctra DSN):
//  * integer nanometers, y axis pointing UP;
//  * pad 1 at the local origin (0, 0), like KiCad's THT footprints;
//  * rotation is counter-clockwise; only multiples of 90° exist, so rotating
//    is a pure swap/negate and every coordinate stays exactly on its grid.
//
// All pads sit on the 2.54 mm grid (5.08 mm for screw terminals, 7.62 / 10.16
// for axial parts). `kicad_name` is the matching KiCad library footprint where
// one with identical pad geometry exists; otherwise (radial capacitors, which
// KiCad ships with 2.50 / 5.00 mm pitch) it names a project-local
// "JuniorCircuits:" variant that must be generated from this definition.
//
// Polarity convention (KiCad): pad 1 is square and marks the polarised or
// first pin. For diodes and LEDs pad 1 is the CATHODE ("K"), while LTspice's
// diode symbols list the anode first — so pads must always be matched by pin
// NAME, never by index (see component_mapper.hpp).
//
// Callers / dependencies
//   footprint/component_mapper, future auto-placer and GUI. Depends on
//   design_rules.hpp and model/types.hpp.
#pragma once

#include "footprint/design_rules.hpp"
#include "model/types.hpp"

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace pcb::footprint {

/// @brief One THT pad in footprint-local coordinates.
struct PadDef {
    std::uint32_t pin = 0;       ///< 1-based pad number
    std::string   name;          ///< e.g. "1", "K", "A", "E"
    Point         pos{};         ///< local, nm
    Coord         drill = 0;     ///< hole diameter
    Coord         diameter = 0;  ///< copper annulus diameter (== drill for NPTH)
    bool          is_pin1_square = false;  ///< square pad marking pin 1 / polarity
    bool          plated = true;           ///< false: non-plated hole, no copper

    friend bool operator==(const PadDef&, const PadDef&) = default;
};

/// @brief A complete footprint: pads, body outline and placement flags.
struct FootprintDef {
    std::string         id;          ///< our id, e.g. "DIP-8"
    std::string         kicad_name;  ///< "Library:Footprint"
    std::vector<PadDef> pads;
    Box                 body{};      ///< component body / courtyard outline, local
    bool                is_perimeter_anchored = false;  ///< must sit on the board edge (headers, terminals)
    bool                is_keepout_only = false;        ///< no electrical pads (mounting holes)
    Coord               keepout_diameter = 0;           ///< round keepout around the origin, 0 = none

    /// @return The pad with this number, or nullptr. O(pads).
    [[nodiscard]] const PadDef* find_pad(std::uint32_t pin) const noexcept;
    /// @return Bounding box of all pads (copper, at their nominal diameter).
    [[nodiscard]] Box pads_bbox() const noexcept;
    /// @return Bounding box of body, pads and keepout (use for collision checks).
    [[nodiscard]] Box extent() const noexcept;

    friend bool operator==(const FootprintDef&, const FootprintDef&) = default;
};

// ---------------------------------------------------------------------------
// Rotation
// ---------------------------------------------------------------------------

/// @brief Rotation by multiples of 90°, counter-clockwise (y up).
enum class Rotation90 : std::uint8_t { R0, R90, R180, R270 };

/// @return The rotation in degrees (0, 90, 180, 270).
[[nodiscard]] constexpr int degrees(Rotation90 r) noexcept { return 90 * static_cast<int>(r); }

/// @brief Counter-clockwise rotation about the origin (y up). Exact: only
///        swaps and negations, so 2.54 mm-grid pads stay on the grid.
[[nodiscard]] constexpr Point rotate(Point p, Rotation90 r) noexcept {
    switch (r) {
        case Rotation90::R0:   return {p.x, p.y};
        case Rotation90::R90:  return {-p.y, p.x};
        case Rotation90::R180: return {-p.x, -p.y};
        case Rotation90::R270: return {p.y, -p.x};
    }
    return p;
}

/// @brief Copy of fp with pads and body rotated about pad 1 (the origin). O(pads).
[[nodiscard]] FootprintDef rotated(const FootprintDef& fp, Rotation90 r);

/// The auto-placer only considers 0° and 90° (180°/270° are the same
/// footprint flipped end-to-end and only matter for polarity, which the
/// netlist already fixes).
[[nodiscard]] constexpr bool is_auto_placement_rotation(Rotation90 r) noexcept {
    return r == Rotation90::R0 || r == Rotation90::R90;
}
/// @brief 0 -> R0, 90 -> R90, anything else -> nullopt.
[[nodiscard]] std::optional<Rotation90> auto_placement_rotation(int degrees) noexcept;
/// @brief rotated() restricted to auto-placement rotations.
/// @throws std::invalid_argument for 180° / 270°.
[[nodiscard]] FootprintDef rotated_for_auto_placement(const FootprintDef& fp, Rotation90 r);

// ---------------------------------------------------------------------------
// Library
// ---------------------------------------------------------------------------

/// @brief All built-ins, including PinHeader_1x01 .. 1x08. Built once (static).
[[nodiscard]] const std::vector<FootprintDef>& builtin_footprints();

/// @brief Lookup by id (case-insensitive). O(library size). @return nullptr if unknown.
[[nodiscard]] const FootprintDef* find_footprint(std::string_view id) noexcept;

inline constexpr int kMaxPinHeaderPins = 8;
/// @brief "PinHeader_1x<n>_P2.54mm" for 1 <= n <= 8; pins run along −y.
/// @throws std::out_of_range otherwise.
[[nodiscard]] FootprintDef make_pin_header_1xN(int n);

/// @brief "DIP-<n>" with 7.62 mm row spacing; n even, 4..40.
/// @throws std::out_of_range otherwise.
/// Pins count counter-clockwise seen from the top: 1..n/2 down the left row,
/// n/2+1..n up the right row.
[[nodiscard]] FootprintDef make_dip(int n);

// ---------------------------------------------------------------------------
// Pads vs. rules
// ---------------------------------------------------------------------------

/// @brief Pad diameter to actually etch/fab under `rules`:
///   max(native, min(rules.min_pad_diameter, neighbour_pitch - rules.clearance))
/// i.e. small pads grow towards min_pad_diameter, but never so far that two
/// neighbours `neighbour_pitch` apart (default 2.54 mm) end up closer than the
/// clearance. Pads that are natively larger are never shrunk. NPTH holes are
/// returned unchanged.
[[nodiscard]] Coord effective_pad_diameter(const PadDef& pad, const DesignRules& rules,
                                           Coord neighbour_pitch = kGridPitch) noexcept;

}  // namespace pcb::footprint
