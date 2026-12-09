// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file footprint_db.hpp
// @brief Built-in footprint library for the LTspice-to-PCB pipeline: the
// through-hole (THT) parts of Phase 2A plus the JEDEC SOIC-8 / SOIC-14
// surface-mount (SMD) op-amp packages of Phase 6B.
//
// Conventions (same as the router's Board / Specctra DSN):
//  * integer nanometers, y axis pointing UP;
//  * pad 1 at the local origin (0, 0), like KiCad's THT footprints;
//  * rotation is counter-clockwise; only multiples of 90° exist, so rotating
//    is a pure swap/negate and every coordinate stays exactly on its grid.
//
// All THT pads sit on the 2.54 mm grid (5.08 mm for screw terminals, 7.62 /
// 10.16 for axial parts). SMD pads (Phase 6B) sit on the 1.27 mm half-grid
// along the pin rows; the JEDEC row span of SOIC (5.40 mm) is the one
// coordinate that is off both grids (see make_soic()). `kicad_name` is the
// matching KiCad library footprint where one with identical pad geometry
// exists; otherwise (radial capacitors, which
// KiCad ships with 2.50 / 5.00 mm pitch) it names a project-local
// "JuniorCircuits:" variant that must be generated from this definition.
//
// Polarity convention (KiCad): pad 1 is square and marks the polarised or
// first pin. For diodes and LEDs pad 1 is the CATHODE ("K"), while LTspice's
// diode symbols list the anode first — so pads must always be matched by pin
// NAME, never by index (see component_mapper.hpp).
//
// Surface-mount pads (Phase 6B)
//   An SMD pad is a copper RECTANGLE width_nm × height_nm (local frame, before
//   rotation) on ONE copper layer, with no hole (drill == 0) and no annular
//   ring: `diameter` is 0 and must never be used for it — call pad_size() /
//   pad_box() instead. The mount layer is decided by the board, not the
//   footprint: F.Cu on a 2-layer board, B.Cu (the only copper) on a 1-layer
//   board (BoardBridge::to_board). Rotating by 90° / 270° swaps width and
//   height (rotated()); effective_pad_diameter() never grows an SMD pad,
//   because LabDIY's min_pad_diameter is a THT annular-ring rule.
//
// Callers / dependencies
//   footprint/component_mapper, placer, router/board_bridge, router/
//   drc_checker, export/*, gui/board_canvas. Depends on
//   design_rules.hpp and model/types.hpp.
#pragma once

#include "footprint/design_rules.hpp"
#include "model/types.hpp"

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace pcb::footprint {

/// @brief How a pad is soldered: through a plated hole, or onto one surface.
enum class MountType : std::uint8_t {
    ThruHole,  ///< round land with a drilled hole, copper on every layer
    SMD,       ///< rectangular land on one copper layer, no hole
};

/// @brief One pad in footprint-local coordinates (THT or SMD).
struct PadDef {
    std::uint32_t pin = 0;       ///< 1-based pad number
    std::string   name;          ///< e.g. "1", "K", "A", "E"
    Point         pos{};         ///< local, nm
    Coord         drill = 0;     ///< hole diameter; 0 for SMD
    Coord         diameter = 0;  ///< THT copper annulus diameter (== drill for NPTH); 0 for SMD
    bool          is_pin1_square = false;  ///< square pad / silkscreen dot marking pin 1 / polarity
    bool          plated = true;           ///< false: non-plated hole, no copper
    MountType     mount = MountType::ThruHole;
    std::int64_t  width_nm = 0;   ///< SMD land size along local x (before rotation), nm
    std::int64_t  height_nm = 0;  ///< SMD land size along local y (before rotation), nm

    /// @return true for a surface-mount (single-layer, undrilled) pad.
    [[nodiscard]] constexpr bool is_smd() const noexcept { return mount == MountType::SMD; }

    friend bool operator==(const PadDef&, const PadDef&) = default;
};

/// @brief Copper size (w, h) of a pad in its footprint's local frame (nm):
///        width × height for SMD, diameter × diameter for THT / NPTH. O(1).
[[nodiscard]] constexpr std::pair<Coord, Coord> pad_size(const PadDef& p) noexcept {
    return p.is_smd() ? std::pair<Coord, Coord>{p.width_nm, p.height_nm} : std::pair<Coord, Coord>{p.diameter, p.diameter};
}

/// @brief Copper bounding box of a pad around `centre` (nm): the exact land
///        for SMD, the circumscribed square of the disk for THT. O(1).
[[nodiscard]] Box pad_box(const PadDef& p, Point centre) noexcept;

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

/// @brief Copy of fp with pads and body rotated about pad 1 (the origin).
///        SMD lands swap width_nm / height_nm for 90° and 270°, because a
///        rectangle's extent along x becomes its extent along y. O(pads).
[[nodiscard]] FootprintDef rotated(const FootprintDef& fp, Rotation90 r);

/// @return true for 90° and 270° (the rotations that swap x and y extents).
[[nodiscard]] constexpr bool swaps_axes(Rotation90 r) noexcept {
    return r == Rotation90::R90 || r == Rotation90::R270;
}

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

/// JEDEC SOIC (MS-012, 3.9 mm body) land pattern, as KiCad's
/// Package_SO:SOIC-<n>_3.9x<L>mm_P1.27mm: 1.27 mm pitch, 5.40 mm centre-to-
/// centre row span, 1.55 × 0.60 mm rectangular SMD lands.
inline constexpr Coord kSoicPitchNm   = 1'270'000;
inline constexpr Coord kSoicRowSpanNm = 5'400'000;
inline constexpr Coord kSoicPadWNm    = 1'550'000;  ///< along x: across the row
inline constexpr Coord kSoicPadHNm    = 600'000;    ///< along y: along the row

/// @brief "SOIC-<n>" (n = 8 or 14): pad 1 at (0, 0), pins counter-clockwise
///        seen from the top like make_dip() — 1..n/2 down the left row
///        (y = −(i−1)·1.27 mm), n/2+1..n up the right row at x = 5.40 mm.
/// @throws std::out_of_range for any other n.
[[nodiscard]] FootprintDef make_soic(int n);

// ---------------------------------------------------------------------------
// Pads vs. rules
// ---------------------------------------------------------------------------

/// @brief Pad diameter to actually etch/fab under `rules`:
///   max(native, min(rules.min_pad_diameter, neighbour_pitch - rules.clearance))
/// i.e. small pads grow towards min_pad_diameter, but never so far that two
/// neighbours `neighbour_pitch` apart (default 2.54 mm) end up closer than the
/// clearance. Pads that are natively larger are never shrunk. NPTH holes are
/// returned unchanged, and so are SMD pads (their `diameter` is 0: the
/// growth rule is an annular-ring rule for drilled holes and would inflate a
/// 0.60 mm SOIC land into its neighbours; use pad_size() for SMD copper).
[[nodiscard]] Coord effective_pad_diameter(const PadDef& pad, const DesignRules& rules,
                                           Coord neighbour_pitch = kGridPitch) noexcept;

}  // namespace pcb::footprint
