// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file silkscreen.hpp
// @brief Silkscreen layout (Phase 6E): where body outlines, polarity dots and
//        labels go so that they stay legible. Shared by the KiCad and the
//        Gerber export, so both show the same legend.
//
// Problem solved
//   A legend printed over a pad is cut off by the fab (the solder mask is open
//   there), one printed over another label cannot be read, and one over the
//   board edge is sawn off. Fixed offsets ("reference above the body") cause
//   all three on any board that is not nearly empty.
//
// Method
//   1. Fixed items: mask openings of the pads, mounting holes, wire jumpers.
//   2. Body outlines. A side that runs through the part's own pads is moved
//      towards the middle of the body if that takes at most kMaxInsetNm (DIP
//      and axial parts); whatever still touches an opening, a jumper wire or an
//      earlier outline is cut out, and scraps below kMinDashNm are dropped.
//   3. Polarity dots at the first free spot around each square pad.
//   4. Labels, greedily, each at the first free candidate: references of all
//      parts outside their bodies (beside the body, so they can be read once
//      the part is soldered), then those of the jumpers, then values inside
//      the body or else outside it, then mounting hole references. Candidates
//      are tried at 1.0 mm and then at 0.8 mm text height, horizontal and
//      vertical.
//   A label without any free spot is not printed (`on_silk` = false); the KiCad
//   file then keeps it on F.Fab, the assembly drawing layer.
//
// Vias are not obstacles: they are tented (covered by the mask).
//
// Units & conventions: integer nm, board frame, y up.
// Complexity: O(L · C · I) for L labels, C candidates (about 150) and I items.
//
// Callers / dependencies
//   export/kicad_pcb_writer, export/fabrication_exporter, tests. Depends on
//   placer/placer_types, router/wire_jumper, footprint/{design_rules,footprint_db}.
#pragma once

#include "footprint/design_rules.hpp"
#include "model/types.hpp"
#include "placer/placer_types.hpp"
#include "router/wire_jumper.hpp"

#include <string>
#include <string_view>
#include <vector>

namespace pcb::exporter {

inline constexpr Coord kSilkStrokeNm       = 150'000;    ///< outline and dot line width
inline constexpr Coord kSilkTextHeightNm   = 1'000'000;  ///< preferred text height
inline constexpr Coord kSilkSmallTextNm    = 800'000;    ///< smallest text a fab prints reliably
inline constexpr Coord kJumperSilkStrokeNm = 300'000;    ///< drawn wire bridge
inline constexpr Coord kSilkClearanceNm    = 150'000;    ///< silk to mask opening and silk to silk
inline constexpr Coord kSilkEdgeNm         = 300'000;    ///< silk to board edge
/// Circle around an M3 hole: just outside its 6 mm mask opening.
inline constexpr Coord kHoleSilkRadiusNm =
    placer::kMountingKeepoutDiameterNm / 2 + kSilkClearanceNm + kSilkStrokeNm;

/// @return Line width of text of height `height_nm` (KiCad's default ratio). O(1).
[[nodiscard]] constexpr Coord silk_text_stroke(Coord height_nm) noexcept { return height_nm * 15 / 100; }

/// @brief A text with its place.
struct SilkLabel {
    std::string text;
    Point       centre{};                    ///< middle of the text
    Coord       height = kSilkTextHeightNm;  ///< capital letter height
    bool        vertical = false;            ///< reads bottom to top
    bool        on_silk = false;             ///< false: no free spot, do not print it
};

/// @brief One straight silkscreen line.
struct SilkLine {
    Point a{}, b{};
    Coord width = kSilkStrokeNm;
};

/// @brief Legend of one part, mounting hole or wire jumper.
struct SilkPart {
    std::vector<SilkLine> lines;
    std::vector<Disk>     circles;  ///< stroked with kSilkStrokeNm, not filled
    SilkLabel             reference;
    SilkLabel             value;
};

/// @brief The legend of a board; indices match the inputs.
struct SilkLayout {
    std::vector<SilkPart> components;  ///< as PlacedBoard::components
    std::vector<SilkPart> holes;       ///< as the first mounting_hole_count keepouts
    std::vector<SilkPart> jumpers;     ///< as the jumpers passed in
};

/// @brief Area a label needs: text of any characters at its height, with line
///        width. Wide enough for both KiCad's and our own Gerber font. O(length).
[[nodiscard]] Box silk_label_box(const SilkLabel& label) noexcept;

/// @brief Lays out the top silkscreen (see file header). Deterministic.
/// @param placed        Placed parts with footprints.
/// @param rules         Rules that fix the pad sizes.
/// @param jumpers       Wire jumpers.
/// @param copper_layers 1: SMD lands are on the bottom and open no top mask.
/// @return The layout.
/// @throws placer::PlacerError if a part has no footprint.
[[nodiscard]] SilkLayout layout_silkscreen(const placer::PlacedBoard& placed, const footprint::DesignRules& rules,
                                           const std::vector<router::WireJumper>& jumpers, int copper_layers);

}  // namespace pcb::exporter
