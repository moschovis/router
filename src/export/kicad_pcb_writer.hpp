// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file kicad_pcb_writer.hpp
// @brief Native KiCad board export (Phase 5A): one self-contained
//        `.kicad_pcb` S-expression file holding the outline, every placed
//        footprint with its pads inlined, M3 mounting holes, wire jumpers,
//        routed tracks and vias, and the filled ground zone.
//
// Problem solved
//   The Gerber / Excellon package of Phase 4C.2 is final artwork: it cannot
//   be edited. Writing the design as a KiCad board lets the user open it in
//   KiCad 7 or 8, inspect it, run KiCad's DRC, tweak it and plot it again.
//   The file must open without any KiCad library installed, so every
//   footprint is written out in full (pads + silkscreen) rather than referred
//   to by library name only — the "Library:Name" id is just a label.
//
// KiCad S-expression grammar used (file format version 20221018 = KiCad 7.0;
// KiCad 8 opens it and upgrades it in memory)
//   (kicad_pcb (version 20221018) (generator "junior_circuits")
//     (general (thickness 1.600000)) (paper "A4")
//     (layers (0 "F.Cu" signal) (31 "B.Cu" signal)
//             (36 "B.SilkS" user "B.Silkscreen") (37 "F.SilkS" user "F.Silkscreen")
//             (38 "B.Mask" user) (39 "F.Mask" user) (44 "Edge.Cuts" user) (49 "F.Fab" user))
//     (setup (pad_to_mask_clearance 0))
//     (net 0 "") (net 1 "<name>") ...
//     (gr_rect (start ..) (end ..) (stroke (width 0.150000) (type solid)) (fill none) (layer "Edge.Cuts"))
//     (footprint "<id>" (layer "F.Cu") (at x y rot)
//       (fp_text reference "R1" (at 0 -2.54 0) (layer "F.SilkS") (effects (font (size 1 1) (thickness 0.15))))
//       (fp_text value "10k" ...)
//       (fp_line (start ..) (end ..) (stroke (width ..) (type solid)) (layer "F.SilkS"))
//       (pad "1" thru_hole rect|circle (at lx ly rot) (size d d) (drill d)
//            (layers "*.Cu" "*.Mask") (net n "<name>")))
//     (segment (start ..) (end ..) (width w) (layer "B.Cu") (net n))
//     (via (at ..) (size d) (drill d) (layers "F.Cu" "B.Cu") (net n))
//     (zone (net n) (net_name "GND") (layer "B.Cu") (hatch edge 0.5) (connect_pads (clearance c))
//       (min_thickness 0.2) (filled_areas_thickness no) (fill yes (thermal_gap g) (thermal_bridge_width w))
//       (polygon (pts (xy ..) ...)) (filled_polygon (layer "B.Cu") (pts (xy ..) ...)) ...))
//   Strings are double-quoted with KiCad's backslash escapes for '"' and '\'.
//   Choices made for KiCad 7 + 8 compatibility (both parsers accept them):
//   * Reference / Value are `fp_text reference|value`. The KiCad 8
//     `(property "Reference" .. (at ..) (effects ..))` form does not exist in
//     format 20221018 — KiCad 7 rejects it — while KiCad 8 converts fp_text
//     into its Reference / Value fields on load.
//   * Layer names are the canonical ones ("F.SilkS", user name
//     "F.Silkscreen"), with KiCad's fixed layer numbers (B.Mask = 38,
//     F.Mask = 39; 40/41 are Dwgs.User / Cmts.User). Both parsers resolve
//     items by canonical name.
//   * No `generator_version` (a KiCad 8 header token unknown to KiCad 7).
//
// Coordinate conversion (exact)
//   Internal: integer nm, origin at the board's LOWER-left corner, y UP.
//   KiCad:    mm, origin at the board's UPPER-left corner, y DOWN.
//     x_mm = x_nm / 1e6,   y_mm = (height_nm − y_nm) / 1e6
//   Every value is printed with format_mm6(), i.e. by integer division into
//   whole mm and a 6-digit remainder: 1 nm = 0.000001 mm is the last digit,
//   so the text is the exact nm value and nothing is lost to rounding.
//   A footprint is placed at its pad 1 (our footprint origin) with angle θ
//   (0 or 90). KiCad stores pad positions in the footprint's UNROTATED local
//   frame (y down) and rotates them by θ counter-clockwise as seen on
//   screen: offset = (lx·cosθ + ly·sinθ, −lx·sinθ + ly·cosθ). Our local pad
//   (px, py) (y up) therefore becomes (px, −py); for θ = 90 KiCad yields
//   (−py, −px), which is exactly our CCW rotation (−py, px) with y flipped,
//   so absolute pad centres match to the nm.
//
// Element mapping
//   * Nets: (net 0 "") is KiCad's "no net"; net i + 1 is
//     PlacedBoard::net_names[i] (spice NetId i). Tracks, jumpers and the
//     zone are matched to these by net NAME (their own ids are board-level).
//   * Pads: size = effective_pad_diameter (what the router cleared). Pin-1 /
//     polarity pads are `rect` with the inscribed square ⌊d/√2⌋ — the same
//     geometry as the Gerber export, so the copper stays inside the disk
//     every clearance was computed for.
//   * SMD lands (Phase 6B): (pad "<n>" smd rect (at x y rot) (size w h)
//     (layers "F.Cu" "F.Paste" "F.Mask")) with no (drill ...); "B.Cu"
//     "B.Paste" "B.Mask" on a 1-layer board, whose only copper is B.Cu.
//     The size is the unrotated land: KiCad applies the pad angle itself.
//     A footprint with any SMD land gets (attr smd) instead of through_hole.
//   * Copper layers of `paths`: on a 1-layer board LayerId 0 is "B.Cu"
//     (single-sided, BoardBridge convention); on a 2-layer board 0 is "F.Cu"
//     and 1 is "B.Cu". More than 2 copper layers is not supported.
//   * Legend: positions come from layout_silkscreen() (export/silkscreen.hpp).
//     A label for which the board has no room is written on F.Fab, the
//     assembly drawing layer. The angle of fp_text is absolute, like that of
//     pads, while its position is in the footprint's unrotated frame.
//   * M3 holes: footprints H1..H4 with one unplated 3.20 mm hole, a 6.00 mm
//     mask opening (no copper: a washer must not touch copper) and a circle
//     just outside it on F.SilkS. Their id has no "MountingHole:" library
//     prefix: the hole differs from KiCad's own (bigger mask opening), and
//     KiCad reports a footprint that names a library it cannot find there.
//   * Wire jumpers: one footprint "JMP<n>" per jumper, two plated 0.80 mm
//     holes (a hole shared by two jumpers is emitted once), the wire drawn
//     on F.Fab from pad1 to pad2 and between the pads on F.SilkS, and the ref
//     as its reference.
//   * Junctions: a segment is cut where a branch of its net meets it, because
//     KiCad joins tracks at their ends only.
//   * GND pads without room for two thermal spokes (ThermalReliefPad::solid)
//     carry (zone_connect 2), so a zone refill also joins them solidly.
//   * Ground zone: the outline is the pour boundary (board inset by
//     edge_clearance); the fill is the pour raster decomposed exactly into
//     rectangles (FabricationExporter::pour_rectangles) plus one rectangle
//     per thermal spoke, each a `filled_polygon`. KiCad keeps the loaded
//     fill until the user refills the zone.
//
// Complexity
//   O(P + S + V + J + N) for P pads, S track segments, V vias, J jumpers and
//   N pour raster nodes; the output is linear in the same terms.
//
// Callers / dependencies
//   Tests (tests/kicad_export_test); later the CLI and the GUI. Depends on
//   placer/placer_types, router/board_bridge (RoutePath), router/wire_jumper,
//   plane/ground_pour, footprint/{design_rules,footprint_db},
//   export/gerber_writer (format_mm6), export/silkscreen and
//   export/fabrication_exporter.
#pragma once

#include "footprint/design_rules.hpp"
#include "placer/placer_types.hpp"
#include "plane/ground_pour.hpp"
#include "router/board_bridge.hpp"
#include "router/wire_jumper.hpp"

#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace pcb::exporter {

inline constexpr Coord kKiCadBoardThicknessNm = 1'600'000;  ///< 1.6 mm FR-4
inline constexpr Coord kKiCadJumperFabNm      = 200'000;    ///< jumper wire on the assembly layer
inline constexpr Coord kKiCadZoneMinThickNm   = 200'000;    ///< zone min_thickness

/// @brief Writes a placed (and optionally routed / poured) board as a KiCad
///        `.kicad_pcb` file. Stateless; see the file header for the grammar.
class KiCadPcbWriter {
public:
    /// @brief Renders the board and writes it to `filepath` (LF line ends).
    /// @param filepath Output file; its directory must exist.
    /// @param placed   Placed components, outline, keepouts, net names.
    /// @param paths    Routed copper (e.g. JumperRoutingResult::bottom_layer_paths
    ///                 or RoutingResult::routed_paths).
    /// @param rules    Manufacturing rules (track width, via, pad growth, pour).
    /// @param pour     Ground pour; has_ground_net == false writes no zone.
    /// @param jumpers  Wire jumpers of a single-sided board.
    /// @param copper_layer_count 1 or 2 copper layers in `paths`; 0 = infer
    ///                 (2 if any path has a via or a layer index ≥ 1, else 1).
    ///                 Pass it explicitly for a 2-layer route that happens to
    ///                 use only LayerId 0.
    /// @return true if the file was written completely; false on an I/O
    ///         error or inconsistent input (unknown net name, > 2 layers,
    ///         unresolved footprint). Never throws. O(P + S + V + J + N).
    static bool write(const std::string& filepath, const placer::PlacedBoard& placed,
                      const std::vector<router::RoutePath>& paths, const footprint::DesignRules& rules,
                      const plane::GroundPourResult& pour = {}, const std::vector<router::WireJumper>& jumpers = {},
                      int copper_layer_count = 0);

    /// @brief The file contents write() would produce.
    /// @return The `.kicad_pcb` text, or nullopt for inconsistent input (see
    ///         write()). Never throws except std::bad_alloc.
    [[nodiscard]] static std::optional<std::string> render(const placer::PlacedBoard& placed,
                                                           const std::vector<router::RoutePath>& paths,
                                                           const footprint::DesignRules& rules,
                                                           const plane::GroundPourResult& pour = {},
                                                           const std::vector<router::WireJumper>& jumpers = {},
                                                           int copper_layer_count = 0);

    /// @brief KiCad name of copper layer `layer` on a board with
    ///        `copper_layers` layers (see file header). O(1).
    /// @return "F.Cu" / "B.Cu", or nullopt if unsupported.
    [[nodiscard]] static std::optional<std::string_view> copper_layer_name(LayerId layer, int copper_layers) noexcept;

    /// @brief KiCad string literal: wraps in '"' and backslash-escapes '"'
    ///        and '\'. O(length).
    [[nodiscard]] static std::string quote(std::string_view s);
};

}  // namespace pcb::exporter
