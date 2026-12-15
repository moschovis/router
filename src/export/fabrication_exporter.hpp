// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file fabrication_exporter.hpp
// @brief Fabrication package of a THT board (Phase 4C.2, 2-layer in 5C):
//        copper (B.Cu, and F.Cu on 2-layer boards), board outline, top
//        silkscreen (Gerber RS-274X) and the NC drill program (Excellon).
//
// What the fab / etcher needs
//   * B_Cu.gbr — everything that must remain copper after etching, as one
//     dark image: the ground pour (G36/G37 regions), every pad (flashes),
//     every track and every thermal spoke (D01 draws with round apertures).
//     Overlaps are harmless (dark ∪ dark); foreign copper never overlaps
//     because the router and the pour engine already enforced clearances.
//   * Edge_Cuts.gbr — the board rectangle (0,0)–(width,height), 0.15 mm stroke.
//   * F_Silkscreen.gbr — legend on the component side: body outlines,
//     polarity dots, reference and value labels, wire jumper bridges with
//     their refs, and the M3 mounting-hole circles. Where each item goes is
//     decided by layout_silkscreen() (export/silkscreen.hpp), which keeps the
//     legend off pads, other legend and the board edge.
//   * F_Cu.gbr — 2-layer boards only: every plated pad (THT pads have
//     copper on both sides), every F.Cu track and every via ring.
//   * drill.drl — every hole: component leads, jumper holes, vias, M3 holes.
//     SMD lands (drill == 0) produce no drill hit.
//     Tools are keyed by diameter, so a via drill equal to the lead drill
//     (LabDIY: both 0.80 mm) shares T01; FabHouse vias (0.40 mm) get their
//     own tool (T03C0.400).
//
// Copper layer of a track (`copper_layer_count`, same convention as
// BoardBridge and KiCadPcbWriter)
//   1 layer : every track is B.Cu, whatever its LayerId (the physical board
//             of a single-sided route has one layer, LayerId 0 = B.Cu).
//   2 layers: LayerId 0 = F.Cu (top), LayerId 1 = B.Cu (bottom). Vias are
//             flashed on both copper layers at rules.via_diameter and
//             drilled at rules.via_drill. The ground pour, thermal spokes
//             and jumper lands are B.Cu features.
//
// Geometry decisions (all in integer nm, board frame, y up)
//   * Round pads are flashed at the diameter the router cleared
//     (effective_pad_diameter: LabDIY grows pads to min_pad_diameter).
//   * SMD lands (Phase 6B) are flashed with a rectangular aperture
//     %ADDnnR,<w>X<h>*% of the land's size (w and h swapped for a part
//     rotated by 90°), ONLY on their mount layer: F_Cu.gbr on a 2-layer
//     board, B_Cu.gbr on a 1-layer board — never on both, since they have
//     no hole connecting the sides.
//   * Pin-1 / polarity pads (PadDef::is_pin1_square) of THT parts get a SQUARE aperture
//     inscribed in that disk: side = ⌊d/√2⌋. Its corners touch the circle,
//     so the copper never leaves the disk every clearance was computed
//     for. Trade-off: a smaller pad (1.272 mm for a 1.8 mm land, annular
//     ring 0.236 mm around a 0.8 mm drill) instead of a DRC violation at the
//     corners of a circumscribed square (which would reach 0.37 mm further).
//   * Tracks and spokes are drawn with round apertures: the stroked shape is
//     the capsule (segment ⊕ disk) that routing and pour validated.
//   * The pour raster (GroundPourResult::raster) is converted EXACTLY into
//     rectangles — maximal horizontal runs of filled squares merged
//     vertically while the run repeats — and each rectangle becomes one
//     G36/G37 region. Their union is the raster's union of squares to the
//     nm (node ± s/2, with s − s/2 on the high side so neighbours tile
//     without gaps or overlap). Complexity O(N) for N raster nodes.
//
// Callers / dependencies
//   Tests, gui/gui_state (1- and 2-layer runs). Depends on placer/placer_types.hpp,
//   router/board_bridge.hpp, router/wire_jumper.hpp, plane/ground_pour.hpp,
//   export/gerber_writer.hpp, export/drill_writer.hpp, export/silkscreen.hpp.
#pragma once

#include "export/drill_writer.hpp"
#include "export/gerber_writer.hpp"
#include "export/silkscreen.hpp"
#include "footprint/design_rules.hpp"
#include "placer/placer_types.hpp"
#include "plane/ground_pour.hpp"
#include "router/board_bridge.hpp"
#include "router/wire_jumper.hpp"

#include <string>
#include <vector>

namespace pcb::exporter {

inline constexpr Coord kOutlineStrokeNm = 150'000;  ///< Edge_Cuts line width

/// @brief Writes the fabrication package.
class FabricationExporter {
public:
    /// @brief Creates `output_dir` (with parents) and writes B_Cu.gbr,
    ///        Edge_Cuts.gbr, F_Silkscreen.gbr and drill.drl.
    /// @param paths  Copper tracks to plot (all their tracks are B.Cu, e.g.
    ///               JumperRoutingResult::bottom_layer_paths).
    /// @param pour   Ground pour (regions + thermal spokes); an empty result
    ///               (no ground net) plots no pour.
    /// @param jumpers Wire jumpers (pads on copper, holes, silkscreen bridges).
    /// @param copper_layer_count 1 (B.Cu only) or 2 (also writes F_Cu.gbr,
    ///        flashes and drills the vias of `paths`).
    /// @return true if every file was written completely; false on any I/O
    ///         or filesystem error or a layer count other than 1 / 2 (never
    ///         throws). O(N + pads + segments + vias).
    static bool export_package(const std::string& output_dir, const placer::PlacedBoard& placed,
                               const std::vector<router::RoutePath>& paths, const plane::GroundPourResult& pour,
                               const footprint::DesignRules& rules,
                               const std::vector<router::WireJumper>& jumpers = {}, int copper_layer_count = 1);

    // -- The individual layers (exposed for tests) ---------------------------------
    /// @return The B_Cu.gbr contents: pour, pads, jumper lands, B.Cu tracks
    ///         (see the layer convention above), via rings (2 layers), spokes.
    [[nodiscard]] static std::string bottom_copper(const placer::PlacedBoard& placed,
                                                   const std::vector<router::RoutePath>& paths,
                                                   const plane::GroundPourResult& pour,
                                                   const footprint::DesignRules& rules,
                                                   const std::vector<router::WireJumper>& jumpers,
                                                   int copper_layer_count = 1);
    /// @return The F_Cu.gbr contents of a 2-layer board: plated pads, F.Cu
    ///         tracks (LayerId 0) and via rings. O(pads + segments + vias).
    [[nodiscard]] static std::string top_copper(const placer::PlacedBoard& placed,
                                                const std::vector<router::RoutePath>& paths,
                                                const footprint::DesignRules& rules);
    /// @return The Edge_Cuts.gbr contents.
    [[nodiscard]] static std::string edge_cuts(const placer::PlacedBoard& placed);
    /// @return The F_Silkscreen.gbr contents (see layout_silkscreen()).
    [[nodiscard]] static std::string silkscreen(const placer::PlacedBoard& placed,
                                                const std::vector<router::WireJumper>& jumpers,
                                                const footprint::DesignRules& rules, int copper_layer_count = 1);
    /// @return All holes of the board (call str() for drill.drl).
    [[nodiscard]] static DrillWriter drill(const placer::PlacedBoard& placed,
                                           const std::vector<router::WireJumper>& jumpers);
    /// @return All holes including the plated via holes of `paths`
    ///         (diameter rules.via_drill). O(holes log holes).
    [[nodiscard]] static DrillWriter drill(const placer::PlacedBoard& placed,
                                           const std::vector<router::WireJumper>& jumpers,
                                           const std::vector<router::RoutePath>& paths,
                                           const footprint::DesignRules& rules);

    /// @brief Exact rectangle decomposition of the pour raster (see header).
    /// @return Disjoint rectangles whose union is the filled squares. O(N).
    [[nodiscard]] static std::vector<Box> pour_rectangles(const plane::PourRaster& raster);
    /// @brief Side of the square pin-1 pad inscribed in a land of diameter d:
    ///        ⌊d/√2⌋ (exact integer). O(1).
    [[nodiscard]] static Coord inscribed_square_side(Coord d) noexcept;
};

}  // namespace pcb::exporter
