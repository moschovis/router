// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file ground_pour.hpp
// @brief Copper ground pour with thermal reliefs for single-sided boards
//        (Phase 4C.1): which B.Cu area becomes ground copper, where it must
//        stay away from, how GND pads are tied to it, and which fragments
//        are floating and must be etched away.
//
// Physical problem
//   On an etched single-sided board every square millimetre of copper that is
//   NOT removed stays on the board. Leaving the free area as one big ground
//   plane (a "pour") saves etchant, lowers ground impedance and shields the
//   signal tracks. Three physical constraints shape it:
//   * Isolation. The pour must keep `pour_clearance` (LabDIY 0.5 mm,
//     FabHouse 0.3 mm) from every copper feature of another net, from
//     mechanical keepouts (M3 screw heads and washers short to copper) and
//     `edge_clearance` from the board outline (the cut / routed edge tears
//     copper and exposes it).
//   * Solderability (thermal reliefs). A GND pad merged into a solid plane
//     is a heat sink: the iron cannot bring the joint to ~250 °C before the
//     plane carries the heat away, and the result is a cold joint. Each GND
//     pad is therefore surrounded by an annular gap of `thermal_gap`
//     (0.5 / 0.3 mm) and tied to the plane only by four narrow spokes of
//     `thermal_spoke_width` (0.5 / 0.3 mm) on the cardinal axes. Four spokes
//     of width w carry 4·w mm-wide current paths — plenty for signal ground —
//     while cutting the thermal path by roughly (pad perimeter)/(4·w).
//     A pad hemmed in by foreign tracks may have room for fewer than two
//     spokes. One thin spoke is a weak joint (KiCad: "starved thermal"), so
//     such a pad is joined solidly instead; the same tracks that block the
//     spokes also keep most of the plane, and so its heat sinking, away.
//   * No floating copper. A fragment of pour not connected to ground is an
//     antenna (it couples noise capacitively and has no defined potential);
//     it is removed ("island pruning"). Fragments below `min_island_area`
//     (4 mm²) are removed too: slivers of copper lift during etching.
//
// Units & coordinate conventions
//   Integer nm (pcb::Coord), board frame, y up, origin at the outline's
//   lower-left corner (Board::outline().min). Areas in nm² (int64: 1 mm² =
//   1e12 nm²; a 1 m² board would still fit). Angles of spokes in degrees,
//   counter-clockwise from +x: 0 = +x, 90 = +y, 180 = −x, 270 = −y.
//
// Model (see ground_pour.cpp for the algorithm)
//   * The pour is a node-centred raster of step `PourConfig::grid_step_nm`
//     (default 0.127 mm = 0.1"/20, the router's jumper grid, so every
//     2.54 mm pad centre is a node). Node (i, j) stands for the copper square
//     of side s centred on origin + (i·s, j·s). A node is filled only if its
//     WHOLE square keeps the required distance from every cutout: the test
//     uses the distance from the centre minus the half diagonal s·√2/2, so
//     rasterisation can only remove copper, never violate a clearance.
//   * Cutouts (obstacles) are exact shapes: capsules (tracks, round pads,
//     keepouts) or rectangles (square pads), each with its keep-away distance.
//   * Thermal spokes are exact vector rectangles; they are validated against
//     the exact cutouts, never against the raster.
//   * Connectivity: 4-connected raster components of fill, joined to GND
//     pads by spokes and to GND tracks where a fill node lies on the track.
//
// Callers / dependencies
//   Tests and (Phase 4C.2) the fabrication exporter. Input: the physical
//   single-sided board and its B.Cu tracks, e.g. JumperRoutingResult::
//   physical_board / bottom_layer_paths. Depends on model/board.hpp,
//   footprint/design_rules.hpp and router/board_bridge.hpp (RoutePath).
#pragma once

#include "footprint/design_rules.hpp"
#include "model/board.hpp"
#include "model/types.hpp"
#include "router/board_bridge.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace pcb::plane {

/// @brief One copper spoke of a thermal relief: an axis-aligned rectangle of
///        width `width_nm` around the segment start → end.
struct ThermalSpoke {
    Point2D<std::int64_t> start_nm{};  ///< on the pad's copper edge (nm)
    Point2D<std::int64_t> end_nm{};    ///< inside the first pour square past the gap (nm)
    std::int64_t          width_nm = 0;  ///< = rules.thermal_spoke_width
    int                   angle_deg = 0;  ///< 0, 90, 180 or 270 (CCW from +x)
    bool                  firm = true;    ///< lands on pour at least as wide and deep as the spoke itself
};

/// @brief Thermal relief of one GND pad: annular gap + surviving spokes.
struct ThermalReliefPad {
    std::string               component_ref;
    int                       pin_number = -1;  ///< numeric pin name, −1 if not numeric
    Point2D<std::int64_t>     center_nm{};
    std::int64_t              drill_diameter_nm = 0;
    std::int64_t              pad_diameter_nm = 0;  ///< disk diameter, or the larger side of a square pad
    std::int64_t              gap_nm = 0;           ///< pad copper → pour (= rules.thermal_gap)
    std::int64_t              spoke_width_nm = 0;
    std::vector<ThermalSpoke> spokes;  ///< ≤ 4; a spoke is omitted if it would violate a clearance
                                       ///< or does not reach any kept pour
    bool solid = false;  ///< fewer than kMinThermalSpokes firm spokes fit: no relief, the pour runs onto the pad
};

/// Firm spokes a relief needs (KiCad's default count); a pad with fewer gets no
/// relief. A spoke ending on a sliver of pour does not count: KiCad removes
/// such slivers on a refill, and they carry little current or heat anyway.
inline constexpr std::size_t kMinThermalSpokes = 2;

/// @brief Pour options.
struct PourConfig {
    std::string  ground_net_name = "0";  ///< exact match; "GND" (any case) also accepted
    bool         remove_isolated_islands = true;
    std::int64_t min_island_area_nm2 = 4'000'000'000'000LL;  ///< 4 mm²: smaller fragments are removed
    bool         generate_thermal_reliefs = true;  ///< false: GND pads merge solidly into the pour
    Coord        grid_step_nm = 127'000;           ///< raster step (0.1"/20)
    Coord        max_spoke_reach_nm = 1'000'000;   ///< spoke may run this far past the gap to find pour
};

/// @brief What a cutout is, for reporting.
enum class CutoutKind : std::uint8_t { Track, Pad, Keepout, ThermalGap };

/// @brief Exact obstacle: copper shape + keep-away distance. The pour must
///        stay ≥ keep_away_nm from the shape. Shape = rectangle if `rect`,
///        otherwise the capsule of radius `radius_nm` around segment a–b
///        (a == b: a disk).
struct PourCutout {
    CutoutKind         kind = CutoutKind::Pad;
    std::string        owner;  ///< "U1-3", "net SIG", "KEEPOUT1-1", ...
    Point              a{}, b{};
    Coord              radius_nm = 0;
    std::optional<Box> rect;
    Coord              keep_away_nm = 0;

    /// @brief Euclidean distance from p to the shape (0 inside). O(1).
    [[nodiscard]] double distance(Point p) const noexcept;
};

/// @brief The pour as a node-centred raster (see file header).
struct PourRaster {
    Point                     origin{};  ///< node (0, 0) (nm)
    Coord                     step = 0;  ///< node pitch = square side (nm)
    int                       nx = 0, ny = 0;
    std::vector<std::uint8_t> fill;  ///< nx·ny, row-major (j·nx + i); 1 = copper square

    [[nodiscard]] bool  at(int i, int j) const noexcept {
        return i >= 0 && j >= 0 && i < nx && j < ny && fill[static_cast<std::size_t>(j) * nx + i] != 0;
    }
    [[nodiscard]] Point node(int i, int j) const noexcept { return {origin.x + i * step, origin.y + j * step}; }
};

/// @brief Result of GroundPourEngine::generate().
struct GroundPourResult {
    bool                          has_ground_net = false;
    std::int64_t                  ground_net_id = -1;
    std::string                   ground_net_name;
    int                           thermal_pad_count = 0;  ///< GND pads with ≥ 1 spoke (solid pads not counted)
    std::vector<ThermalReliefPad> thermal_pads;           ///< every GND pad on the pour layer
    int                           disconnected_gnd_pad_count = 0;
    std::vector<std::string>      disconnected_gnd_pad_names;  ///< "U1-4": no path to kept pour
    std::int64_t                  total_pour_area_nm2 = 0;     ///< kept fill squares (spokes excluded)
    int                           isolated_islands_removed = 0;  ///< fill regions reaching no GND pad
    int                           small_regions_removed = 0;     ///< connected but < min_island_area

    // Boundary and obstacle definitions
    Box                     boundary_nm{};  ///< outline inset by rules.edge_clearance
    std::vector<PourCutout> cutouts;        ///< foreign tracks/pads (+pour_clearance), keepouts
                                            ///< (+pour_clearance), GND pad gaps (+thermal_gap)
    PourRaster              raster;         ///< the final pour
};

/// @brief Generates the ground pour of a single-sided (B.Cu) board.
class GroundPourEngine {
public:
    /// @brief Pour with pads only (no tracks on the board).
    /// @param board Physical board; the pour lies on layer 0.
    /// @param rules Manufacturing rules (pour_clearance, thermal_*, edge_clearance, track_width).
    /// @param config Options.
    /// @return has_ground_net == false (and nothing else) if no GND net exists.
    /// @throws std::invalid_argument on a non-positive grid step.
    [[nodiscard]] static GroundPourResult generate(const Board& board, const footprint::DesignRules& rules,
                                                   const PourConfig& config = PourConfig{});

    /// @brief Pour around routed copper.
    /// @param tracks Routes whose layer-0 tracks are copper (width rules.track_width);
    ///        nets are matched by name. GND tracks join the pour, all others are cutouts.
    /// Complexity: O(N + Σ_cutouts cells(cutout bbox) + G·(cutouts + reach/s)) for N raster
    /// nodes and G GND pads; memory O(N).
    [[nodiscard]] static GroundPourResult generate(const Board& board, std::span<const router::RoutePath> tracks,
                                                   const footprint::DesignRules& rules,
                                                   const PourConfig& config = PourConfig{});
};

}  // namespace pcb::plane
