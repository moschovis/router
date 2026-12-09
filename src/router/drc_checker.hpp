// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file drc_checker.hpp
// @brief Independent post-route DRC (Phase 6A): geometric clearance / short
//        check and electrical copper connectivity of the FINAL board, run on
//        the exported geometry only, never on the router's 3-D grid.
//
// Why an independent checker
//   The router reasons about grid nodes and occupancy counters; the board
//   that is manufactured is the polylines, vias and pads written to the
//   Gerbers and the .kicad_pcb. A bug anywhere between the two (grid
//   quantisation, the optimiser's shortcuts, jumper pad insertion, a layer
//   relabelling in the exporters, a mis-bound op-amp pin) would be invisible
//   to the router's own success flag. DrcChecker rebuilds the copper from
//   exactly the inputs the exporters receive and checks it from scratch.
//
// Physical model (features are "capsules": a segment swept by a disk, or
// axis-aligned rectangles for SMD lands)
//   * track segment   : capsule, radius = track_width / 2, ONE layer;
//   * via             : disk (degenerate capsule), radius = via_diameter / 2,
//                       every copper layer (plated barrel);
//   * component pad   : disk of the manufactured land (effective_pad_diameter,
//                       as BoardBridge::to_board), every copper layer (THT);
//   * SMD land        : RECTANGLE (rotated width × height, as to_board) on
//                       its ONE mount layer — F.Cu on 2 layers, B.Cu on 1.
//                       drill == 0 never makes it a through-hole: it neither
//                       bridges layers nor meets copper on the other layer,
//                       so a B.Cu track under a F.Cu SOIC is legal and does
//                       NOT connect to it (only a via can). Distances: rect
//                       to capsule = distance from the rectangle to the
//                       capsule axis (0 if the axis enters it) − radius;
//                       rect to rect = Euclidean gap of the two boxes;
//   * wire-jumper pad : disk of WireJumper::pad_diameter_nm, every copper
//                       layer; the two pads of a jumper are joined by the
//                       wire itself (electrically, not as copper geometry);
//   * keepout / NPTH  : netless disk on every layer: copper must keep
//                       `clearance` from it, it conducts nothing;
//   * board outline   : tracks keep edge_clearance from their copper edge,
//                       vias the same from their ring (as GridBuilder).
//   The ground pour is NOT checked here: GroundPourEngine generates it with
//   its own pour_clearance and island pruning (Phase 4C.1).
//
// Algorithms
//   1. Sweep-and-prune: features sorted by bounding-box min x; a pair is only
//      tested if their x-ranges, grown by the clearance, overlap. Pairs whose
//      layer masks do not intersect are skipped (a F.Cu track crossing a
//      B.Cu track is legal — that is what two layers are for).
//   2. Clearance: for features of DIFFERENT nets (or a netless obstacle),
//      gap = dist(axis_a, axis_b) − r_a − r_b; gap ≤ 0 is a Short, gap <
//      clearance a Clearance violation. Same-net pairs are never violations.
//   3. Connectivity (Disjoint-Set / Union-Find, path halving + union by
//      rank): every pair with gap ≤ 0 is united, regardless of net — copper
//      that touches IS connected, which is also why a short merges two nets.
//      Layers are bridged only where a feature spans several layers (vias,
//      THT pads, jumper pads), because a single-layer track never meets a
//      feature on another layer. Jumper wires unite their two pads.
//      Afterwards, for every net, the pins are grouped by their root: the
//      unique largest group is "connected", every pin outside it is
//      reported. If there is no unique largest group (e.g. a broken 2-pin
//      net) every pin of the net is reported: none of them reaches the rest.
//   4. Floating ICs (Phase 6B zero-pin guard): a placed IC ("U"/"X"
//      designator or IC category) with ≥ 2 copper pads of which none carries
//      a net is reported — typically a symbol whose .asy was not found, so
//      the netlist has no pins for it. Such a board fails, because the pin
//      check above cannot see pins that have no net at all.
//
// Units & coordinate conventions
//   Board frame, integer nanometres (pcb::Coord = int64_t), y up, origin at
//   the lower-left outline corner — the frame of PlacedBoard, RoutePath and
//   the exporters. Segment crossing is decided exactly (int64 orientation
//   signs); distances are then computed in double, whose rounding on
//   board-sized values (< 2^31 nm) is far below 1 nm. A clearance violation
//   is reported only if it undercuts the rule by more than kDrcToleranceNm
//   = 1 nm, so copper placed exactly at the rule is never flagged by
//   floating-point noise. Copper layer ids follow the
//   exporters: 2 layers → 0 = F.Cu, 1 = B.Cu; 1 layer → 0 = B.Cu.
//
// Complexity
//   O(F log F + K) for F features and K candidate pairs of the sweep (K is
//   O(F) for routed boards, O(F²) worst case), plus O(F α(F)) for the
//   Union-Find and O(P) for the P pins. Memory O(F + P).
//
// Callers / dependencies
//   gui/gui_state (execute_pipeline logs the report), tests/drc_checker_test.
//   Depends on router/board_bridge (pads as built for the router),
//   router/wire_jumper (WireJumper), placer/placer_types, footprint rules.
#pragma once

#include "footprint/design_rules.hpp"
#include "placer/placer_types.hpp"
#include "router/board_bridge.hpp"
#include "router/wire_jumper.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace pcb::router {

/// Rounding tolerance (nm) in favour of the design; see the file header.
inline constexpr Coord kDrcToleranceNm = 1;

/// @brief What a DRC violation is.
enum class DrcViolationKind : std::uint8_t {
    Short,          ///< copper of two different nets touches or overlaps (gap ≤ 0)
    Clearance,      ///< 0 < gap < clearance between different nets
    Obstacle,       ///< copper within `clearance` of (or inside) a keepout / NPTH hole
    EdgeClearance,  ///< track or via closer to the board outline than edge_clearance
};

/// @return Stable display name ("Short", "Clearance", ...). O(1).
[[nodiscard]] constexpr const char* to_string(DrcViolationKind k) noexcept {
    switch (k) {
        case DrcViolationKind::Short: return "Short";
        case DrcViolationKind::Clearance: return "Clearance";
        case DrcViolationKind::Obstacle: return "Obstacle";
        case DrcViolationKind::EdgeClearance: return "EdgeClearance";
    }
    return "?";
}

/// @brief One geometric rule violation.
struct DrcViolation {
    DrcViolationKind kind = DrcViolationKind::Clearance;
    std::string      layer;        ///< "F.Cu" / "B.Cu" (first common layer)
    std::string      net_a;        ///< net of the first feature ("" if netless)
    std::string      net_b;        ///< net of the second feature ("" for the edge / netless)
    std::string      feature_a;    ///< e.g. "track IN", "via OUT", "pad U1.3", "jumper JMP1.1"
    std::string      feature_b;    ///< e.g. "pad R2.1", "keepout 2", "board edge"
    Point            location{};   ///< nm, closest point on feature_a's axis
    Coord            gap_nm = 0;   ///< copper-to-copper gap (negative: overlap depth)
    Coord            required_nm = 0;  ///< the rule that was violated
    std::string      message;      ///< one human-readable line
};

/// @brief A component pin whose copper does not reach the rest of its net.
struct UnconnectedPin {
    std::string ref;        ///< designator, e.g. "U1"
    std::string pin;        ///< physical pad number, e.g. "3"
    std::string net;        ///< net name, e.g. "IN"
    Point       position{}; ///< pad centre (nm)
    std::string message;    ///< "Unconnected pin: U1 pin 3 on net IN"
};

/// @brief A placed IC none of whose pads is connected to any net.
struct FloatingIc {
    std::string ref;            ///< designator, e.g. "U2"
    std::string footprint_id;   ///< e.g. "DIP-8"
    std::size_t pad_count = 0;  ///< copper pads of the footprint
    Point       position{};     ///< pad 1 (nm)
    std::string message;        ///< "IC U2 has 0 mapped pins (...)"
};

/// @brief Result of DrcChecker::verify().
struct DrcReport {
    std::vector<DrcViolation>   violations;        ///< sorted by kind, then location
    std::vector<UnconnectedPin> unconnected_pins;  ///< sorted by net, ref, pin
    std::vector<FloatingIc>     floating_ics;      ///< ICs with 0 connected nets, in placement order
    std::size_t                 feature_count = 0;   ///< copper + obstacle features checked
    std::size_t                 pair_count = 0;      ///< candidate pairs tested exactly
    std::size_t                 net_count = 0;       ///< nets with ≥ 2 pins checked for continuity
    std::size_t                 pin_count = 0;       ///< pins of those nets
    std::size_t                 connected_net_count = 0;  ///< nets whose pins are all on one copper island

    /// @return true if there is no violation, no unconnected pin and no
    ///         floating IC. O(1).
    [[nodiscard]] bool passed() const noexcept {
        return violations.empty() && unconnected_pins.empty() && floating_ics.empty();
    }
    /// @return Number of Short violations. O(V).
    [[nodiscard]] std::size_t short_count() const noexcept;
    /// @brief One summary line, then at most `max_details` diagnostic lines.
    /// @return Lines for the status console (no timestamps). O(V + U).
    [[nodiscard]] std::vector<std::string> summary_lines(std::size_t max_details = 20) const;
};

/// @brief The independent post-route checker (stateless; see file header).
class DrcChecker {
public:
    /// @brief Checks the final board.
    /// @param placed      Placed parts, keepouts and net names (pads are built
    ///                    with BoardBridge::to_board, i.e. the manufactured lands).
    /// @param rules       Manufacturing rules the board was built with.
    /// @param paths       Final copper: polylines and vias, LayerId per
    ///                    `layer_count` (see file header); net by net_name.
    /// @param jumpers     Top-side wire jumpers (1-layer boards), may be empty.
    /// @param layer_count Copper layers, 1 or 2.
    /// @return The report. O(F log F + K) (see file header).
    /// @throws std::invalid_argument for a layer count other than 1 or 2;
    ///         placer::PlacerError for a part without footprint.
    [[nodiscard]] static DrcReport verify(const placer::PlacedBoard& placed, const footprint::DesignRules& rules,
                                          const std::vector<RoutePath>& paths,
                                          const std::vector<WireJumper>& jumpers, int layer_count);

    /// @brief Shortest distance between the closed segments [a0, a1] and
    ///        [b0, b1] (either may be a point); 0 if they cross. Orientation
    ///        signs are exact in int64 (|Δ| < 2^31 nm per factor).
    /// @return Distance in nm (double). O(1).
    [[nodiscard]] static double segment_distance(Point a0, Point a1, Point b0, Point b1) noexcept;
};

}  // namespace pcb::router
