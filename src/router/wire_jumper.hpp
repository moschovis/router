// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file wire_jumper.hpp
// @brief Wire-jumper planning for single-sided boards (Phase 4B.1): when the
//        circuit cannot be routed on one copper layer, find the few straight
//        wire links ("jumpers") on the component side that make it routable.
//
// Problem solved
//   Home-etched LabDIY boards are single-sided: one copper layer (B.Cu). Any
//   non-planar netlist deadlocks there. The classic fix is a bare-wire jumper:
//   two extra holes on the 2.54 mm grid and a straight wire on the component
//   side that hops over the blocking track. Jumpers must be straight (a wire
//   is bent only at its ends), axis-aligned (hand-placed on the 0.1" grid) and
//   of a hand-solderable length (5.08–30.48 mm by default).
//
// Algorithm (virtual jumper planes — the A* is reused unchanged)
//   1. Route on 1 layer with BoardBridge::route(placed, rules, 1). If it is
//      complete, no jumpers are needed. This pass is capped at
//      planar_max_iterations (10): a deadlocked 1-layer PathFinder otherwise
//      grinds through all its iterations (7.6 s at 50 on the LabDIY
//      amplifier vs 1.4 s at 10). Giving up early loses nothing — step 2
//      still contains every jumper-free solution (B.Cu alone), and jumpers
//      cost extra, so a planar route found there has no jumpers.
//   2. Otherwise build a 3-layer "virtual" board:
//        layer 0  JMP.H  virtual horizontal-jumper plane (preferred Horizontal)
//        layer 1  B.Cu   the real copper (no preferred direction)
//        layer 2  JMP.V  virtual vertical-jumper plane (preferred Vertical)
//      and route it with:
//        * forbid_wrong_way (SearchCosts): the "infinite turn penalty". On a
//          jumper plane the A* generates no step against the plane's
//          direction and no diagonal, so a path on JMP.H can only run
//          horizontally and on JMP.V only vertically: every excursion onto a
//          plane is one straight, axis-aligned segment by construction. (The
//          A* has no direction in its state, so a literal turn penalty would
//          need a new search; constraining each plane to one direction gives
//          the same result, and two planes let a jumper run either way.) A
//          large FINITE penalty was tried first: when no straight jumper
//          exists the router then pays it — a 37-turn "jumper" — after
//          flooding the whole 3-layer grid (~20 s); forbidding the moves
//          makes such a net simply unroutable, quickly.
//        * via cost = jumper_cost (200 steps): each layer change is a jumper
//          hole, so a jumper costs ≥ 2 × 200 steps — the "extreme base cost"
//          that makes the router use one only where B.Cu cannot do the job.
//        * escape_radius = 0: the router normally waives the direction bias
//          near pins; that would allow turns on a jumper plane.
//        * snap_to_grid: grid step 0.127 mm (= 2.54 mm / 20) and vias allowed
//          only on the 2.54 mm lattice, so every jumper hole is ON the 0.1"
//          grid exactly — by construction, not by moving holes afterwards
//          (which would disconnect them from the copper).
//      What a jumper may not cross on the component side: component pads
//      (leads stick out of every hole), modelled as netless obstacles on the
//      jumper planes only; keepouts and the edge margin block all layers.
//      Real pads exist on B.Cu only, so a jumper can never start inside a
//      component hole. Component BODIES do not block by default: wire links
//      are fitted first and routinely run under DIP packages and axial parts.
//      Blocking them (block_component_bodies) is available, but on the dense
//      LabDIY amplifier it stops PathFinder from converging (30 iterations,
//      ~30 conflict cells) while without it the run converges in 5.
//   3. Every contiguous jumper-plane track becomes a candidate WireJumper and
//      is validated: exactly 2 points (zero turns), axis-aligned, matching
//      its plane's direction, min_span ≤ span ≤ max_span, and on the grid
//      when snap_to_grid. Rejected candidates are reported with a reason and
//      their nets count as unrouted.
//
// Units & coordinate conventions
//   Integer nm, board frame (origin lower-left, y up), as BoardBridge.
//
// Complexity
//   Two routing runs; the jumper run has 3 layers on a 0.127 mm grid, i.e.
//   ~1.9× the nodes per layer of the 0.1 mm grid: roughly 5–6× the cost of
//   the 1-layer pass.
//
// Callers / dependencies
//   tests/wire_jumper_test, future Phase 4B.2 (jumper export) and the GUI.
//   Depends on router/board_bridge, placer/placer_types, footprint/design_rules.
#pragma once

#include "footprint/design_rules.hpp"
#include "model/types.hpp"
#include "placer/placer_types.hpp"
#include "router/board_bridge.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace pcb::router {

/// Layer indices of the virtual jumper board.
inline constexpr std::uint8_t kJumperPlaneH = 0;  ///< "JMP.H"
inline constexpr std::uint8_t kJumperCopper = 1;  ///< "B.Cu"
inline constexpr std::uint8_t kJumperPlaneV = 2;  ///< "JMP.V"

/// @brief One straight wire link on the component side.
struct WireJumper {
    std::string           ref;                          ///< "JMP1", "JMP2", ...
    std::string           net_name;
    std::int64_t          net_id = -1;                  ///< board-level net index
    Point2D<std::int64_t> pad1{};                       ///< first hole centre (nm)
    Point2D<std::int64_t> pad2{};                       ///< second hole centre (nm)
    std::int64_t          length_nm = 0;                ///< |pad2 − pad1| (axis-aligned)
    bool                  is_horizontal = false;        ///< true: dy == 0; false: dx == 0
    std::int64_t          drill_diameter_nm = 800'000;  ///< 0.8 mm: fits a 0.6 mm wire
    std::int64_t          pad_diameter_nm = 0;          ///< = DesignRules::min_pad_diameter
};

/// @brief Jumper constraints and routing knobs.
struct JumperConfig {
    std::int64_t min_span_nm = 5'080'000;   ///< 5.08 mm: shortest wire bendable by hand
    std::int64_t max_span_nm = 30'480'000;  ///< 30.48 mm: longest unsupported bare wire
    bool         snap_to_grid = true;       ///< jumper holes on the 2.54 mm grid

    std::int64_t drill_diameter_nm = 800'000;  ///< jumper hole drill
    float        jumper_cost = 200.0f;         ///< cost per jumper hole, in grid steps (≈ 25 mm of track)
    bool         block_component_bodies = false;  ///< true: no jumper wire under a part's body
    int          planar_max_iterations = 10;   ///< cap of the 1-layer attempt (deadlock detection)
    int          max_iterations = 50;          ///< PathFinder cap of the jumper pass
};

/// @brief Outcome of jumper planning.
struct JumperRoutingResult {
    bool                     success = false;  ///< complete, 0 conflicts, all jumpers valid
    int                      unrouted_net_count = 0;
    std::vector<std::string> unrouted_net_names;  ///< sorted
    std::vector<WireJumper>  jumpers;             ///< validated jumpers (empty if planar)
    std::vector<RoutePath>   raw_paths;           ///< final routes (incl. jumper-plane spans)
    std::int64_t             total_wirelength_nm = 0;     ///< copper (B.Cu) only
    std::int64_t             total_jumper_length_nm = 0;  ///< sum of jumper spans

    bool                     planar_success = false;   ///< step 1 alone was enough
    bool                     used_jumper_pass = false; ///< step 2 ran
    std::vector<WireJumper>  rejected_jumpers;         ///< candidates failing validation
    std::vector<std::string> rejection_reasons;        ///< parallel to rejected_jumpers
    RoutingResult            routing;                  ///< the final routing run (board, grid, routes)
};

/// @brief Plans wire jumpers for single-sided boards (see file header).
class WireJumperSynthesizer {
public:
    /// @brief Routes `placed` on one layer, adding straight jumpers if needed.
    /// @param placed Legal placement (e.g. from AutoPlacer).
    /// @param rules  Manufacturing rules; jumper pads use min_pad_diameter.
    /// @param config Span limits, grid snapping and routing knobs.
    /// @return Routes, validated jumpers and diagnostics. Deterministic.
    /// @throws std::invalid_argument for inconsistent spans / drill;
    ///         as BoardBridge::route() otherwise.
    [[nodiscard]] static JumperRoutingResult plan_jumpers(const placer::PlacedBoard& placed,
                                                          const footprint::DesignRules& rules,
                                                          const JumperConfig& config = JumperConfig{});

    /// @brief The 3-layer virtual board of step 2 (exposed for tests and
    ///        debugging). O(pads + components).
    [[nodiscard]] static Board make_jumper_board(const placer::PlacedBoard& placed,
                                                 const footprint::DesignRules& rules,
                                                 const JumperConfig& config, std::int64_t grid_step_nm);
};

}  // namespace pcb::router
