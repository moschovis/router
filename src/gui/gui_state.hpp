// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file gui_state.hpp
// @brief Headless state model and controller of the desktop GUI (Phase 5B):
//        schematic loading, board settings, the component review lock, and
//        the full LTspice → placed → routed → poured → exported pipeline.
//
// Why a separate, UI-free layer
//   Every decision the GUI makes (what the review table shows, when the
//   pipeline button is enabled, what the pipeline does) lives here, in plain
//   C++ with no Dear ImGui / OpenGL dependency. The window (app_window.*)
//   only renders this state and forwards user actions to these functions.
//   That keeps the logic testable in CTest without a display
//   (tests/gui_logic_test) and lets the library `gui_core` build on headless
//   CI runners.
//
// State machine
//
//     ┌──────────┐ load_schematic() ok  ┌──────────────┐ assign / confirm  ┌──────────┐
//     │  Empty   │ ───────────────────▶ │  Reviewing   │ ────────────────▶ │  Ready   │
//     │ (no .asc)│ ◀─── load fails ──── │ (≥1 part     │  (last unconfirmed│ (gate    │
//     └──────────┘                      │  NeedsReview)│   part resolved)  │  open)   │
//                                       └──────────────┘                   └────┬─────┘
//                                              ▲   reload / new override        │ run_pipeline()
//                                              └────────────────────────────────┤
//                                                                               ▼
//                                                              ┌────────────────────────────┐
//                                                              │ Executed (results + files) │
//                                                              └────────────────────────────┘
//   * The review lock: MappedDesign::has_unconfirmed_components() is true
//     while any part is NeedsReview (transistors, ICs, unknown symbols).
//     pipeline_gate() refuses to run until the user has assigned or
//     confirmed a footprint for every such part — an unreviewed TO-92 pinout
//     would otherwise be soldered in backwards.
//   * Every override change re-runs ComponentMapper::map() immediately
//     (remap()): the mapper is a pure function of (circuit, overrides), so
//     the table always shows exactly what the pipeline will build.
//   * Results of an earlier run stay visible until the next run replaces
//     them; any change of input invalidates `pipeline_executed`.
//
// 1-layer deadlock (Phase 5C)
//   A single copper layer is planar: two nets whose pins interleave cannot
//   both be routed without crossing. A 1-layer run therefore first routes
//   B.Cu alone (OneLayerStrategy::DetectDeadlock). If nets remain, the run
//   stops BEFORE exporting, with PipelineRun::deadlock set; apply() raises
//   deadlock_pending and the window opens the modal dialog. Each of its
//   three answers is a new run with an explicit strategy
//   (resolution_inputs()):
//     AddWireJumpers     → OneLayerStrategy::WireJumpers (top-side links);
//     ConvertToTwoLayers → layer_count = 2, normal 2-layer run;
//     ExportIncomplete   → OneLayerStrategy::ExportIncomplete: the clean
//                          nets are kept, the rest stay airwires in the
//                          .kicad_pcb; no Gerbers (they would be unusable).
//   Placement is deterministic (seeded annealer), so the re-run places the
//   board exactly as the deadlocked attempt did.
//
//       Ready ──run (1 layer)──▶ Deadlock ──resolve(choice)──▶ Executed
//                                   │ dismiss_deadlock()
//                                   ▼
//                                 Ready (nothing exported)
//
// Post-route DRC (Phase 6A)
//   After routing (and before the pour and the export), execute_pipeline()
//   runs router::DrcChecker::verify() on exactly the copper it is about to
//   export: polylines, vias, jumper pads, pads, keepouts and the outline,
//   independently of the router's grid. The verdict is logged — one
//   "DRC passed: ..." line, or a "WARNING: DRC FAILED ..." line followed by
//   one line per unconnected pin / violation — and kept in PipelineRun /
//   GuiState::drc_report, whose violation locations the board view marks.
//   A deadlocked 1-layer attempt stops before the DRC (nothing is exported).
//
// Threading rules
//   GuiState is owned by the UI thread and is never shared. The pipeline is
//   split into snapshot() (UI thread: copies the inputs), execute_pipeline()
//   (pure function of the snapshot, safe on a worker thread, touches no
//   GuiState) and apply() (UI thread: moves the results in). The window runs
//   execute_pipeline() through std::async and polls the future once per
//   frame, so the UI keeps drawing during the multi-second routing run;
//   run_pipeline() is the synchronous composition used by tests.
//
// Units & coordinate conventions
//   Settings are in mm (float, as edited in the UI); everything handed to
//   the engine is integer nm (pcb::Coord). mm → nm rounds to the nearest nm,
//   then custom board sizes are snapped UP to the 2.54 mm placement pitch
//   and clamped to ≥ 30.48 mm (BoardSizer::clamp_and_snap), so the value
//   shown after editing is the value the placer uses.
//
// Callers / dependencies
//   gui/app_window (rendering), tests/gui_logic_test. Depends on
//   spice/asc_parser, footprint/component_mapper, placer/auto_placer,
//   placer/board_sizer, router/board_bridge, router/wire_jumper,
//   plane/ground_pour, export/kicad_pcb_writer, export/fabrication_exporter.
#pragma once

#include "footprint/component_mapper.hpp"
#include "footprint/design_rules.hpp"
#include "placer/placer_types.hpp"
#include "plane/ground_pour.hpp"
#include "router/board_bridge.hpp"
#include "router/drc_checker.hpp"
#include "router/wire_jumper.hpp"
#include "spice/circuit_graph.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace pcb::gui {

/// Oldest log lines are dropped beyond this (bounded memory in long sessions).
inline constexpr std::size_t kMaxLogLines = 2000;

/// Parser / mapper warnings listed per load; the rest is summarised in one line.
inline constexpr std::size_t kMaxLoggedWarnings = 40;

/// @brief Why the pipeline may not run (PipelineGate::reason).
enum class PipelineBlock : std::uint8_t {
    None,                   ///< allowed
    NoSchematic,            ///< nothing loaded
    UnconfirmedComponents,  ///< review lock: NeedsReview parts remain
    UnresolvedFootprints,   ///< a part has no footprint at all
    InvalidSettings,        ///< layer count not 1 or 2, non-positive custom size
};

/// @brief Verdict of GuiState::pipeline_gate().
struct PipelineGate {
    bool          allowed = false;
    PipelineBlock reason = PipelineBlock::NoSchematic;
    std::string   message;  ///< human-readable explanation, empty if allowed
};

/// @brief How a 1-layer run handles nets B.Cu alone cannot route.
enum class OneLayerStrategy : std::uint8_t {
    DetectDeadlock,    ///< planar route; stop and report a deadlock (GUI default)
    WireJumpers,       ///< WireJumperSynthesizer::route_with_jumpers()
    ExportIncomplete,  ///< planar route; export clean nets, leave airwires
};

/// @brief The three answers of the deadlock dialog.
enum class DeadlockResolution : std::uint8_t { AddWireJumpers, ConvertToTwoLayers, ExportIncomplete };

/// @brief Board / process settings as edited in the UI.
struct PipelineSettings {
    int                   layer_count = 2;  ///< 1 (B.Cu + wire jumpers) or 2 (F.Cu + B.Cu + vias)
    footprint::RulePreset rule_preset = footprint::RulePreset::LabDIY;
    bool                  enable_mounting_holes = true;
    bool                  auto_board_size = true;
    float                 custom_width_mm = 40.64f;   ///< used when !auto_board_size
    float                 custom_height_mm = 40.64f;  ///< used when !auto_board_size
};

/// @brief Where a run wrote its files.
struct PipelineOutputs {
    std::filesystem::path output_dir;       ///< "<schematic dir>/output"
    std::filesystem::path kicad_pcb;        ///< "<output>/<stem>.kicad_pcb"
    std::filesystem::path fabrication_dir;  ///< "<output>/fabrication" (Gerber + drill)
    bool                  kicad_written = false;
    bool                  fabrication_written = false;
};

/// @brief Everything execute_pipeline() needs: a copy, so a worker thread
///        never reads GuiState.
struct PipelineInputs {
    std::string                asc_path;
    spice::CircuitGraph        circuit;
    footprint::OverrideMap     overrides;
    PipelineSettings           settings;
    OneLayerStrategy           one_layer_strategy = OneLayerStrategy::DetectDeadlock;
};

/// @brief Everything one pipeline run produced.
struct PipelineRun {
    bool                             success = false;  ///< all stages ran and every file was written
    bool                             routing_complete = false;  ///< all nets routed, 0 conflicts
    std::string                      error;            ///< first fatal error, empty on success
    std::vector<std::string>         log;              ///< timestamped lines, in order
    footprint::MappedDesign          mapped_design;
    placer::PlacedBoard              placed_board;
    router::RoutingResult            routing_result;   ///< 2-layer run (empty for 1 layer)
    router::JumperRoutingResult      jumper_result;    ///< 1-layer run (empty for 2 layers)
    plane::GroundPourResult          pour_result;
    PipelineOutputs                  outputs;

    // The board as exported / drawn (independent of which router produced it).
    std::vector<router::RoutePath>   board_paths;      ///< copper; LayerId per board_layer_count (see FabricationExporter)
    std::vector<router::WireJumper>  board_jumpers;    ///< top-side wire links (1 layer)
    int                              board_layer_count = 0;  ///< 1 or 2; 0 before routing
    footprint::DesignRules           board_rules{};    ///< rules the board was built with (pad sizes for drawing)
    std::vector<std::string>         unrouted_nets;    ///< sorted; drawn as airwires
    bool                             deadlock = false;  ///< 1-layer deadlock: stopped before export
    bool                             incomplete_export = false;  ///< exported with airwires, no Gerbers
    router::DrcReport                drc_report;       ///< independent post-route DRC (Phase 6A)
    bool                             drc_ran = false;  ///< false: stopped before the DRC (deadlock, error)
};

/// @brief The complete GUI state (see file header for the state machine).
struct GuiState {
    // -- Schematic -------------------------------------------------------------
    std::string         asc_path;
    spice::CircuitGraph circuit;
    bool                schematic_loaded = false;

    // -- Settings ----------------------------------------------------------------
    int                   layer_count = 2;
    footprint::RulePreset rule_preset = footprint::RulePreset::LabDIY;
    bool                  enable_mounting_holes = true;
    bool                  auto_board_size = true;
    float                 custom_width_mm = 40.64f;
    float                 custom_height_mm = 40.64f;
    float                 suggested_width_mm = 0.0f;   ///< BoardSizer::suggest(), 0 if unknown
    float                 suggested_height_mm = 0.0f;

    // -- Component review ------------------------------------------------------------
    footprint::OverrideMap   overrides;
    footprint::MappedDesign  mapped_design;
    std::vector<std::string> available_footprints;  ///< selectable built-in ids (no keepout-only parts)

    // -- Results ---------------------------------------------------------------------
    placer::PlacedBoard         placed_board;
    router::RoutingResult       routing_result;
    router::JumperRoutingResult jumper_result;
    plane::GroundPourResult     pour_result;
    PipelineOutputs             outputs;
    std::vector<std::string>    log_messages;
    bool                        pipeline_executed = false;
    bool                        routing_complete = false;
    std::string                 last_error_message;

    // -- Board view and deadlock (Phase 5C) ------------------------------------------
    std::vector<router::RoutePath>  board_paths;        ///< copper of the last run (see PipelineRun)
    std::vector<router::WireJumper> board_jumpers;
    int                             board_layer_count = 0;
    footprint::DesignRules          board_rules{};
    std::vector<std::string>        unrouted_nets;      ///< airwires of the last run
    bool                            deadlock_pending = false;   ///< the dialog must be shown
    bool                            incomplete_export = false;
    std::uint64_t                   result_generation = 0;  ///< +1 per apply(): canvas cache key

    // -- Post-route DRC (Phase 6A) ----------------------------------------------------
    router::DrcReport               drc_report;         ///< of the last run (see PipelineRun)
    bool                            drc_ran = false;

    /// @brief Fills available_footprints. O(library size).
    GuiState();

    // -- Actions (UI thread) -----------------------------------------------------------

    /// @brief Parses `path` (spice::parse_asc_file) and maps it. Loading a
    ///        DIFFERENT file clears the overrides; reloading the same path
    ///        keeps them (the user edited the schematic, not the review).
    /// @return true on success. On failure the previous schematic is
    ///         unloaded together with its board, last_error_message is set,
    ///         one "ERROR: Cannot load ..." line is logged, and false is
    ///         returned. A folder, a missing file and a file without any
    ///         component (empty, blank sheet, other format) are failures.
    ///         Surrounding blanks and double quotes of `path` are ignored.
    ///         Never throws. O(file size + components · pins).
    bool load_schematic(const std::string& path);

    /// @brief Forgets the last run (board, copper, DRC, deadlock, outputs) and
    ///        bumps result_generation. The schematic and the review are kept.
    void reset_results();

    /// @brief Assigns footprint `footprint_id` to part `ref`: sets
    ///        overrides[ref].footprint_id (which also confirms the part) and
    ///        re-maps. Pin mapping overrides already present are kept.
    /// @return false if no schematic is loaded, `ref` is not a schematic part
    ///         (e.g. a synthesized I/O header) or the id is not a built-in.
    bool assign_footprint(std::string_view ref, std::string_view footprint_id);

    /// @brief Confirms the mapper's suggestion for `ref` (an empty override).
    ///        `ref` may view into mapped_design (which this call replaces).
    /// @return false as assign_footprint(), or if the part has no suggestion
    ///         (logged: a footprint must be chosen from the list first).
    bool confirm_component(std::string_view ref);

    /// @brief Confirms every part can_confirm() accepts, with a single re-map.
    ///        Parts without a suggestion stay NeedsReview.
    /// @return Number of parts that left the NeedsReview state.
    ///         O(components · pins).
    std::size_t confirm_all_suggested();

    /// @return true if the part carries a footprint that exists in the
    ///         library, i.e. there is something to confirm. O(1).
    [[nodiscard]] static bool has_valid_suggestion(const footprint::MappedComponent& m) noexcept;

    /// @return true if "Confirm" would do something for this part: it needs
    ///         review, has a valid suggestion, and is not already overridden
    ///         (an overridden part that still needs review has a pin problem,
    ///         which confirming again cannot solve). O(log overrides).
    [[nodiscard]] bool can_confirm(const footprint::MappedComponent& m) const;

    /// @return Number of parts confirm_all_suggested() would act on. O(n).
    [[nodiscard]] std::size_t confirmable_count() const;

    /// @brief Drops the override of `ref` (the part may become NeedsReview again).
    /// @return true if an override was removed.
    bool clear_override(std::string_view ref);

    /// @brief Re-runs ComponentMapper::map(circuit, overrides), refreshes the
    ///        suggested board size and invalidates earlier results.
    ///        O(components · pins).
    void remap();

    /// @brief Recomputes suggested_width/height_mm from the current mapping
    ///        and settings (call after a settings change). Never throws.
    void refresh_suggested_size();

    /// @brief Snaps custom_width/height_mm to what the placer will use
    ///        (≥ 30.48 mm, multiple of 2.54 mm, rounded up). O(1).
    void snap_custom_size();

    /// @return Number of parts still NeedsReview. O(n).
    [[nodiscard]] std::size_t unconfirmed_count() const;

    /// @brief The pipeline-legality check behind the RUN button. O(n).
    [[nodiscard]] PipelineGate pipeline_gate() const;

    /// @return The settings block. O(1).
    [[nodiscard]] PipelineSettings settings() const;

    /// @brief Copies the inputs for execute_pipeline(). O(circuit size).
    [[nodiscard]] PipelineInputs snapshot(OneLayerStrategy strategy = OneLayerStrategy::DetectDeadlock) const;

    /// @brief Inputs of the re-run answering the deadlock dialog: clears
    ///        deadlock_pending, logs the choice and, for ConvertToTwoLayers,
    ///        sets layer_count = 2 (see file header). O(circuit size).
    [[nodiscard]] PipelineInputs resolution_inputs(DeadlockResolution choice);

    /// @brief resolution_inputs() → execute_pipeline() → apply(), synchronously.
    /// @return true if the re-run exported; false if no deadlock is pending,
    ///         the gate is closed, or the run failed.
    bool resolve_deadlock(DeadlockResolution choice);

    /// @brief Closes the dialog without a re-run (nothing is exported).
    void dismiss_deadlock();

    /// @brief Moves a finished run's results in and appends its log.
    void apply(PipelineRun run);

    /// @brief snapshot() → execute_pipeline() → apply(), synchronously.
    /// @return run.success, or false (with last_error_message) if the gate
    ///         is closed. Never throws.
    bool run_pipeline();

    /// @brief Logs the mapper's warnings for one part (empty `ref`: for all),
    ///        at most kMaxLoggedWarnings lines. O(warnings).
    void log_map_warnings(std::string_view ref);

    /// @brief Logs why `ref` is still NeedsReview after an action on it, e.g.
    ///        a pin without a pad. Nothing if the part is confirmed. O(n).
    void log_if_still_locked(std::string_view ref);

    /// @brief Appends "[HH:MM:SS] message" to log_messages (bounded by
    ///        kMaxLogLines). O(1) amortised.
    void log(std::string_view message);
};

// -- Pure functions (any thread) ----------------------------------------------------------

/// @brief Where an unconverged route still overlaps (Phase 6A board-view
///        markers): the routing-grid nodes claimed by the routes of two or
///        more nets, converted to the board frame (GridTransform::to_nm) and
///        thinned to one point per `bucket_nm` square, so an overlap running
///        along a track gives a row of markers rather than one per 0.1 mm node.
/// @return Board-frame points (nm, y up); empty when rr.conflict_cells == 0.
///         Clearance-halo conflicts without a shared node are not included:
///         the DRC's Clearance findings mark those. O(Σ route cells).
[[nodiscard]] std::vector<Point> router_conflict_points(const router::RoutingResult& rr,
                                                        Coord bucket_nm = 1'000'000);

/// @brief Picks the schematic out of a drag-and-drop payload (GLFW drop
///        callback, UTF-8 paths): the first path whose extension is ".asc"
///        (case-insensitive).
/// @return The path, or nullopt if none of the dropped files is an .asc.
///         O(total path length).
[[nodiscard]] std::optional<std::string> first_schematic_path(std::span<const std::string> paths);

/// @brief Runs the full pipeline on a snapshot: map → place → route (2-layer
///        BoardBridge, or 1 layer per in.one_layer_strategy) → B.Cu ground
///        pour → export (.kicad_pcb, plus the 1- or 2-layer Gerber + drill
///        package unless the board is an incomplete export). A 1-layer
///        DetectDeadlock run with unrouted nets stops before the pour and
///        export with PipelineRun::deadlock set. 2-layer boards: the pour is
///        computed on B.Cu with the vias as pads (cutouts / thermal reliefs).
/// @return The results; never throws (failures go to PipelineRun::error).
///         Complexity: dominated by routing (see BoardBridge / PathFinder).
[[nodiscard]] PipelineRun execute_pipeline(const PipelineInputs& in);

/// @brief Airwires of the unrouted nets: per net, the Euclidean minimum
///        spanning tree (Prim) of its absolute pad centres.
/// @return Segments (board frame, nm). O(Σ k²) for k pads per listed net.
[[nodiscard]] std::vector<std::array<Point, 2>> ratsnest(const placer::PlacedBoard& placed,
                                                         const std::vector<std::string>& unrouted_nets);

/// @return The manufacturing rules of a preset. O(1).
[[nodiscard]] footprint::DesignRules rules_for(const PipelineSettings& s) noexcept;

/// @return The placer configuration for these settings (edge clearance from
///         the preset, mounting holes, custom size in nm or automatic). O(1).
[[nodiscard]] placer::PlacerConfig placer_config_for(const PipelineSettings& s);

/// @return mm → nm, rounded to the nearest nm (negative / NaN give 0). O(1).
[[nodiscard]] std::int64_t mm_to_nm(double mm) noexcept;

/// @return "[HH:MM:SS] " for the current local time. O(1).
[[nodiscard]] std::string timestamp();

/// @brief The board used for a 2-layer B.Cu ground pour: the B.Cu side of
///        the physical board (THT pads, keepouts — NOT the F.Cu-only SMD
///        lands, which have no copper on B.Cu) plus one netted round pad per via
///        (diameter rules.via_diameter, drill rules.via_drill), so foreign
///        vias become pour cutouts and GND vias get thermal reliefs.
/// @param paths 2-layer routes (LayerId 1 = B.Cu).
/// @param[out] bottom_tracks B.Cu tracks relabelled to LayerId 0 of the
///        returned board. O(pads + vias + track points).
[[nodiscard]] Board two_layer_pour_board(const placer::PlacedBoard& placed, const footprint::DesignRules& rules,
                                         const std::vector<router::RoutePath>& paths,
                                         std::vector<router::RoutePath>& bottom_tracks);

}  // namespace pcb::gui
