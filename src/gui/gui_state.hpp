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
#include "router/wire_jumper.hpp"
#include "spice/circuit_graph.hpp"

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

namespace pcb::gui {

/// Oldest log lines are dropped beyond this (bounded memory in long sessions).
inline constexpr std::size_t kMaxLogLines = 2000;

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

    /// @brief Fills available_footprints. O(library size).
    GuiState();

    // -- Actions (UI thread) -----------------------------------------------------------

    /// @brief Parses `path` (spice::parse_asc_file) and maps it. Loading a
    ///        DIFFERENT file clears the overrides; reloading the same path
    ///        keeps them (the user edited the schematic, not the review).
    /// @return true on success. On failure the previous schematic is
    ///         unloaded, last_error_message is set, and false is returned.
    ///         Never throws. O(file size + components · pins).
    bool load_schematic(const std::string& path);

    /// @brief Assigns footprint `footprint_id` to part `ref`: sets
    ///        overrides[ref].footprint_id (which also confirms the part) and
    ///        re-maps. Pin mapping overrides already present are kept.
    /// @return false if no schematic is loaded, `ref` is not a schematic part
    ///         (e.g. a synthesized I/O header) or the id is not a built-in.
    bool assign_footprint(std::string_view ref, std::string_view footprint_id);

    /// @brief Confirms the mapper's suggestion for `ref` (an empty override).
    /// @return false as assign_footprint(), or if the part has no suggestion.
    bool confirm_component(std::string_view ref);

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
    [[nodiscard]] PipelineInputs snapshot() const;

    /// @brief Moves a finished run's results in and appends its log.
    void apply(PipelineRun run);

    /// @brief snapshot() → execute_pipeline() → apply(), synchronously.
    /// @return run.success, or false (with last_error_message) if the gate
    ///         is closed. Never throws.
    bool run_pipeline();

    /// @brief Appends "[HH:MM:SS] message" to log_messages (bounded by
    ///        kMaxLogLines). O(1) amortised.
    void log(std::string_view message);
};

// -- Pure functions (any thread) ----------------------------------------------------------

/// @brief Runs the full pipeline on a snapshot: map → place → route (2-layer
///        BoardBridge or 1-layer wire jumpers) → ground pour → export
///        (.kicad_pcb always; Gerber + drill package for 1-layer boards).
///        2-layer boards: the pour is computed on B.Cu with the vias as
///        cutouts; the Gerber package is skipped (and logged) because
///        FabricationExporter plots a single copper layer — the .kicad_pcb
///        holds both layers and the vias, and KiCad can plot it.
/// @return The results; never throws (failures go to PipelineRun::error).
///         Complexity: dominated by routing (see BoardBridge / PathFinder).
[[nodiscard]] PipelineRun execute_pipeline(const PipelineInputs& in);

/// @return The manufacturing rules of a preset. O(1).
[[nodiscard]] footprint::DesignRules rules_for(const PipelineSettings& s) noexcept;

/// @return The placer configuration for these settings (edge clearance from
///         the preset, mounting holes, custom size in nm or automatic). O(1).
[[nodiscard]] placer::PlacerConfig placer_config_for(const PipelineSettings& s);

/// @return mm → nm, rounded to the nearest nm (negative / NaN give 0). O(1).
[[nodiscard]] std::int64_t mm_to_nm(double mm) noexcept;

/// @return "[HH:MM:SS] " for the current local time. O(1).
[[nodiscard]] std::string timestamp();

/// @brief The board used for a 2-layer B.Cu ground pour: the 1-layer
///        physical board (pads, keepouts) plus one netted round pad per via
///        (diameter rules.via_diameter, drill rules.via_drill), so foreign
///        vias become pour cutouts and GND vias get thermal reliefs.
/// @param paths 2-layer routes (LayerId 1 = B.Cu).
/// @param[out] bottom_tracks B.Cu tracks relabelled to LayerId 0 of the
///        returned board. O(pads + vias + track points).
[[nodiscard]] Board two_layer_pour_board(const placer::PlacedBoard& placed, const footprint::DesignRules& rules,
                                         const std::vector<router::RoutePath>& paths,
                                         std::vector<router::RoutePath>& bottom_tracks);

}  // namespace pcb::gui
