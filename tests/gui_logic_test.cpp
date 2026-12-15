// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file gui_logic_test.cpp
// @brief Phase 5B tests of the GUI logic without a window: review-table
//        overrides, the review lock gating the pipeline, settings snapping,
//        and the full pipeline run from a raw GuiState on the benchmark
//        amplifier, checking the files it writes; Phase 5C: 2-layer Gerber
//        packages, the 1-layer deadlock and its three resolutions, the
//        canvas projection (pan / zoom / fit) and the ratsnest airwires;
//        Phase 6C: confirming and resetting parts in every order, parts
//        without a suggestion, "Confirm All Suggested", and unloadable paths.
//
// Links gui_core only (no ImGui / OpenGL), so it runs on headless CI. The
// schematic is written to a temporary directory; outputs land in its
// "output/" subfolder, exactly as in the GUI. Units: mm in settings, nm in results.
#include "asc_builder.hpp"
#include "gui/canvas_view.hpp"
#include "gui/gui_state.hpp"
#include "placer/auto_placer.hpp"
#include "sexpr.hpp"

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <map>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

using pcb::gui::GuiState;
using pcb::gui::PipelineBlock;
namespace fs = std::filesystem;

static int failures = 0;
#define CHECK(cond)                                                                                \
    do {                                                                                           \
        if (!(cond)) { std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); ++failures; }   \
    } while (0)

namespace {

// The benchmark amplifier (same schematic as fabrication_export_test).
constexpr std::string_view kAmp = R"(Version 4
SHEET 1 1600 600
WIRE 768 48 768 -16
WIRE 768 -16 832 -16
WIRE 832 -16 832 64
FLAG -400 16 VCC
IOPIN -400 16 BiDir
FLAG -400 96 0
FLAG -300 16 0
FLAG -300 96 VEE
FLAG 368 80 IN
IOPIN 368 80 In
FLAG 368 48 FB
FLAG 400 32 VCC
FLAG 400 96 VEE
FLAG 432 64 MID
FLAG 516 16 MID
FLAG 516 96 FB
FLAG 616 16 FB
FLAG 616 96 0
FLAG 768 80 MID
FLAG 800 32 VCC
FLAG 800 96 VEE
FLAG 832 64 BUF
FLAG 916 16 BUF
FLAG 916 96 BASE
FLAG 1064 0 VCC
FLAG 1000 48 BASE
FLAG 1064 96 OUT
FLAG 1116 16 OUT
IOPIN 1116 16 Out
FLAG 1116 96 0
FLAG 1216 0 0
FLAG 1216 64 OUT
FLAG 1316 0 VCC
FLAG 1316 64 0
FLAG 216 0 IN
FLAG 216 64 0
SYMBOL voltage -400 0 R0
SYMATTR InstName V1
SYMATTR Value 12
SYMBOL voltage -300 0 R0
SYMATTR InstName V2
SYMATTR Value 12
SYMBOL Opamps\opamp2 400 0 R0
SYMATTR InstName U1A
SYMATTR Value TL072
SYMBOL res 500 0 R0
SYMATTR InstName R1
SYMATTR Value 10k
SYMBOL res 600 0 R0
SYMATTR InstName R2
SYMATTR Value 1k
SYMBOL Opamps\opamp2 800 0 R0
SYMATTR InstName U1B
SYMATTR Value TL072
SYMBOL res 900 0 R0
SYMATTR InstName R3
SYMATTR Value 470
SYMBOL npn 1000 0 R0
SYMATTR InstName Q1
SYMATTR Value 2N3904
SYMBOL res 1100 0 R0
SYMATTR InstName R4
SYMATTR Value 1k
SYMBOL diode 1200 0 R0
SYMATTR InstName D1
SYMATTR Value 1N4148
SYMBOL polcap 1300 0 R0
SYMATTR InstName C2
SYMATTR Value 100µ
SYMBOL cap 200 0 R0
SYMATTR InstName C1
SYMATTR Value 100n
TEXT 0 300 Left 2 !.tran 10m
)";

/// Fresh temporary directory holding amp.asc.
fs::path make_workdir() {
    const fs::path dir = fs::temp_directory_path() / "junior_gui_logic_test";
    fs::remove_all(dir);
    fs::create_directories(dir);
    std::ofstream(dir / "amp.asc", std::ios::binary) << kAmp;
    return dir;
}

std::string slurp(const fs::path& p) {
    std::ifstream f(p, std::ios::binary);
    std::ostringstream ss;
    ss << f.rdbuf();
    return ss.str();
}

bool log_contains(const GuiState& s, std::string_view needle) {
    for (const std::string& l : s.log_messages)
        if (l.find(needle) != std::string::npos) return true;
    return false;
}

/// Confirms every NeedsReview part with its suggested footprint.
void confirm_all(GuiState& s) {
    for (const std::string& ref : s.mapped_design.unconfirmed_refs()) CHECK(s.confirm_component(ref));
}

// ---------------------------------------------------------------------------
// 1. Review table → OverrideMap
// ---------------------------------------------------------------------------
void test_overrides(const fs::path& dir) {
    GuiState s;
    CHECK(!s.available_footprints.empty());
    for (const std::string& id : s.available_footprints) CHECK(id != "MountingHole_M3");  // keepout-only hidden

    const std::string asc = (dir / "amp.asc").string();
    CHECK(s.load_schematic(asc));
    CHECK(s.schematic_loaded && s.last_error_message.empty());
    CHECK(s.circuit.components.size() == 11);  // U1A + U1B merged into U1
    CHECK(!s.circuit.external_ports.empty());
    CHECK(s.suggested_width_mm == 0.0f || s.suggested_width_mm >= 30.48f);

    const auto before = s.mapped_design.unconfirmed_refs();
    CHECK(before.size() >= 2);  // the op-amp and the transistor
    CHECK(s.overrides.empty());

    // Assign a package to an unconfirmed part: written into the map and
    // reflected by the re-mapped design immediately.
    const pcb::footprint::MappedComponent* q = s.mapped_design.find("Q1");
    CHECK(q != nullptr && q->confidence == pcb::spice::FootprintConfidence::NeedsReview);
    const std::string q_fp = q ? q->footprint_id : std::string{};
    CHECK(!q_fp.empty());
    CHECK(s.assign_footprint("q1", q_fp));  // case-insensitive ref, stored under the schematic's spelling
    CHECK(s.overrides.size() == 1 && s.overrides.contains("Q1"));
    CHECK(s.overrides.at("Q1").footprint_id == q_fp);
    q = s.mapped_design.find("Q1");
    CHECK(q && q->is_confirmed_by_override && q->confidence == pcb::spice::FootprintConfidence::AutoMatched);
    CHECK(s.unconfirmed_count() == before.size() - 1);

    // Rejected assignments leave the map untouched.
    CHECK(!s.assign_footprint("Q1", "NoSuchFootprint"));
    CHECK(!s.assign_footprint("Q1", "MountingHole_M3"));
    CHECK(!s.assign_footprint("X99", q_fp));
    for (const auto& c : s.mapped_design.components)
        if (c.is_generated_io_header) CHECK(!s.assign_footprint(c.ref, "PinHeader_1x02_P2.54mm"));
    CHECK(s.overrides.size() == 1 && s.overrides.at("Q1").footprint_id == q_fp);

    // Reloading the same file keeps the review; clearing restores the lock.
    CHECK(s.load_schematic(asc));
    CHECK(s.overrides.contains("Q1") && s.unconfirmed_count() == before.size() - 1);
    CHECK(s.clear_override("Q1"));
    CHECK(s.overrides.empty() && s.unconfirmed_count() == before.size());
    CHECK(!s.clear_override("Q1"));

    // A different schematic starts a fresh review.
    CHECK(s.assign_footprint("Q1", q_fp));
    fs::copy_file(dir / "amp.asc", dir / "amp_copy.asc", fs::copy_options::overwrite_existing);
    CHECK(s.load_schematic((dir / "amp_copy.asc").string()));
    CHECK(s.overrides.empty());
    fs::remove(dir / "amp_copy.asc");

    // A missing file unloads cleanly with an error.
    CHECK(!s.load_schematic((dir / "missing.asc").string()));
    CHECK(!s.schematic_loaded && !s.last_error_message.empty() && s.mapped_design.components.empty());
    std::printf("  overrides: %zu parts needed review, Q1 -> %s recorded and confirmed\n", before.size(), q_fp.c_str());
}

// ---------------------------------------------------------------------------
// 1b. Review actions in every order (Phase 6C). Until then confirm_component()
//     read the footprint id through a pointer into the mapped design it had
//     just rebuilt: a use-after-free that crashed the GUI on "Confirm".
// ---------------------------------------------------------------------------
void test_review_actions(const fs::path& dir) {
    GuiState s;
    CHECK(!s.confirm_component("U1") && s.confirm_all_suggested() == 0 && !s.clear_override("U1"));  // nothing loaded

    // Three suggested parts and one unknown symbol without any suggestion.
    const fs::path file = dir / "review.asc";
    std::ofstream(file, std::ios::binary) << test_asc::AscBuilder{}
                                                 .part("npn", "Q1", "2N3904", {"A", "B", "0"})
                                                 .part("pnp", "Q2", "2N3906", {"A", "B", "0"})
                                                 .part("Opamps\\opamp2", "U1", "TL072", {"A", "B", "VCC", "0", "B"})
                                                 .line("SYMBOL MyMysteryPart 4000 2000 R0")
                                                 .line("SYMATTR InstName Y9")
                                                 .str();
    CHECK(s.load_schematic(file.string()));
    CHECK(s.unconfirmed_count() == 4 && s.confirmable_count() == 3);
    const auto* y9 = s.mapped_design.find("Y9");
    CHECK(y9 != nullptr && !GuiState::has_valid_suggestion(*y9) && !s.can_confirm(*y9));

    // Confirm and reset each part repeatedly, as fast clicking would: the
    // heap is reused between the calls, so stale references surface here.
    for (int round = 0; round < 20; ++round)
        for (const char* ref : {"Q1", "U1", "Q2"}) {
            const std::string suggested = s.mapped_design.find(ref)->footprint_id;
            CHECK(s.confirm_component(ref));
            CHECK(s.overrides.contains(ref));
            CHECK(s.mapped_design.find(ref)->footprint_id == suggested && s.confirmable_count() == 2);
            CHECK(s.clear_override(ref) && s.confirmable_count() == 3);
        }
    // The table passes a reference into the design it is showing.
    CHECK(s.confirm_component(s.mapped_design.components.front().ref));
    CHECK(s.confirm_component(std::string_view{s.mapped_design.find("U1")->ref}));
    CHECK(s.clear_override(std::string_view{s.mapped_design.find("U1")->ref}));

    // A part without a suggestion cannot be confirmed, only assigned.
    CHECK(!s.confirm_component("Y9") && !s.overrides.contains("Y9"));
    CHECK(log_contains(s, "Cannot confirm Y9"));
    CHECK(!s.confirm_component("NoSuchPart") && !s.assign_footprint("Y9", ""));

    // All remaining suggestions in one pass; Y9 stays, and locks the run.
    const std::size_t open = s.confirmable_count();
    CHECK(open >= 1 && s.confirm_all_suggested() == open);
    CHECK(s.confirmable_count() == 0 && s.confirm_all_suggested() == 0);
    CHECK(s.mapped_design.unconfirmed_refs() == std::vector<std::string>{"Y9"} && !s.pipeline_gate().allowed);
    CHECK(s.clear_override("Q1") && s.confirm_all_suggested() == 1);
    std::printf("  review: 60 confirm/reset pairs, confirm-all, Y9 kept locked\n");
}

// ---------------------------------------------------------------------------
// 1c. Paths that cannot be loaded, and switching files mid-session
// ---------------------------------------------------------------------------
void test_load_errors(const fs::path& dir) {
    const std::string asc = (dir / "amp.asc").string();
    std::ofstream(dir / "empty.asc", std::ios::binary) << "";
    std::ofstream(dir / "no_parts.asc", std::ios::binary) << "Version 4\nSHEET 1 880 680\n";
    std::ofstream(dir / "garbage.asc", std::ios::binary) << std::string("\x00\xFF\x13SYMBOL\nWIRE a b\nFLAG\n", 25);

    GuiState s;
    for (const std::string& bad :
         {dir.string(), dir.string() + "/", std::string{}, std::string{"   "}, (dir / "missing.asc").string(),
          (dir / "empty.asc").string(), (dir / "no_parts.asc").string(), (dir / "garbage.asc").string()}) {
        // Each failure comes after a successful load and must clear it.
        // (The review of amp.asc survives, as it does for "Reload".)
        CHECK(s.load_schematic(asc));
        (void)s.confirm_all_suggested();
        CHECK(s.pipeline_gate().allowed);
        const bool loaded = s.load_schematic(bad);
        if (loaded) std::printf("  unexpectedly loaded '%s'\n", bad.c_str());
        CHECK(!loaded && !s.schematic_loaded && !s.last_error_message.empty());
        CHECK(s.mapped_design.components.empty() && s.placed_board.components.empty());
        CHECK(!s.run_pipeline() && s.confirm_all_suggested() == 0 && !s.confirm_component("Q1"));
    }
    CHECK(s.load_schematic(dir.string()) == false && s.last_error_message.find("folder") != std::string::npos);

    // Explorer's "Copy as path" adds quotes.
    CHECK(s.load_schematic(" \"" + asc + "\" ") && s.schematic_loaded);

    // A different file drops the results of the previous board.
    (void)s.confirm_all_suggested();
    CHECK(s.run_pipeline() && !s.board_paths.empty());
    const std::uint64_t gen = s.result_generation;
    CHECK(s.load_schematic((dir / "review.asc").string()));
    CHECK(s.board_paths.empty() && s.placed_board.components.empty() && !s.pipeline_executed && !s.drc_ran);
    CHECK(s.result_generation > gen);  // the canvas redraws
    fs::remove_all(dir / "output");    // the gate test checks that nothing is written
    std::printf("  load errors: folder, missing, blank, empty and garbage files are reported\n");
}

// ---------------------------------------------------------------------------
// 2. Review lock gates the pipeline
// ---------------------------------------------------------------------------
void test_gate(const fs::path& dir) {
    GuiState s;
    CHECK(s.pipeline_gate().reason == PipelineBlock::NoSchematic && !s.pipeline_gate().allowed);
    CHECK(!s.run_pipeline() && !s.pipeline_executed && !s.last_error_message.empty());

    CHECK(s.load_schematic((dir / "amp.asc").string()));
    CHECK(s.mapped_design.has_unconfirmed_components());
    const auto g = s.pipeline_gate();
    CHECK(!g.allowed && g.reason == PipelineBlock::UnconfirmedComponents);
    CHECK(g.message.find(std::to_string(s.unconfirmed_count())) == 0);
    CHECK(!s.run_pipeline() && !s.pipeline_executed);
    CHECK(!fs::exists(dir / "output"));  // nothing was built or written
    CHECK(log_contains(s, "Pipeline blocked"));

    // Confirm all but one: still locked. Then the last one: open.
    auto refs = s.mapped_design.unconfirmed_refs();
    for (std::size_t i = 0; i + 1 < refs.size(); ++i) CHECK(s.confirm_component(refs[i]));
    CHECK(s.mapped_design.has_unconfirmed_components() && !s.pipeline_gate().allowed);
    CHECK(s.confirm_component(refs.back()));
    CHECK(!s.mapped_design.has_unconfirmed_components());
    CHECK(s.pipeline_gate().allowed && s.pipeline_gate().reason == PipelineBlock::None);
    CHECK(s.suggested_width_mm >= 30.48f && s.suggested_height_mm >= 30.48f);

    // Settings validity and custom-size snapping (2.54 mm grid, ≥ 30.48 mm).
    s.layer_count = 3;
    CHECK(s.pipeline_gate().reason == PipelineBlock::InvalidSettings);
    s.layer_count = 1;
    s.auto_board_size = false;
    s.custom_width_mm = 0.0f;
    CHECK(s.pipeline_gate().reason == PipelineBlock::InvalidSettings);
    s.custom_width_mm = 40.0f;
    s.custom_height_mm = 10.0f;
    s.snap_custom_size();
    CHECK(std::fabs(s.custom_width_mm - 40.64f) < 1e-4f && std::fabs(s.custom_height_mm - 30.48f) < 1e-4f);
    s.custom_width_mm = 40.64f;  // already on the grid: unchanged (no float creep)
    s.snap_custom_size();
    CHECK(std::fabs(s.custom_width_mm - 40.64f) < 1e-4f);
    const auto cfg = pcb::gui::placer_config_for(s.settings());
    CHECK(cfg.custom_width_nm == 40'640'000 && cfg.custom_height_nm == 30'480'000);
    s.auto_board_size = true;
    CHECK(pcb::gui::placer_config_for(s.settings()).custom_width_nm == 0);
    CHECK(s.pipeline_gate().allowed);

    // Un-confirming re-locks it.
    CHECK(s.clear_override(refs.back()));
    CHECK(!s.pipeline_gate().allowed);
    std::printf("  gate: locked with %zu unconfirmed, opens after confirming all\n", refs.size());
}

// ---------------------------------------------------------------------------
// 3. End-to-end from a raw GuiState
// ---------------------------------------------------------------------------
void check_kicad(const fs::path& file, std::size_t vias, bool zone) {
    CHECK(fs::exists(file) && fs::file_size(file) > 0);
    const std::string text = slurp(file);
    try {
        const test_sexpr::Node root = test_sexpr::parse(text);
        CHECK(root.head() == "kicad_pcb");
        CHECK(root.children("footprint").size() >= 12);
        CHECK(root.children("via").size() == vias);
        CHECK((root.child("zone") != nullptr) == zone);
    } catch (const std::exception& e) {
        std::printf("  parse error: %s\n", e.what());
        CHECK(false);
    }
}

/// The Gerber files of a package are complete RS-274X files; drill ends with M30.
void check_package(const fs::path& fab, bool top) {
    for (const char* f : {"B_Cu.gbr", "Edge_Cuts.gbr", "F_Silkscreen.gbr"}) {
        const std::string g = slurp(fab / f);
        CHECK(g.find("%FSLAX46Y46*%") != std::string::npos);
        CHECK(g.size() >= 5 && g.compare(g.size() - 5, 5, "M02*\n") == 0);
    }
    CHECK(fs::exists(fab / "F_Cu.gbr") == top);
    if (top) {
        const std::string g = slurp(fab / "F_Cu.gbr");
        CHECK(g.find("Copper,L1,Top") != std::string::npos && g.size() >= 5 && g.compare(g.size() - 5, 5, "M02*\n") == 0);
    }
    const std::string drl = slurp(fab / "drill.drl");
    CHECK(drl.size() >= 4 && drl.compare(drl.size() - 4, 4, "M30\n") == 0);
}

void test_end_to_end(const fs::path& dir) {
    GuiState s;  // defaults: 2 layers, LabDIY, M3 holes, automatic size
    CHECK(s.layer_count == 2 && s.rule_preset == pcb::footprint::RulePreset::LabDIY);
    CHECK(s.load_schematic((dir / "amp.asc").string()));
    confirm_all(s);
    CHECK(s.pipeline_gate().allowed);

    // 2-layer: route, B.Cu pour around vias, .kicad_pcb AND the full
    // 2-layer Gerber + drill package (Phase 5C).
    const std::uint64_t gen0 = s.result_generation;
    CHECK(s.run_pipeline());
    CHECK(s.result_generation == gen0 + 1);
    CHECK(s.pipeline_executed && s.last_error_message.empty() && !s.deadlock_pending);
    CHECK(s.placed_board.components.size() == s.mapped_design.components.size());
    CHECK(s.placed_board.mounting_hole_count == 4);
    CHECK(s.board_layer_count == 2 && !s.board_paths.empty() && s.board_jumpers.empty());
    CHECK(s.pour_result.has_ground_net && s.pour_result.total_pour_area_nm2 > 0);
    CHECK(s.outputs.kicad_pcb == dir / "output" / "amp.kicad_pcb" && s.outputs.kicad_written);
    CHECK(s.outputs.fabrication_written && s.outputs.fabrication_dir == dir / "output" / "fabrication");
    check_kicad(s.outputs.kicad_pcb, s.routing_result.via_count, true);
    check_package(s.outputs.fabrication_dir, true);
    CHECK(log_contains(s, "2-layer Gerber + drill package"));
    // Phase 6A: the independent DRC ran on the exported copper and passed.
    CHECK(s.drc_ran && s.drc_report.passed() && s.drc_report.net_count > 0);
    CHECK(log_contains(s, "DRC passed: 0 violations"));
    std::printf("  2-layer: %s + F_Cu/B_Cu Gerbers, %.1f mm wire, %zu vias, routing %s\n",
                s.outputs.kicad_pcb.filename().string().c_str(),
                static_cast<double>(s.routing_result.total_wirelength_nm) / 1e6, s.routing_result.via_count,
                s.routing_complete ? "complete" : "INCOMPLETE");

    // FabHouse 2-layer: vias (if any) reach the file and the drill.
    s.rule_preset = pcb::footprint::RulePreset::FabHouse;
    CHECK(s.run_pipeline());
    check_kicad(s.outputs.kicad_pcb, s.routing_result.via_count, true);
    check_package(s.outputs.fabrication_dir, true);
    s.rule_preset = pcb::footprint::RulePreset::LabDIY;

    // The 2-layer B.Cu pour board: one netted pad per via, B.Cu tracks only.
    std::vector<pcb::router::RoutePath> paths(1);
    paths[0].net_name = s.placed_board.net_names.at(0);
    paths[0].vias = {{5'080'000, 5'080'000}};
    paths[0].tracks.push_back({pcb::LayerId::from_index(0), {{0, 0}, {1, 0}}});  // F.Cu: dropped
    paths[0].tracks.push_back({pcb::LayerId::from_index(1), {{0, 0}, {0, 1}}});  // B.Cu: kept as layer 0
    std::vector<pcb::router::RoutePath> bottom;
    const auto rules = pcb::gui::rules_for(s.settings());
    const pcb::Board base = pcb::router::BoardBridge::to_board(s.placed_board, rules, 1);
    const pcb::Board pb = pcb::gui::two_layer_pour_board(s.placed_board, rules, paths, bottom);
    CHECK(pb.pads().size() == base.pads().size() + 1);
    CHECK(bottom.size() == 1 && bottom[0].tracks.size() == 1 && bottom[0].tracks[0].layer.index() == 0);
    CHECK(bottom[0].vias.empty());
}

// ---------------------------------------------------------------------------
// 4. 1-layer deadlock and its three resolutions
// ---------------------------------------------------------------------------
/// A LabDIY 1-layer state on the amplifier, run once: it deadlocks.
GuiState deadlocked(const fs::path& dir) {
    GuiState s;
    s.layer_count = 1;
    CHECK(s.load_schematic((dir / "amp.asc").string()));
    confirm_all(s);
    fs::remove_all(dir / "output");
    CHECK(!s.run_pipeline());  // stopped before export: not an error, a question
    CHECK(s.deadlock_pending && !s.pipeline_executed && s.last_error_message.empty());
    CHECK(!s.unrouted_nets.empty() && s.board_layer_count == 1);
    CHECK(!fs::exists(dir / "output" / "amp.kicad_pcb"));  // nothing written yet
    CHECK(log_contains(s, "deadlock"));
    CHECK(!s.drc_ran);  // stopped before the DRC: nothing is exported
    return s;
}

void test_deadlock(const fs::path& dir) {
    // The deadlocked attempt is drawable: placed board, clean copper, airwires.
    {
        GuiState s = deadlocked(dir);
        const auto wires = pcb::gui::ratsnest(s.placed_board, s.unrouted_nets);
        CHECK(!wires.empty());
        for (const std::string& n : s.unrouted_nets)
            for (const auto& p : s.board_paths) CHECK(p.net_name != n);  // no copper of a failed net
        // No pending deadlock => nothing to resolve; dismissing clears it.
        s.dismiss_deadlock();
        CHECK(!s.deadlock_pending && !s.resolve_deadlock(pcb::gui::DeadlockResolution::AddWireJumpers));
        std::printf("  deadlock: %zu unrouted net(s) (%s...), %zu airwire(s)\n", s.unrouted_nets.size(),
                    s.unrouted_nets.front().c_str(), wires.size());
    }
    // Option 1: wire jumpers -> complete single-sided board + 1-layer package.
    {
        GuiState s = deadlocked(dir);
        CHECK(s.resolve_deadlock(pcb::gui::DeadlockResolution::AddWireJumpers));
        CHECK(s.pipeline_executed && s.routing_complete && !s.deadlock_pending && s.layer_count == 1);
        CHECK(!s.board_jumpers.empty() && s.board_layer_count == 1 && s.unrouted_nets.empty());
        CHECK(s.jumper_result.physical && s.jumper_result.jumpers.size() == s.board_jumpers.size());
        check_kicad(s.outputs.kicad_pcb, 0, true);
        CHECK(s.outputs.fabrication_written);
        check_package(s.outputs.fabrication_dir, false);
        CHECK(slurp(s.outputs.kicad_pcb).find("junior_circuits:WireJumper") != std::string::npos);
        // Every log line carries a "[HH:MM:SS] " timestamp.
        bool stamped = true;
        for (const std::string& l : s.log_messages) stamped &= l.size() > 11 && l[0] == '[' && l[3] == ':' && l[9] == ']';
        CHECK(stamped);
        std::printf("  -> jumpers: %zu wire links, pour %.1f mm^2, 1-layer package\n", s.board_jumpers.size(),
                    static_cast<double>(s.pour_result.total_pour_area_nm2) / 1e12);
    }
    // Option 2: convert to 2 layers -> setting switched, complete 2-layer package.
    {
        GuiState s = deadlocked(dir);
        CHECK(s.resolve_deadlock(pcb::gui::DeadlockResolution::ConvertToTwoLayers));
        CHECK(s.layer_count == 2 && s.board_layer_count == 2 && s.pipeline_executed && s.routing_complete);
        CHECK(s.board_jumpers.empty());
        check_package(s.outputs.fabrication_dir, true);
        std::printf("  -> 2 layers: %zu vias, routing complete\n", s.routing_result.via_count);
    }
    // Option 3: export incomplete -> .kicad_pcb with airwires, no Gerbers.
    {
        GuiState s = deadlocked(dir);
        const auto unrouted = s.unrouted_nets;
        CHECK(s.resolve_deadlock(pcb::gui::DeadlockResolution::ExportIncomplete));
        CHECK(s.pipeline_executed && !s.routing_complete && s.incomplete_export && s.layer_count == 1);
        CHECK(s.unrouted_nets == unrouted);  // same deterministic placement and planar route
        CHECK(s.outputs.kicad_written && !s.outputs.fabrication_written);
        CHECK(!fs::exists(s.outputs.fabrication_dir / "B_Cu.gbr"));
        check_kicad(s.outputs.kicad_pcb, 0, true);
        // The failed nets have no copper in the file, but their pads keep
        // their nets, so KiCad shows the open connections as ratsnest.
        const test_sexpr::Node root = test_sexpr::parse(slurp(s.outputs.kicad_pcb));
        std::set<std::string> seg_nets, pad_nets;
        std::map<std::string, std::string> id_to_name;
        for (const auto* n : root.children("net")) id_to_name[n->kids.at(1).atom] = n->kids.at(2).atom;
        for (const auto* sg : root.children("segment")) seg_nets.insert(id_to_name[sg->child("net")->kids.at(1).atom]);
        for (const auto* fp : root.children("footprint"))
            for (const auto* pad : fp->children("pad"))
                if (const auto* n = pad->child("net")) pad_nets.insert(n->kids.at(2).atom);
        for (const std::string& n : unrouted) {
            CHECK(!seg_nets.contains(n));
            CHECK(pad_nets.contains(n));
        }
        CHECK(!seg_nets.empty());  // the clean nets were kept
        CHECK(log_contains(s, "Gerber package withheld"));
        std::printf("  -> incomplete: %zu routed nets kept, %zu left as airwires, no Gerbers\n", seg_nets.size(),
                    unrouted.size());
    }
}

// ---------------------------------------------------------------------------
// 5. Canvas projection (ViewTransform) and airwires
// ---------------------------------------------------------------------------
void test_canvas_view() {
    using pcb::gui::CanvasPt;
    using pcb::gui::ViewTransform;
    ViewTransform v;
    // Fit a 50 x 25 mm board into 540 x 290 px with 20 px margins: width-bound
    // (500 px / 50 mm = 10 px/mm), centred, y flipped.
    v.fit(50'000'000, 25'000'000, 540.0, 290.0, 20.0);
    CHECK(std::fabs(v.scale - 1e-5) < 1e-12);
    const CanvasPt bl = v.to_canvas({0, 0}), tr = v.to_canvas({50'000'000, 25'000'000});
    CHECK(std::fabs(bl.x - 20.0) < 1e-6 && std::fabs(tr.x - 520.0) < 1e-6);
    CHECK(std::fabs(bl.y - 270.0) < 1e-6 && std::fabs(tr.y - 20.0) < 1e-6);  // board y up = screen up
    // Round trip board -> canvas -> board is exact to the nm.
    const pcb::Point p{12'345'678, 9'876'543};
    CHECK(v.to_board(v.to_canvas(p)) == p);
    // Zoom about the cursor keeps the board point under it.
    const CanvasPt c{333.0, 111.0};
    const pcb::Point under = v.to_board(c);
    v.zoom_at(c, 1.2 * 1.2 * 1.2);
    CHECK(std::fabs(v.scale - 1e-5 * 1.728) < 1e-12);
    const CanvasPt again = v.to_canvas(under);
    CHECK(std::fabs(again.x - c.x) < 1e-3 && std::fabs(again.y - c.y) < 1e-3);
    // Pan moves everything by the drag delta; zoom is clamped.
    const CanvasPt before = v.to_canvas(p);
    v.pan(15.0, -7.0);
    const CanvasPt after = v.to_canvas(p);
    CHECK(std::fabs(after.x - before.x - 15.0) < 1e-9 && std::fabs(after.y - before.y + 7.0) < 1e-9);
    v.zoom_at(c, 1e12);
    CHECK(v.scale == ViewTransform::kMaxScale);
    v.zoom_at(c, 1e-30);
    CHECK(v.scale == ViewTransform::kMinScale);
    const ViewTransform keep = v;
    v.fit(0, 10, 100, 100);  // degenerate: unchanged
    CHECK(v.scale == keep.scale && v.ox == keep.ox && v.oy == keep.oy);
}

void test_ratsnest(const fs::path& dir) {
    GuiState s;
    CHECK(s.load_schematic((dir / "amp.asc").string()));
    confirm_all(s);
    pcb::placer::PlacedBoard placed;
    {
        const auto in = s.snapshot();
        placed = pcb::placer::AutoPlacer::place(s.mapped_design, pcb::gui::rules_for(in.settings),
                                                pcb::gui::placer_config_for(in.settings));
    }
    // Airwires of every net: a spanning tree per net (pads − 1 edges each).
    std::map<std::string, std::size_t> pads_per_net;
    for (const auto& c : placed.components)
        for (const auto& [pad, net] : c.component.pad_nets) ++pads_per_net[placed.net_name(net)];
    std::vector<std::string> all;
    std::size_t expected = 0;
    for (const auto& [name, k] : pads_per_net) {
        all.push_back(name);
        expected += k - 1;
    }
    const auto wires = pcb::gui::ratsnest(placed, all);
    CHECK(wires.size() == expected);
    CHECK(pcb::gui::ratsnest(placed, {}).empty());
    CHECK(pcb::gui::ratsnest(placed, {"NO_SUCH_NET"}).empty());
}

}  // namespace

// ---------------------------------------------------------------------------
// Drag-and-drop payload (Phase 6A)
// ---------------------------------------------------------------------------
void test_drop_paths() {
    using pcb::gui::first_schematic_path;
    const std::vector<std::string> mixed = {"C:/x/readme.txt", "C:/x/amp.ASC", "C:/x/b.asc"};
    CHECK(first_schematic_path(mixed) == std::optional<std::string>{"C:/x/amp.ASC"});
    const std::vector<std::string> none = {"C:/x/amp.asy", "asc", "C:/x/a.asc.bak"};
    CHECK(!first_schematic_path(none).has_value());
    CHECK(!first_schematic_path(std::vector<std::string>{}).has_value());
    // Greek UTF-8 file name ("kyklwma" in Greek letters): bytes pass through untouched.
    const std::vector<std::string> utf8 = {"C:/\xce\xba\xcf\x8d\xce\xba\xce\xbb\xcf\x89\xce\xbc\xce\xb1.asc"};
    CHECK(first_schematic_path(utf8) == std::optional<std::string>{utf8[0]});
}

int main() {
    const fs::path dir = make_workdir();
    test_drop_paths();
    test_overrides(dir);
    test_review_actions(dir);
    test_load_errors(dir);
    test_gate(dir);
    test_end_to_end(dir);
    test_deadlock(dir);
    test_canvas_view();
    test_ratsnest(dir);
    fs::remove_all(dir);
    if (failures == 0) std::printf("gui_logic_test: all checks passed\n");
    else std::printf("%d check(s) failed\n", failures);
    return failures == 0 ? 0 : 1;
}
