// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file gui_logic_test.cpp
// @brief Phase 5B tests of the GUI logic without a window: review-table
//        overrides, the review lock gating the pipeline, settings snapping,
//        and the full pipeline run from a raw GuiState on the benchmark
//        amplifier (2-layer and 1-layer), checking the files it writes.
//
// Links gui_core only (no ImGui / OpenGL), so it runs on headless CI. The
// schematic is written to a temporary directory; outputs land in its
// "output/" subfolder, exactly as in the GUI. Units: mm in settings, nm in results.
#include "gui/gui_state.hpp"
#include "sexpr.hpp"

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <string_view>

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

void test_end_to_end(const fs::path& dir) {
    GuiState s;  // defaults: 2 layers, LabDIY, M3 holes, automatic size
    CHECK(s.layer_count == 2 && s.rule_preset == pcb::footprint::RulePreset::LabDIY);
    CHECK(s.load_schematic((dir / "amp.asc").string()));
    confirm_all(s);
    CHECK(s.pipeline_gate().allowed);

    // 2-layer: BoardBridge route, B.Cu pour around vias, .kicad_pcb only.
    CHECK(s.run_pipeline());
    CHECK(s.pipeline_executed && s.last_error_message.empty());
    CHECK(s.placed_board.components.size() == s.mapped_design.components.size());
    CHECK(s.placed_board.mounting_hole_count == 4);
    CHECK(!s.routing_result.routed_paths.empty() && !s.jumper_result.physical);
    CHECK(s.pour_result.has_ground_net && s.pour_result.total_pour_area_nm2 > 0);
    CHECK(s.outputs.output_dir == dir / "output");
    CHECK(s.outputs.kicad_pcb == dir / "output" / "amp.kicad_pcb" && s.outputs.kicad_written);
    CHECK(!s.outputs.fabrication_written);
    check_kicad(s.outputs.kicad_pcb, s.routing_result.via_count, true);
    CHECK(log_contains(s, "vias") && log_contains(s, "Wrote ") && log_contains(s, "Gerber package skipped"));
    const std::size_t vias2 = s.routing_result.via_count;
    std::printf("  2-layer: %s, %.1f mm wire, %zu vias, routing %s\n", s.outputs.kicad_pcb.filename().string().c_str(),
                static_cast<double>(s.routing_result.total_wirelength_nm) / 1e6, vias2,
                s.routing_complete ? "complete" : "INCOMPLETE");

    // Changing an input invalidates the results until the next run.
    s.layer_count = 1;
    CHECK(s.clear_override(s.overrides.begin()->first));
    CHECK(!s.pipeline_executed);
    confirm_all(s);

    // 1-layer: wire jumpers, pour, .kicad_pcb + Gerber/drill package.
    CHECK(s.run_pipeline());
    CHECK(s.pipeline_executed && s.routing_complete);
    CHECK(s.jumper_result.physical && s.routing_result.routed_paths.empty());
    check_kicad(s.outputs.kicad_pcb, 0, true);
    CHECK(s.outputs.fabrication_written && s.outputs.fabrication_dir == dir / "output" / "fabrication");
    for (const char* f : {"B_Cu.gbr", "Edge_Cuts.gbr", "F_Silkscreen.gbr"}) {
        const std::string g = slurp(s.outputs.fabrication_dir / f);
        CHECK(g.find("%FSLAX46Y46*%") != std::string::npos);
        CHECK(g.size() >= 5 && g.compare(g.size() - 5, 5, "M02*\n") == 0);  // complete file
    }
    const std::string drl = slurp(s.outputs.fabrication_dir / "drill.drl");
    CHECK(drl.size() >= 4 && drl.compare(drl.size() - 4, 4, "M30\n") == 0);
    CHECK(log_contains(s, "wire jumpers") && log_contains(s, "mm^2") && log_contains(s, "fabrication"));
    // Every log line carries a "[HH:MM:SS] " timestamp.
    bool stamped = true;
    for (const std::string& l : s.log_messages) stamped &= l.size() > 11 && l[0] == '[' && l[3] == ':' && l[9] == ']';
    CHECK(stamped);
    std::printf("  1-layer: %zu jumpers, pour %.1f mm^2, Gerbers + drill in %s\n", s.jumper_result.jumpers.size(),
                static_cast<double>(s.pour_result.total_pour_area_nm2) / 1e12,
                s.outputs.fabrication_dir.filename().string().c_str());

    // FabHouse 2-layer: the router uses vias; they reach the file and the
    // B.Cu pour treats them as pads (cutouts / thermal reliefs).
    s.layer_count = 2;
    s.rule_preset = pcb::footprint::RulePreset::FabHouse;
    CHECK(s.run_pipeline());
    CHECK(s.pipeline_executed && s.pour_result.has_ground_net);
    check_kicad(s.outputs.kicad_pcb, s.routing_result.via_count, true);
    std::size_t via_reliefs = 0;
    for (const auto& t : s.pour_result.thermal_pads) via_reliefs += t.component_ref.rfind("$VIA", 0) == 0 ? 1 : 0;
    std::printf("  FabHouse 2-layer: %zu vias (%zu GND vias with thermal reliefs), routing %s\n",
                s.routing_result.via_count, via_reliefs, s.routing_complete ? "complete" : "INCOMPLETE");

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

}  // namespace

int main() {
    const fs::path dir = make_workdir();
    test_overrides(dir);
    test_gate(dir);
    test_end_to_end(dir);
    fs::remove_all(dir);
    if (failures == 0) std::printf("gui_logic_test: all checks passed\n");
    else std::printf("%d check(s) failed\n", failures);
    return failures == 0 ? 0 : 1;
}
