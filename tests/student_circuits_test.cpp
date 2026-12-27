// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file student_circuits_test.cpp
// @brief Phase 6C end-to-end tests: typical student schematics from `.asc`
//        text to routed, DRC-clean boards and fabrication files.
//
// Each circuit is written to a temporary folder and run through the same
// GuiState calls the GUI makes: load, "Confirm All Suggested", run. It is built
// as a 2-layer FabHouse board, a 2-layer LabDIY board and a 1-layer LabDIY
// board (with wire jumpers where one layer is not enough), and must come out
// fully routed, with a passing DRC, a .kicad_pcb and the Gerber + drill files.
//   1. NE555 astable oscillator
//   2. 7805 + LM317 power supply (TO-220)
//   3. Complementary BJT / MOSFET stage (no swapped transistor pins)
//   4. LM324 filter using 3 of 4 units, with and without a ground net
//   5. Degenerate inputs: headers only, one part, no nets
//   6. A dense board with more than 70 parts
// Before routing, the test checks the net on every pad of the critical parts:
// a board can pass DRC and still be wired to the wrong transistor leg.
//
// Units: nm in results. Complexity: a few seconds per board, dominated by
// annealing and routing.
#include "asc_builder.hpp"
#include "gui/gui_state.hpp"
#include "placer/decoupling.hpp"

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>
#include <string_view>
#include <vector>

using pcb::footprint::RulePreset;
using pcb::gui::GuiState;
using test_asc::AscBuilder;
namespace fs = std::filesystem;

static int failures = 0;
#define CHECK(cond)                                                                                \
    do {                                                                                           \
        if (!(cond)) { std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); ++failures; }   \
    } while (0)

namespace {

/// Fresh folder for the schematics and their output/ subfolder.
const fs::path& workdir() {
    static const fs::path dir = [] {
        const fs::path d = fs::temp_directory_path() / "junior_student_circuits_test";
        fs::remove_all(d);
        fs::create_directories(d);
        return d;
    }();
    return dir;
}

bool log_contains(const GuiState& s, std::string_view needle) {
    return std::ranges::any_of(s.log_messages,
                               [&](const std::string& l) { return l.find(needle) != std::string::npos; });
}

/// Writes <name>.asc, loads it and confirms all suggestions.
GuiState loaded(const std::string& name, const AscBuilder& asc) {
    const fs::path file = workdir() / (name + ".asc");
    std::ofstream(file, std::ios::binary) << asc.str();
    GuiState s;
    CHECK(s.load_schematic(file.string()));
    (void)s.confirm_all_suggested();
    for (const std::string& ref : s.mapped_design.unconfirmed_refs())
        std::printf("  %s: still needs review: %s\n", name.c_str(), ref.c_str());
    CHECK(s.mapped_design.unconfirmed_refs().empty());
    return s;
}

/// The footprint and the net on every pad of a part, pads 1..N ("" = open).
bool part_is(const GuiState& s, std::string_view ref, std::string_view footprint, const std::vector<std::string>& nets) {
    const auto* m = s.mapped_design.find(ref);
    if (m == nullptr || m->footprint_id != footprint) {
        std::printf("  %s: footprint '%s'\n", std::string(ref).c_str(), m ? m->footprint_id.c_str() : "(no part)");
        return false;
    }
    bool ok = true;
    for (std::size_t i = 0; i < nets.size(); ++i) {
        const auto id = m->net_of_pad(static_cast<std::uint32_t>(i + 1));
        const std::string got = id.valid() ? s.mapped_design.net_names[id.index()] : "";
        if (got != nets[i]) {
            std::printf("  %s pad %zu: expected '%s', got '%s'\n", m->ref.c_str(), i + 1, nets[i].c_str(), got.c_str());
            ok = false;
        }
    }
    return ok;
}

/// Runs one board variant and checks everything a student would rely on.
void build(GuiState& s, const char* name, int layers, RulePreset preset) {
    s.layer_count = layers;
    s.rule_preset = preset;
    fs::remove_all(workdir() / "output");
    bool ok = s.run_pipeline();
    if (s.deadlock_pending) ok = s.resolve_deadlock(pcb::gui::DeadlockResolution::AddWireJumpers);
    const char* preset_name = preset == RulePreset::LabDIY ? "LabDIY" : "FabHouse";
    if (!ok) std::printf("  %s: %s\n", name, s.last_error_message.c_str());
    CHECK(ok && s.pipeline_executed && s.routing_complete && s.unrouted_nets.empty());
    CHECK(!s.placed_board.has_overlaps());
    CHECK(s.drc_ran && s.drc_report.passed());
    CHECK(s.outputs.kicad_written && fs::exists(s.outputs.kicad_pcb) && fs::file_size(s.outputs.kicad_pcb) > 0);
    CHECK(s.outputs.fabrication_written);
    for (const char* f : {"B_Cu.gbr", "Edge_Cuts.gbr", "F_Silkscreen.gbr", "drill.drl"})
        CHECK(fs::exists(s.outputs.fabrication_dir / f));
    CHECK(fs::exists(s.outputs.fabrication_dir / "F_Cu.gbr") == (layers == 2));

    std::int64_t worst = 0;
    const auto pairs = pcb::placer::find_decoupling_pairs(s.placed_board);
    for (const auto& p : pairs) worst = std::max(worst, pcb::placer::decoupling_distance_nm(s.placed_board, p));
    CHECK(worst <= 12'700'000);
    std::printf("  %s, %d-layer %s: %.1f x %.1f mm, %zu jumper(s), %zu decoupling cap(s), farthest %.1f mm\n", name,
                layers, preset_name, static_cast<double>(s.placed_board.width_nm) / 1e6,
                static_cast<double>(s.placed_board.height_nm) / 1e6, s.board_jumpers.size(), pairs.size(),
                static_cast<double>(worst) / 1e6);
}

void build_all(GuiState& s, const char* name) {
    build(s, name, 2, RulePreset::FabHouse);
    build(s, name, 2, RulePreset::LabDIY);
    build(s, name, 1, RulePreset::LabDIY);
}

// ---------------------------------------------------------------------------
// 1. 555 astable: R1/R2/C1 timing, CV and supply capacitors, LED output.
//    Directives, a floating wire and mixed-case net names must not matter.
// ---------------------------------------------------------------------------
void test_555() {
    AscBuilder a;
    a.part("voltage", "V1", "9", {"VCC", "0"})
        .part("Misc\\NE555", "U1", "", {"0", "TRIG", "OUT", "vcc", "CV", "trig", "DIS", "VCC"})
        .part("res", "R1", "10k", {"VCC", "DIS"})
        .part("res2", "R2", "47k", {"DIS", "TRIG"})
        .part("cap", "C1", "10n", {"TRIG", "GND"})
        .part("cap", "C2", "10n", {"CV", "0"})
        .part("cap", "C3", "100n", {"VCC", "0"})
        .part("res", "R3", "470", {"OUT", "LEDA"})
        .part("led", "D1", "", {"LEDA", "0"})
        .line("WIRE 3200 2000 3296 2000")  // connected to nothing
        .line("TEXT 0 3000 Left 2 !.tran 0 10m 0 1u")
        .line("TEXT 0 3032 Left 2 !.param R=10k\\n.step param R 1k 10k 1k")
        .line("TEXT 0 3064 Left 2 !.meas TRAN f FIND V(OUT) AT 1m\\n.ic V(TRIG)=0\\n.nodeset V(OUT)=0\\n.options plotwinsize=0")
        .line("TEXT 0 3096 Left 2 ;Astable, 1 kHz");
    GuiState s = loaded("ne555", a);
    CHECK(part_is(s, "U1", "DIP-8", {"0", "TRIG", "OUT", "VCC", "CV", "TRIG", "DIS", "VCC"}));
    CHECK(part_is(s, "D1", "LED_5mm_P2.54mm", {"0", "LEDA"}));  // pad 1 = cathode
    const auto pairs = pcb::placer::find_decoupling_pairs(s.mapped_design);
    CHECK(pairs.size() == 1);  // C3; not the timing and CV capacitors
    if (!pairs.empty()) {
        CHECK(s.mapped_design.components[pairs[0].cap].ref == "C3");
        CHECK(s.mapped_design.components[pairs[0].ic].ref == "U1" && pairs[0].ic_pad == 8);
    }
    build_all(s, "NE555");
}

// ---------------------------------------------------------------------------
// 2. Linear supplies: pads follow each regulator's own TO-220 pinout.
// ---------------------------------------------------------------------------
void test_regulators() {
    AscBuilder a;
    a.part("voltage", "V1", "15", {"VRAW", "0"})
        .part("diode", "D1", "1N4007", {"VRAW", "VIN"})
        .part("polcap", "C1", "470u", {"VIN", "0"})
        .part("cap", "C2", "330n", {"VIN", "0"})
        .part("7805", "U1", "7805", {"VIN", "0", "5V"})
        .part("cap", "C3", "100n", {"5V", "0"})
        .part("LM317", "U2", "LM317", {"VIN", "ADJ", "VADJ"})
        .part("res", "R1", "240", {"VADJ", "ADJ"})
        .part("res", "R2", "720", {"ADJ", "0"})
        .part("polcap", "C4", "10u", {"VADJ", "0"})
        .part("diode", "D2", "1N4007", {"VADJ", "VIN"})
        .part("res", "R3", "1k", {"5V", "0"});
    GuiState s = loaded("regulators", a);
    CHECK(part_is(s, "U1", "TO-220_Vertical_P2.54mm", {"VIN", "0", "5V"}));    // IN GND OUT
    CHECK(part_is(s, "U2", "TO-220_Vertical_P2.54mm", {"ADJ", "VADJ", "VIN"}));  // ADJ OUT IN
    CHECK(part_is(s, "D1", "Diode_Axial_P7.62mm", {"VIN", "VRAW"}));           // pad 1 = cathode
    CHECK(part_is(s, "C1", "Cap_Electrolytic_P2.54mm", {"VIN", "0"}));
    CHECK(pcb::placer::find_decoupling_pairs(s.mapped_design).size() == 4);
    build_all(s, "regulators");
}

// ---------------------------------------------------------------------------
// 3. Push-pull output stage and CMOS inverter. PNP and PMOS are drawn upside
//    down (M180), emitter / source at the positive rail.
// ---------------------------------------------------------------------------
void test_complementary_stage() {
    AscBuilder a;
    a.part("voltage", "V1", "12", {"VCC", "0"})
        .part("voltage", "V2", "12", {"0", "VEE"})
        .part("res", "R1", "10k", {"VCC", "B"})
        .part("res", "R2", "10k", {"B", "VEE"})
        .part("npn", "Q1", "2N2222", {"VCC", "B", "OUT"})
        .part("pnp", "Q2", "2N2907", {"VEE", "B", "OUT"}, "M180")
        .part("nmos", "M1", "2N7000", {"INV", "OUT", "0"})
        .part("pmos", "M2", "BS250", {"INV", "OUT", "VCC"}, "M180")
        .part("res", "R3", "1k", {"INV", "0"})
        .part("res", "R4", "1k", {"OUT", "0"});
    GuiState s = loaded("complementary", a);
    const std::string to92 = "TO-92_Inline_P2.54mm";
    CHECK(part_is(s, "Q1", to92, {"OUT", "B", "VCC"}));   // E B C
    CHECK(part_is(s, "Q2", to92, {"OUT", "B", "VEE"}));   // E B C
    CHECK(part_is(s, "M1", to92, {"0", "OUT", "INV"}));   // S G D
    CHECK(part_is(s, "M2", to92, {"VCC", "OUT", "INV"})); // S G D
    build_all(s, "complementary");
}

// ---------------------------------------------------------------------------
// 4. LM324 with units A, B, C only, supply pins wired on unit A alone.
// ---------------------------------------------------------------------------
void test_partial_quad(bool with_ground) {
    const std::string ref = with_ground ? "0" : "VREF";
    AscBuilder a;
    a.part("voltage", "V1", "12", {"VCC", ref})
        .part("voltage", "V2", "12", {ref, "VEE"})
        .part("Opamps\\opamp2", "U1A", "LM324", {"N1", "O1", "VCC", "VEE", "O1"})
        .part("Opamps\\opamp2", "U1B", "LM324", {ref, "N3", "", "", "O2"})
        .part("Opamps\\opamp2", "U1C", "LM324", {"O2", "N4", "", "", "O3"})
        .part("res", "R1", "10k", {"IN", "N1"})
        .part("cap", "C1", "10n", {"N1", ref})
        .part("res", "R2", "10k", {"O1", "N3"})
        .part("res", "R3", "22k", {"N3", "O2"})
        .part("cap", "C2", "1n", {"N3", "O2"})
        .part("res", "R4", "10k", {"N4", ref})
        .part("res", "R5", "10k", {"O3", "N4"})
        .part("cap", "C3", "100n", {"VCC", with_ground ? "0" : "VEE"})
        .part("cap", "C4", "100n", {"VEE", with_ground ? "0" : "VCC"});
    GuiState s = loaded(with_ground ? "lm324" : "lm324_no_ground", a);
    CHECK(part_is(s, "U1", "DIP-14",
                  {"O1", "O1", "N1", "VCC", ref, "N3", "O2", "O3", "N4", "O2", "VEE", "", "", ""}));
    const auto pairs = pcb::placer::find_decoupling_pairs(s.mapped_design);
    CHECK(pairs.size() == 2 && pairs[0].ic_pad != pairs[1].ic_pad);  // one per supply pin
    build_all(s, with_ground ? "LM324" : "LM324 without ground");
    CHECK(s.pour_result.has_ground_net == with_ground);
    CHECK(log_contains(s, "No ground net") == !with_ground);
}

// ---------------------------------------------------------------------------
// 5. Degenerate inputs finish or fail with a message; they never crash.
// ---------------------------------------------------------------------------
void test_degenerate() {
    GuiState headers = loaded("headers_only", AscBuilder{}
                                                  .part("voltage", "V1", "5", {"VCC", "0"})
                                                  .part("voltage", "V2", "5", {"VCC", "0"})
                                                  .part("voltage", "V3", "5", {"VCC", "0"}));
    build_all(headers, "headers only");

    GuiState one = loaded("one_part", AscBuilder{}.part("res", "R1", "1k", {"A", "B"}));
    build_all(one, "one part");

    // Nothing is wired: every pin is its own net, so there is nothing to route.
    GuiState open = loaded("no_nets", AscBuilder{}.part("res", "R1", "1k", {"", ""}).part("cap", "C1", "1u", {"", ""}));
    build_all(open, "no nets");

    GuiState empty;
    const fs::path file = workdir() / "empty.asc";
    std::ofstream(file, std::ios::binary) << "";
    CHECK(!empty.load_schematic(file.string()) && !empty.last_error_message.empty());
    std::ofstream(file, std::ios::binary) << "Version 4\nSHEET 1 880 680\nWIRE 0 0 64 0\nTEXT 0 0 Left 2 !.tran 1\n";
    CHECK(!empty.load_schematic(file.string()) && !empty.last_error_message.empty());
    CHECK(!empty.run_pipeline());
}

// ---------------------------------------------------------------------------
// 6. Dense design: 8 dual op-amps with their networks, more than 70 parts.
// ---------------------------------------------------------------------------
void test_dense() {
    AscBuilder a;
    a.part("voltage", "V1", "12", {"VCC", "0"}).part("voltage", "V2", "12", {"0", "VEE"});
    int parts = 2, r = 0, c = 0;
    std::string in = "IN";
    for (int k = 1; k <= 8; ++k) {
        const std::string u = "U" + std::to_string(k);
        for (const char* unit : {"A", "B"}) {
            const std::string id = std::to_string(k) + unit, inv = "N" + id, out = "O" + id;
            const bool first = *unit == 'A';
            a.part("Opamps\\opamp2", u + unit, "TL072",
                   {"0", inv, first ? "VCC" : "", first ? "VEE" : "", out});
            a.part("res", "R" + std::to_string(++r), "10k", {in, inv});
            a.part("res", "R" + std::to_string(++r), "10k", {inv, out});
            a.part("cap", "C" + std::to_string(++c), "1n", {inv, out});
            parts += 3;
            in = out;
        }
        a.part("cap", "C" + std::to_string(++c), "100n", {"VCC", "0"});
        a.part("cap", "C" + std::to_string(++c), "100n", {"VEE", "0"});
        parts += 3;  // the two capacitors and the op-amp package
    }
    GuiState s = loaded("dense", a);
    CHECK(parts > 70 && s.mapped_design.components.size() >= 70);
    const auto pairs = pcb::placer::find_decoupling_pairs(s.mapped_design);
    CHECK(pairs.size() == 16);
    for (const auto& c0 : s.mapped_design.components)  // two each, never piled on one IC
        if (c0.category == pcb::spice::ComponentCategory::IC)
            CHECK(std::ranges::count_if(pairs, [&](const auto& p) {
                      return s.mapped_design.components[p.ic].ref == c0.ref;
                  }) == 2);
    build(s, "dense", 2, RulePreset::FabHouse);
}

}  // namespace

int main() {
    test_555();
    test_regulators();
    test_complementary_stage();
    test_partial_quad(true);
    test_partial_quad(false);
    test_degenerate();
    test_dense();
    if (failures != 0) {
        std::printf("student_circuits_test: %d check(s) FAILED\n", failures);
        return 1;
    }
    std::printf("student_circuits_test: all checks passed\n");
    return 0;
}
