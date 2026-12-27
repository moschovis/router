// Tests for the LTspice .asc lexer/parser and the logical CircuitGraph
// (Phase 1 of the LTspice-to-PCB pipeline). Framework-free, like the others.
//
// All schematic coordinates below were derived by hand from the standard
// LTspice symbol pin offsets and the R/M transforms; the expected nets are
// therefore an independent check of the Union-Find reconstruction.
#include "spice/asc_lexer.hpp"
#include "asc_builder.hpp"
#include "spice/asc_parser.hpp"
#include "spice/part_names.hpp"
#include "spice/circuit_graph.hpp"

#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>
#include <string_view>
#include <vector>

using namespace pcb::spice;

static int failures = 0;
#define CHECK(cond)                                                              \
    do {                                                                         \
        if (!(cond)) { std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); ++failures; } \
    } while (0)

namespace {

using Pins = std::vector<PinRef>;

/// Net with the given name has exactly these pins (order-insensitive).
bool net_is(const CircuitGraph& g, std::string_view name, Pins expected) {
    const LogicalNet* n = g.find_net(name);
    if (n == nullptr) {
        std::printf("  net '%.*s' not found\n", static_cast<int>(name.size()), name.data());
        return false;
    }
    std::ranges::sort(expected);
    if (n->pins != expected) {
        std::printf("  net '%s' pins:", n->name.c_str());
        for (const PinRef& p : n->pins) std::printf(" %s.%u", p.component_ref.c_str(), p.pin_index);
        std::printf("\n");
        return false;
    }
    return true;
}

/// Net containing the given pin has exactly these pins.
bool net_of_pin_is(const CircuitGraph& g, std::string_view ref, std::string_view pin, Pins expected,
                   std::string_view unit = {}) {
    const std::string_view net = g.net_of(ref, pin, unit);
    return !net.empty() && net_is(g, net, std::move(expected));
}

void dump_warnings(const CircuitGraph& g) {
    for (const ParseWarning& w : g.warnings) std::printf("  warning (line %zu): %s\n", w.line, w.message.c_str());
}

bool has_warning_containing(const CircuitGraph& g, std::string_view needle) {
    return std::ranges::any_of(g.warnings, [&](const ParseWarning& w) {
        return w.message.find(needle) != std::string::npos;
    });
}

/// UTF-8 -> UTF-16LE bytes (BMP only is enough for the test data).
std::string to_utf16le(std::string_view utf8, bool bom) {
    std::string out;
    if (bom) out += "\xFF\xFE";
    for (std::size_t i = 0; i < utf8.size();) {
        const auto c = static_cast<unsigned char>(utf8[i]);
        unsigned cp = 0;
        std::size_t len = 1;
        if (c < 0x80) cp = c;
        else if ((c & 0xE0) == 0xC0) { cp = c & 0x1Fu; len = 2; }
        else { cp = c & 0x0Fu; len = 3; }
        for (std::size_t k = 1; k < len; ++k) cp = (cp << 6) | (static_cast<unsigned char>(utf8[i + k]) & 0x3Fu);
        out.push_back(static_cast<char>(cp & 0xFF));
        out.push_back(static_cast<char>(cp >> 8));
        i += len;
    }
    return out;
}

// ---------------------------------------------------------------------------

void test_transforms() {
    const SchPoint p{16, 96};
    CHECK((transform_offset(p, Orientation::R0) == SchPoint{16, 96}));
    CHECK((transform_offset(p, Orientation::R90) == SchPoint{-96, 16}));
    CHECK((transform_offset(p, Orientation::R180) == SchPoint{-16, -96}));
    CHECK((transform_offset(p, Orientation::R270) == SchPoint{96, -16}));
    CHECK((transform_offset(p, Orientation::M0) == SchPoint{-16, 96}));
    CHECK((transform_offset(p, Orientation::M90) == SchPoint{-96, -16}));
    CHECK((transform_offset(p, Orientation::M180) == SchPoint{16, -96}));
    CHECK((transform_offset(p, Orientation::M270) == SchPoint{96, 16}));
    // Four R90 steps are the identity; mirroring twice too.
    SchPoint q = p;
    for (int i = 0; i < 4; ++i) q = transform_offset(q, Orientation::R90);
    CHECK(q == p);
    CHECK(transform_offset(transform_offset(p, Orientation::M0), Orientation::M0) == p);

    CHECK(parse_orientation("r270") == Orientation::R270);
    CHECK(!parse_orientation("R45").has_value());

    const SymbolDef* op = find_builtin_symbol("Opamps\\opamp2");
    CHECK(op != nullptr && op->pins.size() == 5 && op->category == ComponentCategory::IC);
    CHECK(find_builtin_symbol("LED") != nullptr);
    CHECK(find_builtin_symbol("UniversalOpamp2") != nullptr);
    CHECK(find_builtin_symbol("no_such_symbol") == nullptr);
}

void test_lexer() {
    const std::string text =
        "Version 4\r\nSHEET 1 880 680\r\n\r\nWIRE 0 16 32 16\r\nLINE Normal 0 0 10 10\r\n"
        "SYMATTR Value SINE(0 1 1k)\r\nTEXT -8 200 Left 2 !.tran 0 1m 0\r\nDATAFLAG 1 2 \"\"";
    const auto recs = lex_asc(text);
    CHECK(recs.size() == 7);
    if (recs.size() != 7) return;
    CHECK(recs[0].kind == AscRecordKind::Version);
    CHECK(recs[1].kind == AscRecordKind::Sheet);
    CHECK(recs[2].kind == AscRecordKind::Wire && recs[2].args.size() == 4 && recs[2].line == 4);
    CHECK(recs[3].kind == AscRecordKind::Graphic);
    CHECK(recs[4].kind == AscRecordKind::SymAttr && skip_tokens(recs[4].rest, 1) == "SINE(0 1 1k)");
    CHECK(recs[5].kind == AscRecordKind::Text && skip_tokens(recs[5].rest, 4) == "!.tran 0 1m 0");
    CHECK(recs[6].kind == AscRecordKind::Other && recs[6].keyword == "DATAFLAG");
}

// 1. RC low-pass: V1 -> R1 (R90) -> Vout, C1 to ground. C1.A lands on the
//    interior of the R1->Vout wire and C1's wire ends on the interior of the
//    ground wire (T-junctions); the ground FLAG sits mid-wire too.
void test_rc_filter() {
    constexpr std::string_view kAsc = R"(Version 4
SHEET 1 880 680
WIRE 0 16 32 16
WIRE 112 16 256 16
WIRE 0 96 0 128
WIRE 0 128 288 128
WIRE 192 80 192 128
FLAG 96 128 0
FLAG 256 16 Vout
SYMBOL voltage 0 0 R0
WINDOW 123 0 0 Left 0
SYMATTR InstName V1
SYMATTR Value 5
SYMBOL res 128 0 R90
WINDOW 0 0 56 VBottom 2
SYMATTR InstName R1
SYMATTR Value 10k
SYMBOL cap 176 16 R0
SYMATTR InstName C1
SYMATTR Value 100n
LINE Normal 300 300 400 400
RECTANGLE Normal 10 10 50 50
CIRCLE Normal 0 0 20 20
ARC Normal 0 0 20 20 0 0 20 20
TEXT -32 200 Left 2 !.tran 10m
TEXT -32 230 Left 2 ;RC low-pass
)";
    const CircuitGraph g = parse_asc(kAsc);
    CHECK(g.warnings.empty());
    dump_warnings(g);
    CHECK(g.components.size() == 3);
    CHECK(g.nets.size() == 3);

    const SpiceComponent* v1 = g.find_component("V1");
    const SpiceComponent* r1 = g.find_component("R1");
    const SpiceComponent* c1 = g.find_component("C1");
    CHECK(v1 && r1 && c1);
    if (!v1 || !r1 || !c1) return;

    CHECK(r1->value == "10k" && c1->value == "100n" && v1->value == "5");
    CHECK(v1->category == ComponentCategory::PowerSource && v1->is_external_io);
    CHECK(r1->category == ComponentCategory::Resistor && !r1->is_external_io);
    CHECK(c1->category == ComponentCategory::Capacitor);
    for (const SpiceComponent* c : {v1, r1, c1}) CHECK(c->confidence == FootprintConfidence::AutoMatched);

    // R90 resistor: A (16,16) -> (112,16), B (16,96) -> (32,16).
    CHECK(r1->orientation == Orientation::R90);
    CHECK((r1->pins.at(0).position == SchPoint{112, 16}));
    CHECK((r1->pins.at(1).position == SchPoint{32, 16}));
    CHECK((r1->pins.at(1).local_offset == SchPoint{16, 96}));

    CHECK(net_is(g, "Vout", {{"R1", 1}, {"C1", 1}}));
    CHECK(net_is(g, "0", {{"V1", 2}, {"C1", 2}}));
    CHECK(net_is(g, "GND", {{"V1", 2}, {"C1", 2}}));  // alias lookup
    CHECK(net_of_pin_is(g, "V1", "+", {{"V1", 1}, {"R1", 2}}));
    CHECK(g.net_of("V1", "+") == "N001");

    const LogicalNet* gnd = g.find_net("0");
    CHECK(gnd && gnd->is_ground && gnd->is_labeled && !gnd->is_external_io);
    const LogicalNet* vout = g.find_net("Vout");
    CHECK(vout && !vout->is_ground && vout->is_labeled);
    CHECK(g.find_net("N001") && !g.find_net("N001")->is_labeled);

    // NetId <-> name consistency.
    for (const SpiceComponent& c : g.components)
        for (const SpicePin& p : c.pins) CHECK(p.net.valid() && g.net(p.net).name == p.net_name);

    CHECK(g.spice_directives.size() == 1 && g.spice_directives.at(0) == ".tran 10m");
}

// 2. Dual op-amp split into U1A (follower) and U1B (follower) at different
//    places, power via VCC/VEE flags only.
void test_split_opamp() {
    constexpr std::string_view kAsc = R"(Version 4
SHEET 1 1200 680
WIRE 316 80 368 80
WIRE 368 48 368 -16
WIRE 368 -16 432 -16
WIRE 432 -16 432 64
WIRE 768 48 768 -16
WIRE 768 -16 832 -16
WIRE 832 -16 832 64
FLAG 400 32 VCC
FLAG 400 96 VEE
FLAG 800 32 VCC
FLAG 800 96 VEE
FLAG 368 80 IN
FLAG 432 64 MID
FLAG 768 80 MID
FLAG 832 64 OUT
FLAG 0 216 VCC
FLAG 0 296 0
FLAG 100 216 0
FLAG 100 296 VEE
FLAG 316 160 0
SYMBOL Opamps\opamp2 400 0 R0
SYMATTR InstName U1A
SYMATTR Value TL072
SYMBOL Opamps\opamp2 800 0 R0
SYMATTR InstName U1B
SYMATTR Value TL072
SYMBOL voltage 0 200 R0
SYMATTR InstName V2
SYMATTR Value 12
SYMBOL voltage 100 200 R0
SYMATTR InstName V3
SYMATTR Value 12
SYMBOL res 300 64 R0
SYMATTR InstName R2
SYMATTR Value 100k
)";
    const CircuitGraph g = parse_asc(kAsc);
    CHECK(g.warnings.empty());
    dump_warnings(g);

    CHECK(g.components.size() == 4);
    CHECK(g.find_component("U1A") == nullptr && g.find_component("U1B") == nullptr);
    const SpiceComponent* u1 = g.find_component("U1");
    CHECK(u1 != nullptr);
    if (u1 == nullptr) return;
    CHECK(g.components.front().ref == "U1");  // takes the place of the first unit
    CHECK(u1->value == "TL072");
    CHECK(u1->category == ComponentCategory::IC);
    CHECK(u1->confidence == FootprintConfidence::NeedsReview);
    CHECK(!u1->is_external_io);
    CHECK((u1->unit_refs == std::vector<std::string>{"U1A", "U1B"}));
    CHECK(u1->pins.size() == 10);
    for (std::size_t i = 0; i < u1->pins.size(); ++i) {
        CHECK(u1->pins[i].index == i + 1);
        CHECK(u1->pins[i].unit == (i < 5 ? "A" : "B"));
    }
    CHECK(u1->find_pin("OUT", "B") && u1->find_pin("OUT", "B")->index == 10);
    CHECK((u1->find_pin("V+", "B")->position == SchPoint{800, 32}));

    // Exactly 6 logical nets, each with exactly the expected pins.
    CHECK(g.nets.size() == 6);
    CHECK(net_is(g, "VCC", {{"U1", 3}, {"U1", 8}, {"V2", 1}}));
    CHECK(net_is(g, "VEE", {{"U1", 4}, {"U1", 9}, {"V3", 2}}));
    CHECK(net_is(g, "0", {{"V2", 2}, {"V3", 1}, {"R2", 2}}));
    CHECK(net_is(g, "IN", {{"U1", 1}, {"R2", 1}}));
    CHECK(net_is(g, "MID", {{"U1", 2}, {"U1", 5}, {"U1", 6}}));
    CHECK(net_is(g, "OUT", {{"U1", 7}, {"U1", 10}}));
    CHECK(g.net_of("U1", "V+", "A") == "VCC" && g.net_of("U1", "V+", "B") == "VCC");
    CHECK(g.net_of("U1", "V-", "A") == "VEE" && g.net_of("U1", "V-", "B") == "VEE");
}

// 2b. Units whose supply pins disagree are still merged but reported.
void test_split_opamp_power_mismatch() {
    constexpr std::string_view kAsc = R"(Version 4
FLAG 400 32 VCC
FLAG 800 32 VDD
FLAG 400 96 0
FLAG 800 96 0
SYMBOL opamp2 400 0 R0
SYMATTR InstName U3A
SYMBOL opamp2 800 0 R0
SYMATTR InstName U3B
)";
    const CircuitGraph g = parse_asc(kAsc);
    CHECK(g.components.size() == 1 && g.components.at(0).ref == "U3");
    CHECK(has_warning_containing(g, "supply pin V+ of U3"));
}

// 3. Labels connect disjoint wire islands; IOPIN ports; rotated/mirrored parts.
void test_flags_iopins_orientations() {
    constexpr std::string_view kAsc = R"(Version 4
SHEET 1 1000 600
WIRE 464 184 520 184
WIRE 764 300 764 284
WIRE 764 284 804 284
FLAG 0 16 IN
IOPIN 0 16 In
FLAG 80 16 Vmid
FLAG 284 16 vmid
FLAG 284 96 GND
FLAG 400 184 VMID
FLAG 520 184 OUT
IOPIN 520 184 Out
FLAG 584 100 0
FLAG 584 36 OUT
FLAG 700 252 Vmid
FLAG 764 204 gnd
FLAG 764 300 COLL
FLAG 884 284 IN
SYMBOL res 96 0 R90
SYMATTR InstName R1
SYMATTR Value 1k
SYMBOL res 300 0 M0
SYMATTR InstName R2
SYMATTR Value 2k2
SYMBOL cap 400 200 R270
SYMATTR InstName C1
SYMATTR Value 1u
SYMBOL diode 600 100 R180
SYMATTR InstName D1
SYMATTR Value 1N4148
SYMBOL npn 700 300 M180
SYMATTR InstName Q1
SYMATTR Value 2N3904
SYMBOL res 900 300 M90
SYMATTR InstName R3
SYMATTR Value 47k
)";
    const CircuitGraph g = parse_asc(kAsc);
    CHECK(g.warnings.empty());
    dump_warnings(g);
    CHECK(g.components.size() == 6);
    CHECK(g.nets.size() == 5);

    // Spot-check transformed pin positions.
    const SpiceComponent* r2 = g.find_component("R2");
    const SpiceComponent* c1 = g.find_component("C1");
    const SpiceComponent* d1 = g.find_component("D1");
    const SpiceComponent* q1 = g.find_component("Q1");
    const SpiceComponent* r3 = g.find_component("R3");
    CHECK(r2 && c1 && d1 && q1 && r3);
    if (!r2 || !c1 || !d1 || !q1 || !r3) return;
    CHECK((r2->find_pin("A")->position == SchPoint{284, 16}));
    CHECK((c1->find_pin("B")->position == SchPoint{464, 184}));
    CHECK((d1->find_pin("K")->position == SchPoint{584, 36}));
    CHECK((q1->find_pin("E")->position == SchPoint{764, 204}));
    CHECK((r3->find_pin("B")->position == SchPoint{804, 284}));

    CHECK(net_is(g, "IN", {{"R1", 2}, {"R3", 1}}));
    CHECK(net_is(g, "Vmid", {{"R1", 1}, {"R2", 1}, {"C1", 1}, {"Q1", 2}}));
    CHECK(g.find_net("Vmid")->name == "Vmid");  // first spelling wins
    CHECK(net_is(g, "0", {{"R2", 2}, {"D1", 1}, {"Q1", 3}}));
    CHECK(net_is(g, "OUT", {{"C1", 2}, {"D1", 2}}));
    CHECK(net_is(g, "COLL", {{"Q1", 1}, {"R3", 2}}));

    CHECK(g.find_net("IN")->is_external_io);
    CHECK(g.find_net("OUT")->is_external_io);
    CHECK(!g.find_net("Vmid")->is_external_io);
    CHECK(g.find_net("0")->is_ground);

    CHECK(g.external_ports.size() == 2);
    if (g.external_ports.size() == 2) {
        CHECK(g.external_ports[0].net_name == "IN");
        CHECK(g.external_ports[0].direction == PortDirection::Input);
        CHECK(g.external_ports[1].net_name == "OUT");
        CHECK(g.external_ports[1].direction == PortDirection::Output);
        CHECK((g.external_ports[1].position == SchPoint{520, 184}));
    }

    CHECK(d1->category == ComponentCategory::Diode && d1->confidence == FootprintConfidence::AutoMatched);
    CHECK(q1->category == ComponentCategory::Transistor && q1->confidence == FootprintConfidence::NeedsReview);
}

// 4. Unknown / custom symbols, .subckt and .model directives, junk records.
void test_unknown_symbols_and_subckt() {
    namespace fs = std::filesystem;
    const fs::path dir = fs::temp_directory_path() / "pcb_spice_parser_test_syms";
    fs::create_directories(dir);
    {
        // Pins deliberately out of SpiceOrder in the file.
        std::ofstream(dir / "custom_amp.asy", std::ios::binary) << "Version 4\nSymbolType CELL\n"
            "LINE Normal 0 0 64 32\n"
            "SYMATTR Prefix X\n"
            "PIN 64 32 NONE 8\nPINATTR PinName out\nPINATTR SpiceOrder 2\n"
            "PIN 0 32 NONE 8\nPINATTR PinName in\nPINATTR SpiceOrder 1\n";
        std::ofstream(dir / "header2.asy", std::ios::binary) << "Version 4\nSymbolType BLOCK\n"
            "PIN 0 0 LEFT 8\nPINATTR PinName 1\nPINATTR SpiceOrder 1\n"
            "PIN 0 32 LEFT 8\nPINATTR PinName 2\nPINATTR SpiceOrder 2\n";
    }

    constexpr std::string_view kAsc = R"(Version 4
SHEET 1 880 680
WIRE 1 2 x
WIRE 0 32 -64 32
WIRE 64 32 128 32
FLAG -64 32 SIG
FLAG 128 32 AMP_OUT
FLAG 300 0 AMP_OUT
FLAG 300 32 0
SYMBOL mychip 200 200 R0
SYMATTR InstName X1
SYMATTR Value mychip
SYMBOL weirdthing 400 400 R0
SYMATTR InstName Z9
SYMBOL custom_amp 0 0 R0
SYMATTR InstName XA1
SYMBOL header2 300 0 R0
SYMATTR InstName J1
SYMBOL res -80 16 R0
SYMATTR InstName R1
SYMATTR Value 1k
FLAG -64 112 0
DATAFLAG 10 10 ""
BUSTAP 0 0 16 16
TEXT 0 300 Left 2 !.subckt mychip in out vcc\n.ends mychip
TEXT 0 330 Left 2 !.model D1N4148 D(Is=2.52n Rs=.568)
TEXT 0 360 Left 2 ;.subckt commented_out a b
)";
    AscParseOptions opt;
    opt.symbol_search_paths.push_back(dir);
    const CircuitGraph g = parse_asc(kAsc, opt);

    CHECK(g.components.size() == 5);
    const SpiceComponent* x1 = g.find_component("X1");
    const SpiceComponent* z9 = g.find_component("Z9");
    const SpiceComponent* xa1 = g.find_component("XA1");
    const SpiceComponent* j1 = g.find_component("J1");
    const SpiceComponent* r1 = g.find_component("R1");
    CHECK(x1 && z9 && xa1 && j1 && r1);
    if (!x1 || !z9 || !xa1 || !j1 || !r1) return;

    // Unknown symbol without geometry: kept, flagged, no pins.
    CHECK(x1->confidence == FootprintConfidence::NeedsReview);
    CHECK(x1->category == ComponentCategory::IC);  // X prefix = subcircuit
    CHECK(x1->pins.empty() && x1->value == "mychip");
    CHECK(z9->confidence == FootprintConfidence::NeedsReview);
    CHECK(z9->category == ComponentCategory::Unknown);
    CHECK(has_warning_containing(g, "unknown symbol 'mychip' for X1 (defined by a .subckt directive)"));
    CHECK(has_warning_containing(g, "unknown symbol 'weirdthing' for Z9"));
    CHECK(has_warning_containing(g, "malformed WIRE"));

    // Custom .asy from the search path: pins reordered by SpiceOrder.
    CHECK(xa1->category == ComponentCategory::IC);
    CHECK(xa1->confidence == FootprintConfidence::NeedsReview);
    CHECK(xa1->pins.size() == 2);
    if (xa1->pins.size() == 2) {
        CHECK(xa1->pins[0].name == "in" && xa1->pins[1].name == "out");
        CHECK((xa1->pins[1].position == SchPoint{64, 32}));
    }
    CHECK(j1->category == ComponentCategory::Connector);
    CHECK(j1->confidence == FootprintConfidence::NeedsReview && j1->is_external_io);
    CHECK(r1->confidence == FootprintConfidence::AutoMatched);

    CHECK(net_is(g, "SIG", {{"XA1", 1}, {"R1", 1}}));
    CHECK(net_is(g, "AMP_OUT", {{"XA1", 2}, {"J1", 1}}));
    CHECK(net_is(g, "0", {{"J1", 2}, {"R1", 2}}));

    CHECK((g.subcircuit_names == std::vector<std::string>{"mychip"}));
    CHECK(g.spice_directives.size() == 3);
    if (g.spice_directives.size() == 3) {
        CHECK(g.spice_directives[0] == ".subckt mychip in out vcc");
        CHECK(g.spice_directives[1] == ".ends mychip");
        CHECK(g.spice_directives[2].starts_with(".model D1N4148"));
    }

    // Without the search path the custom symbols are unknown, but nothing breaks.
    const CircuitGraph g2 = parse_asc(kAsc);
    CHECK(g2.components.size() == 5);
    CHECK(g2.find_component("XA1") && g2.find_component("XA1")->pins.empty());
    CHECK(has_warning_containing(g2, "unknown symbol 'custom_amp'"));
    CHECK(has_warning_containing(g2, "net label 'AMP_OUT' is not connected"));

    std::error_code ec;
    fs::remove_all(dir, ec);
}

// 5. UTF-16LE file (as LTspice writes when 'µ'/'Ω' appear), with and without
//    BOM, plus the legacy single-byte Windows-1252 'µ'.
void test_utf16_input() {
    // Source is UTF-8: "\xC2\xB5" = 'µ', "\xCE\xA9" = 'Ω'.
    const std::string asc_utf8 =
        "Version 4\r\n"
        "SHEET 1 880 680\r\n"
        "WIRE 0 16 32 16\r\n"
        "FLAG 112 16 out\r\n"
        "FLAG 112 80 0\r\n"
        "FLAG 0 96 0\r\n"
        "SYMBOL voltage 0 0 R0\r\n"
        "SYMATTR InstName V1\r\n"
        "SYMATTR Value 9\r\n"
        "SYMBOL res 128 0 R90\r\n"
        "SYMATTR InstName R1\r\n"
        "SYMATTR Value 4.7k\xCE\xA9\r\n"
        "SYMBOL polcap 96 16 R0\r\n"
        "SYMATTR InstName C1\r\n"
        "SYMATTR Value 10\xC2\xB5\r\n";

    for (const bool bom : {false, true}) {
        const std::string bytes = to_utf16le(asc_utf8, bom);
        CHECK(decode_asc_bytes(bytes).source_encoding == TextEncoding::Utf16LE);
        CHECK(decode_asc_bytes(bytes).utf8 == asc_utf8);

        const CircuitGraph g = parse_asc(bytes);
        CHECK(g.warnings.empty());
        dump_warnings(g);
        const SpiceComponent* r1 = g.find_component("R1");
        const SpiceComponent* c1 = g.find_component("C1");
        CHECK(r1 && c1);
        if (!r1 || !c1) continue;
        CHECK(r1->value == "4.7k\xCE\xA9");
        CHECK(c1->value == "10\xC2\xB5");
        CHECK(c1->category == ComponentCategory::PolarizedCapacitor);
        CHECK(c1->confidence == FootprintConfidence::AutoMatched);
        CHECK(net_is(g, "out", {{"R1", 1}, {"C1", 1}}));
        CHECK(net_is(g, "0", {{"V1", 2}, {"C1", 2}}));
        CHECK(net_of_pin_is(g, "V1", "+", {{"V1", 1}, {"R1", 2}}));
    }

    // Same file from disk via parse_asc_file.
    {
        namespace fs = std::filesystem;
        const fs::path file = fs::temp_directory_path() / "pcb_spice_parser_test_utf16.asc";
        std::ofstream(file, std::ios::binary) << to_utf16le(asc_utf8, false);
        const CircuitGraph g = parse_asc_file(file);
        CHECK(g.find_component("C1") && g.find_component("C1")->value == "10\xC2\xB5");
        std::error_code ec;
        fs::remove(file, ec);

        bool threw = false;
        try { (void)parse_asc_file(file); } catch (const AscError&) { threw = true; }
        CHECK(threw);
    }

    // Legacy ANSI file: 'µ' as the single byte 0xB5.
    const std::string ansi = "Version 4\nSYMBOL cap 0 0 R0\nSYMATTR InstName C9\nSYMATTR Value 22\xB5\n";
    CHECK(decode_asc_bytes(ansi).source_encoding == TextEncoding::Windows1252);
    const CircuitGraph g = parse_asc(ansi);
    CHECK(g.find_component("C9") && g.find_component("C9")->value == "22\xC2\xB5");
    // Plain UTF-8 stays as is.
    CHECK(decode_asc_bytes(asc_utf8).source_encoding == TextEncoding::Utf8);
}

// ---------------------------------------------------------------------------
// Phase 6C: what student schematics contain besides the basics
// ---------------------------------------------------------------------------
void test_student_schematics() {
    // Ground aliases and letter case name one net; NC is not a net.
    const CircuitGraph g = parse_asc(test_asc::AscBuilder{}
                                         .part("res", "R1", "1k", {"vcc", "0"})
                                         .part("res", "R2", "1k", {"VCC", "GND"})
                                         .part("res", "R3", "1k", {"Vcc", "AGND"})
                                         .part("res", "R4", "1k", {"NC", "DGND"})
                                         .part("res", "R5", "1k", {"NC", "com"})
                                         .line("TEXT 0 900 Left 2 !.dc V1 0 5 0.1\\n.ac dec 10 1 1Meg")
                                         .line("TEXT 0 932 Left 2 !.options reltol=1e-4")
                                         .line("WIRE 5000 3000 5100 3000")
                                         .str());
    dump_warnings(g);
    CHECK(net_is(g, "VCC", {{"R1", 1}, {"R2", 1}, {"R3", 1}}));
    CHECK(net_of_pin_is(g, "R1", "B", {{"R1", 2}, {"R2", 2}, {"R3", 2}, {"R4", 2}, {"R5", 2}}));
    CHECK(g.net_of("R4", "A") != g.net_of("R5", "A"));  // two open pins, not joined
    CHECK(has_warning_containing(g, "AGND"));           // merging two grounds is worth a word

    // A designator used twice: both parts survive.
    const CircuitGraph twice = parse_asc(
        test_asc::AscBuilder{}.part("res", "R1", "1k", {"A", "B"}).part("res", "R1", "2k", {"B", "C"}).str());
    CHECK(twice.components.size() == 2 && twice.find_component("R1") != nullptr);
    CHECK(!twice.warnings.empty());

    // PNP / PMOS .asy files have the collector / drain at the top; mirrored
    // with M180 the emitter / source is. Both must bind by name.
    for (const char* orient : {"R0", "M180"}) {
        const CircuitGraph t = parse_asc(test_asc::AscBuilder{}
                                             .part("pnp", "Q1", "2N3906", {"NC1", "NB", "NE"}, orient)
                                             .part("pmos", "M1", "BS250", {"ND", "NG", "NS"}, orient)
                                             .str());
        CHECK(t.net_of("Q1", "C") == "NC1" && t.net_of("Q1", "B") == "NB" && t.net_of("Q1", "E") == "NE");
        CHECK(t.net_of("M1", "D") == "ND" && t.net_of("M1", "G") == "NG" && t.net_of("M1", "S") == "NS");
    }

    // Folders and missing files are errors with a message, not crashes.
    for (const auto& bad : {std::filesystem::temp_directory_path(), std::filesystem::path{"no_such_file.asc"}}) {
        bool threw = false;
        try { (void)parse_asc_file(bad); } catch (const AscError& e) { threw = std::string{e.what()}.size() > 5; }
        CHECK(threw);
    }
}

void test_part_names() {
    using pcb::spice::identify_part;
    using F = pcb::spice::PartFamily;
    const std::pair<const char*, F> kCases[] = {
        {"NE555", F::Timer555},        {"LM555CN", F::Timer555},       {"TLC555", F::Timer555},
        {"4N25", F::Optocoupler6},     {"PC817", F::Optocoupler4},     {"PC817C", F::Optocoupler4},
        {"7805", F::RegulatorPositive}, {"LM7812CT", F::RegulatorPositive}, {"7815", F::RegulatorPositive},
        {"7905", F::RegulatorNegative}, {"LM7912", F::RegulatorNegative},
        {"LM317", F::RegulatorAdjustable}, {"LM317T", F::RegulatorAdjustable},
        {"78L05", F::Regulator78L},    {"79L12", F::Regulator79L},
        {"LM393", F::ComparatorDual},  {"LM339N", F::ComparatorQuad},  {"LM311", F::ComparatorSingle},
        {"potentiometer", F::Potentiometer}, {"xtal", F::Crystal},     {"crystal", F::Crystal},
        // Plain values and other parts must not match.
        {"10k", F::None}, {"100n", F::None}, {"", F::None}, {"4k7", F::None}, {"1Meg", F::None},
        {"TL072", F::None}, {"2N7000", F::None}, {"1N4148", F::None}, {"LM324", F::None},
    };
    for (const auto& [text, family] : kCases) {
        if (identify_part(text) != family) std::printf("  wrong family for '%s'\n", text);
        CHECK(identify_part(text) == family);
    }
}

}  // namespace

int main() {
    test_transforms();
    test_lexer();
    test_rc_filter();
    test_split_opamp();
    test_split_opamp_power_mismatch();
    test_flags_iopins_orientations();
    test_unknown_symbols_and_subckt();
    test_utf16_input();
    test_student_schematics();
    test_part_names();

    if (failures == 0) std::printf("spice_parser_test: all checks passed\n");
    else std::printf("spice_parser_test: %d check(s) FAILED\n", failures);
    return failures == 0 ? 0 : 1;
}
