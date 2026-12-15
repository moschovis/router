// End-to-end tests: LTspice .asc (Phase 1 parser) -> THT footprint mapping
// with review lock (Phase 2B).
#include "asc_builder.hpp"
#include "footprint/component_mapper.hpp"
#include "spice/asc_parser.hpp"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <string_view>
#include <vector>

using pcb::footprint::ComponentMapper;
using pcb::footprint::ComponentOverride;
using pcb::footprint::MappedComponent;
using pcb::footprint::MappedDesign;
using pcb::footprint::OverrideMap;
using pcb::spice::CircuitGraph;
using pcb::spice::FootprintConfidence;
using pcb::spice::parse_asc;

static int failures = 0;
#define CHECK(cond)                                                              \
    do {                                                                         \
        if (!(cond)) { std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); ++failures; } \
    } while (0)

namespace {

const MappedComponent& comp(const MappedDesign& d, std::string_view ref) {
    const MappedComponent* m = d.find(ref);
    if (m == nullptr) {
        std::printf("FATAL: mapped component %.*s missing\n", static_cast<int>(ref.size()), ref.data());
        std::exit(1);
    }
    return *m;
}

/// Net name on a pad ("" if unbound).
std::string pad_net(const CircuitGraph& g, const MappedComponent& m, std::uint32_t pad) {
    const auto id = m.net_of_pad(pad);
    return id.valid() ? g.net(id).name : std::string{};
}

/// Pads 1..expected.size() carry exactly these nets ("" = unbound).
bool pads_are(const CircuitGraph& g, const MappedComponent& m, const std::vector<std::string>& expected) {
    bool ok = m.footprint.has_value() && m.footprint->pads.size() == expected.size();
    for (std::size_t i = 0; i < expected.size(); ++i) {
        const std::string got = pad_net(g, m, static_cast<std::uint32_t>(i + 1));
        if (got != expected[i]) {
            std::printf("  %s pad %zu: expected '%s', got '%s'\n", m.ref.c_str(), i + 1, expected[i].c_str(),
                        got.c_str());
            ok = false;
        }
    }
    return ok;
}

bool has_warning(const MappedDesign& d, std::string_view ref, std::string_view needle) {
    return std::ranges::any_of(d.warnings, [&](const auto& w) {
        return w.ref == ref && w.message.find(needle) != std::string::npos;
    });
}

void dump(const MappedDesign& d) {
    for (const auto& w : d.warnings) std::printf("  map warning [%s] %s\n", w.ref.c_str(), w.message.c_str());
}

// Split dual op-amp: U1A = non-inverting gain stage (R1/R2), U1B = buffer,
// Q1 = emitter follower into R4, D1 clamps OUT (cathode on OUT), C2 decouples
// VCC, C1 filters IN. Dual supply V1 (VCC) / V2 (VEE).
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

// a) + b) Initial mapping: only U1 and Q1 need review.
void test_initial_mapping() {
    const CircuitGraph g = parse_asc(kAmp);
    CHECK(g.warnings.empty());
    CHECK(g.components.size() == 11);  // 12 symbols, U1A+U1B -> U1

    const MappedDesign d = ComponentMapper{}.map(g);
    dump(d);
    CHECK(d.components.size() == 12);  // + generated I/O header

    // Review lock.
    CHECK(d.has_unconfirmed_components());
    CHECK((d.unconfirmed_refs() == std::vector<std::string>{"U1", "Q1"}));
    for (const char* ref : {"V1", "V2", "R1", "R2", "R3", "R4", "D1", "C1", "C2", "J1"})
        CHECK(comp(d, ref).confidence == FootprintConfidence::AutoMatched);

    // Suggestions.
    CHECK(comp(d, "R1").footprint_id == "Resistor_Axial_P7.62mm");
    CHECK(comp(d, "C1").footprint_id == "Cap_Radial_P2.54mm");
    CHECK(comp(d, "C2").footprint_id == "Cap_Electrolytic_P2.54mm");
    CHECK(comp(d, "D1").footprint_id == "Diode_Axial_P7.62mm");
    CHECK(comp(d, "Q1").footprint_id == "TO-92_Inline_P2.54mm");
    CHECK(comp(d, "U1").footprint_id == "DIP-8");
    CHECK(comp(d, "V1").footprint_id == "PinHeader_1x02_P2.54mm");

    // Diode bound BY NAME: Phase 1 has A = pin 1, K = pin 2, but KiCad pad 1
    // (square) is the cathode.
    const MappedComponent& d1 = comp(d, "D1");
    CHECK(g.find_component("D1")->pins.at(0).name == "A");
    CHECK(pads_are(g, d1, {"OUT", "0"}));
    CHECK(d1.pin_to_pad.at("K") == 1 && d1.pin_to_pad.at("A") == 2);
    CHECK(d1.footprint->find_pad(1)->is_pin1_square && d1.footprint->find_pad(1)->name == "K");

    // Polarized cap: + on pad 1 (square).
    CHECK(pads_are(g, comp(d, "C2"), {"VCC", "0"}));
    CHECK(comp(d, "C2").footprint->find_pad(1)->name == "+");

    // Transistor default order 1=E, 2=B, 3=C.
    CHECK(pads_are(g, comp(d, "Q1"), {"OUT", "BASE", "VCC"}));

    // Power headers: pad 1 = +, pad 2 = −, on the board edge.
    CHECK(pads_are(g, comp(d, "V1"), {"VCC", "0"}));
    CHECK(pads_are(g, comp(d, "V2"), {"0", "VEE"}));
    CHECK(comp(d, "V1").is_perimeter_anchored && comp(d, "V2").is_perimeter_anchored);
    CHECK(comp(d, "V1").pad_labels.at(1) == "VCC");

    // I/O: VCC is already on V1's header, so only IN and OUT get a new header.
    const MappedComponent& j1 = comp(d, "J1");
    CHECK(j1.is_generated_io_header && j1.is_perimeter_anchored);
    CHECK(j1.footprint_id == "PinHeader_1x02_P2.54mm");
    CHECK(pads_are(g, j1, {"IN", "OUT"}));
    CHECK(j1.silkscreen_label == "J1: IN/OUT");
    CHECK(j1.pad_labels.at(1) == "IN" && j1.pad_labels.at(2) == "OUT");

    CHECK(!comp(d, "R1").is_perimeter_anchored && !comp(d, "U1").is_perimeter_anchored);
}

// c) Confirm U1 and Q1: lock released; exact DIP-8 pinout; labels.
void test_confirmed_mapping() {
    const CircuitGraph g = parse_asc(kAmp);
    OverrideMap ov;
    ov["U1"] = ComponentOverride{};                 // accept the DIP-8 suggestion
    ov["q1"] = ComponentOverride{"TO-92_Inline_P2.54mm", {}};  // case-insensitive ref
    const MappedDesign d = ComponentMapper{}.map(g, ov);
    dump(d);

    CHECK(!d.has_unconfirmed_components());
    CHECK(d.unconfirmed_refs().empty());

    // TL072 / LM358: 1=OutA 2=In-A 3=In+A 4=V- 5=In+B 6=In-B 7=OutB 8=V+.
    const MappedComponent& u1 = comp(d, "U1");
    CHECK(u1.is_confirmed_by_override && u1.confidence == FootprintConfidence::AutoMatched);
    CHECK(pads_are(g, u1, {"MID", "FB", "IN", "VEE", "MID", "BUF", "BUF", "VCC"}));
    // Both units' supply pins collapse onto one physical pad each.
    CHECK(u1.pin_to_pad.at("A:V+") == 8 && u1.pin_to_pad.at("B:V+") == 8);
    CHECK(u1.pin_to_pad.at("A:V-") == 4 && u1.pin_to_pad.at("B:V-") == 4);
    CHECK(u1.pin_to_pad.size() == 10 && u1.pad_nets.size() == 8);
    CHECK(u1.silkscreen_label == "U1: TL072");

    CHECK(comp(d, "Q1").is_confirmed_by_override);
    CHECK(pads_are(g, comp(d, "Q1"), {"OUT", "BASE", "VCC"}));

    // Silkscreen.
    CHECK(comp(d, "R1").silkscreen_label == "R1: 10k");
    CHECK(comp(d, "R3").silkscreen_label == "R3: 470");
    CHECK(comp(d, "C2").silkscreen_label == "C2: 100\xC2\xB5");
    CHECK(comp(d, "V1").silkscreen_label == "V1: 12");
    CHECK(pcb::footprint::make_silkscreen_label("TP1", "") == "TP1");

    // Perimeter flags: power and I/O headers only.
    for (const MappedComponent& m : d.components) {
        const bool header = m.ref == "V1" || m.ref == "V2" || m.ref == "J1";
        CHECK(m.is_perimeter_anchored == header);
    }

    // Every pin of every schematic component landed on exactly one pad.
    for (const auto& c : g.components) {
        const MappedComponent& m = comp(d, c.ref);
        for (const auto& p : c.pins) {
            const auto it = m.pin_to_pad.find(pcb::footprint::pin_key(p));
            CHECK(it != m.pin_to_pad.end() && m.net_of_pad(it->second) == p.net);
        }
    }
}

// d) Single op-amps, transistor pin-order overrides, unknown symbols, I/O split.
void test_single_opamp_overrides_unknown() {
    constexpr std::string_view kAsc = R"(Version 4
FLAG -32 80 P
FLAG -32 48 N
FLAG 0 32 VCC
FLAG 0 96 VEE
FLAG 32 64 O
FLAG 168 80 P
FLAG 168 48 N2
FLAG 232 64 O2
FLAG 516 0 O
FLAG 516 64 0
FLAG 664 0 VCC
FLAG 600 48 O2
FLAG 664 96 E
SYMBOL Opamps\UniversalOpamp2 0 0 R0
SYMATTR InstName U2
SYMATTR Value TL071
SYMBOL Opamps\opamp 200 0 R0
SYMATTR InstName U3
SYMBOL mychip 400 400 R0
SYMATTR InstName X1
SYMATTR Value mychip
SYMBOL LED 500 0 R0
SYMATTR InstName D2
SYMBOL npn 600 0 R0
SYMATTR InstName Q2
SYMATTR Value BC547
)";
    const CircuitGraph g = parse_asc(kAsc);
    const MappedDesign d0 = ComponentMapper{}.map(g);
    dump(d0);

    // LM741 / TL071: 2=In- 3=In+ 4=V- 6=Out 7=V+, pads 1/5/8 unbound.
    CHECK(pads_are(g, comp(d0, "U2"), {"", "N", "P", "VEE", "", "O", "VCC", ""}));
    CHECK(comp(d0, "U2").confidence == FootprintConfidence::NeedsReview);
    // 3-pin "opamp": same pads, no supply, with a warning.
    CHECK(pads_are(g, comp(d0, "U3"), {"", "N2", "P", "", "", "O2", "", ""}));
    CHECK(has_warning(d0, "U3", "no supply pins"));
    // LED by name: K -> pad 1.
    CHECK(comp(d0, "D2").footprint_id == "LED_5mm_P2.54mm");
    CHECK(pads_are(g, comp(d0, "D2"), {"0", "O"}));
    CHECK(comp(d0, "D2").silkscreen_label == "D2");
    // Unknown symbol: unresolved, flagged, no crash.
    const MappedComponent& x1 = comp(d0, "X1");
    CHECK(!x1.is_resolved() && x1.footprint_id.empty() && x1.pad_nets.empty());
    CHECK(x1.confidence == FootprintConfidence::NeedsReview);
    CHECK(has_warning(d0, "X1", "no known pins"));
    CHECK((d0.unconfirmed_refs() == std::vector<std::string>{"U2", "U3", "X1", "Q2"}));
    CHECK(d0.find("J1") == nullptr);  // no IOPINs

    // BC547 is C-B-E, not the default E-B-C: known by part number since
    // Phase 6C. An explicit full order is still accepted.
    CHECK(pads_are(g, comp(d0, "Q2"), {"VCC", "O2", "E"}));
    OverrideMap ov;
    ov["U2"] = {};
    ov["U3"] = {};
    ov["X1"] = ComponentOverride{"DIP-8", {}};
    ov["Q2"] = ComponentOverride{std::nullopt, {{"C", 1}, {"B", 2}, {"E", 3}}};
    const MappedDesign d1 = ComponentMapper{}.map(g, ov);
    dump(d1);
    // Phase 6B zero-pin guard: X1 has no pins (no .asy), so even with a
    // footprint override it stays locked — a floating IC must never pass.
    CHECK((d1.unconfirmed_refs() == std::vector<std::string>{"X1"}));
    CHECK(pads_are(g, comp(d1, "Q2"), {"VCC", "O2", "E"}));
    CHECK(comp(d1, "Q2").pin_to_pad.at("C") == 1);
    CHECK(comp(d1, "X1").is_resolved() && comp(d1, "X1").footprint_id == "DIP-8");
    CHECK(comp(d1, "X1").pad_nets.empty());
    CHECK(has_warning(d1, "X1", "left unconnected"));
    CHECK(has_warning(d1, "X1", "IC X1 has 0 mapped pins (symbol .asy missing or unmapped)"));

    // Bad overrides keep the lock: partial map shorts pad 1, unknown footprint,
    // unknown pin, unknown ref.
    OverrideMap bad;
    bad["Q2"] = ComponentOverride{std::nullopt, {{"C", 3}}};  // E is still on pad 3
    bad["X1"] = ComponentOverride{"DIP-99", {}};
    bad["U2"] = ComponentOverride{std::nullopt, {{"Vcc", 8}}};
    bad["R99"] = {};
    const MappedDesign d2 = ComponentMapper{}.map(g, bad);
    CHECK(d2.has_unconfirmed_components());
    CHECK(comp(d2, "Q2").confidence == FootprintConfidence::NeedsReview);
    CHECK(has_warning(d2, "Q2", "would join nets"));
    CHECK(comp(d2, "X1").confidence == FootprintConfidence::NeedsReview && !comp(d2, "X1").is_resolved());
    CHECK(has_warning(d2, "X1", "unknown footprint 'DIP-99'"));
    CHECK(comp(d2, "U2").confidence == FootprintConfidence::NeedsReview);
    CHECK(has_warning(d2, "U2", "unknown pin 'Vcc'"));
    CHECK(has_warning(d2, "R99", "ignored"));
    // U3 has no override here, the other three were rejected: all four stay locked.
    CHECK((d2.unconfirmed_refs() == std::vector<std::string>{"U2", "U3", "X1", "Q2"}));
    CHECK(comp(d2, "D2").confidence == FootprintConfidence::AutoMatched);
}

// d) Ten I/O nets: headers split at 8 pins, deterministic order and refs.
void test_io_header_split() {
    std::string asc = "Version 4\n";
    for (int k = 0; k < 5; ++k) {
        const int x = k * 200 + 16;
        const std::string a = "S" + std::to_string(2 * k + 1), b = "S" + std::to_string(2 * k + 2);
        asc += "FLAG " + std::to_string(x) + " 16 " + a + "\nIOPIN " + std::to_string(x) + " 16 BiDir\n";
        asc += "FLAG " + std::to_string(x) + " 96 " + b + "\nIOPIN " + std::to_string(x) + " 96 BiDir\n";
        asc += "SYMBOL res " + std::to_string(k * 200) + " 0 R0\nSYMATTR InstName R" + std::to_string(k + 1) +
               "\nSYMATTR Value 1k\n";
    }
    const CircuitGraph g = parse_asc(asc);
    CHECK(g.external_ports.size() == 10);
    const MappedDesign d = ComponentMapper{}.map(g);
    CHECK(!d.has_unconfirmed_components());
    CHECK(d.components.size() == 7);
    const MappedComponent& j1 = comp(d, "J1");
    const MappedComponent& j2 = comp(d, "J2");
    CHECK(j1.footprint_id == "PinHeader_1x08_P2.54mm" && j2.footprint_id == "PinHeader_1x02_P2.54mm");
    CHECK(pads_are(g, j1, {"S1", "S2", "S3", "S4", "S5", "S6", "S7", "S8"}));
    CHECK(pads_are(g, j2, {"S9", "S10"}));
    CHECK(j2.silkscreen_label == "J2: S9/S10");
    CHECK(j1.is_perimeter_anchored && j2.is_perimeter_anchored);
    CHECK(j1.confidence == FootprintConfidence::AutoMatched);

    // Deterministic: same input, same output.
    const MappedDesign again = ComponentMapper{}.map(g);
    CHECK(again.components.size() == d.components.size());
    for (std::size_t i = 0; i < d.components.size(); ++i) {
        CHECK(again.components[i].ref == d.components[i].ref);
        CHECK(again.components[i].pad_nets == d.components[i].pad_nets);
    }
}

/// One universal op-amp U1 with the given Value, all five pins on named nets.
std::string one_opamp(std::string_view value) {
    return "Version 4\nFLAG -32 80 P\nFLAG -32 48 N\nFLAG 0 32 VCC\nFLAG 0 96 VEE\nFLAG 32 64 O\n"
           "SYMBOL Opamps\\UniversalOpamp2 0 0 R0\nSYMATTR InstName U1\nSYMATTR Value " +
           std::string{value} + "\n";
}

/// An IC U1 with one pin per name; pin k is on net "N_<name>".
CircuitGraph named_ic(std::string_view symbol, std::string_view value, const std::vector<std::string>& names) {
    CircuitGraph g;
    pcb::spice::SpiceComponent c;
    c.ref = "U1";
    c.symbol = symbol;
    c.value = value;
    c.category = pcb::spice::ComponentCategory::IC;
    for (std::size_t k = 0; k < names.size(); ++k) {
        const pcb::spice::NetId net{static_cast<std::uint32_t>(k)};
        pcb::spice::LogicalNet n;
        n.id = net;
        n.name = "N_" + names[k];
        g.nets.push_back(n);
        pcb::spice::SpicePin p;
        p.name = names[k];
        p.index = static_cast<std::uint32_t>(k + 1);
        p.net = net;
        p.net_name = n.name;
        c.pins.push_back(p);
    }
    g.components.push_back(c);
    return g;
}

// e) Instrumentation amps: AD623 pinout, RG / REF warnings, package overrides.
void test_instrumentation_amps() {
    // Drawn as a universal op-amp: five pads bound, RG and REF reported.
    const CircuitGraph g = parse_asc(one_opamp("AD623"));
    const MappedDesign d = ComponentMapper{}.map(g);
    dump(d);
    CHECK(comp(d, "U1").footprint_id == "DIP-8");
    CHECK(pads_are(g, comp(d, "U1"), {"", "N", "P", "VEE", "", "O", "VCC", ""}));
    CHECK(comp(d, "U1").confidence == FootprintConfidence::NeedsReview);
    CHECK(has_warning(d, "U1", "RG (pads 1, 8)") && has_warning(d, "U1", "REF (pad 5)"));
    CHECK(has_warning(d, "U1", "gain = 1 ") && has_warning(d, "U1", "100k/(G-1)"));
    // The open-RG gain is 5, not 1, for the AD627 and INA126.
    CHECK(has_warning(ComponentMapper{}.map(parse_asc(one_opamp("ad627anz"))), "U1", "gain = 5 "));

    // SOIC-8 is accepted with the same pads; DIP-14 is refused.
    OverrideMap ov;
    ov["U1"] = ComponentOverride{"SOIC-8", {}};
    const MappedDesign soic = ComponentMapper{}.map(g, ov);
    CHECK(!soic.has_unconfirmed_components() && comp(soic, "U1").footprint_id == "SOIC-8");
    CHECK(pads_are(g, comp(soic, "U1"), {"", "N", "P", "VEE", "", "O", "VCC", ""}));
    ov["U1"] = ComponentOverride{"DIP-14", {}};
    const MappedDesign dip14 = ComponentMapper{}.map(g, ov);
    CHECK(dip14.has_unconfirmed_components() && has_warning(dip14, "U1", "need an 8-pin package"));

    // Real INA symbols: bound by name, in any pin order and spelling.
    const CircuitGraph a = named_ic("AD623", "AD623ANZ", {"+IN", "-IN", "REF", "OUT", "+RG", "-RG", "+VS", "-VS"});
    const MappedDesign da = ComponentMapper{}.map(a);
    CHECK(pads_are(a, comp(da, "U1"), {"N_-RG", "N_-IN", "N_+IN", "N_-VS", "N_REF", "N_OUT", "N_+VS", "N_+RG"}));
    CHECK(da.warnings.empty());
    const CircuitGraph b = named_ic("ti\\INA128", "", {"Vo", "V+", "V-", "Vin+", "Vin-", "Ref", "RG2", "RG1"});
    const MappedDesign db = ComponentMapper{}.map(b);
    CHECK(pads_are(b, comp(db, "U1"), {"N_RG1", "N_Vin-", "N_Vin+", "N_V-", "N_Ref", "N_Vo", "N_V+", "N_RG2"}));
    CHECK(db.warnings.empty());

    // AD8221 / AD8226: inputs on 1 and 4, RG on 2 and 3, not the AD620 pinout.
    const CircuitGraph e = named_ic("AD8221", "", {"IN-", "RG1", "RG2", "IN+", "VEE", "REF", "OUT", "VCC"});
    const MappedDesign de = ComponentMapper{}.map(e);
    CHECK(pads_are(e, comp(de, "U1"), {"N_IN-", "N_RG1", "N_RG2", "N_IN+", "N_VEE", "N_REF", "N_OUT", "N_VCC"}));
    CHECK(has_warning(de, "U1", "SOIC-8 / MSOP only"));
    const CircuitGraph f = parse_asc(one_opamp("AD8226ARZ"));  // drawn as an op-amp
    const MappedDesign df = ComponentMapper{}.map(f);
    CHECK(pads_are(f, comp(df, "U1"), {"N", "", "", "P", "VEE", "", "O", "VCC"}));
    CHECK(has_warning(df, "U1", "RG (pads 2, 3)") && has_warning(df, "U1", "REF (pad 6)"));

    // An unknown pin name falls back to the generic IC, with a note.
    const MappedDesign du = ComponentMapper{}.map(named_ic("INA333", "INA333", {"IN+", "IN-", "FOO"}));
    CHECK(has_warning(du, "U1", "unknown pin name 'FOO'") && has_warning(du, "U1", "unrecognized IC pinout"));
}

// e) TLC / TLV part numbers select the single, dual or quad pinout.
void test_tlc_packages() {
    const std::vector<std::string> single{"", "N", "P", "VEE", "", "O", "VCC", ""};
    const std::vector<std::string> dual{"O", "N", "P", "VEE", "", "", "", "VCC"};
    const std::vector<std::string> quad{"O", "N", "P", "VCC", "", "", "", "", "", "", "VEE", "", "", ""};
    const struct {
        const char* value;
        const char* footprint;
        const std::vector<std::string>& pads;
    } kCases[] = {
        {"OP177", "DIP-8", single},    {"TLC081", "DIP-8", single},     {"TLC2652", "DIP-8", single},
        {"TLC272", "DIP-8", dual},     {"TLC27L2CP", "DIP-8", dual},    {"TLV2372", "DIP-8", dual},
        {"TLC2274", "DIP-14", quad},   {"TLC2274ACN", "DIP-14", quad},  {"TLC27L4", "DIP-14", quad},
        {"TLC27L4CN", "DIP-14", quad}, {"TLC2254", "DIP-14", quad},     {"tlc084", "DIP-14", quad},
        {"LT1013CN8", "DIP-8", dual},  {"AD822AN", "DIP-8", dual},      {"LF353", "DIP-8", dual},
        {"OPA2134PA", "DIP-8", dual},  {"OPA227P", "DIP-8", single},    {"OPA277", "DIP-8", single},
        {"OPA4134", "DIP-14", quad},   {"LT1014", "DIP-14", quad},      {"LF347N", "DIP-14", quad},
    };
    for (const auto& k : kCases) {
        const CircuitGraph g = parse_asc(one_opamp(k.value));
        const MappedDesign d = ComponentMapper{}.map(g);
        const bool ok = comp(d, "U1").footprint_id == k.footprint && pads_are(g, comp(d, "U1"), k.pads);
        if (!ok) std::printf("  wrong package or pinout for %s\n", k.value);
        CHECK(ok);
        CHECK(!has_warning(d, "U1", "could not be determined"));
        // Unused units: the note says how to terminate them.
        CHECK(has_warning(d, "U1", "follower (OUT to In-") == (&k.pads != &single));
    }

    // The number does not tell the package: say so instead of guessing silently.
    for (const char* value : {"TLC", "TLV2460"})
        CHECK(has_warning(ComponentMapper{}.map(parse_asc(one_opamp(value))), "U1",
                          "package (single/dual/quad) could not be determined"));
}

/// Maps a one-part schematic.
struct OnePart {
    CircuitGraph graph;
    MappedDesign design;
};
OnePart one_part(const std::string& symbol, const std::string& ref, const std::string& value,
                 const std::vector<std::string>& nets, const std::string& orient = "R0") {
    OnePart r{parse_asc(test_asc::AscBuilder{}.part(symbol, ref, value, nets, orient).str()), {}};
    r.design = ComponentMapper{}.map(r.graph);
    return r;
}

// f) Phase 6C: every stock symbol a student is likely to use, pad by pad.
void test_student_parts() {
    const std::string to92 = "TO-92_Inline_P2.54mm", to220 = "TO-220_Vertical_P2.54mm";
    const struct {
        const char* symbol;
        const char* ref;
        const char* value;
        std::vector<std::string> nets;  // in symbol pin order (see asc_builder.hpp)
        std::string footprint;
        std::vector<std::string> pads;
        const char* orient = "R0";
    } kCases[] = {
        {"res2", "R1", "1k", {"A", "B"}, "Resistor_Axial_P7.62mm", {"A", "B"}},
        {"ind2", "L1", "1m", {"A", "B"}, "Inductor_Axial_P10.16mm", {"A", "B"}},
        {"schottky", "D1", "1N5819", {"AN", "CA"}, "Diode_Axial_P7.62mm", {"CA", "AN"}},
        {"varactor", "D2", "MV2201", {"AN", "CA"}, "Diode_Axial_P7.62mm", {"CA", "AN"}},
        {"pot", "U9", "", {"E1", "E2", "W"}, "Potentiometer_Trimmer_P2.54mm", {"E1", "W", "E2"}},
        {"Misc\\xtal", "C1", "", {"A", "B"}, "Crystal_HC49_P5.08mm", {"A", "B"}},
        {"bv", "B1", "V=1", {"P", "N"}, "PinHeader_1x02_P2.54mm", {"P", "N"}},
        {"bi", "B2", "I=1", {"P", "N"}, "PinHeader_1x02_P2.54mm", {"P", "N"}},
        {"sw", "S1", "SW", {"A", "B", "C", "D"}, "PinHeader_1x04_P2.54mm", {"A", "B", "C", "D"}},
        // Transistors: E-B-C / S-G-D in TO-92, C-B-E for BC types, B-C-E and
        // G-D-S in TO-220; the same when the PNP / PMOS is drawn upside down.
        {"npn2", "Q1", "2N3904", {"C", "B", "E"}, to92, {"E", "B", "C"}},
        {"pnp2", "Q2", "2N3906", {"C", "B", "E"}, to92, {"E", "B", "C"}, "M180"},
        {"npn", "Q3", "BC337", {"C", "B", "E"}, to92, {"C", "B", "E"}},
        {"pnp", "Q4", "BC557B", {"C", "B", "E"}, to92, {"C", "B", "E"}, "M180"},
        {"npn", "Q5", "TIP31C", {"C", "B", "E"}, to220, {"B", "C", "E"}},
        {"nmos", "M1", "2N7000", {"D", "G", "S"}, to92, {"S", "G", "D"}},
        {"pmos", "M2", "", {"D", "G", "S"}, to92, {"S", "G", "D"}, "M180"},
        {"nmos", "M3", "IRFZ44N", {"D", "G", "S"}, to220, {"G", "D", "S"}},
        {"nmos4", "M4", "", {"D", "G", "S", "S"}, to92, {"S", "G", "D"}},
        {"pmos4", "M5", "", {"D", "G", "S", "VDD"}, to92, {"S", "G", "D"}},
        {"njf", "J1", "2N3819", {"D", "G", "S"}, to92, {"S", "G", "D"}},
        {"pjf", "J2", "2N5460", {"D", "G", "S"}, to92, {"S", "G", "D"}},
        {"Misc\\NE555", "U1", "", {"1", "2", "3", "4", "5", "6", "7", "8"}, "DIP-8",
         {"1", "2", "3", "4", "5", "6", "7", "8"}},
        {"Optos\\4N25", "U2", "", {"A", "K", "C", "E", "B"}, "DIP-6", {"A", "K", "", "E", "C", "B"}},
        {"Optos\\PC817A", "U3", "", {"A", "K", "C", "E"}, "DIP-4", {"A", "K", "E", "C"}},
        {"7805", "U4", "7805", {"I", "G", "O"}, to220, {"I", "G", "O"}},
        {"7812", "U5", "", {"I", "G", "O"}, to220, {"I", "G", "O"}},
        {"7815", "U6", "LM7815CT", {"I", "G", "O"}, to220, {"I", "G", "O"}},
        {"7905", "U7", "7905", {"I", "G", "O"}, to220, {"G", "I", "O"}},
        {"7912", "U8", "", {"I", "G", "O"}, to220, {"G", "I", "O"}},
        {"LM317", "U10", "LM317", {"I", "ADJ", "O"}, to220, {"ADJ", "O", "I"}},
        {"Opamps\\opamp2", "U11", "LM393", {"P", "N", "VCC", "0", "O"}, "DIP-8",
         {"O", "N", "P", "0", "", "", "", "VCC"}},
        {"Opamps\\opamp2", "U12", "LM339", {"P", "N", "VCC", "0", "O"}, "DIP-14",
         {"O", "", "VCC", "", "", "N", "P", "", "", "", "", "0", "", ""}},
    };
    for (const auto& k : kCases) {
        const OnePart r = one_part(k.symbol, k.ref, k.value, k.nets, k.orient);
        const MappedComponent& m = comp(r.design, k.ref);
        const bool ok = m.footprint_id == k.footprint && pads_are(r.graph, m, k.pads);
        if (!ok) {
            std::printf("  %s %s: got footprint '%s'\n", k.symbol, k.value, m.footprint_id.c_str());
            dump(r.design);
        }
        CHECK(ok);
    }

    // A bulk pin wired away from the source cannot be built: say so, but do
    // not block the part.
    const OnePart bulk = one_part("pmos4", "M5", "", {"D", "G", "S", "VDD"});
    CHECK(has_warning(bulk.design, "M5", "bulk"));
    CHECK(!has_warning(one_part("nmos4", "M4", "", {"D", "G", "S", "S"}).design, "M4", "bulk"));
    OverrideMap ov;
    ov["M5"] = ComponentOverride{"TO-220_Vertical_P2.54mm", {}};  // other package, other lead order
    const MappedDesign power = ComponentMapper{}.map(bulk.graph, ov);
    CHECK(!power.has_unconfirmed_components() && pads_are(bulk.graph, comp(power, "M5"), {"G", "D", "S"}));

    // The 78L05 is wired the other way round from the 7805.
    const OnePart small = one_part("7805", "U1", "78L05", {"I", "G", "O"});
    CHECK(comp(small.design, "U1").footprint_id == to92);
    CHECK(pads_are(small.graph, comp(small.design, "U1"), {"O", "G", "I"}));
}

// g) ICs of unknown pinout: pad = numeric pin name, else SpiceOrder, else position.
void test_generic_ic() {
    CircuitGraph g = named_ic("74HC04", "", {"a", "b", "c"});
    const std::uint32_t orders[] = {1, 6, 8};
    for (std::size_t i = 0; i < 3; ++i) g.components[0].pins[i].spice_order = orders[i];
    MappedDesign d = ComponentMapper{}.map(g);
    CHECK(comp(d, "U1").footprint_id == "DIP-8");
    CHECK(pads_are(g, comp(d, "U1"), {"N_a", "", "", "", "", "N_b", "", "N_c"}));

    std::vector<std::string> names;
    for (int i = 16; i >= 1; --i) names.push_back(std::to_string(i));  // drawn in reverse order
    g = named_ic("MyChip", "", names);
    d = ComponentMapper{}.map(g);
    CHECK(comp(d, "U1").footprint_id == "DIP-16");
    CHECK(pad_net(g, comp(d, "U1"), 1) == "N_1" && pad_net(g, comp(d, "U1"), 16) == "N_16");

    names.clear();
    for (int i = 1; i <= 18; ++i) names.push_back("P" + std::to_string(i));
    g = named_ic("Bigger", "", names);
    d = ComponentMapper{}.map(g);
    CHECK(comp(d, "U1").footprint_id == "DIP-18" && pad_net(g, comp(d, "U1"), 18) == "N_P18");
    CHECK(comp(d, "U1").pin_to_pad.size() == 18);

    // The chosen SOIC keeps the same numbering.
    g = named_ic("Chip14", "", {"1", "2", "3", "4", "5", "6", "7", "8", "9", "10", "11", "12", "13", "14"});
    OverrideMap ov;
    ov["U1"] = ComponentOverride{"SOIC-14", {}};
    d = ComponentMapper{}.map(g, ov);
    CHECK(!d.has_unconfirmed_components() && pad_net(g, comp(d, "U1"), 14) == "N_14");
}

// f) LM386: LTspice's SpiceOrder is not the pad order; an op-amp symbol
//    renamed LM386 must not get the single op-amp's output pad.
void test_lm386() {
    const CircuitGraph a = named_ic("LM386", "LM386", {"inn", "inp", "byp", "g1", "g8", "out", "vs", "gnd"});
    const MappedDesign da = ComponentMapper{}.map(a);
    CHECK(comp(da, "U1").footprint_id == "DIP-8" && da.warnings.empty());
    CHECK(pads_are(a, comp(da, "U1"), {"N_g1", "N_inn", "N_inp", "N_gnd", "N_out", "N_vs", "N_byp", "N_g8"}));
    const CircuitGraph b = parse_asc(one_opamp("LM386N-1"));
    CHECK(pads_are(b, comp(ComponentMapper{}.map(b), "U1"), {"", "N", "P", "VEE", "O", "VCC", "", ""}));
}

// g) An op-amp whose package is not known is bound as a single, with a note.
void test_unknown_opamp_package() {
    const auto noted = [](const char* value) {
        return has_warning(ComponentMapper{}.map(parse_asc(one_opamp(value))), "U1", "not known");
    };
    CHECK(noted("AD8066") && noted("LT1366"));
    CHECK(!noted("LM741") && !noted("TL072") && !noted("LT1001") && !noted("OPA2134") && !noted(""));
}

// The value printed on the board: the part number, never only the package.
void test_printed_value() {
    const auto value = [](std::string_view symbol, std::string_view given) {
        return comp(ComponentMapper{}.map(named_ic(symbol, given, {"In+", "In-", "V+", "V-", "OUT"})), "U1").value;
    };
    CHECK(value("OpAmps\\OP177A", "") == "OP177A");
    CHECK(value("TLC2274", "") == "TLC2274");
    CHECK(value("Opamps\\opamp2", "TL072") == "TL072");
    CHECK(value("OpAmps\\UniversalOpAmp", "") == "OPAMP" && value("Opamps\\opamp", "") == "OPAMP");
    // A generic op-amp cannot be bought: say so.
    CHECK(has_warning(ComponentMapper{}.map(parse_asc(one_opamp(""))), "U1", "not a real part"));
    CHECK(!has_warning(ComponentMapper{}.map(parse_asc(one_opamp("LM741"))), "U1", "not a real part"));
}

// h) Part of a quad, supply pins wired on one unit only (any unit).
void test_partial_multi_unit() {
    for (const bool first : {true, false}) {
        const std::string vp1 = first ? "VCC" : "", vm1 = first ? "VEE" : "";
        const std::string vp2 = first ? "" : "VCC", vm2 = first ? "" : "VEE";
        const CircuitGraph g = parse_asc(test_asc::AscBuilder{}
                                             .part("Opamps\\opamp2", "U1A", "LM324", {"P1", "N1", vp1, vm1, "O1"})
                                             .part("Opamps\\opamp2", "U1B", "LM324", {"P2", "N2", vp2, vm2, "O2"})
                                             .part("Opamps\\opamp2", "U1C", "LM324", {"P3", "N3", "", "", "O3"})
                                             .str());
        const MappedDesign d = ComponentMapper{}.map(g);
        CHECK(comp(d, "U1").footprint_id == "DIP-14" && !has_warning(d, "U1", "would join"));
        CHECK(pads_are(g, comp(d, "U1"),
                       {"O1", "N1", "P1", "VCC", "P2", "N2", "O2", "O3", "N3", "P3", "VEE", "", "", ""}));
    }
}

}  // namespace

int main() {
    test_initial_mapping();
    test_confirmed_mapping();
    test_single_opamp_overrides_unknown();
    test_io_header_split();
    test_instrumentation_amps();
    test_tlc_packages();
    test_lm386();
    test_unknown_opamp_package();
    test_printed_value();
    test_student_parts();
    test_generic_ic();
    test_partial_multi_unit();

    if (failures == 0) std::printf("component_mapper_test: all checks passed\n");
    else std::printf("component_mapper_test: %d check(s) FAILED\n", failures);
    return failures == 0 ? 0 : 1;
}
