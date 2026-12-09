// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file smd_opamp_test.cpp
// @brief Phase 6B tests: SOIC-8 / SOIC-14 SMD op-amp packages through the
//        whole pipeline, .asy discovery fallback and the zero-pin IC guard.
//
//   1. SOIC-8 & SOIC-14 geometry: 1.27 mm pitch, 5.40 mm row span,
//      1.55 × 0.60 mm lands, drill 0, counter-clockwise numbering, and the
//      90° rotation swapping width / height; SMD lands are never grown by
//      LabDIY's min_pad_diameter.
//   2. End-to-end SOIC-8 amplifier (2 layers, FabHouse): parse -> override
//      U1 to SOIC-8 -> place -> route -> DRC with 0 violations; the five
//      active pins (2, 3, 4, 6, 7) are reached by F.Cu copper only (moving
//      that copper to B.Cu disconnects them: an SMD land is no through-hole);
//      the .kicad_pcb has `smd rect` lands with "F.Paste", the drill file
//      has no hit on U1, the rectangular aperture is on F_Cu.gbr only; and
//      LabDIY + SMD raises the "FabHouse rules are recommended" warning.
//   3. Quad op-amp TLC2274 (4 units, no .asy: op-amp name fallback) on
//      SOIC-14: all 14 pads bind to the JEDEC quad roles, the board routes
//      and passes the DRC; a single TLC2274 unit still uses the quad
//      pinout; an INA128 without .asy is a zero-pin IC that the mapper keeps
//      locked and the DRC fails as a floating IC.
//   4. 1-layer SMD: SOIC-8 lands are on B.Cu (layer 0), connect to the
//      bottom copper, pass the DRC, and export as B.Cu / B.Paste / B.Mask.
//   5. .asy discovery: a symbol in a sub-folder of the schematic's directory
//      (symbols/ti/INA128.asy) is found by parse_asc_file(); the op-amp part
//      name patterns accept TL072 / LM358 / ... and reject INA128, 10k, ...
//
// Units: LTspice schematic units (y down) in the .asc texts, board nm (y up)
// everywhere else. Every parse is hermetic (search_ltspice_libraries =
// false): the result must not depend on the LTspice installation.
#include "export/drill_writer.hpp"
#include "export/fabrication_exporter.hpp"
#include "export/kicad_pcb_writer.hpp"
#include "footprint/component_mapper.hpp"
#include "footprint/design_rules.hpp"
#include "footprint/footprint_db.hpp"
#include "placer/auto_placer.hpp"
#include "router/board_bridge.hpp"
#include "router/drc_checker.hpp"
#include "router/wire_jumper.hpp"
#include "spice/asc_parser.hpp"

#include <algorithm>
#include <array>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <map>
#include <set>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

using pcb::Box;
using pcb::Coord;
using pcb::LayerId;
using pcb::Point;
using pcb::footprint::ComponentMapper;
using pcb::footprint::ComponentOverride;
using pcb::footprint::DesignRules;
using pcb::footprint::FootprintDef;
using pcb::footprint::MappedDesign;
using pcb::footprint::OverrideMap;
using pcb::footprint::PadDef;
using pcb::footprint::RulePreset;
using pcb::placer::AutoPlacer;
using pcb::placer::PlacedBoard;
using pcb::placer::PlacerConfig;
using pcb::router::BoardBridge;
using pcb::router::DrcChecker;
using pcb::router::DrcReport;
using pcb::router::RoutePath;
using pcb::router::RoutingResult;

static int failures = 0;
#define CHECK(cond)                                                                                \
    do {                                                                                           \
        if (!(cond)) { std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); ++failures; }   \
    } while (0)

namespace {

constexpr Coord MM = 1'000'000;

/// Hermetic parse options (see file header).
pcb::spice::CircuitGraph parse(std::string_view asc) {
    pcb::spice::AscParseOptions o;
    o.search_ltspice_libraries = false;
    return pcb::spice::parse_asc(asc, o);
}

// Two single op-amps (same circuit as drc_checker_test's kTwoOpamps): a
// non-inverting stage U1 (mirrored, M180) into an inverting stage U2
// (rotated, R270). U1 is moved to SOIC-8 by an override.
//   U1 @ (400, 400) M180: In+ (368,320)  In- (368,352)  V+ (400,368)  V- (400,304)  OUT (432,336)
//   U2 @ (1000,400) R270: In+ (1080,432) In- (1048,432) V+ (1032,400) V- (1096,400) OUT (1064,368)
constexpr std::string_view kTwoOpamps = R"(Version 4
SHEET 1 1600 800
WIRE 368 320 304 320
WIRE 368 352 304 352
WIRE 400 368 400 432
WIRE 400 304 400 240
WIRE 432 336 496 336
WIRE 1080 432 1080 496
WIRE 1048 432 1048 496
WIRE 1032 400 968 400
WIRE 1096 400 1160 400
WIRE 1064 368 1064 304
FLAG 304 320 IN
IOPIN 304 320 In
FLAG 304 352 FB1
FLAG 400 432 VCC
IOPIN 400 432 BiDir
FLAG 400 240 VEE
IOPIN 400 240 BiDir
FLAG 496 336 MID
FLAG 1080 496 0
FLAG 1048 496 FB2
FLAG 968 400 VCC
FLAG 1160 400 VEE
FLAG 1064 304 OUT
IOPIN 1064 304 Out
FLAG 616 16 FB1
FLAG 616 96 0
FLAG 716 16 MID
FLAG 716 96 FB1
FLAG 816 16 MID
FLAG 816 96 FB2
FLAG 916 16 FB2
FLAG 916 96 OUT
SYMBOL Opamps\opamp2 400 400 M180
SYMATTR InstName U1
SYMATTR Value TL071
SYMBOL Opamps\opamp2 1000 400 R270
SYMATTR InstName U2
SYMATTR Value TL071
SYMBOL res 600 0 R0
SYMATTR InstName R1
SYMATTR Value 1k
SYMBOL res 700 0 R0
SYMATTR InstName R2
SYMATTR Value 10k
SYMBOL res 800 0 R0
SYMATTR InstName R3
SYMATTR Value 10k
SYMBOL res 900 0 R0
SYMATTR InstName R4
SYMATTR Value 22k
TEXT 0 600 Left 2 !.tran 10m
)";

/// U1 role -> net in kTwoOpamps, by single op-amp pad (3 In+, 2 In-, 7 V+, 4 V-, 6 OUT).
const std::map<std::uint32_t, std::string> kU1Nets = {{3, "IN"}, {2, "FB1"}, {7, "VCC"}, {4, "VEE"}, {6, "MID"}};

/// A quad TLC2274 drawn as four units U1A..U1D of a symbol with no .asy
/// anywhere ("TLC2274"): the parser's op-amp name fallback must give each
/// unit the opamp2 pins. Unit k (k = 1..4, letters A..D) at x = 400k, y = 0,
/// R0: In+ (x−32, 80), In- (x−32, 48), V+ (x, 32), V- (x, 96), OUT (x+32, 64)
/// — connected by FLAGs on the pins. Each unit is a non-inverting stage:
/// Rf<k> from O<k> to N<k>, Rg<k> from N<k> to ground; P<k>, O<k>, VCC, VEE
/// and 0 are brought out by IOPINs (headers). An INA128 (X/U symbol without
/// .asy, no op-amp name) is appended when `with_ina` is set.
std::string quad_asc(bool with_ina) {
    std::string s = "Version 4\nSHEET 1 2400 1000\n";
    const char letters[4] = {'A', 'B', 'C', 'D'};
    for (int k = 1; k <= 4; ++k) {
        const int x = 400 * k;
        const std::string n = std::to_string(k);
        const auto flag = [&](int fx, int fy, const std::string& name) {
            s += "FLAG " + std::to_string(fx) + " " + std::to_string(fy) + " " + name + "\n";
        };
        flag(x - 32, 80, "P" + n);
        s += "IOPIN " + std::to_string(x - 32) + " 80 In\n";
        flag(x - 32, 48, "N" + n);
        flag(x, 32, "VCC");
        flag(x, 96, "VEE");
        flag(x + 32, 64, "O" + n);
        s += "IOPIN " + std::to_string(x + 32) + " 64 Out\n";
        // Rf at (x, 400): A (x+16, 416), B (x+16, 496); Rg at (x+100, 400).
        flag(x + 16, 416, "O" + n);
        flag(x + 16, 496, "N" + n);
        flag(x + 116, 416, "N" + n);
        flag(x + 116, 496, "0");
        s += "SYMBOL TLC2274 " + std::to_string(x) + " 0 R0\nSYMATTR InstName U1" + letters[k - 1] +
             "\nSYMATTR Value TLC2274\n";
        s += "SYMBOL res " + std::to_string(x) + " 400 R0\nSYMATTR InstName RF" + n + "\nSYMATTR Value 10k\n";
        s += "SYMBOL res " + std::to_string(x + 100) + " 400 R0\nSYMATTR InstName RG" + n + "\nSYMATTR Value 1k\n";
    }
    // Supplies and ground reach the outside world once.
    s += "IOPIN 400 32 BiDir\nIOPIN 400 96 BiDir\nIOPIN 516 496 BiDir\n";
    if (with_ina) s += "SYMBOL INA128 2200 600 R0\nSYMATTR InstName U9\nSYMATTR Value INA128\n";
    return s;
}

struct Routed {
    PlacedBoard   placed;
    DesignRules   rules;
    MappedDesign  design;
    RoutingResult routing;
};

Routed place_and_route(const MappedDesign& d, RulePreset preset, int layers) {
    Routed r;
    r.rules = DesignRules::for_preset(preset);
    r.design = d;
    r.placed = AutoPlacer::place(d, r.rules, PlacerConfig::for_rules(r.rules));
    if (layers == 2) r.routing = BoardBridge::route(r.placed, r.rules, 2);
    return r;
}

void print_report(const char* what, const DrcReport& rep) {
    std::printf("  %s:\n", what);
    for (const std::string& l : rep.summary_lines(12)) std::printf("    %s\n", l.c_str());
}

bool has_warning(const MappedDesign& d, std::string_view ref, std::string_view text) {
    return std::ranges::any_of(d.warnings, [&](const auto& w) {
        return w.ref == ref && w.message.find(text) != std::string::npos;
    });
}

/// Board-frame rectangle of SMD land `pad` of part `ref` (rotation applied).
Box land_of(const PlacedBoard& pb, std::string_view ref, std::uint32_t pad) {
    const auto* c = pb.find(ref);
    if (c == nullptr) return {};
    const auto& defs = c->footprint().pads;
    const auto pos = c->absolute_pad_positions();
    const bool swap = pcb::footprint::swaps_axes(pcb::placer::to_footprint_rotation(c->rotation));
    for (std::size_t i = 0; i < defs.size(); ++i)
        if (defs[i].pin == pad)
            return Box::centered(pos[i], swap ? defs[i].height_nm : defs[i].width_nm,
                                 swap ? defs[i].width_nm : defs[i].height_nm);
    return {};
}


/// Distance from segment [a, b] to the closed rectangle (0 if it enters).
double segment_box(Point a, Point b, const Box& r) {
    if (r.contains(a) || r.contains(b)) return 0.0;
    const Point c[4] = {r.min, {r.max.x, r.min.y}, r.max, {r.min.x, r.max.y}};
    double best = 1e300;
    for (int k = 0; k < 4; ++k) best = std::min(best, DrcChecker::segment_distance(a, b, c[k], c[(k + 1) % 4]));
    return best;
}

/// Does any track of `paths` on `layer` reach the land with its copper
/// (centreline within track_width / 2 of the rectangle)?
bool track_touches(const std::vector<RoutePath>& paths, std::size_t layer, const Box& land, Coord track_w) {
    for (const RoutePath& p : paths)
        for (const auto& t : p.tracks) {
            if (t.layer.index() != layer) continue;
            for (std::size_t k = 0; k + 1 < t.points.size(); ++k)
                if (segment_box(t.points[k], t.points[k + 1], land) <= static_cast<double>((track_w + 1) / 2))
                    return true;
        }
    return false;
}

bool has_unconnected(const DrcReport& rep, std::string_view ref, std::string_view pin) {
    return std::ranges::any_of(rep.unconnected_pins, [&](const auto& u) { return u.ref == ref && u.pin == pin; });
}

std::size_t count(std::string_view hay, std::string_view needle) {
    std::size_t n = 0;
    for (std::size_t at = hay.find(needle); at != std::string_view::npos; at = hay.find(needle, at + 1)) ++n;
    return n;
}

/// "X<x>Y<y>" as the Excellon writer prints a hit.
std::string drill_hit(Point p) {
    return "X" + pcb::exporter::format_mm_trim(p.x) + "Y" + pcb::exporter::format_mm_trim(p.y);
}

constexpr std::array<std::uint32_t, 5> kActive{2, 3, 4, 6, 7};

// ---------------------------------------------------------------------------
// 1. Geometry
// ---------------------------------------------------------------------------
void test_geometry() {
    std::printf("[1] SOIC-8 / SOIC-14 geometry\n");
    using namespace pcb::footprint;
    for (const int n : {8, 14}) {
        const FootprintDef* f = find_footprint("SOIC-" + std::to_string(n));
        CHECK(f != nullptr);
        if (f == nullptr) continue;
        CHECK(f->kicad_name ==
              (n == 8 ? "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm" : "Package_SO:SOIC-14_3.9x8.7mm_P1.27mm"));
        CHECK(f->pads.size() == static_cast<std::size_t>(n));
        const int half = n / 2;
        for (const PadDef& p : f->pads) {
            CHECK(p.is_smd() && p.mount == MountType::SMD && p.plated);
            CHECK(p.drill == 0 && p.diameter == 0);
            CHECK(p.width_nm == 1'550'000 && p.height_nm == 600'000);
            // Counter-clockwise from pad 1 at (0, 0): left row down, right row up.
            const int i = static_cast<int>(p.pin);
            const Point want = i <= half ? Point{0, -(i - 1) * Coord{1'270'000}}
                                         : Point{5'400'000, -(n - i) * Coord{1'270'000}};
            CHECK(p.pos == want);
        }
        // Pitch between neighbours and row span, measured.
        CHECK(f->find_pad(1)->pos.y - f->find_pad(2)->pos.y == 1'270'000);
        CHECK(f->find_pad(static_cast<std::uint32_t>(n))->pos.x - f->find_pad(1)->pos.x == 5'400'000);
        CHECK(f->find_pad(static_cast<std::uint32_t>(half))->pos.y ==
              f->find_pad(static_cast<std::uint32_t>(half + 1))->pos.y);
        // The extent covers every land.
        const Box e = f->extent();
        for (const PadDef& p : f->pads) {
            const Box l = pad_box(p, p.pos);
            CHECK(e.contains(l.min) && e.contains(l.max));
        }
        // 90° / 270°: positions rotate CCW and land sizes swap; 180°: no swap.
        const FootprintDef r90 = rotated(*f, Rotation90::R90);
        const FootprintDef r180 = rotated(*f, Rotation90::R180);
        const FootprintDef r270 = rotated(*f, Rotation90::R270);
        for (std::size_t k = 0; k < f->pads.size(); ++k) {
            CHECK(r90.pads[k].pos == rotate(f->pads[k].pos, Rotation90::R90));
            CHECK(r90.pads[k].width_nm == 600'000 && r90.pads[k].height_nm == 1'550'000);
            CHECK(r270.pads[k].width_nm == 600'000 && r270.pads[k].height_nm == 1'550'000);
            CHECK(r180.pads[k].width_nm == 1'550'000 && r180.pads[k].height_nm == 600'000);
        }
        // Never inflated by the THT pad-growth rule (LabDIY: 1.80 mm).
        for (const RulePreset pr : {RulePreset::LabDIY, RulePreset::FabHouse})
            CHECK(effective_pad_diameter(f->pads[0], DesignRules::for_preset(pr)) == 0);
    }
    // DIP and SOIC share the numbering: pad i is in the same row in both.
    const FootprintDef dip = make_dip(14), soic = make_soic(14);
    for (std::uint32_t i = 1; i <= 14; ++i) CHECK((dip.find_pad(i)->pos.x == 0) == (soic.find_pad(i)->pos.x == 0));
    // The router grid divides both pitches, so the lands sit on node rows.
    CHECK(pcb::router::kDefaultRoutingGridStepNm == 127'000);
    CHECK(1'270'000 % pcb::router::kDefaultRoutingGridStepNm == 0 && 2'540'000 % pcb::router::kDefaultRoutingGridStepNm == 0);

    // Board bridge: SMD lands are single-layer rectangles at layer 0 (F.Cu on
    // 2 layers, B.Cu on 1); THT pads stay round on every layer.
    const MappedDesign d =
        ComponentMapper{}.map(parse(kTwoOpamps), OverrideMap{{"U1", ComponentOverride{"SOIC-8", {}}}});
    const DesignRules rules = DesignRules::for_preset(RulePreset::FabHouse);
    const PlacedBoard pb = AutoPlacer::place(d, rules, PlacerConfig::for_rules(rules));
    for (const int layers : {1, 2}) {
        const pcb::Board b = BoardBridge::to_board(pb, rules, layers);
        CHECK(b.layer(LayerId::from_index(0)).name == (layers == 2 ? "F.Cu" : "B.Cu"));
        for (std::uint32_t pin = 1; pin <= 8; ++pin) {
            const auto id = b.find_pad("U1", std::to_string(pin));
            CHECK(id.has_value());
            if (!id) continue;
            const pcb::Pad& p = b.pad(*id);
            CHECK(p.drill == 0 && !p.is_through_hole());
            CHECK(p.layers == pcb::LayerMask::single(LayerId::from_index(0)));
            CHECK(std::holds_alternative<Box>(p.shape));
            CHECK(p.bbox() == land_of(pb, "U1", pin));
        }
        const auto u2 = b.find_pad("U2", "1");
        CHECK(u2 && std::holds_alternative<pcb::Disk>(b.pad(*u2).shape) &&
              b.pad(*u2).layers == pcb::LayerMask::first_n(static_cast<std::size_t>(layers)));
    }
}

// ---------------------------------------------------------------------------
// 2. SOIC-8 amplifier, 2 layers, FabHouse
// ---------------------------------------------------------------------------
void test_soic8_two_layer() {
    std::printf("[2] SOIC-8 amplifier: parse -> override -> place -> route (2 layers) -> DRC -> export\n");
    const auto g = parse(kTwoOpamps);
    const OverrideMap ov{{"U1", ComponentOverride{"SOIC-8", {}}}, {"U2", ComponentOverride{}}};
    const MappedDesign d = ComponentMapper{}.map(g, ov, RulePreset::FabHouse);
    const auto* u1 = d.find("U1");
    CHECK(u1 != nullptr && u1->footprint_id == "SOIC-8" && u1->is_confirmed_by_override);
    CHECK(!d.has_unconfirmed_components());
    if (u1 == nullptr) return;
    // Single op-amp pinout on SOIC-8: In+ 3, In- 2, V+ 7, V- 4, OUT 6.
    CHECK(u1->pin_to_pad.at("In+") == 3 && u1->pin_to_pad.at("In-") == 2 && u1->pin_to_pad.at("V+") == 7 &&
          u1->pin_to_pad.at("V-") == 4 && u1->pin_to_pad.at("OUT") == 6);
    for (const auto& [pad, net] : kU1Nets) CHECK(u1->pad_nets.count(pad) && g.net(u1->pad_nets.at(pad)).name == net);
    CHECK(u1->pad_nets.size() == 5);
    CHECK(!has_warning(d, "U1", "SMD footprint"));  // FabHouse: no SMD warning

    // LabDIY + SMD: explicit warning (0.80 mm traces vs 0.60 mm lands).
    const MappedDesign lab = ComponentMapper{}.map(g, ov, RulePreset::LabDIY);
    CHECK(has_warning(lab, "U1", "SMD footprint SOIC-8 with LabDIY rules: 0.80 mm DIY traces are wider than the "
                                 "0.60 mm SOIC pads; FabHouse rules are recommended"));
    CHECK(!has_warning(lab, "U2", "SMD footprint"));

    const Routed r = place_and_route(d, RulePreset::FabHouse, 2);
    const auto& paths = r.routing.routed_paths;
    std::printf("  routed %zu/%zu nets, %zu vias, %zu conflict cells\n", paths.size(), r.routing.routable_nets,
                r.routing.via_count, r.routing.conflict_cells);
    CHECK(r.routing.success);

    const DrcReport rep = DrcChecker::verify(r.placed, r.rules, paths, {}, 2);
    print_report("SOIC-8, 2 layers", rep);
    CHECK(rep.violations.empty());  // 0 clearance / short / edge violations
    CHECK(rep.unconnected_pins.empty() && rep.floating_ics.empty() && rep.passed());

    // Every active pin is reached by F.Cu copper (layer 0) — the only layer
    // the land exists on.
    for (const std::uint32_t pin : kActive) {
        const bool f_cu = track_touches(paths, 0, land_of(r.placed, "U1", pin), r.rules.track_width);
        if (!f_cu) std::printf("  U1 pad %u: no F.Cu track reaches the land\n", pin);
        CHECK(f_cu);
        CHECK(!has_unconnected(rep, "U1", std::to_string(pin)));
    }
    // Not a through-hole: the same copper moved to B.Cu no longer connects pad 3.
    {
        std::vector<RoutePath> moved = paths;
        const Box land3 = land_of(r.placed, "U1", 3);
        for (RoutePath& p : moved)
            for (auto& t : p.tracks)
                if (t.layer.index() == 0) {
                    bool touches = false;
                    for (std::size_t k = 0; k + 1 < t.points.size(); ++k)
                        touches = touches || segment_box(t.points[k], t.points[k + 1], land3) <=
                                                 static_cast<double>((r.rules.track_width + 1) / 2);
                    if (touches) t.layer = LayerId::from_index(1);
                }
        const DrcReport bad = DrcChecker::verify(r.placed, r.rules, moved, {}, 2);
        CHECK(has_unconnected(bad, "U1", "3"));
    }

    // KiCad: 8 SMD lands with paste + mask on the front, no drill, attr smd.
    const auto kicad = pcb::exporter::KiCadPcbWriter::render(r.placed, paths, r.rules, {}, {}, 2);
    CHECK(kicad.has_value());
    if (kicad) {
        CHECK(count(*kicad, " smd rect (at ") == 8);
        CHECK(count(*kicad, "(layers \"F.Cu\" \"F.Paste\" \"F.Mask\")") == 8);
        CHECK(kicad->find("(pad \"3\" smd rect") != std::string::npos);
        CHECK(kicad->find("(size 1.550000 0.600000) (layers \"F.Cu\"") != std::string::npos);
        CHECK(kicad->find("\"B.Paste\"") == std::string::npos);
        CHECK(count(*kicad, "(attr smd)") == 1);
        // No (drill ...) on any SMD pad line.
        bool smd_drill = false;
        for (std::size_t at = kicad->find(" smd rect"); at != std::string::npos; at = kicad->find(" smd rect", at + 1))
            smd_drill = smd_drill || kicad->substr(at, kicad->find('\n', at) - at).find("drill") != std::string::npos;
        CHECK(!smd_drill);
    }

    // Drill: no hit on any U1 land; every other hole is still there.
    const pcb::exporter::DrillWriter drl = pcb::exporter::FabricationExporter::drill(r.placed, {}, paths, r.rules);
    const std::string drl_text = drl.str();
    for (std::uint32_t pin = 1; pin <= 8; ++pin) {
        const Box l = land_of(r.placed, "U1", pin);
        CHECK(drl_text.find(drill_hit({(l.min.x + l.max.x) / 2, (l.min.y + l.max.y) / 2})) == std::string::npos);
    }
    std::set<Point> holes;
    for (const auto& c : r.placed.components) {
        const auto pos = c.absolute_pad_positions();
        for (std::size_t i = 0; i < pos.size(); ++i)
            if (!c.footprint().pads[i].is_smd() && c.footprint().pads[i].drill > 0) holes.insert(pos[i]);
    }
    for (const RoutePath& p : paths) holes.insert(p.vias.begin(), p.vias.end());
    for (std::size_t k = 0; k < r.placed.mounting_hole_count; ++k) holes.insert(r.placed.keepouts[k].center);
    CHECK(drl.hole_count() == holes.size());

    // Gerber: the rectangular land aperture is on F_Cu only.
    const std::string top = pcb::exporter::FabricationExporter::top_copper(r.placed, paths, r.rules);
    const std::string bot = pcb::exporter::FabricationExporter::bottom_copper(r.placed, paths, {}, r.rules, {}, 2);
    const bool top_rect = top.find("R,1.550000X0.600000*%") != std::string::npos ||
                          top.find("R,0.600000X1.550000*%") != std::string::npos;
    const bool bot_rect = bot.find("R,1.550000X0.600000*%") != std::string::npos ||
                          bot.find("R,0.600000X1.550000*%") != std::string::npos;
    CHECK(top_rect && !bot_rect);
}

// ---------------------------------------------------------------------------
// 3. Quad TLC2274 on SOIC-14 + zero-pin IC guard
// ---------------------------------------------------------------------------
void test_quad_and_zero_pin_guard() {
    std::printf("[3] TLC2274 quad on SOIC-14, single-unit quad / dual pinouts, INA128 zero-pin guard\n");
    const auto g = parse(quad_asc(false));
    const auto* c = g.find_component("U1");
    CHECK(c != nullptr && c->pins.size() == 20 && c->unit_refs.size() == 4);
    CHECK(std::ranges::any_of(g.warnings, [](const auto& w) {
        return w.message.find("'TLC2274' for U1A not found (.asy missing): assuming the opamp2 pin frame") !=
               std::string::npos;
    }));

    // Suggestion: DIP-14 (4 units / TLC2274). Override: SOIC-14, same pinout.
    const MappedDesign d0 = ComponentMapper{}.map(g);
    CHECK(d0.find("U1") && d0.find("U1")->footprint_id == "DIP-14");
    const MappedDesign d = ComponentMapper{}.map(g, OverrideMap{{"U1", ComponentOverride{"SOIC-14", {}}}},
                                                 RulePreset::FabHouse);
    const auto* u1 = d.find("U1");
    CHECK(u1 != nullptr && u1->footprint_id == "SOIC-14");
    if (u1 == nullptr) return;
    const std::map<std::uint32_t, std::string> jedec = {
        {1, "O1"},  {2, "N1"},  {3, "P1"},  {4, "VCC"}, {5, "P2"},  {6, "N2"},  {7, "O2"},
        {8, "O3"},  {9, "N3"},  {10, "P3"}, {11, "VEE"}, {12, "P4"}, {13, "N4"}, {14, "O4"}};
    CHECK(u1->pad_nets.size() == 14);
    for (const auto& [pad, net] : jedec) {
        const bool ok = u1->pad_nets.count(pad) != 0 && g.net(u1->pad_nets.at(pad)).name == net;
        if (!ok) std::printf("  U1 pad %u is not on %s\n", pad, net.c_str());
        CHECK(ok);
    }
    CHECK(u1->pin_to_pad.at("A:OUT") == 1 && u1->pin_to_pad.at("B:In+") == 5 && u1->pin_to_pad.at("C:In-") == 9 &&
          u1->pin_to_pad.at("D:OUT") == 14 && u1->pin_to_pad.at("A:V+") == 4 && u1->pin_to_pad.at("D:V-") == 11);
    for (const auto& w : d.warnings) CHECK(w.message.find("0 mapped pins") == std::string::npos);

    const Routed r = place_and_route(d, RulePreset::FabHouse, 2);
    std::printf("  routed %zu/%zu nets, %zu vias\n", r.routing.routed_paths.size(), r.routing.routable_nets,
                r.routing.via_count);
    CHECK(r.routing.success);
    const DrcReport rep = DrcChecker::verify(r.placed, r.rules, r.routing.routed_paths, {}, 2);
    print_report("TLC2274 on SOIC-14", rep);
    CHECK(rep.passed());
    for (std::uint32_t pin = 1; pin <= 14; ++pin) CHECK(!has_unconnected(rep, "U1", std::to_string(pin)));

    // One unit of a quad / dual part keeps the package pinout (unit A).
    const auto one = [](const char* symbol, const char* value) {
        return std::string{"Version 4\nSHEET 1 800 400\nFLAG 368 80 P\nFLAG 368 48 N\nFLAG 400 32 VCC\n"
                           "FLAG 400 96 VEE\nFLAG 432 64 O\nSYMBOL "} +
               symbol + " 400 0 R0\nSYMATTR InstName U5\nSYMATTR Value " + value + "\n";
    };
    const struct {
        const char* symbol;
        const char* value;
        const char* fp;
        std::map<std::uint32_t, std::string> pads;
    } kOne[] = {
        {"TLC2274", "TLC2274", "DIP-14", {{1, "O"}, {2, "N"}, {3, "P"}, {4, "VCC"}, {11, "VEE"}}},
        {"Opamps\\opamp2", "LM324N", "DIP-14", {{1, "O"}, {2, "N"}, {3, "P"}, {4, "VCC"}, {11, "VEE"}}},
        {"Opamps\\opamp2", "TL072", "DIP-8", {{1, "O"}, {2, "N"}, {3, "P"}, {8, "VCC"}, {4, "VEE"}}},
        {"Opamps\\opamp2", "TL071", "DIP-8", {{6, "O"}, {2, "N"}, {3, "P"}, {7, "VCC"}, {4, "VEE"}}},
    };
    for (const auto& k : kOne) {
        const auto g1 = parse(one(k.symbol, k.value));
        const MappedDesign d1 = ComponentMapper{}.map(g1);
        const auto* m = d1.find("U5");
        CHECK(m != nullptr && m->footprint_id == k.fp && m->pad_nets.size() == 5);
        if (m == nullptr) continue;
        for (const auto& [pad, net] : k.pads) {
            const bool ok = m->pad_nets.count(pad) != 0 && g1.net(m->pad_nets.at(pad)).name == net;
            if (!ok) std::printf("  %s (%s): pad %u is not on %s\n", k.value, k.fp, pad, net.c_str());
            CHECK(ok);
        }
    }

    // Zero-pin guard: INA128 has no .asy and no op-amp name -> 0 pins.
    const auto gi = parse(quad_asc(true));
    const auto* ina = gi.find_component("U9");
    CHECK(ina != nullptr && ina->pins.empty() && ina->category == pcb::spice::ComponentCategory::IC);
    const OverrideMap ovi{{"U1", ComponentOverride{"SOIC-14", {}}}, {"U9", ComponentOverride{"DIP-8", {}}}};
    const MappedDesign di = ComponentMapper{}.map(gi, ovi, RulePreset::FabHouse);
    CHECK(has_warning(di, "U9", "IC U9 has 0 mapped pins (symbol .asy missing or unmapped)"));
    CHECK((di.unconfirmed_refs() == std::vector<std::string>{"U9"}));  // the override cannot confirm it
    CHECK(di.find("U9") && di.find("U9")->is_resolved() && di.find("U9")->pad_nets.empty());

    const Routed ri = place_and_route(di, RulePreset::FabHouse, 2);
    const DrcReport repi = DrcChecker::verify(ri.placed, ri.rules, ri.routing.routed_paths, {}, 2);
    print_report("TLC2274 + floating INA128", repi);
    CHECK(!repi.passed());
    CHECK(repi.floating_ics.size() == 1 && repi.floating_ics[0].ref == "U9" && repi.floating_ics[0].pad_count == 8);
    const auto lines = repi.summary_lines();
    CHECK(std::ranges::any_of(lines, [](const std::string& l) {
        return l.find("IC U9 has 0 mapped pins (symbol .asy missing or unmapped)") != std::string::npos;
    }));
    CHECK(repi.violations.empty() && repi.unconnected_pins.empty());  // the rest of the board is fine
}

// ---------------------------------------------------------------------------
// 4. 1-layer SMD
// ---------------------------------------------------------------------------
void test_one_layer() {
    std::printf("[4] SOIC-8 on a 1-layer board: lands on B.Cu\n");
    const MappedDesign d = ComponentMapper{}.map(
        parse(kTwoOpamps), OverrideMap{{"U1", ComponentOverride{"SOIC-8", {}}}, {"U2", ComponentOverride{}}},
        RulePreset::FabHouse);
    const Routed r = place_and_route(d, RulePreset::FabHouse, 1);
    const auto jr = pcb::router::WireJumperSynthesizer::route_with_jumpers(r.placed, r.rules);
    std::printf("  1-layer: success %d, %zu jumpers, unrouted %d\n", jr.success ? 1 : 0, jr.jumpers.size(),
                jr.unrouted_net_count);
    CHECK(jr.success);

    const DrcReport rep = DrcChecker::verify(r.placed, r.rules, jr.bottom_layer_paths, jr.jumpers, 1);
    print_report("SOIC-8, 1 layer", rep);
    CHECK(rep.passed());
    for (const std::uint32_t pin : kActive) {
        CHECK(track_touches(jr.bottom_layer_paths, 0, land_of(r.placed, "U1", pin), r.rules.track_width));
        CHECK(!has_unconnected(rep, "U1", std::to_string(pin)));
    }

    const auto kicad = pcb::exporter::KiCadPcbWriter::render(r.placed, jr.bottom_layer_paths, r.rules, {}, jr.jumpers, 1);
    CHECK(kicad.has_value());
    if (kicad) {
        CHECK(count(*kicad, "(layers \"B.Cu\" \"B.Paste\" \"B.Mask\")") == 8);
        CHECK(kicad->find("\"F.Paste\"") == std::string::npos);
    }
    const std::string bot =
        pcb::exporter::FabricationExporter::bottom_copper(r.placed, jr.bottom_layer_paths, {}, r.rules, jr.jumpers, 1);
    CHECK(bot.find("R,1.550000X0.600000*%") != std::string::npos ||
          bot.find("R,0.600000X1.550000*%") != std::string::npos);
}

// ---------------------------------------------------------------------------
// 5. Recursive .asy discovery next to the schematic
// ---------------------------------------------------------------------------
void test_asy_discovery() {
    std::printf("[5] .asy discovery: <asc dir>/symbols/ti/INA128.asy, op-amp name patterns\n");
    namespace fs = std::filesystem;
    const fs::path dir = fs::temp_directory_path() / "pcb_smd_opamp_test_asy";
    std::error_code ec;
    fs::remove_all(dir, ec);
    fs::create_directories(dir / "symbols" / "ti", ec);
    {
        std::ofstream asy(dir / "symbols" / "ti" / "INA128.asy", std::ios::binary);
        asy << "Version 4\nSymbolType CELL\nSYMATTR Prefix X\n";
        const char* names[8] = {"RG1", "IN-", "IN+", "V-", "REF", "OUT", "V+", "RG2"};
        for (int i = 0; i < 8; ++i)
            asy << "PIN " << (i < 4 ? -64 : 64) << " " << (i % 4) * 32 << " NONE 0\nPINATTR PinName " << names[i]
                << "\nPINATTR SpiceOrder " << (i + 1) << "\n";
        std::ofstream asc(dir / "amp.asc", std::ios::binary);
        asc << "Version 4\nSHEET 1 800 400\nFLAG -64 0 RGA\nFLAG 64 96 RGB\nSYMBOL INA128 0 0 R0\n"
               "SYMATTR InstName U9\nSYMATTR Value INA128\n";
    }
    pcb::spice::AscParseOptions o;
    o.search_ltspice_libraries = false;
    const auto g = pcb::spice::parse_asc_file(dir / "amp.asc", o);
    const auto* u9 = g.find_component("U9");
    CHECK(u9 != nullptr && u9->pins.size() == 8);
    if (u9 != nullptr && u9->pins.size() == 8) CHECK(u9->pins[0].name == "RG1" && u9->pins[7].name == "RG2");
    const MappedDesign d = ComponentMapper{}.map(g);
    CHECK(!has_warning(d, "U9", "0 mapped pins"));  // found, so not a zero-pin IC
    fs::remove_all(dir, ec);

    using pcb::spice::looks_like_opamp_part;
    for (const char* yes : {"TLC2274", "tl072", "LM358N", "Opamps\\LT1001", "NE5532", "AD8605", "MCP6002", "OPA2134",
                            "my_opamp", "LM741"})
        CHECK(looks_like_opamp_part(yes));
    for (const char* no : {"INA128", "10k", "res", "", "2N3904", "TLC555"}) CHECK(!looks_like_opamp_part(no));
}

}  // namespace

int main() {
    test_geometry();
    test_soic8_two_layer();
    test_quad_and_zero_pin_guard();
    test_one_layer();
    test_asy_discovery();
    if (failures != 0) {
        std::printf("%d check(s) FAILED\n", failures);
        return 1;
    }
    std::printf("smd_opamp_test: all checks passed\n");
    return 0;
}
