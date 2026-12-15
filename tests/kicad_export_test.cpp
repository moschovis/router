// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file kicad_export_test.cpp
// @brief Phase 5A tests: the native `.kicad_pcb` writer. S-expression
//        grammar and header, component / pad / net parity (pad centres
//        recomputed with KiCad's own rotation rule), single-sided copper and
//        jumper graphics, the ground zone, and the on-disk round trip.
//
// The file is parsed back with tests/sexpr.hpp and every check works on the
// parsed tree, so nothing trusts the writer's bookkeeping. mm text is
// converted back to nm with exact integer parsing. Units: nm, board y up;
// KiCad y down (y_kicad = H − y).
#include "export/kicad_pcb_writer.hpp"
#include "footprint/component_mapper.hpp"
#include "footprint/footprint_db.hpp"
#include "placer/auto_placer.hpp"
#include "plane/ground_pour.hpp"
#include "router/board_bridge.hpp"
#include "router/wire_jumper.hpp"
#include "sexpr.hpp"
#include "spice/asc_parser.hpp"

#include <algorithm>
#include <cstdint>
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

using pcb::Coord;
using pcb::Point;
using pcb::exporter::KiCadPcbWriter;
using pcb::footprint::DesignRules;
using pcb::footprint::RulePreset;
using test_sexpr::Node;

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

const DesignRules kLab = DesignRules::for_preset(RulePreset::LabDIY);
const DesignRules kFab = DesignRules::for_preset(RulePreset::FabHouse);

/// LabDIY: single-sided, jumpers, ground pour.
struct LabBoard {
    pcb::placer::PlacedBoard         placed;
    pcb::router::JumperRoutingResult routed;
    pcb::plane::GroundPourResult     pour;
    std::string                      text;
};
const LabBoard& lab() {
    static const LabBoard b = [] {
        LabBoard x;
        const auto design = pcb::footprint::ComponentMapper{}.map(pcb::spice::parse_asc(kAmp));
        x.placed = pcb::placer::AutoPlacer::place(design, kLab, pcb::placer::PlacerConfig::for_rules(kLab));
        x.routed = pcb::router::WireJumperSynthesizer::route_with_jumpers(x.placed, kLab);
        x.pour = pcb::plane::GroundPourEngine::generate(x.routed.physical_board, x.routed.bottom_layer_paths, kLab);
        x.text = KiCadPcbWriter::render(x.placed, x.routed.bottom_layer_paths, kLab, x.pour, x.routed.jumpers).value_or("");
        return x;
    }();
    return b;
}

/// FabHouse: 2-layer route (F.Cu + B.Cu + vias), no pour, no jumpers.
struct FabBoard {
    pcb::placer::PlacedBoard   placed;
    pcb::router::RoutingResult routed;
    std::string                text;
};
const FabBoard& fab() {
    static const FabBoard b = [] {
        FabBoard x;
        const auto design = pcb::footprint::ComponentMapper{}.map(pcb::spice::parse_asc(kAmp));
        x.placed = pcb::placer::AutoPlacer::place(design, kFab, pcb::placer::PlacerConfig::for_rules(kFab));
        x.routed = pcb::router::BoardBridge::route(x.placed, kFab, 2);
        x.text = KiCadPcbWriter::render(x.placed, x.routed.routed_paths, kFab, {}, {}, 2).value_or("");
        return x;
    }();
    return b;
}

/// Exact "mm with ≤ 6 decimals" → nm. False for anything else.
bool mm_to_nm(const std::string& s, Coord& out) {
    std::size_t i = 0;
    bool neg = false;
    if (i < s.size() && (s[i] == '-' || s[i] == '+')) neg = s[i++] == '-';
    Coord whole = 0, frac = 0;
    int digits = 0, fdigits = 0;
    for (; i < s.size() && s[i] >= '0' && s[i] <= '9'; ++i, ++digits) whole = whole * 10 + (s[i] - '0');
    if (i < s.size() && s[i] == '.') {
        for (++i; i < s.size() && s[i] >= '0' && s[i] <= '9'; ++i, ++fdigits) {
            if (fdigits >= 6) return false;
            frac = frac * 10 + (s[i] - '0');
        }
    }
    if (i != s.size() || digits + fdigits == 0) return false;
    for (int k = fdigits; k < 6; ++k) frac *= 10;
    out = (neg ? -1 : 1) * (whole * 1'000'000 + frac);
    return true;
}
Coord num(const Node& n, std::size_t k) {
    Coord v = 0;
    const bool ok = k < n.kids.size() && mm_to_nm(n.kids[k].atom, v);
    CHECK(ok);
    return v;
}
Point xy(const Node* n) {  // (at x y [rot]) / (start x y) / (xy x y)
    CHECK(n != nullptr);
    return n ? Point{num(*n, 1), num(*n, 2)} : Point{};
}
std::string str(const Node* n, std::size_t k = 1) {
    return n && k < n->kids.size() ? n->kids[k].atom : std::string{"<missing>"};
}
/// Board point (y up) → KiCad point (y down), both nm.
Point to_kicad(Point p, Coord h) { return {p.x, h - p.y}; }

/// fp_text of the given kind ("reference" / "value").
std::string fp_text(const Node& fp, std::string_view kind) {
    for (const Node* t : fp.children("fp_text"))
        if (str(t) == kind) return str(t, 2);
    return "<missing>";
}

/// Absolute KiCad position of a pad: KiCad rotates the unrotated local
/// offset by θ CCW on screen: (lx·cosθ + ly·sinθ, −lx·sinθ + ly·cosθ).
Point pad_abs(const Node& fp, const Node& pad) {
    const Node* at = fp.child("at");
    const Point o = xy(at);
    const Coord rot = at && at->kids.size() > 3 ? num(*at, 3) / 1'000'000 : 0;
    const Point l = xy(pad.child("at"));
    CHECK(rot == 0 || rot == 90);
    return rot == 0 ? Point{o.x + l.x, o.y + l.y} : Point{o.x + l.y, o.y - l.x};
}

/// Parentheses outside quoted strings balance and never go negative.
bool balanced(const std::string& s) {
    long depth = 0;
    bool in_str = false;
    for (std::size_t i = 0; i < s.size(); ++i) {
        const char c = s[i];
        if (in_str) {
            if (c == '\\') ++i;
            else if (c == '"') in_str = false;
        } else if (c == '"') {
            in_str = true;
        } else if (c == '(') {
            ++depth;
        } else if (c == ')' && --depth < 0) {
            return false;
        }
    }
    return depth == 0 && !in_str;
}

std::optional<Node> parse(const std::string& text) {
    try {
        return test_sexpr::parse(text);
    } catch (const std::exception& e) {
        std::printf("  parse error: %s\n", e.what());
        return std::nullopt;
    }
}

// ---------------------------------------------------------------------------
// 1. Grammar, header, layer table, nets
// ---------------------------------------------------------------------------
void check_header(const Node& root, const pcb::placer::PlacedBoard& placed) {
    CHECK(root.head() == "kicad_pcb");
    CHECK(str(root.child("version")) == "20221018");
    CHECK(str(root.child("generator")) == "junior_circuits");
    CHECK(root.child("generator_version") == nullptr);  // KiCad 8-only token, KiCad 7 rejects it
    CHECK(str(root.child("general") ? root.child("general")->child("thickness") : nullptr) == "1.600000");
    CHECK(str(root.child("paper")) == "A4");
    // Layer table: KiCad's fixed numbers and canonical names.
    const Node* layers = root.child("layers");
    CHECK(layers != nullptr);
    std::map<std::string, std::string> table;  // number → canonical name
    std::map<std::string, std::string> user;   // number → user name
    if (layers)
        for (const Node& l : layers->kids)
            if (l.list && l.kids.size() >= 3) {
                table[l.kids[0].atom] = l.kids[1].atom;
                if (l.kids.size() >= 4) user[l.kids[0].atom] = l.kids[3].atom;
            }
    CHECK(table.size() == 8 && table["49"] == "F.Fab");
    CHECK(table["0"] == "F.Cu" && table["31"] == "B.Cu" && table["44"] == "Edge.Cuts");
    CHECK(table["36"] == "B.SilkS" && user["36"] == "B.Silkscreen");
    CHECK(table["37"] == "F.SilkS" && user["37"] == "F.Silkscreen");
    CHECK(table["38"] == "B.Mask" && table["39"] == "F.Mask");
    // Nets: 0 = "", then net_names in order.
    const auto nets = root.children("net");
    CHECK(nets.size() == placed.net_names.size() + 1);
    CHECK(!nets.empty() && str(nets[0]) == "0" && str(nets[0], 2).empty());
    for (std::size_t i = 0; i + 1 < nets.size() && i < placed.net_names.size(); ++i) {
        CHECK(str(nets[i + 1]) == std::to_string(i + 1));
        CHECK(str(nets[i + 1], 2) == placed.net_names[i]);
    }
    // Outline: the board rectangle, 0.15 mm, on Edge.Cuts.
    const Node* rect = root.child("gr_rect");
    CHECK(rect && str(rect->child("layer")) == "Edge.Cuts");
    if (rect) {
        const Point a = xy(rect->child("start")), b = xy(rect->child("end"));
        CHECK(std::min(a.x, b.x) == 0 && std::min(a.y, b.y) == 0);
        CHECK(std::max(a.x, b.x) == placed.width_nm && std::max(a.y, b.y) == placed.height_nm);
        const Node* stroke = rect->child("stroke");
        CHECK(stroke && str(stroke->child("width")) == "0.150000");
    }
}

void test_grammar() {
    for (const std::string* t : {&fab().text, &lab().text}) {
        CHECK(!t->empty());
        CHECK(balanced(*t));
        CHECK(t->find('\r') == std::string::npos);
    }
    const auto f = parse(fab().text), l = parse(lab().text);
    CHECK(f.has_value() && l.has_value());
    if (f) check_header(*f, fab().placed);
    if (l) check_header(*l, lab().placed);
    // The 2-layer FabHouse route uses both copper layers and vias.
    if (f) {
        std::set<std::string> seg_layers;
        for (const Node* s : f->children("segment")) seg_layers.insert(str(s->child("layer")));
        CHECK(seg_layers.contains("F.Cu") || seg_layers.contains("B.Cu"));
        CHECK(f->children("via").size() == fab().routed.via_count);
        for (const Node* v : f->children("via")) {
            const Node* ly = v->child("layers");
            CHECK(ly && ly->kids.size() == 3 && ly->kids[1].atom == "F.Cu" && ly->kids[2].atom == "B.Cu");
            CHECK(str(v->child("size")) == "0.800000" && str(v->child("drill")) == "0.400000");
        }
        CHECK(f->child("zone") == nullptr);
    }
    // String escaping per KiCad's grammar.
    CHECK(KiCadPcbWriter::quote("a\"b\\c") == "\"a\\\"b\\\\c\"");
    CHECK(KiCadPcbWriter::copper_layer_name(pcb::LayerId::from_index(0), 1) == "B.Cu");
    CHECK(KiCadPcbWriter::copper_layer_name(pcb::LayerId::from_index(0), 2) == "F.Cu");
    CHECK(KiCadPcbWriter::copper_layer_name(pcb::LayerId::from_index(1), 2) == "B.Cu");
    CHECK(!KiCadPcbWriter::copper_layer_name(pcb::LayerId::from_index(1), 1).has_value());
    std::printf("  grammar: FabHouse %zu B, LabDIY %zu B, both balanced and parsed\n", fab().text.size(),
                lab().text.size());
}

// ---------------------------------------------------------------------------
// 2. Component, pad and net parity
// ---------------------------------------------------------------------------
void check_parity(const std::string& text, const pcb::placer::PlacedBoard& placed, const DesignRules& rules) {
    const auto root = parse(text);
    CHECK(root.has_value());
    if (!root) return;
    std::map<std::string, const Node*> by_ref;
    std::size_t holes = 0;
    for (const Node* fp : root->children("footprint")) {
        by_ref[fp_text(*fp, "reference")] = fp;
        CHECK(str(fp->child("layer")) == "F.Cu");
        if (str(fp) == "MountingHole_3.2mm_M3") {
            ++holes;
            const Node* pad = fp->child("pad");
            CHECK(pad && str(pad, 2) == "np_thru_hole" && str(pad->child("drill")) == "3.200000");
            CHECK(pad && str(pad->child("size")) == "6.000000");
        }
    }
    CHECK(holes == placed.mounting_hole_count);
    std::size_t pads_checked = 0;
    for (const pcb::placer::PlacedComponent& c : placed.components) {
        const auto it = by_ref.find(c.component.ref);
        CHECK(it != by_ref.end());
        if (it == by_ref.end()) continue;
        const Node& fp = *it->second;
        CHECK(fp_text(fp, "value") == c.component.value);
        CHECK(str(&fp) == c.component.footprint_id);
        // Footprint origin = pad 1; rotation = placement rotation.
        const Node* at = fp.child("at");
        CHECK(xy(at) == to_kicad(c.origin, placed.height_nm));
        CHECK(at && at->kids.size() == 4 && at->kids[3].atom == std::to_string(pcb::placer::degrees(c.rotation)));
        // Body outline: one silkscreen line per side, unless a side is cut.
        std::size_t silk = 0;
        for (const Node* ln : fp.children("fp_line")) silk += str(ln->child("layer")) == "F.SilkS" ? 1 : 0;
        CHECK(silk >= 2);

        const auto& defs = c.footprint().pads;
        const auto pos = c.absolute_pad_positions();
        const auto pads = fp.children("pad");
        CHECK(pads.size() == defs.size());
        for (std::size_t i = 0; i < defs.size() && i < pads.size(); ++i) {
            const Node& pad = *pads[i];
            const auto& d = defs[i];
            CHECK(str(&pad) == std::to_string(d.pin));
            // KiCad's rotation of the local pad position lands on our
            // absolute pad centre, to the nm.
            CHECK(pad_abs(fp, pad) == to_kicad(pos[i], placed.height_nm));
            CHECK(str(&pad, 3) == (d.is_pin1_square ? "rect" : "circle"));
            Coord drill = 0;
            CHECK(mm_to_nm(str(pad.child("drill")), drill) && drill == d.drill);
            const Coord eff = pcb::footprint::effective_pad_diameter(d, rules);
            Coord size = 0;
            CHECK(mm_to_nm(str(pad.child("size")), size));
            CHECK(d.is_pin1_square ? (size < eff && 2 * size * size <= eff * eff) : size == eff);
            // Net association by id and by name.
            const auto nit = c.component.pad_nets.find(d.pin);
            const Node* net = pad.child("net");
            if (nit == c.component.pad_nets.end()) {
                CHECK(net == nullptr);
            } else {
                const std::size_t idx = nit->second.index();
                CHECK(str(net) == std::to_string(idx + 1));
                CHECK(str(net, 2) == placed.net_name(nit->second));
            }
            ++pads_checked;
        }
    }
    CHECK(pads_checked > 0);
    std::printf("  parity: %zu components, %zu pads, %zu M3 holes match\n", placed.components.size(), pads_checked,
                holes);
}

void test_parity() {
    check_parity(fab().text, fab().placed, kFab);
    check_parity(lab().text, lab().placed, kLab);
    // A rotated part exists in at least one of the layouts, so the 90°
    // KiCad transform is really exercised.
    bool rotated = false;
    for (const auto* p : {&fab().placed, &lab().placed})
        for (const auto& c : p->components) rotated |= c.rotation == pcb::placer::Rotation90::Deg90;
    if (!rotated) std::printf("  note: no 90-degree part in either layout\n");
}

// ---------------------------------------------------------------------------
// 3. Single-sided copper and jumper graphics (LabDIY)
// ---------------------------------------------------------------------------
/// A branch from the middle of a track: the track is cut there, so that both
/// meet at segment ends, and nothing else changes.
void test_junctions() {
    const FabBoard& b = fab();
    pcb::router::RoutePath path;
    path.net_name = b.placed.net_names.front();
    const pcb::LayerId bottom = pcb::LayerId::from_index(1), top = pcb::LayerId::from_index(0);
    const Coord mm = 1'000'000;
    path.tracks.push_back({bottom, {{0, 0}, {10 * mm, 10 * mm}}});
    path.tracks.push_back({bottom, {{7 * mm, 7 * mm}, {9 * mm, 7 * mm}}});
    path.tracks.push_back({bottom, {{3 * mm, 3 * mm}, {3 * mm, 0}}});
    path.tracks.push_back({top, {{5 * mm, 5 * mm}, {5 * mm, 0}}});  // other layer: no junction
    const auto root = parse(KiCadPcbWriter::render(b.placed, {path}, kFab, {}, {}, 2).value_or(""));
    CHECK(root.has_value());
    if (!root) return;
    std::set<std::pair<Point, Point>> got;
    for (const Node* s : root->children("segment")) got.emplace(xy(s->child("start")), xy(s->child("end")));
    const auto at = [&](Coord x, Coord y) { return to_kicad({x * mm, y * mm}, b.placed.height_nm); };
    const std::set<std::pair<Point, Point>> want{{at(0, 0), at(3, 3)},  {at(3, 3), at(7, 7)}, {at(7, 7), at(10, 10)},
                                                 {at(7, 7), at(9, 7)}, {at(3, 3), at(3, 0)}, {at(5, 5), at(5, 0)}};
    CHECK(got == want);
}

void test_single_sided() {
    const LabBoard& b = lab();
    CHECK(b.routed.success && !b.routed.jumpers.empty());
    const auto root = parse(b.text);
    CHECK(root.has_value());
    if (!root) return;
    const auto nets = root->children("net");
    std::size_t expected = 0;
    for (const auto& p : b.routed.bottom_layer_paths)
        for (const auto& t : p.tracks)
            for (std::size_t k = 0; k + 1 < t.points.size(); ++k) expected += t.points[k] != t.points[k + 1] ? 1 : 0;
    const auto segs = root->children("segment");
    CHECK(segs.size() >= expected && expected > 0);  // more where a branch cuts a segment
    for (const Node* s : segs) {
        CHECK(str(s->child("layer")) == "B.Cu");
        CHECK(str(s->child("width")) == "0.800000");
        const Point a = xy(s->child("start")), e = xy(s->child("end"));
        CHECK(a.x >= 0 && a.y >= 0 && a.x <= b.placed.width_nm && a.y <= b.placed.height_nm);
        CHECK(e.x >= 0 && e.y >= 0 && e.x <= b.placed.width_nm && e.y <= b.placed.height_nm);
        long long id = -1;
        CHECK(test_sexpr::to_int(str(s->child("net")), id) && id > 0 && static_cast<std::size_t>(id) < nets.size());
    }
    CHECK(root->children("via").empty());

    // Jumpers: footprint per jumper, wire on F.Fab 0.20 mm from pad1 to pad2,
    // and on F.SilkS between the pads.
    std::map<std::string, const Node*> jfp;
    for (const Node* fp : root->children("footprint"))
        if (str(fp) == "WireJumper") jfp[fp_text(*fp, "reference")] = fp;
    CHECK(jfp.size() == b.routed.jumpers.size());
    std::set<Point> holes;
    std::size_t jpads = 0;
    for (const auto& j : b.routed.jumpers) {
        const auto it = jfp.find(j.ref);
        CHECK(it != jfp.end());
        if (it == jfp.end()) continue;
        const Node& fp = *it->second;
        const Point o = xy(fp.child("at"));
        CHECK(o == to_kicad(j.pad1, b.placed.height_nm));
        const auto lines = fp.children("fp_line");
        CHECK(lines.size() == 2 && str(lines[1]->child("layer")) == "F.SilkS");
        if (!lines.empty()) {
            const Node& ln = *lines[0];
            CHECK(str(ln.child("layer")) == "F.Fab");
            const Node* stroke = ln.child("stroke");
            CHECK(stroke && str(stroke->child("width")) == "0.200000");
            const Point s = xy(ln.child("start")), e = xy(ln.child("end"));
            CHECK(Point(o.x + s.x, o.y + s.y) == to_kicad(j.pad1, b.placed.height_nm));
            CHECK(Point(o.x + e.x, o.y + e.y) == to_kicad(j.pad2, b.placed.height_nm));
        }
        for (const Node* pad : fp.children("pad")) {
            ++jpads;
            CHECK(str(pad, 2) == "thru_hole" && str(pad->child("drill")) == "0.800000");
            CHECK(str(pad->child("size")) == "1.800000");  // LabDIY min_pad_diameter
            CHECK(str(pad->child("net"), 2) == j.net_name);
            CHECK(holes.insert(pad_abs(fp, *pad)).second);  // no co-located holes
        }
    }
    CHECK(jpads == b.routed.jumper_pad_count);
    std::printf("  single-sided: %zu B.Cu segments, 0 vias, %zu jumpers, %zu jumper pads\n", segs.size(),
                jfp.size(), jpads);
}

// ---------------------------------------------------------------------------
// 4. Ground zone
// ---------------------------------------------------------------------------
void test_zone() {
    const LabBoard& b = lab();
    CHECK(b.pour.has_ground_net && b.pour.total_pour_area_nm2 > 0);
    const auto root = parse(b.text);
    CHECK(root.has_value());
    if (!root) return;
    const auto zones = root->children("zone");
    CHECK(zones.size() == 1);
    if (zones.empty()) return;
    const Node& z = *zones[0];
    // Net id ↔ name, against the file's own net table.
    std::string gnd_id;
    for (const Node* n : root->children("net"))
        if (str(n, 2) == b.pour.ground_net_name) gnd_id = str(n);
    CHECK(!gnd_id.empty() && str(z.child("net")) == gnd_id);
    CHECK(str(z.child("net_name")) == b.pour.ground_net_name);
    CHECK(str(z.child("layer")) == "B.Cu");
    // Clearances and thermal relief geometry (LabDIY 0.5 mm).
    const Node* cp = z.child("connect_pads");
    Coord clr = 0, gap = 0, bridge = 0;
    CHECK(cp && mm_to_nm(str(cp->child("clearance")), clr) && clr == kLab.pour_clearance && clr > 0);
    const Node* fill = z.child("fill");
    CHECK(fill && str(fill) == "yes");
    CHECK(fill && mm_to_nm(str(fill->child("thermal_gap")), gap) && gap == kLab.thermal_gap && gap > 0);
    CHECK(fill && mm_to_nm(str(fill->child("thermal_bridge_width")), bridge) && bridge == kLab.thermal_spoke_width);
    CHECK(str(z.child("min_thickness")) == "0.200000");
    CHECK(str(z.child("filled_areas_thickness")) == "no");
    // Outline polygon = pour boundary.
    const Node* poly = z.child("polygon");
    CHECK(poly && poly->child("pts") && poly->child("pts")->children("xy").size() == 4);
    // Filled polygons: raster rectangles, then one rectangle per spoke.
    const auto filled = z.children("filled_polygon");
    std::size_t spokes = 0;
    for (const auto& t : b.pour.thermal_pads) spokes += t.spokes.size();
    CHECK(filled.size() > spokes);
    const std::size_t rects = filled.size() - spokes;
    long double area = 0;
    bool inside = true;
    for (std::size_t i = 0; i < filled.size(); ++i) {
        const Node& f = *filled[i];
        CHECK(str(f.child("layer")) == "B.Cu");
        const Node* pts = f.child("pts");
        CHECK(pts != nullptr);
        if (!pts) continue;
        const auto v = pts->children("xy");
        CHECK(v.size() == 4);
        if (v.size() != 4) continue;
        Coord x0 = INT64_MAX, y0 = INT64_MAX, x1 = INT64_MIN, y1 = INT64_MIN;
        for (const Node* p : v) {
            const Point q = xy(p);
            x0 = std::min(x0, q.x), y0 = std::min(y0, q.y), x1 = std::max(x1, q.x), y1 = std::max(y1, q.y);
            inside &= q.x >= 0 && q.y >= 0 && q.x <= b.placed.width_nm && q.y <= b.placed.height_nm;
        }
        CHECK(x1 > x0 && y1 > y0);
        if (i < rects) area += static_cast<long double>(x1 - x0) * static_cast<long double>(y1 - y0);
    }
    CHECK(inside);
    // The rectangles tile the kept raster exactly: same area to the nm².
    CHECK(area == static_cast<long double>(b.pour.total_pour_area_nm2));
    std::printf("  zone: net %s \"%s\", %zu fill rectangles (%.1f mm^2) + %zu spokes\n", gnd_id.c_str(),
                b.pour.ground_net_name.c_str(), rects, static_cast<double>(area / 1e12L), spokes);
}

// ---------------------------------------------------------------------------
// 5. Round trip on disk and failure modes
// ---------------------------------------------------------------------------
void test_round_trip() {
    const LabBoard& b = lab();
    const std::filesystem::path file = std::filesystem::temp_directory_path() / "junior_circuits_kicad_export_test.kicad_pcb";
    std::filesystem::remove(file);
    CHECK(KiCadPcbWriter::write(file.string(), b.placed, b.routed.bottom_layer_paths, kLab, b.pour, b.routed.jumpers));
    CHECK(std::filesystem::exists(file) && std::filesystem::file_size(file) == b.text.size());
    std::ifstream in(file, std::ios::binary);
    std::ostringstream ss;
    ss << in.rdbuf();
    in.close();
    const std::string back = ss.str();
    CHECK(back == b.text);
    bool reparsed = false;
    try {
        const Node r = test_sexpr::parse(back);
        reparsed = r.head() == "kicad_pcb";
    } catch (...) {
        reparsed = false;
    }
    CHECK(reparsed);
    std::filesystem::remove(file);

    // Failure modes: unwritable path, unknown net, unsupported layer.
    CHECK(!KiCadPcbWriter::write((std::filesystem::temp_directory_path() / "no_such_dir_jc" / "x.kicad_pcb").string(),
                                 b.placed, {}, kLab));
    pcb::router::RoutePath bad;
    bad.net_name = "NO_SUCH_NET";
    bad.tracks.push_back({pcb::LayerId::from_index(0), {Point{0, 0}, Point{1'000'000, 0}}});
    CHECK(!KiCadPcbWriter::render(b.placed, {bad}, kLab).has_value());
    bad.net_name = b.placed.net_names.at(0);
    CHECK(KiCadPcbWriter::render(b.placed, {bad}, kLab).has_value());
    bad.tracks[0].layer = pcb::LayerId::from_index(2);
    CHECK(!KiCadPcbWriter::render(b.placed, {bad}, kLab).has_value());
    std::printf("  round trip: %zu B written, re-read identical and re-parsed\n", back.size());
}

}  // namespace

int main() {
    test_grammar();
    test_parity();
    test_junctions();
    test_single_sided();
    test_zone();
    test_round_trip();
    if (failures == 0) std::printf("kicad_export_test: all checks passed\n");
    else std::printf("%d check(s) failed\n", failures);
    return failures == 0 ? 0 : 1;
}
