// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file fabrication_export_test.cpp
// @brief Phase 4C.2 tests: RS-274X syntax and aperture dictionary, exact
//        G36/G37 pour regions, Excellon tools / hits / deduplication, and
//        the full fabrication package of the routed, poured LabDIY amplifier;
//        Phase 5C: the 2-layer package (F_Cu.gbr, layer split, via drills).
//
// The files are parsed back here with a minimal independent reader, so the
// checks do not trust the writer's own bookkeeping. Units: nm, y up.
#include "export/drill_writer.hpp"
#include "export/fabrication_exporter.hpp"
#include "export/gerber_writer.hpp"
#include "footprint/component_mapper.hpp"
#include "footprint/footprint_db.hpp"
#include "placer/auto_placer.hpp"
#include "plane/ground_pour.hpp"
#include "router/wire_jumper.hpp"
#include "spice/asc_parser.hpp"

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

using pcb::Box;
using pcb::Coord;
using pcb::Point;
using pcb::exporter::DrillWriter;
using pcb::exporter::FabricationExporter;
using pcb::exporter::GerberWriter;
using pcb::footprint::DesignRules;
using pcb::footprint::RulePreset;

static int failures = 0;
#define CHECK(cond)                                                                                \
    do {                                                                                           \
        if (!(cond)) { std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); ++failures; }   \
    } while (0)

namespace {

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

/// The routed + poured LabDIY amplifier, computed once.
struct Amp {
    pcb::placer::PlacedBoard              placed;
    pcb::router::JumperRoutingResult      routed;
    pcb::plane::GroundPourResult          pour;
};
const Amp& amp() {
    static const Amp a = [] {
        Amp x;
        const auto design = pcb::footprint::ComponentMapper{}.map(pcb::spice::parse_asc(kAmp));
        x.placed = pcb::placer::AutoPlacer::place(design, kLab, pcb::placer::PlacerConfig::for_rules(kLab));
        x.routed = pcb::router::WireJumperSynthesizer::route_with_jumpers(x.placed, kLab);
        x.pour = pcb::plane::GroundPourEngine::generate(x.routed.physical_board, x.routed.bottom_layer_paths, kLab);
        return x;
    }();
    return a;
}

std::vector<std::string> lines_of(const std::string& s) {
    std::vector<std::string> out;
    std::istringstream in(s);
    for (std::string l; std::getline(in, l);) out.push_back(l);
    return out;
}

/// "X123Y-45D01*" → {123, −45, 1}; false if the line is not a coordinate op.
bool parse_op(const std::string& l, Point& p, int& d) {
    long long x = 0, y = 0;
    int op = 0, n = 0;
    if (std::sscanf(l.c_str(), "X%lldY%lldD%d*%n", &x, &y, &op, &n) != 3 || n != static_cast<int>(l.size())) return false;
    p = {x, y};
    d = op;
    return true;
}

/// Minimal RS-274X reader: aperture dictionary and usage statistics.
struct GerberStats {
    std::map<int, std::string> apertures;  // D code → "C,1.800000"
    std::set<int>              used;
    bool                       use_before_define = false;
    int                        flashes = 0, draws = 0, moves = 0, regions = 0, arcs = 0;
    std::vector<std::vector<Point>> region_contours;
};
GerberStats scan(const std::string& file) {
    GerberStats g;
    std::vector<Point>* contour = nullptr;
    for (const std::string& l : lines_of(file)) {
        int d = 0;
        Point p;
        if (l.rfind("%ADD", 0) == 0) {
            int code = 0, n = 0;
            std::sscanf(l.c_str(), "%%ADD%d%n", &code, &n);
            g.apertures[code] = l.substr(static_cast<std::size_t>(n), l.size() - static_cast<std::size_t>(n) - 2);
        } else if (l == "G36*") {
            g.region_contours.emplace_back();
            contour = &g.region_contours.back();
            ++g.regions;
        } else if (l == "G37*") {
            contour = nullptr;
        } else if (l.rfind("G03", 0) == 0) {
            ++g.arcs;
        } else if (parse_op(l, p, d)) {
            if (contour) contour->push_back(p);
            else if (d == 3) ++g.flashes;
            else if (d == 1) ++g.draws;
            else ++g.moves;
        } else if (l.size() >= 3 && l[0] == 'D' && l.back() == '*') {
            const int code = std::atoi(l.c_str() + 1);
            if (!g.apertures.contains(code)) g.use_before_define = true;
            g.used.insert(code);
        }
    }
    return g;
}

/// Header and trailer required by the spec, in order.
void check_envelope(const std::string& f) {
    const auto ls = lines_of(f);
    CHECK(!ls.empty() && ls.back() == "M02*");
    CHECK(std::count(ls.begin(), ls.end(), "M02*") == 1);
    const auto pos = [&](std::string_view s) {
        return std::find(ls.begin(), ls.end(), s) - ls.begin();
    };
    const auto mo = pos("%MOMM*%"), fs = pos("%FSLAX46Y46*%"), ip = pos("%IPPOS*%"), lp = pos("%LPD*%");
    CHECK(mo < fs && fs < ip && ip < lp && lp < static_cast<long>(ls.size()));
    for (std::size_t i = 0; i < ls.size(); ++i) {
        const auto& l = ls[i];
        CHECK(!l.empty() && (l.back() == '*' || l.back() == '%'));  // every statement terminated
        if (l.rfind("%ADD", 0) == 0) CHECK(static_cast<long>(i) > lp);
    }
}

// ---------------------------------------------------------------------------
// 1. RS-274X syntax and apertures
// ---------------------------------------------------------------------------
void test_gerber_syntax() {
    CHECK(pcb::exporter::format_mm6(1'800'000) == "1.800000");
    CHECK(pcb::exporter::format_mm6(-2'540'000) == "-2.540000");
    CHECK(pcb::exporter::format_mm6(63'500) == "0.063500");
    CHECK(FabricationExporter::inscribed_square_side(1'800'000) == 1'272'792);  // ⌊1.8/√2⌋ mm
    CHECK(2 * pcb::Wide{1'272'792} * 1'272'792 <= pcb::Wide{1'800'000} * 1'800'000);
    CHECK(2 * pcb::Wide{1'272'793} * 1'272'793 > pcb::Wide{1'800'000} * 1'800'000);

    GerberWriter g{"Copper,L1,Bot"};
    const int c18 = g.circle_aperture(1'800'000);
    const int c16 = g.circle_aperture(1'600'000);
    const int sq = g.rect_aperture(1'272'792, 1'272'792);
    const int tr = g.circle_aperture(800'000);
    CHECK(c18 == 10 && c16 == 11 && sq == 12 && tr == 13 && g.circle_aperture(1'800'000) == 10);
    CHECK(g.aperture_count() == 4);
    g.flash(c18, {12'700'000, 15'240'000});
    g.flash(c18, {15'240'000, 15'240'000});  // same aperture: no second D10*
    g.flash(sq, {2'540'000, 2'540'000});
    const std::vector<Point> pl{{0, 0}, {1'000'001, 0}, {1'000'001, -3}};
    g.draw(tr, pl);
    g.circle(tr, {5'000'000, 5'000'000}, 1'500'000);
    const std::string f = g.str();
    check_envelope(f);
    CHECK(f.find("%ADD10C,1.800000*%\n%ADD11C,1.600000*%\n%ADD12R,1.272792X1.272792*%\n%ADD13C,0.800000*%\n") != std::string::npos);
    CHECK(f.find("D10*\nX12700000Y15240000D03*\nX15240000Y15240000D03*\nD12*\nX2540000Y2540000D03*\n") != std::string::npos);
    CHECK(f.find("D13*\nX0Y0D02*\nX1000001Y0D01*\nX1000001Y-3D01*\n") != std::string::npos);  // nm exact
    CHECK(f.find("X6500000Y5000000D02*\nG03X6500000Y5000000I-1500000J0D01*\nG01*\n") != std::string::npos);
    const GerberStats s = scan(f);
    CHECK(!s.use_before_define && s.flashes == 3 && s.draws == 2 && s.arcs == 1);

    // The amplifier's copper layer.
    const Amp& a = amp();
    const std::string cu = FabricationExporter::bottom_copper(a.placed, a.routed.bottom_layer_paths, a.pour, kLab,
                                                              a.routed.jumpers);
    check_envelope(cu);
    const GerberStats st = scan(cu);
    CHECK(!st.use_before_define);
    for (const int d : st.used) CHECK(st.apertures.contains(d) && d >= 10);
    for (const auto& [d, def] : st.apertures) CHECK(st.used.contains(d));  // no dead definitions
    std::set<std::string> defs;
    for (const auto& [d, def] : st.apertures) defs.insert(def);
    CHECK(defs.size() == st.apertures.size());          // deduplicated
    CHECK(defs.contains("C,0.800000"));                 // LabDIY track
    CHECK(defs.contains("C,1.800000"));                 // LabDIY land
    CHECK(defs.contains("C,0.500000"));                 // thermal spoke
    CHECK(defs.contains("R,1.272792X1.272792"));        // pin-1 squares
    // Flashes: every plated component pad + every unique jumper land.
    std::size_t plated = 0, squares = 0;
    for (const auto& c : a.placed.components)
        for (const auto& pd : c.footprint().pads) {
            plated += pd.plated ? 1 : 0;
            squares += pd.plated && pd.is_pin1_square ? 1 : 0;
        }
    std::set<Point> lands;
    for (const auto& j : a.routed.jumpers) { lands.insert(j.pad1); lands.insert(j.pad2); }
    CHECK(st.flashes == static_cast<int>(plated + lands.size()));
    CHECK(squares > 0);
    std::printf("  B_Cu: %zu apertures, %d flashes (%zu pin-1 squares, %zu jumper lands), %d draws, %d regions\n",
                st.apertures.size(), st.flashes, squares, lands.size(), st.draws, st.regions);

    // Edge cuts: exactly the rectangle, closed, 0.15 mm.
    const std::string ec = FabricationExporter::edge_cuts(a.placed);
    check_envelope(ec);
    const std::string w = std::to_string(a.placed.width_nm), h = std::to_string(a.placed.height_nm);
    CHECK(ec.find("%ADD10C,0.150000*%") != std::string::npos);
    CHECK(ec.find("D10*\nX0Y0D02*\nX" + w + "Y0D01*\nX" + w + "Y" + h + "D01*\nX0Y" + h + "D01*\nX0Y0D01*\nM02*") !=
          std::string::npos);
}

// ---------------------------------------------------------------------------
// 2. Ground pour polygon integrity
// ---------------------------------------------------------------------------
/// Vertical text is the horizontal one turned 90° counter-clockwise.
void test_vertical_text() {
    pcb::exporter::GerberWriter across{"Legend,Top"}, up{"Legend,Top"};
    across.text(across.circle_aperture(150'000), {0, 0}, 600'000, "L");  // "06,00,40": down, then right
    up.text(up.circle_aperture(150'000), {0, 0}, 600'000, "L", true);
    CHECK(across.str().find("X0Y600000D02*\nX0Y0D01*\nX400000Y0D01*\n") != std::string::npos);
    CHECK(up.str().find("X-600000Y0D02*\nX0Y0D01*\nX0Y400000D01*\n") != std::string::npos);
}

void test_pour_regions() {
    // Synthetic raster: an L shape + a separate square, odd step (exactness of s/2).
    pcb::plane::PourRaster r;
    r.origin = {1'000, 2'000};
    r.step = 127'001;
    r.nx = 5;
    r.ny = 4;
    r.fill = {1, 1, 1, 0, 0,   // j = 0
              1, 1, 1, 0, 1,   // j = 1
              1, 0, 0, 0, 0,   // j = 2
              1, 0, 0, 0, 0};  // j = 3
    const std::vector<Box> rects = FabricationExporter::pour_rectangles(r);
    // Expected: [0..2]×[0..1], [4]×[1], [0]×[2..3].
    const Coord lo = 63'500, hi = 63'501;
    const auto box = [&](int i0, int j0, int i1, int j1) {
        return Box{{r.node(i0, j0).x - lo, r.node(i0, j0).y - lo}, {r.node(i1, j1).x + hi, r.node(i1, j1).y + hi}};
    };
    CHECK(rects.size() == 3);
    const std::set<std::pair<Point, Point>> got = [&] {
        std::set<std::pair<Point, Point>> s;
        for (const Box& b : rects) s.emplace(b.min, b.max);
        return s;
    }();
    for (const Box& e : {box(0, 0, 2, 1), box(4, 1, 4, 1), box(0, 2, 0, 3)}) CHECK(got.contains({e.min, e.max}));

    // The amplifier pour: G36/G37 blocks == rectangles, vertex for vertex.
    const Amp& a = amp();
    const std::string cu = FabricationExporter::bottom_copper(a.placed, a.routed.bottom_layer_paths, a.pour, kLab,
                                                              a.routed.jumpers);
    const GerberStats st = scan(cu);
    const std::vector<Box> amp_rects = FabricationExporter::pour_rectangles(a.pour.raster);
    CHECK(st.regions == static_cast<int>(amp_rects.size()) && st.regions > 0);
    pcb::Wide area = 0;
    bool vertices_exact = st.region_contours.size() == amp_rects.size();
    for (std::size_t k = 0; k < amp_rects.size() && vertices_exact; ++k) {
        const Box& b = amp_rects[k];
        const std::vector<Point> want{b.min, {b.max.x, b.min.y}, b.max, {b.min.x, b.max.y}, b.min};
        vertices_exact = st.region_contours[k] == want;
        area += pcb::Wide{b.width()} * b.height();
    }
    CHECK(vertices_exact);
    CHECK(area == a.pour.total_pour_area_nm2);  // no square lost or duplicated
    // Point-sample every raster node: inside exactly one region iff filled.
    const auto& R = a.pour.raster;
    int mismatches = 0;
    for (int j = 0; j < R.ny; ++j)
        for (int i = 0; i < R.nx; ++i) {
            const Point n = R.node(i, j);
            int inside = 0;
            for (const Box& b : amp_rects) inside += (n.x > b.min.x && n.x < b.max.x && n.y > b.min.y && n.y < b.max.y) ? 1 : 0;
            mismatches += inside != (R.at(i, j) ? 1 : 0);
        }
    CHECK(mismatches == 0);
    std::printf("  pour: %zu regions, %.3f mm2 (== pour area), %d node mismatches\n", amp_rects.size(),
                static_cast<double>(area) / 1e12, mismatches);
}

// ---------------------------------------------------------------------------
// 3. Excellon
// ---------------------------------------------------------------------------
void test_drill() {
    CHECK(pcb::exporter::format_mm_trim(12'700'000) == "12.7");
    CHECK(pcb::exporter::format_mm_trim(3'000'000) == "3.0");
    CHECK(pcb::exporter::format_mm_trim(-810'000) == "-0.81");
    CHECK(pcb::exporter::format_mm_trim(1) == "0.000001");

    DrillWriter d;
    CHECK(d.add_hole({1'270'000, 2'540'000}, 800'000));
    CHECK(!d.add_hole({1'270'000, 2'540'000}, 800'000));  // coincident: one hit
    CHECK(!d.add_hole({0, 0}, 0));
    CHECK(d.add_hole({0, 0}, 1'000'000));
    CHECK(d.add_hole({5'000'000, 0}, 3'200'000, false));
    CHECK(d.hole_count() == 3 && d.duplicates_dropped() == 1);
    const std::string s = d.str();
    CHECK(s.rfind("M48\n", 0) == 0 && s.find("METRIC,LZ\n") != std::string::npos);
    CHECK(s.find("T01C0.800\nT02C3.200\nT03C1.000\n%\n") != std::string::npos);
    CHECK(s.find("T01\nX1.27Y2.54\nT02\nX5.0Y0.0\nT03\nX0.0Y0.0\nM30\n") != std::string::npos);
    CHECK(s.size() >= 4 && s.substr(s.size() - 4) == "M30\n");

    // Amplifier: parse the program back.
    const Amp& a = amp();
    const DrillWriter dw = FabricationExporter::drill(a.placed, a.routed.jumpers);
    const std::string prog = dw.str();
    std::map<int, std::string> tools;
    std::map<int, std::set<std::pair<std::string, std::string>>> hits;
    int current = -1;
    bool in_header = true;
    for (const std::string& l : lines_of(prog)) {
        int t = 0;
        char dia[32] = {};
        if (in_header && std::sscanf(l.c_str(), "T%dC%31s", &t, dia) == 2) tools[t] = dia;
        else if (l == "%") in_header = false;
        else if (!in_header && l.size() > 1 && l[0] == 'T' && std::sscanf(l.c_str(), "T%d", &t) == 1) current = t;
        else if (!in_header && l[0] == 'X') {
            const auto y = l.find('Y');
            CHECK(hits[current].emplace(l.substr(1, y - 1), l.substr(y + 1)).second);  // no repeated hit
        }
    }
    CHECK(tools[1] == "0.800" && tools[2] == "3.200");
    CHECK(hits[2].size() == 4);  // the four M3 corners
    // Expected T01 hits computed independently: 0.8 mm leads + unique jumper holes.
    std::size_t leads08 = 0, other = 0;
    for (const auto& c : a.placed.components)
        for (const auto& pd : c.footprint().pads) (pd.drill == 800'000 ? leads08 : other) += 1;
    std::set<Point> jh;
    for (const auto& j : a.routed.jumpers) { jh.insert(j.pad1); jh.insert(j.pad2); }
    std::size_t other_hits = 0;
    for (const auto& [t, hs] : hits) other_hits += t >= 3 ? hs.size() : 0;
    std::printf("  drill: T01 %zu hits (%zu leads + %zu jumper holes), T02 %zu, other tools %zu hits, %zu dup dropped\n",
                hits[1].size(), leads08, jh.size(), hits[2].size(), other_hits, dw.duplicates_dropped());
    CHECK(hits[1].size() == leads08 + jh.size());
    CHECK(other_hits == other);
    CHECK(dw.duplicates_dropped() == 2 * a.routed.jumpers.size() - jh.size());  // shared jumper holes
    CHECK(dw.hole_count() == leads08 + other + jh.size() + 4);
}

// ---------------------------------------------------------------------------
// 4. End-to-end package
// ---------------------------------------------------------------------------
void test_package() {
    const Amp& a = amp();
    CHECK(a.routed.success && a.pour.has_ground_net && !a.routed.jumpers.empty());
    const std::filesystem::path dir = std::filesystem::current_path() / "fab_export_test_out";
    std::filesystem::remove_all(dir);
    const bool ok = FabricationExporter::export_package(dir.string(), a.placed, a.routed.bottom_layer_paths, a.pour,
                                                        kLab, a.routed.jumpers);
    CHECK(ok);
    const auto read = [&](const char* name) {
        std::ifstream f(dir / name, std::ios::binary);
        std::ostringstream ss;
        ss << f.rdbuf();
        return ss.str();
    };
    const std::string cu = read("B_Cu.gbr"), ec = read("Edge_Cuts.gbr"), sk = read("F_Silkscreen.gbr"), dr = read("drill.drl");
    CHECK(!cu.empty() && !ec.empty() && !sk.empty() && !dr.empty());
    // Files on disk == in-memory layers (nothing lost in I/O, LF line ends).
    CHECK(cu == FabricationExporter::bottom_copper(a.placed, a.routed.bottom_layer_paths, a.pour, kLab, a.routed.jumpers));
    CHECK(ec == FabricationExporter::edge_cuts(a.placed));
    CHECK(sk == FabricationExporter::silkscreen(a.placed, a.routed.jumpers, kLab));
    CHECK(dr == FabricationExporter::drill(a.placed, a.routed.jumpers).str());
    CHECK(cu.find('\r') == std::string::npos);

    check_envelope(cu);
    check_envelope(ec);
    check_envelope(sk);
    const GerberStats c = scan(cu), e = scan(ec), s = scan(sk);
    CHECK(c.regions > 0 && c.flashes > 0 && c.draws > 0);        // pour, pads, tracks + spokes
    CHECK(e.draws == 4 && e.moves == 1 && e.flashes == 0 && e.regions == 0);
    CHECK(s.flashes == 0 && s.regions == 0);
    // Silkscreen: 4 M3 circles (+ polarity dots), one closed body outline
    // per component, one wire per jumper, text strokes.
    std::size_t squares = 0;
    for (const auto& comp : a.placed.components)
        for (const auto& pd : comp.footprint().pads) squares += pd.is_pin1_square ? 1 : 0;
    CHECK(s.arcs == static_cast<int>(4 + squares));
    CHECK(s.draws > static_cast<int>(4 * a.placed.components.size() + a.routed.jumpers.size()));
    CHECK(sk.find("C,0.300000*%") != std::string::npos);  // jumper wire graphic
    CHECK(dr.find("T02C3.200") != std::string::npos && dr.rfind("M30\n") == dr.size() - 4);
    // Every silkscreen coordinate lies on the board.
    bool on_board = true;
    for (const std::string& l : lines_of(sk)) {
        Point p;
        int d = 0;
        if (parse_op(l, p, d)) on_board &= p.x >= 0 && p.y >= 0 && p.x <= a.placed.width_nm && p.y <= a.placed.height_nm;
    }
    CHECK(on_board);
    std::printf("  package: B_Cu %zu B, Edge_Cuts %zu B, F_Silkscreen %zu B (%d strokes, %d arcs), drill %zu B -> %s\n",
                cu.size(), ec.size(), sk.size(), s.draws, s.arcs, dr.size(), dir.string().c_str());

    // A path that cannot be a directory (an existing file) fails cleanly.
    CHECK(!FabricationExporter::export_package((dir / "B_Cu.gbr").string(), a.placed, a.routed.bottom_layer_paths,
                                               a.pour, kLab, a.routed.jumpers));
}

// ---------------------------------------------------------------------------
// 5. 2-layer package (Phase 5C): F_Cu.gbr, per-layer tracks, via rings + drills
// ---------------------------------------------------------------------------
void test_two_layer_package() {
    const DesignRules fab = DesignRules::for_preset(RulePreset::FabHouse);
    const auto design = pcb::footprint::ComponentMapper{}.map(pcb::spice::parse_asc(kAmp));
    const auto placed = pcb::placer::AutoPlacer::place(design, fab, pcb::placer::PlacerConfig::for_rules(fab));
    const auto routed = pcb::router::BoardBridge::route(placed, fab, 2);
    CHECK(routed.success);
    std::vector<pcb::router::RoutePath> paths = routed.routed_paths;
    // The amplifier routes without vias, so one synthetic net crossing
    // layers through two vias is added: the file contents, not the
    // geometry, are under test here.
    pcb::router::RoutePath x;
    x.net_name = paths.front().net_name;
    x.vias = {Point{5'080'000, 5'080'000}, Point{7'620'000, 5'080'000}};
    x.tracks.push_back({pcb::LayerId::from_index(0), {Point{2'540'000, 5'080'000}, Point{5'080'000, 5'080'000}}});
    x.tracks.push_back({pcb::LayerId::from_index(1), {Point{5'080'000, 5'080'000}, Point{7'620'000, 5'080'000}}});
    x.tracks.push_back({pcb::LayerId::from_index(0), {Point{7'620'000, 5'080'000}, Point{7'620'000, 7'620'000}}});
    paths.push_back(x);

    std::size_t top_segs = 0, bot_segs = 0, vias = 0, plated = 0, square = 0;
    for (const auto& p : paths) {
        vias += p.vias.size();
        for (const auto& t : p.tracks) (t.layer.index() == 0 ? top_segs : bot_segs) += t.points.size() - 1;
    }
    for (const auto& c : placed.components)
        for (const auto& pd : c.footprint().pads) {
            plated += pd.plated ? 1 : 0;
            square += pd.plated && pd.is_pin1_square ? 1 : 0;
        }
    CHECK(top_segs > 0 && bot_segs > 0 && vias == 2);

    const std::filesystem::path dir = std::filesystem::current_path() / "fab_export_2layer_out";
    std::filesystem::remove_all(dir);
    CHECK(FabricationExporter::export_package(dir.string(), placed, paths, {}, fab, {}, 2));
    for (const char* f : {"F_Cu.gbr", "B_Cu.gbr", "Edge_Cuts.gbr", "F_Silkscreen.gbr", "drill.drl"})
        CHECK(std::filesystem::exists(dir / f));
    const auto read = [&](const char* name) {
        std::ifstream f(dir / name, std::ios::binary);
        std::ostringstream ss;
        ss << f.rdbuf();
        return ss.str();
    };
    const std::string top = read("F_Cu.gbr"), bot = read("B_Cu.gbr"), drl = read("drill.drl");
    CHECK(top == FabricationExporter::top_copper(placed, paths, fab));
    check_envelope(top);
    check_envelope(bot);
    CHECK(top.find("%TF.FileFunction,Copper,L1,Top*%") != std::string::npos);
    CHECK(bot.find("%TF.FileFunction,Copper,L2,Bot*%") != std::string::npos);
    const GerberStats t = scan(top), b = scan(bot);
    // Each layer: every plated pad + every via flashed; only its own tracks drawn.
    CHECK(t.flashes == static_cast<int>(plated + vias) && b.flashes == static_cast<int>(plated + vias));
    CHECK(t.draws == static_cast<int>(top_segs) && b.draws == static_cast<int>(bot_segs));
    CHECK(t.regions == 0 && b.regions == 0);  // no pour in this package
    CHECK(top.find("C,0.800000*%") != std::string::npos);  // via ring aperture (FabHouse 0.80 mm)
    CHECK(top.find("C,0.250000*%") != std::string::npos);  // track aperture
    CHECK(square > 0 && top.find("R,") != std::string::npos);
    // Drill: vias are plated holes with their own tool (0.40 mm).
    const DrillWriter d = FabricationExporter::drill(placed, {}, paths, fab);
    CHECK(drl == d.str());
    CHECK(d.hit_count(fab.via_drill) == vias);
    CHECK(d.tools().contains(fab.via_drill) && d.tools().at(fab.via_drill) >= 3);
    CHECK(drl.find("C0.400") != std::string::npos);
    // The 1-layer drill of the same board has no via holes.
    CHECK(FabricationExporter::drill(placed, {}).hit_count(fab.via_drill) == 0);
    // An unsupported layer count is refused without writing.
    CHECK(!FabricationExporter::export_package((dir / "x").string(), placed, paths, {}, fab, {}, 3));
    CHECK(!std::filesystem::exists(dir / "x"));
    std::printf("  2-layer package: F_Cu %zu B (%d flashes, %d draws), B_Cu %zu B (%d draws), %zu via drills\n",
                top.size(), t.flashes, t.draws, bot.size(), b.draws, d.hit_count(fab.via_drill));
}

}  // namespace

int main() {
    test_gerber_syntax();
    test_vertical_text();
    test_pour_regions();
    test_drill();
    test_package();
    test_two_layer_package();
    if (failures == 0) std::printf("fabrication_export_test: all checks passed\n");
    else std::printf("%d check(s) failed\n", failures);
    return failures == 0 ? 0 : 1;
}
