// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file verified_circuits_test.cpp
// @brief Phase 6D golden tests: well-known reference circuits, checked against
//        pad tables written by hand from the datasheets.
//
// Problem solved
//   A board can pass DRC, connect every net and still be useless because a
//   pinout is wrong. The pipeline cannot find that by itself: mapper, router
//   and DRC all trust the same pin map. Here the expected net of every pad
//   comes from the manufacturer's datasheet (pin names in the comments), and
//   it is compared with the .kicad_pcb file, i.e. with what is manufactured.
//
// Method, for each circuit
//   .asc text -> load -> "Confirm All Suggested" -> run, as a 2-layer FabHouse
//   and as a 1-layer LabDIY board. Then the written .kicad_pcb is parsed again:
//     1. every pad of every part carries the net of the table, and no part is
//        missing or extra;
//     2. the copper joins all pads of each net: segments, vias and wire
//        jumpers, traced here without the project's own DRC code;
//     3. tracks, vias and pads of different nets keep the preset's clearance;
//     4. the project's own DRC passes and no net is unrouted;
//     5. the silkscreen can be read: nothing on a pad, on other legend or over
//        the board edge, references printed, ICs named by part number.
//
// Units: nm; .kicad_pcb numbers are mm, y down. Complexity: O(n²) per board in
// the number of copper items (a few hundred).
#include "asc_builder.hpp"
#include "footprint/design_rules.hpp"
#include "gui/gui_state.hpp"
#include "sexpr.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <numbers>
#include <numeric>
#include <set>
#include <string>
#include <utility>
#include <vector>

using pcb::footprint::RulePreset;
using pcb::gui::GuiState;
using test_asc::AscBuilder;
using test_sexpr::Node;
namespace fs = std::filesystem;

static int failures = 0;
#define CHECK(cond)                                                                                \
    do {                                                                                           \
        if (!(cond)) { std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); ++failures; }   \
    } while (0)

namespace {

/// Fresh folder for the schematics, their symbols and the boards.
const fs::path& workdir() {
    static const fs::path dir = [] {
        const fs::path d = fs::temp_directory_path() / "junior_verified_circuits_test";
        fs::remove_all(d);
        fs::create_directories(d);
        return d;
    }();
    return dir;
}

// ---------------------------------------------------------------------------
// Schematic + expectation
// ---------------------------------------------------------------------------

/// @brief A schematic and, independently of it, the net of every pad.
struct Circuit {
    explicit Circuit(std::string n) : name{std::move(n)} {}

    std::string                                     name;
    AscBuilder                                      asc{};
    std::map<std::string, std::vector<std::string>> pads{};    ///< ref -> nets of pads 1..N ("" = open)
    std::map<std::string, std::set<std::string>>    either{};  ///< two-lead parts without polarity

    /// Resistor, film capacitor, coil: either way round is correct.
    Circuit& two(const std::string& symbol, const std::string& ref, const std::string& value, const std::string& a,
                 const std::string& b) {
        asc.part(symbol, ref, value, {a, b});
        either[ref] = {a, b};
        return *this;
    }
    /// Supply or signal source: a 2-pin header, pad 1 = plus.
    Circuit& source(const std::string& ref, const std::string& value, const std::string& plus, const std::string& minus) {
        asc.part("voltage", ref, value, {plus, minus});
        pads[ref] = {plus, minus};
        return *this;
    }
    /// Any other part. `expected`: nets of pads 1..N, from the datasheet.
    Circuit& dev(const std::string& symbol, const std::string& ref, const std::string& value,
                 const std::vector<std::string>& nets, const std::vector<std::string>& expected,
                 const std::string& orient = "R0") {
        asc.part(symbol, ref, value, nets, orient);
        pads[ref] = expected;
        return *this;
    }
    /// One op-amp of a multi-unit package (In+, In-, V+, V-, OUT).
    Circuit& unit(const std::string& ref, const std::string& value, const std::vector<std::string>& nets) {
        asc.part("Opamps\\opamp2", ref, value, nets);
        return *this;
    }
    /// The package the units above belong to: nets of pads 1..N.
    Circuit& expect(const std::string& ref, const std::vector<std::string>& nets) {
        pads[ref] = nets;
        return *this;
    }
};

/// @brief Writes a symbol file next to the schematics: pin names in SpiceOrder,
///        as in LTspice's own .asy; the geometry comes from AscBuilder.
void write_symbol(const std::string& name, const std::vector<std::string>& pin_names) {
    const auto& at = AscBuilder::pins(name);
    CHECK(at.size() == pin_names.size());
    std::ofstream f(workdir() / (name + ".asy"), std::ios::binary);
    f << "Version 4\nSymbolType CELL\nSYMATTR Value " << name << "\nSYMATTR Prefix X\n";
    for (std::size_t i = 0; i < pin_names.size(); ++i)
        f << "PIN " << at[i].first << ' ' << at[i].second << " NONE 0\nPINATTR PinName " << pin_names[i]
          << "\nPINATTR SpiceOrder " << i + 1 << '\n';
}

// ---------------------------------------------------------------------------
// The .kicad_pcb, read back
// ---------------------------------------------------------------------------

/// @brief One piece of copper: a thick line (a pad or via is one of length 0).
struct Copper {
    double      x1, y1, x2, y2, r;  ///< nm
    unsigned    layers;             ///< bit 0 = F.Cu, bit 1 = B.Cu
    std::string net;
    std::string what;
    bool        pad = false;
};

double num(const Node* n, std::size_t k) {
    if (n == nullptr || k >= n->kids.size()) {
        std::printf("FAIL number missing in the .kicad_pcb\n");
        ++failures;
        return 0;
    }
    return std::stod(n->kids[k].atom) * 1e6;
}
std::string word(const Node* n, std::size_t k) { return n && k < n->kids.size() ? n->kids[k].atom : ""; }

double point_line(double px, double py, const Copper& c) {
    const double dx = c.x2 - c.x1, dy = c.y2 - c.y1, l2 = dx * dx + dy * dy;
    const double t = l2 > 0 ? std::clamp(((px - c.x1) * dx + (py - c.y1) * dy) / l2, 0.0, 1.0) : 0.0;
    return std::hypot(px - c.x1 - t * dx, py - c.y1 - t * dy);
}

/// Distance between the edges of two pieces of copper (<= 0: they touch).
double gap(const Copper& a, const Copper& b) {
    const auto side = [](const Copper& c, double x, double y) {
        return (c.x2 - c.x1) * (y - c.y1) - (c.y2 - c.y1) * (x - c.x1);
    };
    const bool cross = side(a, b.x1, b.y1) * side(a, b.x2, b.y2) < 0 && side(b, a.x1, a.y1) * side(b, a.x2, a.y2) < 0;
    const double d = cross ? 0.0
                           : std::min({point_line(a.x1, a.y1, b), point_line(a.x2, a.y2, b), point_line(b.x1, b.y1, a),
                                       point_line(b.x2, b.y2, a)});
    return d - a.r - b.r;
}

/// @brief A footprint of the file: its reference and the net of each pad.
struct FilePart {
    std::string                        ref;
    std::map<std::string, std::string> nets;  ///< pad number -> net ("" = none)
};

/// @brief The whole board. `wires`: the two ends of each wire jumper, as
///        indices into `copper`; they are joined above the board.
struct BoardFile {
    std::vector<FilePart>                            parts;
    std::vector<Copper>                              copper;
    std::vector<std::pair<std::size_t, std::size_t>> wires;
};

BoardFile read_board(const fs::path& file) {
    std::ifstream in(file, std::ios::binary);
    const std::string text{std::istreambuf_iterator<char>(in), {}};
    const Node root = test_sexpr::parse(text);
    CHECK(root.head() == "kicad_pcb");

    std::map<std::string, std::string> net_name;  // id -> name
    for (const Node* n : root.children("net")) net_name[word(n, 1)] = word(n, 2);

    BoardFile b;
    for (const Node* fp : root.children("footprint")) {
        FilePart part;
        for (const Node* t : fp->children("fp_text"))
            if (word(t, 1) == "reference") part.ref = word(t, 2);
        const Node* at = fp->child("at");
        const double ox = num(at, 1), oy = num(at, 2);
        const double turn = at->kids.size() > 3 ? std::stod(at->kids[3].atom) * std::numbers::pi / 180 : 0;
        for (const Node* pad : fp->children("pad")) {
            const std::string no = word(pad, 1);
            if (no.empty()) continue;  // mechanical hole
            const Node* net = pad->child("net");
            if (net != nullptr) CHECK(net_name[word(net, 1)] == word(net, 2));
            part.nets[no] = word(net, 2);
            // KiCad turns the local offset counter-clockwise on a y-down sheet.
            const double lx = num(pad->child("at"), 1), ly = num(pad->child("at"), 2);
            const double x = ox + lx * std::cos(turn) + ly * std::sin(turn);
            const double y = oy - lx * std::sin(turn) + ly * std::cos(turn);
            const double r = std::min(num(pad->child("size"), 1), num(pad->child("size"), 2)) / 2;
            const std::string layer = word(pad->child("layers"), 1);
            b.copper.push_back({x, y, x, y, r, layer == "*.Cu" ? 3U : layer == "F.Cu" ? 1U : 2U, part.nets[no],
                                part.ref + "." + no, true});
        }
        if (part.nets.empty()) continue;  // mounting hole
        if (word(fp, 1) != "WireJumper") {
            b.parts.push_back(std::move(part));
            continue;
        }
        // A jumper is wiring, not a part. Its line shows where the wire ends;
        // the second pad is absent if it shares the hole of another jumper.
        const Node* line = fp->child("fp_line");
        const Node* end = line ? line->child("end") : nullptr;
        const double ex = ox + num(end, 1), ey = oy + num(end, 2);
        const std::string net = part.nets.begin()->second;
        b.copper.push_back({ox, oy, ox, oy, 0, 3U, net, part.ref});
        b.copper.push_back({ex, ey, ex, ey, 0, 3U, net, part.ref});
        b.wires.emplace_back(b.copper.size() - 2, b.copper.size() - 1);
    }
    for (const Node* s : root.children("segment")) {
        const Node *p = s->child("start"), *q = s->child("end");
        b.copper.push_back({num(p, 1), num(p, 2), num(q, 1), num(q, 2), num(s->child("width"), 1) / 2,
                            word(s->child("layer"), 1) == "F.Cu" ? 1U : 2U, net_name[word(s->child("net"), 1)], "track"});
    }
    for (const Node* v : root.children("via")) {
        const Node* p = v->child("at");
        b.copper.push_back({num(p, 1), num(p, 2), num(p, 1), num(p, 2), num(v->child("size"), 1) / 2, 3U,
                            net_name[word(v->child("net"), 1)], "via"});
    }
    return b;
}

/// Step 1 of the file header: every pad against the datasheet table.
void check_pads(const Circuit& c, const BoardFile& b) {
    std::map<std::string, int> pads_on_net;
    for (const FilePart& p : b.parts)
        for (const auto& [no, net] : p.nets) ++pads_on_net[net];

    std::set<std::string> seen;
    for (const FilePart& p : b.parts) {
        CHECK(seen.insert(p.ref).second);
        const auto net = [&](std::size_t no) {
            const auto it = p.nets.find(std::to_string(no));
            return it == p.nets.end() ? std::string{"<no pad>"} : it->second;
        };
        if (const auto e = c.either.find(p.ref); e != c.either.end()) {
            const bool right = p.nets.size() == 2 && std::set<std::string>{net(1), net(2)} == e->second;
            if (!right) std::printf("  %s: wrong nets '%s', '%s'\n", p.ref.c_str(), net(1).c_str(), net(2).c_str());
            CHECK(right);
            continue;
        }
        const auto t = c.pads.find(p.ref);
        if (t == c.pads.end()) {
            std::printf("  unexpected part '%s'\n", p.ref.c_str());
            CHECK(t != c.pads.end());
            continue;
        }
        if (p.nets.size() != t->second.size())
            std::printf("  %s has %zu pads, datasheet %zu\n", p.ref.c_str(), p.nets.size(), t->second.size());
        CHECK(p.nets.size() == t->second.size());
        for (std::size_t i = 0; i < t->second.size(); ++i) {
            const std::string& want = t->second[i];
            const std::string got = net(i + 1);
            // An open pin may have a net, but then nothing else is on it.
            const bool right = want.empty() ? got.empty() || pads_on_net[got] == 1 : got == want;
            if (!right)
                std::printf("  %s pad %zu: datasheet '%s', file '%s'\n", p.ref.c_str(), i + 1, want.c_str(), got.c_str());
            CHECK(right);
        }
    }
    CHECK(seen.size() == c.pads.size() + c.either.size());
}

/// Steps 2 and 3: copper continuity within a net, clearance between nets.
/// @return Number of nets.
std::size_t check_copper(const BoardFile& b, double clearance) {
    std::vector<std::size_t> parent(b.copper.size());
    std::iota(parent.begin(), parent.end(), std::size_t{0});
    const auto find = [&](std::size_t i) {
        while (parent[i] != i) i = parent[i] = parent[parent[i]];
        return i;
    };
    std::size_t tight = 0, open = 0;
    for (std::size_t i = 0; i < b.copper.size(); ++i)
        for (std::size_t j = i + 1; j < b.copper.size(); ++j) {
            const Copper &p = b.copper[i], &q = b.copper[j];
            if ((p.layers & q.layers) == 0) continue;
            const double g = gap(p, q);
            if (p.net == q.net && !p.net.empty()) {
                if (g <= 0) parent[find(i)] = find(j);
            } else if (g < clearance - 2) {  // 2 nm: rounding of doubles
                if (++tight <= 3)
                    std::printf("  %s [%s] and %s [%s] are %.4f mm apart\n", p.what.c_str(), p.net.c_str(),
                                q.what.c_str(), q.net.c_str(), g / 1e6);
            }
        }
    for (const auto& [p, q] : b.wires) parent[find(p)] = find(q);

    std::map<std::string, std::size_t> island;  // net -> root of its first pad
    for (std::size_t i = 0; i < b.copper.size(); ++i) {
        const Copper& p = b.copper[i];
        if (!p.pad || p.net.empty()) continue;
        const auto it = island.emplace(p.net, find(i)).first;
        if (it->second != find(i) && ++open <= 3)
            std::printf("  pad %s is not joined to net '%s'\n", p.what.c_str(), p.net.c_str());
    }
    CHECK(tight == 0);
    CHECK(open == 0);
    return island.size();
}

/// @brief One silkscreen item of the file, as points with a radius (mm).
struct Ink {
    std::vector<std::pair<double, double>> dots;
    double                                 r = 0;
    std::size_t                            part = 0;  ///< footprint index
    bool                                   text = false;
    std::string                            what;
};

/// Step 5 of the file header. Every item is sampled as dots, so no formula is
/// shared with the layout code: a line or circle every 0.05 mm, a text as the
/// area of its capital letters (0.8 times the height wide, at least as much
/// as KiCad's and the Gerber font take on average).
/// @param may_miss References that may be left to the assembly layer.
void check_silk(const fs::path& file, std::size_t may_miss) {
    std::ifstream in(file, std::ios::binary);
    const Node root = test_sexpr::parse(std::string{std::istreambuf_iterator<char>(in), {}});
    const Node* edge = root.child("gr_rect");
    CHECK(edge != nullptr);
    if (edge == nullptr) return;
    const auto mm = [](const Node* n, std::size_t k) { return num(n, k) / 1e6; };
    const double w = std::max(mm(edge->child("start"), 1), mm(edge->child("end"), 1));
    const double h = std::max(mm(edge->child("start"), 2), mm(edge->child("end"), 2));
    struct Opening { double x, y, r; };
    std::vector<Opening> openings;
    std::vector<Ink> inks;
    std::size_t part = 0, missing = 0;
    for (const Node* fp : root.children("footprint")) {
        ++part;
        const Node* at = fp->child("at");
        const double turn = at->kids.size() > 3 ? std::stod(at->kids[3].atom) * std::numbers::pi / 180 : 0;
        const auto place = [&](double lx, double ly) {
            return std::pair{mm(at, 1) + lx * std::cos(turn) + ly * std::sin(turn),
                             mm(at, 2) - lx * std::sin(turn) + ly * std::cos(turn)};
        };
        for (const Node* pad : fp->children("pad")) {
            if (word(pad->child("layers"), 1) == "B.Cu") continue;  // no opening on this side
            const auto [x, y] = place(mm(pad->child("at"), 1), mm(pad->child("at"), 2));
            openings.push_back({x, y, std::min(mm(pad->child("size"), 1), mm(pad->child("size"), 2)) / 2});
        }
        for (const Node* t : fp->children("fp_text")) {
            const bool silk = word(t->child("layer"), 1) == "F.SilkS";
            if (word(t, 1) == "reference" && !silk) {
                std::printf("  reference '%s' is not printed\n", word(t, 2).c_str());
                ++missing;
            }
            CHECK(word(t, 2) != "DIP-8" && word(t, 2) != "DIP-14" && word(t, 2) != "SOIC-8");
            if (!silk) continue;
            Ink ink{{}, 0, part, true, word(t, 2)};
            const double size = mm(t->child("effects")->child("font")->child("size"), 1);
            CHECK(size >= 0.8);
            const auto chars = std::ranges::count_if(ink.what, [](char ch) { return (ch & 0xC0) != 0x80; });
            const auto [x, y] = place(mm(t->child("at"), 1), mm(t->child("at"), 2));
            const double half = 0.8 * size * static_cast<double>(chars) / 2;
            const bool up = std::stod(t->child("at")->kids[3].atom) == 90;
            for (double u = -half; u <= half; u += 0.1)
                for (double v = -size / 2; v <= size / 2; v += 0.1)
                    ink.dots.emplace_back(x + (up ? v : u), y + (up ? u : v));
            inks.push_back(std::move(ink));
        }
        for (const Node* l : fp->children("fp_line")) {
            if (word(l->child("layer"), 1) != "F.SilkS") continue;
            Ink ink{{}, mm(l->child("stroke")->child("width"), 1) / 2, part, false, "line"};
            const auto [x1, y1] = place(mm(l->child("start"), 1), mm(l->child("start"), 2));
            const auto [x2, y2] = place(mm(l->child("end"), 1), mm(l->child("end"), 2));
            const int n = 1 + static_cast<int>(std::hypot(x2 - x1, y2 - y1) / 0.05);
            for (int k = 0; k <= n; ++k) ink.dots.emplace_back(x1 + (x2 - x1) * k / n, y1 + (y2 - y1) * k / n);
            inks.push_back(std::move(ink));
        }
        for (const Node* o : fp->children("fp_circle")) {
            Ink ink{{}, mm(o->child("stroke")->child("width"), 1) / 2, part, false, "circle"};
            const auto [x, y] = place(mm(o->child("center"), 1), mm(o->child("center"), 2));
            const double r = std::hypot(mm(o->child("end"), 1) - mm(o->child("center"), 1),
                                        mm(o->child("end"), 2) - mm(o->child("center"), 2));
            for (double a = 0; a < 2 * std::numbers::pi; a += 0.05 / r)
                ink.dots.emplace_back(x + r * std::cos(a), y + r * std::sin(a));
            inks.push_back(std::move(ink));
        }
    }
    std::size_t on_pad = 0, off_board = 0, overlaps = 0;
    for (const Ink& i : inks) {
        bool pad = false, off = false;
        for (const auto& [x, y] : i.dots) {
            off |= x - i.r < 0 || y - i.r < 0 || x + i.r > w || y + i.r > h;
            for (const Opening& o : openings) pad |= std::hypot(x - o.x, y - o.y) < o.r + i.r;
        }
        if (pad) std::printf("  '%s' lies on a pad\n", i.what.c_str());
        on_pad += pad ? 1 : 0;
        off_board += off ? 1 : 0;
    }
    for (std::size_t a = 0; a < inks.size(); ++a)
        for (std::size_t b = a + 1; b < inks.size(); ++b) {
            const Ink &p = inks[a], &q = inks[b];
            if (p.part == q.part && !p.text && !q.text) continue;  // corners of one outline
            const bool hit = std::ranges::any_of(p.dots, [&](const auto& d) {
                return std::ranges::any_of(q.dots, [&](const auto& e) {
                    return std::hypot(d.first - e.first, d.second - e.second) < p.r + q.r + 0.02;
                });
            });
            if (hit) std::printf("  '%s' and '%s' overlap\n", p.what.c_str(), q.what.c_str());
            overlaps += hit ? 1 : 0;
        }
    CHECK(!inks.empty());
    CHECK(missing <= may_miss);
    CHECK(on_pad == 0);
    CHECK(off_board == 0);
    CHECK(overlaps == 0);
}

void run(const Circuit& c) {
    const fs::path file = workdir() / (c.name + ".asc");
    std::ofstream(file, std::ios::binary) << c.asc.str();
    for (const auto& [layers, preset] : {std::pair{2, RulePreset::FabHouse}, std::pair{1, RulePreset::LabDIY}}) {
        GuiState s;
        CHECK(s.load_schematic(file.string()));
        (void)s.confirm_all_suggested();
        s.layer_count = layers;
        s.rule_preset = preset;
        bool ok = s.run_pipeline();
        if (s.deadlock_pending) ok = s.resolve_deadlock(pcb::gui::DeadlockResolution::AddWireJumpers);
        if (!ok) std::printf("  %s: %s\n", c.name.c_str(), s.last_error_message.c_str());
        CHECK(ok && s.routing_complete && s.unrouted_nets.empty());
        CHECK(s.drc_ran && s.drc_report.passed());
        CHECK(s.outputs.kicad_written);
        if (!s.outputs.kicad_written) continue;

        const int before = failures;
        const BoardFile b = read_board(s.outputs.kicad_pcb);
        check_pads(c, b);
        // A crowded 1-layer board has wires where a reference should go (and
        // is etched at home, without a silkscreen).
        check_silk(s.outputs.kicad_pcb, layers == 1 ? 3 : 0);
        const auto rules = pcb::footprint::DesignRules::for_preset(preset);
        const std::size_t nets = check_copper(b, static_cast<double>(rules.clearance));
        std::size_t pads = 0;
        for (const FilePart& p : b.parts) pads += p.nets.size();
        std::printf("  %-22s %d layer(s): %2zu parts, %3zu pads, %2zu nets, %2zu jumper(s)  %s\n", c.name.c_str(),
                    layers, b.parts.size(), pads, nets, b.wires.size(), failures == before ? "ok" : "FAILED");
        // Kept for a manual check with KiCad's own DRC.
        fs::copy_file(s.outputs.kicad_pcb, workdir() / (c.name + "_" + std::to_string(layers) + "L.kicad_pcb"),
                      fs::copy_options::overwrite_existing);
    }
}

// ---------------------------------------------------------------------------
// Timers, supplies, audio
// ---------------------------------------------------------------------------

/// TI NE555 (SLFS022), astable. 1 GND, 2 TRIG, 3 OUT, 4 RESET, 5 CONT, 6 THRES,
/// 7 DISCH, 8 VCC. LED: pad 1 = cathode (KiCad convention, flat side).
Circuit ne555_astable() {
    Circuit c{"ne555_astable"};
    c.source("V1", "9", "VCC", "0")
        .dev("Misc\\NE555", "U1", "", {"0", "CT", "OUT", "VCC", "CV", "CT", "DIS", "VCC"},
             {"0", "CT", "OUT", "VCC", "CV", "CT", "DIS", "VCC"})
        .two("res", "R1", "10k", "VCC", "DIS")
        .two("res", "R2", "47k", "DIS", "CT")
        .two("cap", "C1", "10n", "CT", "0")
        .two("cap", "C2", "10n", "CV", "0")
        .two("cap", "C3", "100n", "VCC", "0")
        .two("res", "R3", "470", "OUT", "LA")
        .dev("led", "D1", "", {"LA", "0"}, {"0", "LA"});
    return c;
}

/// TI LM7805 (SLVS056), TO-220: 1 INPUT, 2 COMMON, 3 OUTPUT. 0.33 / 0.1 uF are
/// the datasheet's input and output capacitors. 1N4007: pad 1 = cathode.
Circuit lm7805_supply() {
    Circuit c{"lm7805_supply"};
    c.source("V1", "12", "RAW", "0")
        .dev("diode", "D1", "1N4007", {"RAW", "VIN"}, {"VIN", "RAW"})
        .dev("polcap", "C1", "470u", {"VIN", "0"}, {"VIN", "0"})
        .two("cap", "C2", "330n", "VIN", "0")
        .dev("7805", "U1", "7805", {"VIN", "0", "V5"}, {"VIN", "0", "V5"})
        .two("cap", "C3", "100n", "V5", "0")
        .two("res", "R1", "1k", "V5", "0");
    return c;
}

/// TI LM317 (SLVS044), TO-220: 1 ADJUST, 2 OUTPUT, 3 INPUT. D1 / D2 are the
/// datasheet's protection diodes. Trimmer: pad 2 = wiper.
Circuit lm317_supply() {
    Circuit c{"lm317_supply"};
    c.source("V1", "15", "VIN", "0")
        .dev("LM317", "U1", "LM317", {"VIN", "ADJ", "VO"}, {"ADJ", "VO", "VIN"})
        .two("res", "R1", "240", "VO", "ADJ")
        .dev("pot", "RV1", "5k", {"ADJ", "0", "0"}, {"ADJ", "0", "0"})
        .two("cap", "C1", "100n", "VIN", "0")
        .dev("polcap", "C2", "10u", {"ADJ", "0"}, {"ADJ", "0"})
        .dev("polcap", "C3", "1u", {"VO", "0"}, {"VO", "0"})
        .dev("diode", "D1", "1N4002", {"VO", "VIN"}, {"VIN", "VO"})
        .dev("diode", "D2", "1N4002", {"ADJ", "VO"}, {"VO", "ADJ"})
        .two("res", "R2", "1k", "VO", "0");
    return c;
}

/// TI LM386 (SNAS545), "Amplifier with gain = 200". 1 GAIN, 2 -INPUT,
/// 3 +INPUT, 4 GND, 5 VOUT, 6 VS, 7 BYPASS, 8 GAIN. The symbol lists its pins
/// as inn, inp, byp, g1, g8, out, vs, gnd, which is NOT the pad order.
Circuit lm386_gain200() {
    Circuit c{"lm386_gain200"};
    c.source("V1", "9", "VS", "0")
        .source("V2", "SINE(0 10m 1k)", "IN", "0")
        .dev("pot", "RV1", "10k", {"IN", "0", "WIPER"}, {"IN", "WIPER", "0"})
        .dev("LM386", "U1", "LM386", {"0", "WIPER", "BYP", "G1", "G8", "OUT", "VS", "0"},
             {"G1", "0", "WIPER", "0", "OUT", "VS", "BYP", "G8"})
        .dev("polcap", "C1", "10u", {"G1", "G8"}, {"G1", "G8"})
        .dev("polcap", "C2", "10u", {"BYP", "0"}, {"BYP", "0"})
        .two("cap", "C3", "47n", "OUT", "ZOB")
        .two("res", "R1", "10", "ZOB", "0")
        .dev("polcap", "C4", "250u", {"OUT", "SPK"}, {"OUT", "SPK"})
        .two("res", "R2", "8", "SPK", "0")
        .two("cap", "C5", "100n", "VS", "0");
    return c;
}

// ---------------------------------------------------------------------------
// Op-amps and comparators
// ---------------------------------------------------------------------------

/// TI LM358 (SLOS068): 1 1OUT, 2 1IN-, 3 1IN+, 4 GND, 5 2IN+, 6 2IN-, 7 2OUT,
/// 8 VCC. Unit A non-inverting (x11), unit B inverting around mid-supply.
Circuit lm358_amplifiers() {
    Circuit c{"lm358_amplifiers"};
    c.source("V1", "9", "VCC", "0")
        .source("V2", "SINE(1 10m 1k)", "IN", "0")
        .unit("U1A", "LM358", {"IN", "FB", "VCC", "0", "O1"})
        .unit("U1B", "LM358", {"MID", "INV", "", "", "O2"})
        .expect("U1", {"O1", "FB", "IN", "0", "MID", "INV", "O2", "VCC"})
        .two("res", "R1", "1k", "FB", "0")
        .two("res", "R2", "10k", "FB", "O1")
        .two("res", "R3", "10k", "O1", "INV")
        .two("res", "R4", "22k", "INV", "O2")
        .two("res", "R5", "100k", "VCC", "MID")
        .two("res", "R6", "100k", "MID", "0")
        .two("cap", "C1", "100n", "VCC", "0")
        .two("cap", "C2", "1u", "MID", "0");
    return c;
}

/// TI TL072 (SLOS080): the dual pinout, 4 VCC-, 8 VCC+. Split supply:
/// Sallen-Key low-pass (A) and an inverting stage (B).
Circuit tl072_split_supply() {
    Circuit c{"tl072_split_supply"};
    c.source("V1", "12", "VP", "0")
        .source("V2", "12", "0", "VN")
        .source("V3", "SINE(0 1 1k)", "IN", "0")
        .unit("U1A", "TL072", {"N2", "O1", "VP", "VN", "O1"})
        .unit("U1B", "TL072", {"0", "INV", "VP", "VN", "O2"})
        .expect("U1", {"O1", "O1", "N2", "VN", "0", "INV", "O2", "VP"})
        .two("res", "R1", "10k", "IN", "N1")
        .two("res", "R2", "10k", "N1", "N2")
        .two("cap", "C1", "22n", "N1", "O1")
        .two("cap", "C2", "10n", "N2", "0")
        .two("res", "R3", "10k", "O1", "INV")
        .two("res", "R4", "10k", "INV", "O2")
        .two("cap", "C3", "100n", "VP", "0")
        .two("cap", "C4", "100n", "VN", "0");
    return c;
}

/// TI LM324 (SLOS066): 1 1OUT, 2 1IN-, 3 1IN+, 4 VCC, 5 2IN+, 6 2IN-, 7 2OUT,
/// 8 3OUT, 9 3IN-, 10 3IN+, 11 GND, 12 4IN+, 13 4IN-, 14 4OUT.
/// State-variable filter (three units) plus a buffered mid-supply.
Circuit lm324_state_variable() {
    Circuit c{"lm324_state_variable"};
    c.source("V1", "12", "VCC", "0")
        .source("V2", "SINE(6 100m 1k)", "IN", "0")
        .unit("U1A", "LM324", {"BPF", "SUM", "VCC", "0", "HP"})
        .unit("U1B", "LM324", {"REF", "I1", "", "", "BP"})
        .unit("U1C", "LM324", {"REF", "I2", "", "", "LP"})
        .unit("U1D", "LM324", {"MID", "REF", "", "", "REF"})
        .expect("U1", {"HP", "SUM", "BPF", "VCC", "REF", "I1", "BP", "LP", "I2", "REF", "0", "MID", "REF", "REF"})
        .two("res", "R1", "10k", "IN", "SUM")
        .two("res", "R2", "10k", "SUM", "LP")
        .two("res", "R3", "10k", "SUM", "HP")
        .two("res", "R4", "10k", "BP", "BPF")
        .two("res", "R5", "10k", "BPF", "REF")
        .two("res", "R6", "16k", "HP", "I1")
        .two("cap", "C1", "10n", "I1", "BP")
        .two("res", "R7", "16k", "BP", "I2")
        .two("cap", "C2", "10n", "I2", "LP")
        .two("res", "R8", "100k", "VCC", "MID")
        .two("res", "R9", "100k", "MID", "0")
        .two("cap", "C3", "1u", "MID", "0")
        .two("cap", "C4", "100n", "VCC", "0");
    return c;
}

/// TI LM393 (SLCS005): 1 1OUT, 2 1IN-, 3 1IN+, 4 GND, 5 2IN+, 6 2IN-, 7 2OUT,
/// 8 VCC. Window comparator: the open-collector outputs share one pull-up.
Circuit lm393_window() {
    Circuit c{"lm393_window"};
    c.source("V1", "5", "VCC", "0")
        .source("V2", "2.5", "IN", "0")
        .unit("U1A", "LM393", {"HI", "IN", "VCC", "0", "OUT"})
        .unit("U1B", "LM393", {"IN", "LO", "", "", "OUT"})
        .expect("U1", {"OUT", "IN", "HI", "0", "IN", "LO", "OUT", "VCC"})
        .two("res", "R1", "10k", "VCC", "HI")
        .two("res", "R2", "10k", "HI", "LO")
        .two("res", "R3", "10k", "LO", "0")
        .two("res", "R4", "4.7k", "VCC", "OUT")
        .two("cap", "C1", "100n", "VCC", "0");
    return c;
}

/// TI LM339 (SLCS006). Supply on 3 (VCC) and 12 (GND), unlike a quad op-amp.
/// Inputs (-, +) and the output they drive: 6, 7 -> 1; 4, 5 -> 2; 8, 9 -> 14;
/// 10, 11 -> 13. Four-step level indicator.
Circuit lm339_level() {
    Circuit c{"lm339_level"};
    c.source("V1", "5", "VCC", "0")
        .source("V2", "2", "IN", "0")
        .unit("U1A", "LM339", {"T1", "IN", "VCC", "0", "L1"})
        .unit("U1B", "LM339", {"T2", "IN", "", "", "L2"})
        .unit("U1C", "LM339", {"T3", "IN", "", "", "L3"})
        .unit("U1D", "LM339", {"T4", "IN", "", "", "L4"})
        .expect("U1", {"L1", "L2", "VCC", "IN", "T2", "IN", "T1", "IN", "T3", "IN", "T4", "0", "L4", "L3"})
        .two("res", "R1", "1k", "VCC", "T4")
        .two("res", "R2", "1k", "T4", "T3")
        .two("res", "R3", "1k", "T3", "T2")
        .two("res", "R4", "1k", "T2", "T1")
        .two("res", "R5", "1k", "T1", "0")
        .two("res", "R6", "10k", "VCC", "L1")
        .two("res", "R7", "10k", "VCC", "L2")
        .two("res", "R8", "10k", "VCC", "L3")
        .two("res", "R9", "10k", "VCC", "L4")
        .two("cap", "C1", "100n", "VCC", "0");
    return c;
}

/// TI LM311 (SLCS007), drawn with LTspice's LT1011 symbol: 1 EMIT OUT (GND),
/// 2 IN+, 3 IN-, 4 VCC-, 5 BALANCE, 6 BAL/STRB, 7 COL OUT, 8 VCC+.
/// Zero-crossing detector with hysteresis, balance pins tied together.
Circuit lm311_zero_cross() {
    Circuit c{"lm311_zero_cross"};
    c.source("V1", "12", "VP", "0")
        .source("V2", "12", "0", "VN")
        .source("V3", "SINE(0 1 50)", "IN", "0")
        .dev("LT1011", "U1", "LM311", {"0", "REF", "IN", "VN", "BAL", "BAL", "OUT", "VP"},
             {"0", "REF", "IN", "VN", "BAL", "BAL", "OUT", "VP"})
        .two("res", "R1", "1k", "REF", "0")
        .two("res", "R2", "100k", "REF", "OUT")
        .two("res", "R3", "1k", "VP", "OUT")
        .two("cap", "C1", "100n", "VP", "0")
        .two("cap", "C2", "100n", "VN", "0");
    return c;
}

/// Analog Devices LT1013 (N8 package): the dual pinout, although LTspice's
/// symbol draws a single unit.
Circuit lt1013_follower() {
    Circuit c{"lt1013_follower"};
    c.source("V1", "5", "VCC", "0")
        .source("V2", "1", "IN", "0")
        .dev("LT1013", "U1", "LT1013", {"IN", "OUT", "VCC", "0", "OUT"}, {"OUT", "OUT", "IN", "0", "", "", "", "VCC"})
        .two("res", "R1", "10k", "OUT", "0")
        .two("cap", "C1", "100n", "VCC", "0");
    return c;
}

// ---------------------------------------------------------------------------
// Optocouplers and discrete transistors
// ---------------------------------------------------------------------------

/// Vishay 4N25: 1 anode, 2 cathode, 3 NC, 4 emitter, 5 collector, 6 base.
/// Sharp PC817: 1 anode, 2 cathode, 3 emitter, 4 collector.
/// Two isolated input channels with a separate ground.
Circuit optocouplers() {
    Circuit c{"optocouplers"};
    c.source("V1", "5", "VCC", "0")
        .source("V2", "24", "IN1", "ISO")
        .source("V3", "24", "IN2", "ISO")
        .two("res", "R1", "2.2k", "IN1", "A1")
        .two("res", "R2", "2.2k", "IN2", "A2")
        .dev("Optos\\4N25", "U1", "", {"A1", "ISO", "OUT1", "0", "BASE"}, {"A1", "ISO", "", "0", "OUT1", "BASE"})
        .two("res", "R3", "1Meg", "BASE", "0")
        .two("res", "R4", "10k", "VCC", "OUT1")
        .dev("Optos\\PC817A", "U2", "", {"A2", "ISO", "OUT2", "0"}, {"A2", "ISO", "0", "OUT2"})
        .two("res", "R5", "10k", "VCC", "OUT2");
    return c;
}

/// onsemi 2N3904, TO-92: 1 E, 2 B, 3 C. onsemi BC547, TO-92: 1 C, 2 B, 3 E.
/// Common-emitter stage and emitter follower: both lead orders on one board.
Circuit bjt_amplifier() {
    Circuit c{"bjt_amplifier"};
    c.source("V1", "12", "VCC", "0")
        .source("V2", "SINE(0 10m 1k)", "IN", "0")
        .dev("polcap", "C1", "10u", {"B1", "IN"}, {"B1", "IN"})
        .two("res", "R1", "47k", "VCC", "B1")
        .two("res", "R2", "10k", "B1", "0")
        .two("res", "R3", "4.7k", "VCC", "COL")
        .two("res", "R4", "1k", "EM", "0")
        .dev("polcap", "C2", "100u", {"EM", "0"}, {"EM", "0"})
        .dev("npn", "Q1", "2N3904", {"COL", "B1", "EM"}, {"EM", "B1", "COL"})
        .dev("npn", "Q2", "BC547B", {"VCC", "COL", "OUT"}, {"VCC", "COL", "OUT"})
        .two("res", "R5", "1k", "OUT", "0");
    return c;
}

/// onsemi TIP31C / TIP32C, TO-220: 1 B, 2 C, 3 E. H-bridge with 1N4007
/// free-wheeling diodes; the PNPs are drawn upside down, emitter on top.
Circuit tip_h_bridge() {
    Circuit c{"tip_h_bridge"};
    c.source("V1", "12", "VM", "0")
        .source("V2", "5", "INA", "0")
        .source("V3", "5", "INB", "0")
        .source("V4", "0", "MA", "MB")  // motor terminals
        .dev("pnp", "Q1", "TIP32C", {"MA", "BA", "VM"}, {"BA", "MA", "VM"}, "M180")
        .dev("npn", "Q2", "TIP31C", {"MA", "BA", "0"}, {"BA", "MA", "0"})
        .dev("pnp", "Q3", "TIP32C", {"MB", "BB", "VM"}, {"BB", "MB", "VM"}, "M180")
        .dev("npn", "Q4", "TIP31C", {"MB", "BB", "0"}, {"BB", "MB", "0"})
        .two("res", "R1", "220", "INA", "BA")
        .two("res", "R2", "220", "INB", "BB")
        .dev("diode", "D1", "1N4007", {"MA", "VM"}, {"VM", "MA"})
        .dev("diode", "D2", "1N4007", {"0", "MA"}, {"MA", "0"})
        .dev("diode", "D3", "1N4007", {"MB", "VM"}, {"VM", "MB"})
        .dev("diode", "D4", "1N4007", {"0", "MB"}, {"MB", "0"})
        .dev("polcap", "C1", "470u", {"VM", "0"}, {"VM", "0"});
    return c;
}

/// Infineon IRLZ44N, TO-220: 1 G, 2 D, 3 S. onsemi 2N7000, TO-92: 1 S, 2 G,
/// 3 D. Low-side switches for an inductive and an LED load.
Circuit mosfet_switches() {
    Circuit c{"mosfet_switches"};
    c.source("V1", "12", "VCC", "0")
        .source("V2", "5", "CTRL", "0")
        .two("res", "R1", "100", "CTRL", "GATE")
        .two("res", "R2", "100k", "GATE", "0")
        .dev("nmos", "M1", "IRLZ44N", {"SW1", "GATE", "0"}, {"GATE", "SW1", "0"})
        .two("ind", "L1", "10m", "VCC", "SW1")
        .dev("diode", "D1", "1N4007", {"SW1", "VCC"}, {"VCC", "SW1"})
        .dev("nmos", "M2", "2N7000", {"SW2", "GATE", "0"}, {"0", "GATE", "SW2"})
        .two("res", "R3", "1k", "VCC", "LA")
        .dev("led", "D2", "", {"LA", "SW2"}, {"SW2", "LA"});
    return c;
}

// ---------------------------------------------------------------------------
// Instrumentation amplifiers
// ---------------------------------------------------------------------------

/// Analog Devices AD8221 (SOIC-8 / MSOP): 1 -IN, 2 RG, 3 RG, 4 +IN, 5 -VS,
/// 6 REF, 7 VOUT, 8 +VS; not the AD620 pinout. Bridge amplifier, gain 100.
Circuit ad8221_bridge() {
    Circuit c{"ad8221_bridge"};
    c.source("V1", "5", "VP", "0")
        .source("V2", "5", "0", "VN")
        .dev("AD8221", "U1", "AD8221", {"BM", "RGA", "RGB", "BP", "VN", "0", "OUT", "VP"},
             {"BM", "RGA", "RGB", "BP", "VN", "0", "OUT", "VP"})
        .two("res", "R1", "499", "RGA", "RGB")
        .two("res", "R2", "350", "VP", "BP")
        .two("res", "R3", "350", "BP", "0")
        .two("res", "R4", "350", "VP", "BM")
        .two("res", "R5", "350", "BM", "0")
        .two("res", "R6", "10k", "OUT", "0")
        .two("cap", "C1", "100n", "VP", "0")
        .two("cap", "C2", "100n", "VN", "0");
    return c;
}

/// EEG front end. Analog Devices AD623: 1 -RG, 2 -IN, 3 +IN, 4 -VS, 5 REF,
/// 6 OUTPUT, 7 +VS, 8 +RG. TI TLC2274 (SLOS190): the quad op-amp pinout, 4 VDD+,
/// 11 VDD-. Driven right leg from the split gain resistor, high-pass buffer,
/// gain stage, mid-supply buffer.
Circuit eeg_front_end() {
    Circuit c{"eeg_front_end"};
    c.source("V1", "5", "VCC", "0")
        .source("V2", "0", "EP", "EM")  // electrodes
        .source("V3", "0", "LEG", "0")
        .two("res", "R1", "10k", "EP", "INP")
        .two("res", "R2", "10k", "EM", "INM")
        .dev("AD623", "U1", "AD623", {"RGA", "INM", "INP", "0", "REF", "X1", "VCC", "RGB"},
             {"RGA", "INM", "INP", "0", "REF", "X1", "VCC", "RGB"})
        .two("res", "R3", "2.4k", "RGA", "CM")
        .two("res", "R4", "2.4k", "CM", "RGB")
        .unit("U2A", "TLC2274", {"REF", "DRN", "VCC", "0", "DRO"})
        .unit("U2B", "TLC2274", {"HP", "HPO", "", "", "HPO"})
        .unit("U2C", "TLC2274", {"HPO", "GN", "", "", "OUT"})
        .unit("U2D", "TLC2274", {"MID", "REF", "", "", "REF"})
        .expect("U2", {"DRO", "DRN", "REF", "VCC", "HP", "HPO", "HPO", "OUT", "GN", "HPO", "0", "MID", "REF", "REF"})
        .two("res", "R5", "10k", "CM", "DRN")
        .two("res", "R6", "1Meg", "DRN", "DRO")
        .two("cap", "C1", "1n", "DRN", "DRO")
        .two("res", "R7", "390k", "DRO", "LEG")
        .two("cap", "C2", "1u", "X1", "HP")
        .two("res", "R8", "330k", "HP", "REF")
        .two("res", "R9", "1k", "GN", "REF")
        .two("res", "R10", "47k", "GN", "OUT")
        .two("cap", "C3", "47n", "GN", "OUT")
        .two("res", "R11", "100k", "VCC", "MID")
        .two("res", "R12", "100k", "MID", "0")
        .two("cap", "C4", "1u", "MID", "0")
        .two("cap", "C5", "100n", "VCC", "0")
        .two("cap", "C6", "100n", "VCC", "0");
    return c;
}

}  // namespace

int main() {
    write_symbol("LM386", {"inn", "inp", "byp", "g1", "g8", "out", "vs", "gnd"});
    write_symbol("AD8221", {"IN-", "RG1", "RG2", "IN+", "VEE", "REF", "OUT", "VCC"});
    write_symbol("LT1011", {"GND", "In+", "In-", "V-", "BAL", "STROBE", "OUT", "V+"});
    write_symbol("LT1013", {"In+", "In-", "V+", "V-", "OUT"});
    write_symbol("AD623", {"RG1", "IN-", "IN+", "VS-", "REF", "OUT", "VS+", "RG2"});

    for (const Circuit& c :
         {ne555_astable(), lm7805_supply(), lm317_supply(), lm386_gain200(), lm358_amplifiers(), tl072_split_supply(),
          lm324_state_variable(), lm393_window(), lm339_level(), lm311_zero_cross(), lt1013_follower(), optocouplers(),
          bjt_amplifier(), tip_h_bridge(), mosfet_switches(), ad8221_bridge(), eeg_front_end()})
        run(c);

    if (failures != 0) {
        std::printf("verified_circuits_test: %d check(s) FAILED\n", failures);
        return 1;
    }
    std::printf("verified_circuits_test: all checks passed\n");
    return 0;
}
