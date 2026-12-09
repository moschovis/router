// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file fabrication_exporter.cpp
// @brief Assembles the Gerber layers and the drill program of a placed,
//        routed and poured single-sided board (see fabrication_exporter.hpp).
//        Units: integer nm, board frame (y up).
#include "export/fabrication_exporter.hpp"

#include "footprint/footprint_db.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <map>
#include <set>
#include <utility>

namespace pcb::exporter {

namespace {

[[nodiscard]] std::array<Point, 5> rect_loop(const Box& b) {
    return {b.min, Point{b.max.x, b.min.y}, b.max, Point{b.min.x, b.max.y}, b.min};
}

/// Component body outline in the board frame: rotate about pad 1, translate.
[[nodiscard]] Box body_box(const placer::PlacedComponent& c) {
    const Box r = placer::rotate_box(c.footprint().body, placer::to_footprint_rotation(c.rotation));
    return {r.min + c.origin, r.max + c.origin};
}

[[nodiscard]] Coord jumper_land(const router::WireJumper& j, const footprint::DesignRules& rules) {
    return j.pad_diameter_nm > 0 ? j.pad_diameter_nm : rules.min_pad_diameter;
}

/// Is this track on B.Cu / F.Cu? (see the layer convention in the header)
[[nodiscard]] bool on_bottom(LayerId l, int copper_layers) noexcept {
    return copper_layers == 1 || l.index() == 1;
}
[[nodiscard]] bool on_top(LayerId l, int copper_layers) noexcept { return copper_layers == 2 && l.index() == 0; }

/// Flashes the plated component pads of one copper layer. THT copper
/// exists on both sides, so it is flashed on every layer; an SMD land only
/// on its mount layer (`smd_layer`: F.Cu of a 2-layer board, B.Cu of a
/// 1-layer board), with a rectangular aperture of its rotated size.
void flash_component_pads(GerberWriter& g, const placer::PlacedBoard& placed, const footprint::DesignRules& rules,
                          bool smd_layer) {
    for (const placer::PlacedComponent& c : placed.components) {
        const footprint::FootprintDef& fp = c.footprint();
        const std::vector<Point> pos = c.absolute_pad_positions();
        const bool swap = footprint::swaps_axes(placer::to_footprint_rotation(c.rotation));
        for (std::size_t i = 0; i < fp.pads.size(); ++i) {
            const footprint::PadDef& pd = fp.pads[i];
            if (!pd.plated) continue;  // NPTH holes have no copper
            if (pd.is_smd()) {
                // %ADDnnR,<w>X<h>*%: the land as is, w/h swapped at 90°.
                if (smd_layer)
                    g.flash(swap ? g.rect_aperture(pd.height_nm, pd.width_nm) : g.rect_aperture(pd.width_nm, pd.height_nm),
                            pos[i]);
                continue;
            }
            const Coord d = footprint::effective_pad_diameter(pd, rules);
            if (pd.is_pin1_square) {
                const Coord side = FabricationExporter::inscribed_square_side(d);
                g.flash(g.rect_aperture(side, side), pos[i]);
            } else {
                g.flash(g.circle_aperture(d), pos[i]);
            }
        }
    }
}

/// Via rings: the land the router cleared (rules.via_diameter), deduplicated.
void flash_vias(GerberWriter& g, const std::vector<router::RoutePath>& paths, const footprint::DesignRules& rules) {
    std::set<Point> seen;
    for (const router::RoutePath& p : paths)
        for (const Point v : p.vias)
            if (seen.insert(v).second) g.flash(g.circle_aperture(rules.via_diameter), v);
}

bool write_file(const std::filesystem::path& p, const std::string& data) {
    std::ofstream f(p, std::ios::binary | std::ios::trunc);  // binary: LF line ends on every OS
    if (!f) return false;
    f.write(data.data(), static_cast<std::streamsize>(data.size()));
    f.close();
    return !f.fail();
}

}  // namespace

Coord FabricationExporter::inscribed_square_side(Coord d) noexcept {
    // Largest s with 2·s² ≤ d² (corners on or inside the circle).
    const Wide d2 = Wide{d} * d;
    Coord s = static_cast<Coord>(std::sqrt(static_cast<double>(d2) / 2.0));
    while (s > 0 && 2 * Wide{s} * s > d2) --s;
    while (2 * Wide{s + 1} * (s + 1) <= d2) ++s;
    return s;
}

std::vector<Box> FabricationExporter::pour_rectangles(const plane::PourRaster& r) {
    std::vector<Box> out;
    if (r.nx <= 0 || r.ny <= 0) return out;
    const Coord lo = r.step / 2, hi = r.step - r.step / 2;  // square of node n: [n − lo, n + hi]
    const auto emit = [&](int i0, int i1, int j0, int j1) {
        out.push_back(Box{{r.node(i0, j0).x - lo, r.node(i0, j0).y - lo}, {r.node(i1, j1).x + hi, r.node(i1, j1).y + hi}});
    };
    std::map<std::pair<int, int>, int> open;  // run [i0, i1] → first row
    for (int j = 0; j <= r.ny; ++j) {
        std::set<std::pair<int, int>> runs;
        for (int i = 0; j < r.ny && i < r.nx;) {
            if (!r.at(i, j)) { ++i; continue; }
            const int i0 = i;
            while (i < r.nx && r.at(i, j)) ++i;
            runs.emplace(i0, i - 1);
        }
        for (auto it = open.begin(); it != open.end();) {
            if (runs.contains(it->first)) { ++it; continue; }  // the run continues: grow downwards
            emit(it->first.first, it->first.second, it->second, j - 1);
            it = open.erase(it);
        }
        for (const auto& run : runs) open.emplace(run, j);  // no-op for continuing runs
    }
    return out;
}

std::string FabricationExporter::bottom_copper(const placer::PlacedBoard& placed,
                                               const std::vector<router::RoutePath>& paths,
                                               const plane::GroundPourResult& pour,
                                               const footprint::DesignRules& rules,
                                               const std::vector<router::WireJumper>& jumpers,
                                               int copper_layer_count) {
    GerberWriter g{copper_layer_count == 2 ? "Copper,L2,Bot" : "Copper,L1,Bot",
                   copper_layer_count == 2 ? "B.Cu bottom copper (2-layer board)" : "B.Cu bottom copper (single-sided board)"};
    // 1. Ground pour regions.
    for (const Box& b : pour_rectangles(pour.raster)) {
        const auto loop = rect_loop(b);
        g.region(loop);
    }
    // 2. Component pads (NPTH holes have no copper; SMD lands only on a
    //    1-layer board, where B.Cu is their mount layer).
    flash_component_pads(g, placed, rules, copper_layer_count == 1);
    // 3. Jumper lands (a hole shared by two jumpers is flashed once).
    std::set<Point> lands;
    for (const router::WireJumper& j : jumpers)
        for (const Point p : {j.pad1, j.pad2})
            if (lands.insert(p).second) g.flash(g.circle_aperture(jumper_land(j, rules)), p);
    // 4. Tracks on B.Cu, and via rings (a 1-layer route has no vias).
    const int track = g.circle_aperture(rules.track_width);
    for (const router::RoutePath& p : paths)
        for (const router::TrackPolyline& t : p.tracks)
            if (on_bottom(t.layer, copper_layer_count)) g.draw(track, t.points);
    if (copper_layer_count == 2) flash_vias(g, paths, rules);
    // 5. Thermal spokes.
    for (const plane::ThermalReliefPad& t : pour.thermal_pads)
        for (const plane::ThermalSpoke& s : t.spokes) {
            const std::array<Point, 2> seg{s.start_nm, s.end_nm};
            g.draw(g.circle_aperture(s.width_nm), seg);
        }
    return g.str();
}

std::string FabricationExporter::top_copper(const placer::PlacedBoard& placed,
                                            const std::vector<router::RoutePath>& paths,
                                            const footprint::DesignRules& rules) {
    GerberWriter g{"Copper,L1,Top", "F.Cu top copper (2-layer board)"};
    flash_component_pads(g, placed, rules, true);  // F.Cu is the SMD mount layer of a 2-layer board
    const int track = g.circle_aperture(rules.track_width);
    for (const router::RoutePath& p : paths)
        for (const router::TrackPolyline& t : p.tracks)
            if (on_top(t.layer, 2)) g.draw(track, t.points);
    flash_vias(g, paths, rules);
    return g.str();
}

std::string FabricationExporter::edge_cuts(const placer::PlacedBoard& placed) {
    GerberWriter g{"Profile,NP", "Edge.Cuts board outline"};
    const auto loop = rect_loop(Box{{0, 0}, {placed.width_nm, placed.height_nm}});
    g.draw(g.circle_aperture(kOutlineStrokeNm), loop);
    return g.str();
}

std::string FabricationExporter::silkscreen(const placer::PlacedBoard& placed,
                                            const std::vector<router::WireJumper>& jumpers) {
    GerberWriter g{"Legend,Top", "F.Silkscreen component side legend"};
    const int line = g.circle_aperture(kSilkStrokeNm);
    const Coord h = kSilkTextHeightNm, gap = 400'000, margin = 200'000;
    // Keeps a label inside the board: x clamped, flipped below if no room above.
    const auto place_label = [&](std::string_view text, Coord cx, Coord above_y, Coord below_y) {
        const Coord w = GerberWriter::text_width(text, h);
        const Coord x = std::clamp(cx - w / 2, margin, std::max(margin, placed.width_nm - margin - w));
        Coord y = above_y + gap;
        if (y + h > placed.height_nm - margin) y = std::max(margin, below_y - gap - h);
        g.text(line, {x, y}, h, text);
    };

    for (const placer::PlacedComponent& c : placed.components) {
        const Box body = body_box(c);
        const auto loop = rect_loop(body);
        g.draw(line, loop);
        // Polarity: a dot just outside the body corner nearest to the square pad.
        const footprint::FootprintDef& fp = c.footprint();
        const std::vector<Point> pos = c.absolute_pad_positions();
        for (std::size_t i = 0; i < fp.pads.size(); ++i) {
            if (!fp.pads[i].is_pin1_square) continue;
            const Point p = pos[i];
            const Coord cx = (p.x - body.min.x <= body.max.x - p.x) ? body.min.x - 500'000 : body.max.x + 500'000;
            const Coord cy = (p.y - body.min.y <= body.max.y - p.y) ? body.min.y - 500'000 : body.max.y + 500'000;
            g.circle(line, {cx, cy}, 200'000);
        }
        const std::string& label = c.component.silkscreen_label.empty() ? c.component.ref : c.component.silkscreen_label;
        place_label(label, (body.min.x + body.max.x) / 2, body.max.y, body.min.y);
    }
    // Wire jumpers: the bridge as seen from the component side, plus its ref.
    const int wire = g.circle_aperture(kJumperSilkStrokeNm);
    for (const router::WireJumper& j : jumpers) {
        const std::array<Point, 2> seg{j.pad1, j.pad2};
        g.draw(wire, seg);
        const Point mid{(j.pad1.x + j.pad2.x) / 2, (j.pad1.y + j.pad2.y) / 2};
        if (j.is_horizontal) {
            place_label(j.ref, mid.x, mid.y + 300'000, mid.y - 300'000);
        } else {
            const Coord x = std::min(mid.x + 700'000, placed.width_nm - margin - GerberWriter::text_width(j.ref, h));
            g.text(line, {x, mid.y - h / 2}, h, j.ref);
        }
    }
    // M3 mounting holes: washer / screw-head circle.
    for (std::size_t k = 0; k < placed.mounting_hole_count && k < placed.keepouts.size(); ++k)
        g.circle(line, placed.keepouts[k].center, placed.keepouts[k].radius);
    return g.str();
}

DrillWriter FabricationExporter::drill(const placer::PlacedBoard& placed,
                                       const std::vector<router::WireJumper>& jumpers) {
    DrillWriter d;
    for (const placer::PlacedComponent& c : placed.components) {
        const footprint::FootprintDef& fp = c.footprint();
        const std::vector<Point> pos = c.absolute_pad_positions();
        for (std::size_t i = 0; i < fp.pads.size(); ++i) {
            if (fp.pads[i].is_smd() || fp.pads[i].drill == 0) continue;  // SMD lands: nothing to drill
            d.add_hole(pos[i], fp.pads[i].drill, fp.pads[i].plated);
        }
    }
    for (const router::WireJumper& j : jumpers) {
        d.add_hole(j.pad1, j.drill_diameter_nm, true);
        d.add_hole(j.pad2, j.drill_diameter_nm, true);
    }
    for (std::size_t k = 0; k < placed.mounting_hole_count && k < placed.keepouts.size(); ++k)
        d.add_hole(placed.keepouts[k].center, placer::kMountingHoleDrillNm, false);
    return d;
}

DrillWriter FabricationExporter::drill(const placer::PlacedBoard& placed,
                                       const std::vector<router::WireJumper>& jumpers,
                                       const std::vector<router::RoutePath>& paths,
                                       const footprint::DesignRules& rules) {
    DrillWriter d = drill(placed, jumpers);
    for (const router::RoutePath& p : paths)
        for (const Point v : p.vias) d.add_hole(v, rules.via_drill, true);  // plated: connects F.Cu to B.Cu
    return d;
}

bool FabricationExporter::export_package(const std::string& output_dir, const placer::PlacedBoard& placed,
                                         const std::vector<router::RoutePath>& paths,
                                         const plane::GroundPourResult& pour, const footprint::DesignRules& rules,
                                         const std::vector<router::WireJumper>& jumpers,
                                         int copper_layer_count) {
    if (copper_layer_count != 1 && copper_layer_count != 2) return false;
    try {
        const std::filesystem::path dir{output_dir};
        std::error_code ec;
        std::filesystem::create_directories(dir, ec);
        if (ec || !std::filesystem::is_directory(dir)) return false;
        bool ok = write_file(dir / "B_Cu.gbr", bottom_copper(placed, paths, pour, rules, jumpers, copper_layer_count));
        if (copper_layer_count == 2) ok = write_file(dir / "F_Cu.gbr", top_copper(placed, paths, rules)) && ok;
        ok = write_file(dir / "Edge_Cuts.gbr", edge_cuts(placed)) && ok;
        ok = write_file(dir / "F_Silkscreen.gbr", silkscreen(placed, jumpers)) && ok;
        ok = write_file(dir / "drill.drl", drill(placed, jumpers, paths, rules).str()) && ok;
        return ok;
    } catch (const std::exception&) {
        return false;  // e.g. an unresolved footprint (PlacerError) or bad_alloc
    }
}

}  // namespace pcb::exporter
