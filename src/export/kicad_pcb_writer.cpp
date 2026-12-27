// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file kicad_pcb_writer.cpp
// @brief Serialises a placed / routed / poured board into KiCad's
//        `.kicad_pcb` S-expression format (see kicad_pcb_writer.hpp for the
//        grammar and the nm → mm, y-up → y-down conversion).
//        Units: integer nm in, mm text out; board frame y up in, KiCad y down out.
#include "export/kicad_pcb_writer.hpp"

#include "export/fabrication_exporter.hpp"
#include "export/gerber_writer.hpp"
#include "export/silkscreen.hpp"
#include "footprint/footprint_db.hpp"

#include <algorithm>
#include <exception>
#include <fstream>
#include <map>
#include <set>
#include <string>
#include <unordered_map>

namespace pcb::exporter {

namespace {

/// Builds the file text. Holds the board height (for the y flip) and the
/// net-name → KiCad net id table.
class Emitter {
public:
    Emitter(const placer::PlacedBoard& placed, const footprint::DesignRules& rules, int copper_layers,
            const plane::GroundPourResult& pour)
        : placed_(placed), rules_(rules), copper_layers_(copper_layers) {
        for (const plane::ThermalReliefPad& t : pour.thermal_pads)
            if (t.solid) solid_pads_.emplace(t.component_ref, std::to_string(t.pin_number));
    }

    std::string out;

    // -- Coordinates ----------------------------------------------------------
    // Absolute: x unchanged, y mirrored about the board's mid-line so the
    // upper-left corner becomes KiCad's origin.
    [[nodiscard]] std::string abs_xy(Point p) const { return format_mm6(p.x) + " " + format_mm6(placed_.height_nm - p.y); }
    // Footprint-local (relative to pad 1, unrotated): only the y axis flips;
    // KiCad applies the footprint rotation itself (see header).
    [[nodiscard]] static std::string local_xy(Point p) { return format_mm6(p.x) + " " + format_mm6(-p.y); }
    [[nodiscard]] static std::string mm(Coord v) { return format_mm6(v); }
    /// Board point -> unrotated footprint frame (the inverse of the placement).
    [[nodiscard]] static Point to_local(Point p, Point origin, placer::Rotation90 turn) {
        const Point d = p - origin;
        return turn == placer::Rotation90::Deg0 ? d : Point{d.y, -d.x};
    }

    // -- Nets -----------------------------------------------------------------
    /// KiCad net names must be unique: a repeated or empty name gets the
    /// placer's fallback "N<i>" so every spice net keeps its own id.
    void nets() {
        out += "  (net 0 \"\")\n";
        names_.resize(placed_.net_names.size());
        for (std::size_t i = 0; i < placed_.net_names.size(); ++i) {
            std::string name = placed_.net_names[i];
            if (name.empty() || by_name_.contains(name)) name = "N" + std::to_string(i);
            by_name_.emplace(name, static_cast<int>(i + 1));
            names_[i] = name;
            out += "  (net " + std::to_string(i + 1) + " " + KiCadPcbWriter::quote(name) + ")\n";
        }
    }
    /// @return KiCad id of a net name, or −1 if unknown.
    [[nodiscard]] int net_id(const std::string& name) const {
        const auto it = by_name_.find(name);
        return it == by_name_.end() ? -1 : it->second;
    }
    /// "(net <id> "<name>")" of spice net `n` (pad syntax).
    [[nodiscard]] std::string pad_net(spice::NetId n) const {
        const std::size_t i = n.index();
        if (i >= names_.size()) return {};
        return " (net " + std::to_string(i + 1) + " " + KiCadPcbWriter::quote(names_[i]) + ")";
    }
    [[nodiscard]] std::string pad_net_by_name(const std::string& name) const {
        const int id = net_id(name);
        return id < 0 ? std::string{} : " (net " + std::to_string(id) + " " + KiCadPcbWriter::quote(name) + ")";
    }

    /// Solid zone connection of a GND pad without room for a thermal relief.
    [[nodiscard]] std::string zone_connection(const std::string& ref, const std::string& pin) const {
        return solid_pads_.contains({ref, pin}) ? " (zone_connect 2)" : "";
    }

    // -- Graphics -------------------------------------------------------------
    /// A label; one without room on the silkscreen goes to the assembly layer.
    void fp_text(std::string_view kind, const SilkLabel& l, Point origin, placer::Rotation90 turn) {
        out += "    (fp_text " + std::string{kind} + " " + KiCadPcbWriter::quote(l.text) + " (at " +
               local_xy(to_local(l.centre, origin, turn)) + (l.vertical ? " 90" : " 0") + ") (layer \"" +
               (l.on_silk ? "F.SilkS" : "F.Fab") + "\")\n      (effects (font (size " + mm(l.height) + " " +
               mm(l.height) + ") (thickness " + mm(silk_text_stroke(l.height)) + "))))\n";
    }
    void fp_line(Point a, Point b, Coord width, std::string_view layer = "F.SilkS") {
        out += "    (fp_line (start " + local_xy(a) + ") (end " + local_xy(b) + ") (stroke (width " + mm(width) +
               ") (type solid)) (layer \"" + std::string{layer} + "\"))\n";
    }
    /// Outline and dots of a laid out part.
    void graphics(const SilkPart& p, Point origin, placer::Rotation90 turn) {
        for (const SilkLine& l : p.lines) fp_line(to_local(l.a, origin, turn), to_local(l.b, origin, turn), l.width);
        for (const Disk& d : p.circles) {
            const Point c = to_local(d.center, origin, turn);
            out += "    (fp_circle (center " + local_xy(c) + ") (end " + local_xy({c.x + d.radius, c.y}) +
                   ") (stroke (width " + mm(kSilkStrokeNm) + ") (type solid)) (fill none) (layer \"F.SilkS\"))\n";
        }
    }

    // -- Footprints -----------------------------------------------------------
    void component(const placer::PlacedComponent& c, const SilkPart& silk) {
        const footprint::FootprintDef& fp = c.footprint();  // throws PlacerError if unresolved
        const int deg = placer::degrees(c.rotation);
        const std::string rot = " " + std::to_string(deg);
        const std::string& id = c.component.footprint_id.empty() ? fp.id : c.component.footprint_id;
        out += "  (footprint " + KiCadPcbWriter::quote(id) + " (layer \"F.Cu\") (at " + abs_xy(c.origin) + rot + ")\n";
        const bool smd_part = std::ranges::any_of(fp.pads, [](const footprint::PadDef& p) { return p.is_smd(); });
        out += smd_part ? "    (attr smd)\n" : "    (attr through_hole)\n";
        fp_text("reference", silk.reference, c.origin, c.rotation);
        fp_text("value", silk.value, c.origin, c.rotation);
        graphics(silk, c.origin, c.rotation);

        for (const footprint::PadDef& pd : fp.pads) {
            const std::string num = std::to_string(pd.pin);
            const std::string at = " (at " + local_xy(pd.pos) + rot + ")";  // pad angle is absolute in KiCad
            if (pd.is_smd()) {
                // SMD land: size in the footprint's own frame (KiCad rotates
                // it by the pad angle), no drill, copper + paste + mask of
                // the mount side: F.* on a 2-layer board, B.* on a 1-layer one.
                const char* side = copper_layers_ == 1 ? "B" : "F";
                std::string net;
                if (const auto it = c.component.pad_nets.find(pd.pin); it != c.component.pad_nets.end())
                    net = pad_net(it->second);
                out += "    (pad " + KiCadPcbWriter::quote(num) + " smd rect" + at + " (size " + mm(pd.width_nm) + " " +
                       mm(pd.height_nm) + ") (layers \"" + side + ".Cu\" \"" + side + ".Paste\" \"" + side +
                       ".Mask\")" + net + zone_connection(c.component.ref, num) + ")\n";
                continue;
            }
            if (!pd.plated) {
                out += "    (pad \"\" np_thru_hole circle" + at + " (size " + mm(pd.drill) + " " + mm(pd.drill) +
                       ") (drill " + mm(pd.drill) + ") (layers \"*.Cu\" \"*.Mask\"))\n";
                continue;
            }
            const Coord d = footprint::effective_pad_diameter(pd, rules_);
            // Square polarity pad inscribed in the cleared disk (see header).
            const Coord s = pd.is_pin1_square ? FabricationExporter::inscribed_square_side(d) : d;
            std::string net;
            if (const auto it = c.component.pad_nets.find(pd.pin); it != c.component.pad_nets.end())
                net = pad_net(it->second);
            out += "    (pad " + KiCadPcbWriter::quote(num) + " thru_hole " + (pd.is_pin1_square ? "rect" : "circle") +
                   at + " (size " + mm(s) + " " + mm(s) + ") (drill " + mm(pd.drill) +
                   ") (layers \"*.Cu\" \"*.Mask\")" + net + zone_connection(c.component.ref, num) + ")\n";
        }
        out += "  )\n";
    }

    void mounting_hole(Point centre, const SilkPart& silk) {
        out += "  (footprint \"MountingHole_3.2mm_M3\" (layer \"F.Cu\") (at " + abs_xy(centre) + " 0)\n";
        out += "    (attr exclude_from_pos_files exclude_from_bom)\n";
        fp_text("reference", silk.reference, centre, placer::Rotation90::Deg0);
        fp_text("value", {"MountingHole_3.2mm_M3", centre}, centre, placer::Rotation90::Deg0);
        graphics(silk, centre, placer::Rotation90::Deg0);
        // Unplated: 3.20 mm hole, 6.00 mm mask opening, NO copper layer — the
        // M3 washer area is a mechanical keepout and must stay bare.
        out += "    (pad \"\" np_thru_hole circle (at 0 0) (size " + mm(placer::kMountingKeepoutDiameterNm) + " " +
               mm(placer::kMountingKeepoutDiameterNm) + ") (drill " + mm(placer::kMountingHoleDrillNm) +
               ") (layers \"*.Mask\"))\n  )\n";
    }

    /// @return false if the jumper's net is unknown.
    bool jumper(const router::WireJumper& j, const SilkPart& silk, std::set<Point>& holes) {
        const std::string net = pad_net_by_name(j.net_name);
        if (net.empty()) return false;
        const Coord land = j.pad_diameter_nm > 0 ? j.pad_diameter_nm : rules_.min_pad_diameter;
        const Point rel = j.pad2 - j.pad1;  // footprint origin = pad1
        out += "  (footprint \"WireJumper\" (layer \"F.Cu\") (at " + abs_xy(j.pad1) + " 0)\n";
        out += "    (attr through_hole)\n";
        fp_text("reference", silk.reference, j.pad1, placer::Rotation90::Deg0);
        fp_text("value", {"Wire", silk.reference.centre}, j.pad1, placer::Rotation90::Deg0);
        // The wire from hole to hole for the assembly drawing; on the
        // silkscreen only the part between the pads.
        fp_line({0, 0}, rel, kKiCadJumperFabNm, "F.Fab");
        graphics(silk, j.pad1, placer::Rotation90::Deg0);
        // Two jumpers of one net meeting at a hole (an L-shaped link) share
        // a single drilled pad: emit it once, KiCad would flag co-located holes.
        int n = 0;
        for (const Point p : {j.pad1, j.pad2}) {
            ++n;
            if (!holes.insert(p).second) continue;
            out += "    (pad \"" + std::to_string(n) + "\" thru_hole circle (at " + local_xy(p - j.pad1) + ") (size " +
                   mm(land) + " " + mm(land) + ") (drill " + mm(j.drill_diameter_nm) +
                   ") (layers \"*.Cu\" \"*.Mask\")" + net + ")\n";
        }
        out += "  )\n";
        return true;
    }

    // -- Copper ---------------------------------------------------------------
    /// @brief Cuts the segment a–b wherever another track of the net ends on
    ///        it. KiCad joins tracks at their ends: a branch that starts in the
    ///        middle of a segment is reported as dangling, and "Cleanup Tracks"
    ///        would delete it. O(points of the path · log).
    /// @return a, the junctions in order, b.
    [[nodiscard]] static std::vector<Point> split_at_junctions(const router::RoutePath& p, LayerId layer, Point a, Point b) {
        std::vector<Point> stops{a, b};
        const auto add = [&](Point q) {
            if (q == a || q == b || !Box::from_corners(a, b).contains(q)) return;
            const Wide cross = Wide{b.x - a.x} * (q.y - a.y) - Wide{b.y - a.y} * (q.x - a.x);
            if (cross == 0) stops.push_back(q);
        };
        for (const router::TrackPolyline& t : p.tracks)
            if (t.layer == layer)
                for (const Point q : t.points) add(q);
        for (const Point v : p.vias) add(v);
        std::ranges::sort(stops, {}, [&](Point q) { return dist2(a, q); });
        stops.erase(std::ranges::unique(stops).begin(), stops.end());
        return stops;
    }

    /// @return false for an unknown net or an unsupported layer.
    bool route(const router::RoutePath& p, int layers) {
        const int id = net_id(p.net_name);
        if (id < 0) return false;
        const std::string net = " (net " + std::to_string(id) + "))\n";
        for (const router::TrackPolyline& t : p.tracks) {
            const auto lname = KiCadPcbWriter::copper_layer_name(t.layer, layers);
            if (!lname) return false;
            const std::string tail = ") (width " + mm(rules_.track_width) + ") (layer \"" + std::string{*lname} + "\")" + net;
            for (std::size_t k = 0; k + 1 < t.points.size(); ++k) {
                if (t.points[k] == t.points[k + 1]) continue;  // zero-length segments are rejected by KiCad's DRC
                const std::vector<Point> stops = split_at_junctions(p, t.layer, t.points[k], t.points[k + 1]);
                for (std::size_t s = 0; s + 1 < stops.size(); ++s)
                    out += "  (segment (start " + abs_xy(stops[s]) + ") (end " + abs_xy(stops[s + 1]) + tail;
            }
        }
        for (const Point v : p.vias)
            out += "  (via (at " + abs_xy(v) + ") (size " + mm(rules_.via_diameter) + ") (drill " + mm(rules_.via_drill) +
                   ") (layers \"F.Cu\" \"B.Cu\")" + net;
        return true;
    }

    void polygon_pts(const Box& b, std::string_view indent) {
        out += std::string{indent} + "(pts (xy " + abs_xy(b.min) + ") (xy " + abs_xy({b.max.x, b.min.y}) + ") (xy " +
               abs_xy(b.max) + ") (xy " + abs_xy({b.min.x, b.max.y}) + "))\n";
    }

    /// @return false if the ground net is unknown.
    bool zone(const plane::GroundPourResult& pour) {
        const std::string& name = pour.ground_net_name;
        const int id = net_id(name);
        if (id < 0) return false;
        out += "  (zone (net " + std::to_string(id) + ") (net_name " + KiCadPcbWriter::quote(name) +
               ") (layer \"B.Cu\") (hatch edge 0.5)\n";
        // Zone clearance = pour ↔ foreign copper; the thermal gap and spoke
        // width go into (fill ...), where KiCad keeps them for a refill.
        out += "    (connect_pads (clearance " + mm(rules_.pour_clearance) + "))\n";
        out += "    (min_thickness " + mm(kKiCadZoneMinThickNm) + ") (filled_areas_thickness no)\n";
        out += "    (fill yes (thermal_gap " + mm(rules_.thermal_gap) + ") (thermal_bridge_width " +
               mm(rules_.thermal_spoke_width) + "))\n";
        out += "    (polygon\n";
        polygon_pts(pour.boundary_nm, "      ");
        out += "    )\n";
        // The fill: exact rectangle decomposition of the raster, then the
        // spokes. Each is a simple polygon; their union is the pour.
        const auto filled = [&](const Box& b) {
            out += "    (filled_polygon (layer \"B.Cu\")\n";
            polygon_pts(b, "      ");
            out += "    )\n";
        };
        for (const Box& b : FabricationExporter::pour_rectangles(pour.raster)) filled(b);
        for (const plane::ThermalReliefPad& t : pour.thermal_pads)
            for (const plane::ThermalSpoke& s : t.spokes) {
                // Axis-aligned rectangle of the spoke's width; its pad end is
                // pushed w/2 into the pad's own copper so the spoke overlaps
                // the land by a full half-width instead of touching it at a
                // single point of the circle.
                const Coord h = s.width_nm / 2;
                const auto sign = [](Coord v) -> Coord { return v > 0 ? 1 : (v < 0 ? -1 : 0); };
                const Point dir{sign(s.end_nm.x - s.start_nm.x), sign(s.end_nm.y - s.start_nm.y)};
                const Point a{s.start_nm.x - dir.x * h, s.start_nm.y - dir.y * h};
                const Point e = s.end_nm;
                const Box r = dir.x != 0 ? Box::from_corners({a.x, a.y - h}, {e.x, e.y + h})
                                         : Box::from_corners({a.x - h, a.y}, {e.x + h, e.y});
                filled(r);
            }
        out += "  )\n";
        return true;
    }

private:
    const placer::PlacedBoard&           placed_;
    const footprint::DesignRules&        rules_;
    std::set<std::pair<std::string, std::string>> solid_pads_;  ///< (ref, pad) joined solidly to the pour
    int                                  copper_layers_ = 2;  ///< 1 or 2: SMD lands go to B.* or F.*
    std::vector<std::string>             names_;    // spice NetId → emitted name
    std::unordered_map<std::string, int> by_name_;  // emitted name → KiCad id
};

}  // namespace

std::string KiCadPcbWriter::quote(std::string_view s) {
    std::string q;
    q.reserve(s.size() + 2);
    q += '"';
    for (const char c : s) {
        if (c == '"' || c == '\\') q += '\\';
        q += c;
    }
    q += '"';
    return q;
}

std::optional<std::string_view> KiCadPcbWriter::copper_layer_name(LayerId layer, int copper_layers) noexcept {
    // Single-sided THT boards keep their only copper on the solder side.
    if (copper_layers == 1) return layer.index() == 0 ? std::optional<std::string_view>{"B.Cu"} : std::nullopt;
    if (copper_layers == 2) {
        if (layer.index() == 0) return "F.Cu";
        if (layer.index() == 1) return "B.Cu";
    }
    return std::nullopt;
}

std::optional<std::string> KiCadPcbWriter::render(const placer::PlacedBoard& placed,
                                                  const std::vector<router::RoutePath>& paths,
                                                  const footprint::DesignRules& rules,
                                                  const plane::GroundPourResult& pour,
                                                  const std::vector<router::WireJumper>& jumpers,
                                                  int copper_layer_count) {
    try {
        int layers = copper_layer_count;
        if (layers == 0) {  // infer: any via or any second layer => 2-layer board
            layers = 1;
            for (const router::RoutePath& p : paths) {
                if (!p.vias.empty()) layers = 2;
                for (const router::TrackPolyline& t : p.tracks)
                    if (t.layer.index() >= 1) layers = 2;
            }
        }
        if (layers != 1 && layers != 2) return std::nullopt;

        Emitter e{placed, rules, layers, pour};
        std::string& o = e.out;
        o += "(kicad_pcb (version 20221018) (generator \"junior_circuits\")\n";
        o += "  (general (thickness " + format_mm6(kKiCadBoardThicknessNm) + "))\n";
        o += "  (paper \"A4\")\n";
        o += "  (layers\n"
             "    (0 \"F.Cu\" signal)\n"
             "    (31 \"B.Cu\" signal)\n"
             "    (36 \"B.SilkS\" user \"B.Silkscreen\")\n"
             "    (37 \"F.SilkS\" user \"F.Silkscreen\")\n"
             "    (38 \"B.Mask\" user)\n"
             "    (39 \"F.Mask\" user)\n"
             "    (44 \"Edge.Cuts\" user)\n"
             "    (49 \"F.Fab\" user)\n"
             "  )\n";
        o += "  (setup (pad_to_mask_clearance 0))\n";
        e.nets();
        // Outline: the board rectangle (0,0)–(W,H); after the y flip its
        // corners are (0, H) → (0, 0) in KiCad's frame, i.e. the same rectangle.
        o += "  (gr_rect (start " + e.abs_xy({0, placed.height_nm}) + ") (end " + e.abs_xy({placed.width_nm, 0}) +
             ") (stroke (width " + format_mm6(kOutlineStrokeNm) + ") (type solid)) (fill none) (layer \"Edge.Cuts\"))\n";

        const SilkLayout silk = layout_silkscreen(placed, rules, jumpers, layers);
        for (std::size_t i = 0; i < placed.components.size(); ++i) e.component(placed.components[i], silk.components[i]);
        for (std::size_t k = 0; k < silk.holes.size(); ++k) e.mounting_hole(placed.keepouts[k].center, silk.holes[k]);
        std::set<Point> holes;
        for (std::size_t k = 0; k < jumpers.size(); ++k)
            if (!e.jumper(jumpers[k], silk.jumpers[k], holes)) return std::nullopt;
        for (const router::RoutePath& p : paths)
            if (!e.route(p, layers)) return std::nullopt;
        if (pour.has_ground_net && !e.zone(pour)) return std::nullopt;
        o += ")\n";
        return std::move(o);
    } catch (const std::bad_alloc&) {
        throw;
    } catch (const std::exception&) {
        return std::nullopt;  // e.g. placer::PlacerError: a part without footprint
    }
}

bool KiCadPcbWriter::write(const std::string& filepath, const placer::PlacedBoard& placed,
                           const std::vector<router::RoutePath>& paths, const footprint::DesignRules& rules,
                           const plane::GroundPourResult& pour, const std::vector<router::WireJumper>& jumpers,
                           int copper_layer_count) {
    try {
        const std::optional<std::string> text = render(placed, paths, rules, pour, jumpers, copper_layer_count);
        if (!text) return false;
        std::ofstream f(filepath, std::ios::binary | std::ios::trunc);  // binary: LF on every OS
        if (!f) return false;
        f.write(text->data(), static_cast<std::streamsize>(text->size()));
        f.close();
        return !f.fail();
    } catch (const std::exception&) {
        return false;
    }
}

}  // namespace pcb::exporter
