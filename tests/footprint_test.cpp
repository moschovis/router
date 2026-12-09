// Tests for the Lab/Fab design rules and the THT footprint library (Phase 2A).
// Expected coordinates are written out by hand in nm; every check is exact.
#include "footprint/design_rules.hpp"
#include "footprint/footprint_db.hpp"

#include <cstdio>
#include <cstdlib>
#include <initializer_list>
#include <stdexcept>
#include <string>

// pcb::DesignRules (router) and pcb::footprint::DesignRules coexist: import
// only the geometry helpers from pcb.
using pcb::Box;
using pcb::ceil_div;
using pcb::Coord;
using pcb::Disk;
using pcb::dist2;
using pcb::floor_div;
using pcb::mm;
using pcb::Point;
using pcb::Wide;
using namespace pcb::footprint;

static int failures = 0;
#define CHECK(cond)                                                              \
    do {                                                                         \
        if (!(cond)) { std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); ++failures; } \
    } while (0)

namespace {

const DesignRules kLab = DesignRules::for_preset(RulePreset::LabDIY);
const DesignRules kFab = DesignRules::for_preset(RulePreset::FabHouse);

const FootprintDef& fp(std::string_view id) {
    const FootprintDef* f = find_footprint(id);
    if (f == nullptr) {
        std::printf("FATAL: footprint %.*s missing\n", static_cast<int>(id.size()), id.data());
        std::exit(1);
    }
    return *f;
}

Point pad_pos(const FootprintDef& f, std::uint32_t pin) {
    const PadDef* p = f.find_pad(pin);
    return p != nullptr ? p->pos : Point{-1, -1};
}

/// Grid cells blocked by a pad (effective diameter) plus clearance.
GridBox pad_cells(const PadDef& p, const DesignRules& r, Coord step) {
    const Coord d = effective_pad_diameter(p, r);
    return to_grid_box(Disk{p.pos, ceil_div(d, 2)}.bbox(), r.clearance, step);
}

// ---------------------------------------------------------------------------

void test_presets() {
    CHECK(kLab.preset == RulePreset::LabDIY && to_string(kLab.preset) == "LabDIY");
    CHECK(kLab.track_width == 800'000 && kLab.clearance == 400'000);
    CHECK(kLab.via_diameter == 1'600'000 && kLab.via_drill == 800'000);
    CHECK(kLab.min_pad_diameter == 1'800'000 && kLab.edge_clearance == 1'000'000);
    CHECK(kLab.pour_clearance == 500'000 && kLab.thermal_spoke_width == 500'000 && kLab.thermal_gap == 500'000);

    CHECK(kFab.track_width == 250'000 && kFab.clearance == 200'000);
    CHECK(kFab.via_diameter == 800'000 && kFab.via_drill == 400'000);
    CHECK(kFab.min_pad_diameter == 1'600'000 && kFab.edge_clearance == 500'000);
    CHECK(kFab.pour_clearance == 300'000 && kFab.thermal_spoke_width == 300'000 && kFab.thermal_gap == 300'000);

    const pcb::DesignRules b = kLab.to_board_rules(mm(0.127));
    CHECK(b.track_width == kLab.track_width && b.clearance == kLab.clearance);
    CHECK(b.via_diameter == kLab.via_diameter && b.edge_clearance == kLab.edge_clearance);
    CHECK(b.grid_step == 127'000);
}

// a) Mixed pitch at 0° and 90°: exact nm, ceil/floor grid expansion, no drift.
void test_mixed_pitch_rotation_and_grid() {
    const FootprintDef& dip = fp("DIP-14");
    const FootprintDef& term = fp("ScrewTerminal_1x02_P5.08mm");
    const FootprintDef& res = fp("Resistor_Axial_P10.16mm");

    // 0°: DIP pins counter-clockwise, left row going down (−y), right row up.
    CHECK(dip.pads.size() == 14);
    CHECK((pad_pos(dip, 1) == Point{0, 0}));
    CHECK((pad_pos(dip, 2) == Point{0, -2'540'000}));
    CHECK((pad_pos(dip, 7) == Point{0, -15'240'000}));
    CHECK((pad_pos(dip, 8) == Point{7'620'000, -15'240'000}));
    CHECK((pad_pos(dip, 14) == Point{7'620'000, 0}));
    CHECK(dip.find_pad(1)->is_pin1_square && !dip.find_pad(2)->is_pin1_square);
    CHECK((pad_pos(term, 2) == Point{5'080'000, 0}));
    CHECK((pad_pos(res, 2) == Point{10'160'000, 0}));

    // 90° CCW: (x, y) -> (−y, x).
    const FootprintDef dip90 = rotated_for_auto_placement(dip, Rotation90::R90);
    const FootprintDef term90 = rotated_for_auto_placement(term, Rotation90::R90);
    const FootprintDef res90 = rotated_for_auto_placement(res, Rotation90::R90);
    CHECK((pad_pos(dip90, 1) == Point{0, 0}));
    CHECK((pad_pos(dip90, 7) == Point{15'240'000, 0}));
    CHECK((pad_pos(dip90, 8) == Point{15'240'000, 7'620'000}));
    CHECK((pad_pos(dip90, 14) == Point{0, 7'620'000}));
    CHECK((pad_pos(term90, 2) == Point{0, 5'080'000}));
    CHECK((pad_pos(res90, 2) == Point{0, 10'160'000}));
    // Body: x 0.635..6.985, y −16.51..1.27  ->  x −1.27..16.51, y 0.635..6.985.
    CHECK((dip.body == Box{{635'000, -16'510'000}, {6'985'000, 1'270'000}}));
    CHECK((dip90.body == Box{{-1'270'000, 635'000}, {16'510'000, 6'985'000}}));
    CHECK(dip90.id == dip.id && dip90.pads.size() == dip.pads.size());

    // Rotation algebra is exact.
    CHECK(rotated(rotated(dip, Rotation90::R90), Rotation90::R90) == rotated(dip, Rotation90::R180));
    FootprintDef spin = dip;
    for (int i = 0; i < 4; ++i) spin = rotated(spin, Rotation90::R90);
    CHECK(spin == dip);
    CHECK(rotated(rotated(term, Rotation90::R90), Rotation90::R270) == term);

    // Auto-placement accepts only 0° / 90°.
    CHECK(auto_placement_rotation(0) == Rotation90::R0);
    CHECK(auto_placement_rotation(90) == Rotation90::R90);
    CHECK(!auto_placement_rotation(180).has_value() && !auto_placement_rotation(45).has_value());
    bool threw = false;
    try { (void)rotated_for_auto_placement(dip, Rotation90::R180); } catch (const std::invalid_argument&) { threw = true; }
    CHECK(threw);

    // Grid expansion on a 0.1 mm grid (2.54 mm is NOT a multiple of it).
    const Coord step = 100'000;
    // DIP pin 8 @0°, LabDIY: d 1.6 -> 1.8, r 0.9 + 0.4 = 1.3 mm.
    //   x 6.32..8.92 -> [63, 90] ; y −16.54..−13.94 -> [−166, −139]
    CHECK((pad_cells(*dip.find_pad(8), kLab, step) == GridBox{{63, 90}, {-166, -139}}));
    // Same pad @90°: (15.24, 7.62) -> x 13.94..16.54 -> [139, 166], y 6.32..8.92 -> [63, 90].
    CHECK((pad_cells(*dip90.find_pad(8), kLab, step) == GridBox{{139, 166}, {63, 90}}));
    // Terminal pin 2 @90°: native 2.6 mm kept, r 1.3 + 0.4 = 1.7 -> y 3.38..6.78 -> [33, 68] (exact).
    CHECK((pad_cells(*term90.find_pad(2), kLab, step) == GridBox{{-17, 17}, {33, 68}}));
    // Resistor pin 2 @90°: y 8.86..11.46 -> [88, 115].
    CHECK((pad_cells(*res90.find_pad(2), kLab, step) == GridBox{{-13, 13}, {88, 115}}));
    // FabHouse, same resistor pad: d 1.6, r 0.8 + 0.2 = 1.0 -> y 9.16..11.16 -> [91, 112].
    CHECK((pad_cells(*res90.find_pad(2), kFab, step) == GridBox{{-10, 10}, {91, 112}}));
    CHECK(clearance_cells(kLab.clearance, step) == 4);
    CHECK(clearance_cells(kLab.clearance, 127'000) == 4);  // 0.4 / 0.127 = 3.15 -> 4
    CHECK(clearance_cells(kFab.clearance, 127'000) == 2);  // 1.57 -> 2

    // Zero drift: 10 000 pitches far from the origin, on both sides.
    bool exact = true;
    for (Wide i = -5000; i <= 5000; ++i) {
        const Coord x = i * kGridPitch;
        // 0.127 mm divides 2.54 mm exactly: always 20 cells per pitch.
        exact = exact && nm_to_grid_floor(x, 127'000) == 20 * i && nm_to_grid_ceil(x, 127'000) == 20 * i;
        // 0.1 mm does not: floor/ceil must bracket x within one step.
        const Wide f = nm_to_grid_floor(x, step), c = nm_to_grid_ceil(x, step);
        exact = exact && grid_to_nm(f, step) <= x && x - grid_to_nm(f, step) < step;
        exact = exact && grid_to_nm(c, step) >= x && grid_to_nm(c, step) - x < step;
        exact = exact && f == floor_div(i * 254, 10) && c == ceil_div(i * 254, 10);
    }
    CHECK(exact);
}

// b) Routing corridor between 2.54 mm-pitch pads, and pad growth caps.
void test_pad_corridor() {
    const Coord pitch = kGridPitch, pad16 = mm(1.60);
    // LabDIY: 2.54 − 1.6 = 0.94 < 2·0.4 + 0.8 = 1.6
    CHECK(!kLab.can_route_between_pads(pitch, pad16));
    // FabHouse: 0.94 >= 2·0.2 + 0.25 = 0.65
    CHECK(kFab.can_route_between_pads(pitch, pad16));
    // LabDIY needs 1.6 mm of free gap: 0.1" pitch never, 0.3" (DIP rows) with 1.8 mm pads yes.
    CHECK(kLab.can_route_between_pads(3 * pitch, mm(1.80)));
    // Boundary is inclusive and exact to the nanometer.
    CHECK(kFab.can_route_between_pads(pad16 + mm(0.65), pad16));
    CHECK(!kFab.can_route_between_pads(pad16 + mm(0.65) - 1, pad16));

    CHECK(kLab.min_trace_to_trace_center_nm() == 1'200'000);
    CHECK(kFab.min_trace_to_trace_center_nm() == 450'000);
    CHECK(kLab.min_trace_to_pad_center_nm(mm(1.80)) == 1'700'000);  // 0.9 + 0.4 + 0.4
    CHECK(kFab.min_trace_to_pad_center_nm(pad16) == 1'125'000);     // 0.8 + 0.2 + 0.125
    DesignRules odd = kFab;
    odd.track_width = 3;  // 1.5 nm half-width: rounding goes to the safe side
    CHECK(odd.min_trace_to_pad_center_nm(2) == odd.clearance + 3);

    // Effective diameters.
    const PadDef& dip_pad = *fp("DIP-14").find_pad(2);
    CHECK(effective_pad_diameter(dip_pad, kLab) == 1'800'000);   // grown to min
    CHECK(effective_pad_diameter(dip_pad, kFab) == 1'600'000);   // already at min
    CHECK(effective_pad_diameter(*fp("PinHeader_1x04_P2.54mm").find_pad(1), kLab) == 1'800'000);
    CHECK(effective_pad_diameter(*fp("PinHeader_1x04_P2.54mm").find_pad(1), kFab) == 1'700'000);
    CHECK(effective_pad_diameter(*fp("TO-220_Vertical_P2.54mm").find_pad(2), kLab) == 1'900'000);  // never shrunk
    CHECK(effective_pad_diameter(*fp("ScrewTerminal_1x02_P5.08mm").find_pad(1), kLab) == 2'600'000);

    // LabDIY-grown DIP pads still keep the clearance: 2.54 − 1.8 = 0.74 >= 0.4.
    CHECK(pitch - effective_pad_diameter(dip_pad, kLab) >= kLab.clearance);
    // A more aggressive min pad (2.4 mm) is capped at pitch − clearance = 2.14 mm,
    // which leaves exactly the clearance between neighbours.
    DesignRules big = kLab;
    big.min_pad_diameter = mm(2.40);
    CHECK(effective_pad_diameter(dip_pad, big) == 2'140'000);
    CHECK(pitch - effective_pad_diameter(dip_pad, big) == big.clearance);
    // A wider neighbour pitch lets it grow fully.
    CHECK(effective_pad_diameter(dip_pad, big, 2 * pitch) == 2'400'000);

    // Exhaustive: every pair of plated pads in every built-in footprint keeps the
    // clearance under both presets (and under the aggressive one):
    //   |c1 − c2| >= d1/2 + d2/2 + clearance   <=>   (2|c1 − c2|)² >= (d1 + d2 + 2c)²
    for (const DesignRules* r : std::initializer_list<const DesignRules*>{&kLab, &kFab, &big}) {
        for (const FootprintDef& f : builtin_footprints()) {
            for (std::size_t i = 0; i < f.pads.size(); ++i) {
                for (std::size_t j = i + 1; j < f.pads.size(); ++j) {
                    const PadDef& a = f.pads[i];
                    const PadDef& b = f.pads[j];
                    if (!a.plated || !b.plated) continue;
                    const Wide need = effective_pad_diameter(a, *r) + effective_pad_diameter(b, *r) + 2 * r->clearance;
                    const bool ok = 4 * dist2(a.pos, b.pos) >= need * need;
                    if (!ok) std::printf("  %s pads %u/%u violate clearance (%s)\n", f.id.c_str(), a.pin, b.pin,
                                         std::string{to_string(r->preset)}.c_str());
                    CHECK(ok);
                }
            }
        }
    }
}

// c) Mounting hole and the rest of the library inventory.
void test_mounting_hole_and_library() {
    const FootprintDef& mh = fp("MountingHole_M3");
    CHECK(mh.is_keepout_only && !mh.is_perimeter_anchored);
    CHECK(mh.kicad_name == "MountingHole:MountingHole_3.2mm_M3");
    CHECK(mh.pads.size() == 1);
    CHECK(mh.pads.at(0).drill == 3'200'000);
    CHECK(!mh.pads.at(0).plated);
    CHECK(mh.keepout_diameter == 6'000'000);
    CHECK(effective_pad_diameter(mh.pads.at(0), kLab) == 3'200'000);  // NPTH never grows
    CHECK((mh.extent() == Box{{-3'000'000, -3'000'000}, {3'000'000, 3'000'000}}));
    CHECK(rotated(mh, Rotation90::R90).extent() == mh.extent());

    for (const char* id :
         {"Resistor_Axial_P7.62mm", "Resistor_Axial_P10.16mm", "Cap_Radial_P2.54mm", "Cap_Radial_P5.08mm",
          "Cap_Electrolytic_P2.54mm", "Cap_Electrolytic_P5.08mm", "Inductor_Axial_P10.16mm",
          "Diode_Axial_P7.62mm", "LED_5mm_P2.54mm", "TO-92_Inline_P2.54mm", "TO-220_Vertical_P2.54mm",
          "DIP-8", "DIP-14", "DIP-16", "ScrewTerminal_1x02_P5.08mm", "ScrewTerminal_1x03_P5.08mm",
          "MountingHole_M3"})
        CHECK(find_footprint(id) != nullptr);
    CHECK(find_footprint("dip-8") != nullptr);  // case-insensitive
    CHECK(find_footprint("DIP-9") == nullptr);

    for (int n = 1; n <= kMaxPinHeaderPins; ++n) {
        const FootprintDef& h = fp("PinHeader_1x0" + std::to_string(n) + "_P2.54mm");
        CHECK(h.is_perimeter_anchored && !h.is_keepout_only);
        CHECK(h.pads.size() == static_cast<std::size_t>(n));
        CHECK((pad_pos(h, static_cast<std::uint32_t>(n)) == Point{0, -(n - 1) * kGridPitch}));
    }
    bool threw = false;
    try { (void)make_pin_header_1xN(9); } catch (const std::out_of_range&) { threw = true; }
    CHECK(threw);

    CHECK(fp("ScrewTerminal_1x02_P5.08mm").is_perimeter_anchored);
    CHECK(fp("ScrewTerminal_1x03_P5.08mm").is_perimeter_anchored);
    CHECK((pad_pos(fp("ScrewTerminal_1x03_P5.08mm"), 3) == Point{10'160'000, 0}));
    CHECK(!fp("DIP-8").is_perimeter_anchored && !fp("DIP-8").is_keepout_only);
    CHECK((pad_pos(fp("DIP-16"), 9) == Point{7'620'000, -17'780'000}));
    CHECK(fp("Diode_Axial_P7.62mm").find_pad(1)->name == "K" && fp("Diode_Axial_P7.62mm").find_pad(1)->is_pin1_square);
    CHECK(fp("Cap_Electrolytic_P2.54mm").find_pad(1)->name == "+");

    // Every THT pad of every built-in sits exactly on the 2.54 mm grid; SMD
    // lands (SOIC) on the 1.27 mm pitch along y, undrilled, with a size; and
    // the footprint extent covers all copper.
    for (const FootprintDef& f : builtin_footprints()) {
        CHECK(!f.pads.empty());
        for (const PadDef& p : f.pads) {
            if (p.is_smd()) {
                CHECK(p.pos.y % pcb::footprint::kSoicPitchNm == 0);
                CHECK(p.drill == 0 && p.width_nm > 0 && p.height_nm > 0);
                continue;
            }
            CHECK(p.pos.x % kGridPitch == 0 && p.pos.y % kGridPitch == 0);
            CHECK(p.drill > 0 && p.diameter >= p.drill);
        }
        const Box e = f.extent();
        const Box pb = f.pads_bbox();
        CHECK(e.contains(pb.min) && e.contains(pb.max));
    }
}

}  // namespace

int main() {
    test_presets();
    test_mixed_pitch_rotation_and_grid();
    test_pad_corridor();
    test_mounting_hole_and_library();

    if (failures == 0) std::printf("footprint_test: all checks passed\n");
    else std::printf("footprint_test: %d check(s) FAILED\n", failures);
    return failures == 0 ? 0 : 1;
}
