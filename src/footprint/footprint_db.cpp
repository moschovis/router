// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file footprint_db.cpp
// @brief Built-in THT and SMD footprint definitions, rotation and pad-growth
//        rules.
//
// All THT pad positions are integer multiples of 2.54 mm (or 5.08 mm),
// written as k * P with P = 2'540'000 nm, so no decimal-to-binary rounding
// can creep in. SOIC lands are written from the exact nm constants in
// footprint_db.hpp. Body outlines are approximate courtyards from mm
// constants. Units: integer nm, local frame, y up.
#include "footprint/footprint_db.hpp"

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace pcb::footprint {

namespace {

constexpr Coord P = kGridPitch;  // 2.54 mm

[[nodiscard]] bool iequals(std::string_view a, std::string_view b) noexcept {
    auto lower = [](char c) { return (c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a') : c; };
    return a.size() == b.size() &&
           std::equal(a.begin(), a.end(), b.begin(), [&](char x, char y) { return lower(x) == lower(y); });
}

/// @brief Plated round pad shorthand.
[[nodiscard]] PadDef pad(std::uint32_t pin, std::string name, Coord x, Coord y, Coord drill, Coord dia,
                         bool square = false) {
    return PadDef{pin, std::move(name), Point{x, y}, drill, dia, square, true};
}

/// Box from corner coordinates in mm (constants only; mm() rounds to nm).
[[nodiscard]] Box box_mm(double x0, double y0, double x1, double y1) noexcept {
    return Box::from_corners(Point{mm(x0), mm(y0)}, Point{mm(x1), mm(y1)});
}

/// @brief Two-pad part with pad 2 at (pitch, 0). For polarised parts pass the
///        pin names in KiCad order (pad 1 first: "K" for diodes, "+" for caps).
[[nodiscard]] FootprintDef two_pin(std::string id, std::string kicad, Coord pitch, Coord drill, Coord dia,
                                   Box body, std::string n1 = "1", std::string n2 = "2",
                                   bool pin1_square = false) {
    FootprintDef f;
    f.id = std::move(id);
    f.kicad_name = std::move(kicad);
    f.pads = {pad(1, std::move(n1), 0, 0, drill, dia, pin1_square), pad(2, std::move(n2), pitch, 0, drill, dia)};
    f.body = body;
    return f;
}

/// @brief Three pads in a row at 2.54 mm (TO-92 / TO-220); pad 1 square.
[[nodiscard]] FootprintDef inline3(std::string id, std::string kicad, Coord drill, Coord dia, Box body) {
    FootprintDef f;
    f.id = std::move(id);
    f.kicad_name = std::move(kicad);
    for (std::uint32_t i = 1; i <= 3; ++i)
        f.pads.push_back(pad(i, std::to_string(i), static_cast<Coord>(i - 1) * P, 0, drill, dia, i == 1));
    f.body = body;
    return f;
}

/// @brief Phoenix MKDS-style terminal block, n positions at 5.08 mm, perimeter-anchored.
[[nodiscard]] FootprintDef screw_terminal(int n) {
    const Coord pitch = mm(5.08);
    FootprintDef f;
    f.id = "ScrewTerminal_1x0" + std::to_string(n) + "_P5.08mm";
    f.kicad_name = "TerminalBlock_Phoenix:TerminalBlock_Phoenix_MKDS-1,5-" + std::to_string(n) +
                   "-5.08_1x0" + std::to_string(n) + "_P5.08mm_Horizontal";
    for (int i = 1; i <= n; ++i)
        f.pads.push_back(pad(static_cast<std::uint32_t>(i), std::to_string(i), (i - 1) * pitch, 0,
                             mm(1.30), mm(2.60), i == 1));
    f.body = Box{{-mm(2.54), -mm(5.20)}, {(n - 1) * pitch + mm(2.54), mm(4.60)}};
    f.is_perimeter_anchored = true;
    return f;
}

/// @brief M3 mounting hole: 3.2 mm non-plated drill, 6 mm round keepout, no copper.
[[nodiscard]] FootprintDef mounting_hole_m3() {
    FootprintDef f;
    f.id = "MountingHole_M3";
    f.kicad_name = "MountingHole:MountingHole_3.2mm_M3";
    PadDef h = pad(1, "", 0, 0, mm(3.20), mm(3.20));
    h.plated = false;
    f.pads = {h};
    f.keepout_diameter = mm(6.00);
    f.body = Box::centered(Point{0, 0}, f.keepout_diameter, f.keepout_diameter);
    f.is_keepout_only = true;
    return f;
}

/// @brief Builds the whole library (called once by builtin_footprints()).
[[nodiscard]] std::vector<FootprintDef> make_builtins() {
    const Coord d08 = mm(0.80), p16 = mm(1.60);
    std::vector<FootprintDef> v;

    // Axial passives (pad 2 at +x).
    v.push_back(two_pin("Resistor_Axial_P7.62mm",
                        "Resistor_THT:R_Axial_DIN0207_L6.3mm_D2.5mm_P7.62mm_Horizontal", 3 * P, d08, p16,
                        box_mm(0.66, -1.25, 6.96, 1.25)));
    v.push_back(two_pin("Resistor_Axial_P10.16mm",
                        "Resistor_THT:R_Axial_DIN0207_L6.3mm_D2.5mm_P10.16mm_Horizontal", 4 * P, d08, p16,
                        box_mm(1.93, -1.25, 8.23, 1.25)));
    v.push_back(two_pin("Inductor_Axial_P10.16mm",
                        "Inductor_THT:L_Axial_L5.3mm_D2.2mm_P10.16mm_Horizontal_Vishay_IM-1", 4 * P, d08, p16,
                        box_mm(2.43, -1.10, 7.73, 1.10)));
    // Diode/LED polarity: pad 1 (square) = cathode "K", pad 2 = anode "A",
    // matching the cathode band / flat side on the KiCad silkscreen.
    v.push_back(two_pin("Diode_Axial_P7.62mm", "Diode_THT:D_DO-35_SOD27_P7.62mm_Horizontal", 3 * P, d08, p16,
                        box_mm(1.81, -1.00, 5.81, 1.00), "K", "A", true));

    // Radial capacitors: 2.54-grid variants (KiCad stock pitch is 2.50 / 5.00).
    v.push_back(two_pin("Cap_Radial_P2.54mm", "JuniorCircuits:C_Disc_D5.0mm_W2.5mm_P2.54mm", P, d08, p16,
                        box_mm(-1.23, -1.25, 3.77, 1.25)));
    v.push_back(two_pin("Cap_Radial_P5.08mm", "JuniorCircuits:C_Disc_D7.5mm_W2.5mm_P5.08mm", 2 * P, d08, p16,
                        box_mm(-1.21, -1.25, 6.29, 1.25)));
    v.push_back(two_pin("Cap_Electrolytic_P2.54mm", "JuniorCircuits:CP_Radial_D5.0mm_P2.54mm", P, d08, p16,
                        box_mm(-1.23, -2.50, 3.77, 2.50), "+", "-", true));
    v.push_back(two_pin("Cap_Electrolytic_P5.08mm", "JuniorCircuits:CP_Radial_D10.0mm_P5.08mm", 2 * P,
                        mm(1.00), mm(2.00), box_mm(-2.46, -5.00, 7.54, 5.00), "+", "-", true));

    v.push_back(two_pin("LED_5mm_P2.54mm", "LED_THT:LED_D5.0mm", P, mm(0.90), mm(1.80),
                        box_mm(-1.63, -2.90, 4.17, 2.90), "K", "A", true));

    // Three-lead packages (pinout is part-specific, so pads are numbered).
    v.push_back(inline3("TO-92_Inline_P2.54mm", "Package_TO_SOT_THT:TO-92_Inline_Wide", d08, p16,
                        box_mm(0.14, -1.30, 4.94, 2.50)));
    v.push_back(inline3("TO-220_Vertical_P2.54mm", "Package_TO_SOT_THT:TO-220-3_Vertical", mm(1.10), mm(1.90),
                        box_mm(-2.46, -1.25, 7.54, 3.15)));

    // Trimmer (Bourns 3296W style) and HC-49 crystal. The crystal's 4.88 mm
    // lead pitch is drilled at 5.08 mm, like the radial capacitors above.
    v.push_back(inline3("Potentiometer_Trimmer_P2.54mm", "JuniorCircuits:Potentiometer_Trimmer_3296W_P2.54mm", d08, p16,
                        box_mm(-2.23, -2.42, 7.31, 2.42)));
    v.push_back(two_pin("Crystal_HC49_P5.08mm", "JuniorCircuits:Crystal_HC49-U_Vertical_P5.08mm", 2 * P, d08, p16,
                        box_mm(-3.00, -2.35, 8.08, 2.35)));

    for (const int n : {4, 6, 8, 14, 16, 18, 20, 24, 28}) v.push_back(make_dip(n));
    for (const int n : {8, 14}) v.push_back(make_soic(n));
    for (int n = 1; n <= kMaxPinHeaderPins; ++n) v.push_back(make_pin_header_1xN(n));
    v.push_back(screw_terminal(2));
    v.push_back(screw_terminal(3));
    v.push_back(mounting_hole_m3());
    return v;
}

}  // namespace

// ---------------------------------------------------------------------------
// FootprintDef
// ---------------------------------------------------------------------------

const PadDef* FootprintDef::find_pad(std::uint32_t pin) const noexcept {
    auto it = std::ranges::find(pads, pin, &PadDef::pin);
    return it == pads.end() ? nullptr : &*it;
}

Box pad_box(const PadDef& p, Point centre) noexcept {
    if (p.is_smd()) return Box::centered(centre, p.width_nm, p.height_nm);
    return Disk{centre, ceil_div(p.diameter, 2)}.bbox();  // radius rounded up: covers the copper
}

Box FootprintDef::pads_bbox() const noexcept {
    if (pads.empty()) return Box{};
    Box b = pad_box(pads.front(), pads.front().pos);
    for (const PadDef& p : pads) b = b.united(pad_box(p, p.pos));
    return b;
}

Box FootprintDef::extent() const noexcept {
    Box b = body;
    if (!pads.empty()) b = b.united(pads_bbox());
    if (keepout_diameter > 0) b = b.united(Disk{Point{0, 0}, ceil_div(keepout_diameter, 2)}.bbox());
    return b;
}

// ---------------------------------------------------------------------------
// Rotation
// ---------------------------------------------------------------------------

FootprintDef rotated(const FootprintDef& fp, Rotation90 r) {
    FootprintDef out = fp;
    for (PadDef& p : out.pads) {
        p.pos = rotate(p.pos, r);
        // A 1.55 × 0.60 land turned by 90° is 0.60 × 1.55: swap, never round.
        if (p.is_smd() && swaps_axes(r)) std::swap(p.width_nm, p.height_nm);
    }
    out.body = Box::from_corners(rotate(fp.body.min, r), rotate(fp.body.max, r));
    return out;
}

std::optional<Rotation90> auto_placement_rotation(int deg) noexcept {
    if (deg == 0) return Rotation90::R0;
    if (deg == 90) return Rotation90::R90;
    return std::nullopt;
}

FootprintDef rotated_for_auto_placement(const FootprintDef& fp, Rotation90 r) {
    if (!is_auto_placement_rotation(r))
        throw std::invalid_argument("auto-placement allows only 0 or 90 degrees, got " +
                                    std::to_string(degrees(r)));
    return rotated(fp, r);
}

// ---------------------------------------------------------------------------
// Library
// ---------------------------------------------------------------------------

FootprintDef make_pin_header_1xN(int n) {
    if (n < 1 || n > kMaxPinHeaderPins)
        throw std::out_of_range("PinHeader_1xN: n must be 1.." + std::to_string(kMaxPinHeaderPins));
    FootprintDef f;
    f.id = "PinHeader_1x" + std::string(n < 10 ? "0" : "") + std::to_string(n) + "_P2.54mm";
    f.kicad_name = "Connector_PinHeader_2.54mm:PinHeader_1x" + std::string(n < 10 ? "0" : "") +
                   std::to_string(n) + "_P2.54mm_Vertical";
    // Vertical header: pins run downwards (−y) from pin 1, as in KiCad.
    for (int i = 1; i <= n; ++i)
        f.pads.push_back(pad(static_cast<std::uint32_t>(i), std::to_string(i), 0, -(i - 1) * P, mm(1.00),
                             mm(1.70), i == 1));
    const Coord half = P / 2;
    f.body = Box{{-half, -(n - 1) * P - half}, {half, half}};
    f.is_perimeter_anchored = true;
    return f;
}

FootprintDef make_dip(int n) {
    if (n < 4 || n > 40 || n % 2 != 0) throw std::out_of_range("DIP: n must be even, 4..40");
    const Coord row = 3 * P;  // 7.62 mm
    const int half = n / 2;
    FootprintDef f;
    f.id = "DIP-" + std::to_string(n);
    f.kicad_name = "Package_DIP:DIP-" + std::to_string(n) + "_W7.62mm";
    for (int i = 1; i <= n; ++i) {
        // Counter-clockwise from the top: left row downwards, right row upwards.
        const bool left = i <= half;
        const Coord x = left ? 0 : row;
        const Coord y = left ? -(i - 1) * P : -(n - i) * P;
        f.pads.push_back(pad(static_cast<std::uint32_t>(i), std::to_string(i), x, y, mm(0.80), mm(1.60), i == 1));
    }
    f.body = Box{{mm(0.635), -(half - 1) * P - P / 2}, {row - mm(0.635), P / 2}};
    return f;
}

FootprintDef make_soic(int n) {
    if (n != 8 && n != 14) throw std::out_of_range("SOIC: n must be 8 or 14");
    const int half = n / 2;
    FootprintDef f;
    f.id = "SOIC-" + std::to_string(n);
    // Body length of the JEDEC MS-012 variants: 4.9 mm (AA, 8 pins), 8.7 mm (AB, 14 pins).
    f.kicad_name = n == 8 ? "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm" : "Package_SO:SOIC-14_3.9x8.7mm_P1.27mm";
    for (int i = 1; i <= n; ++i) {
        // Same counter-clockwise numbering as make_dip(): left row downwards
        // from pad 1, right row upwards, so DIP and SOIC share every pinout.
        const bool left = i <= half;
        const Coord x = left ? 0 : kSoicRowSpanNm;
        const Coord y = left ? -(i - 1) * kSoicPitchNm : -(n - i) * kSoicPitchNm;
        PadDef p;
        p.pin = static_cast<std::uint32_t>(i);
        p.name = std::to_string(i);
        p.pos = {x, y};
        p.drill = 0;     // no hole: soldered onto the surface
        p.diameter = 0;  // not a round land; see pad_size()
        p.is_pin1_square = i == 1;  // drives the silkscreen pin-1 dot only
        p.plated = true;
        p.mount = MountType::SMD;
        p.width_nm = kSoicPadWNm;
        p.height_nm = kSoicPadHNm;
        f.pads.push_back(std::move(p));
    }
    // 3.9 mm wide plastic body centred between the rows. Its length (4.9 /
    // 8.7 mm) exceeds the pin column ((half − 1) · 1.27 = 3.81 / 7.62 mm) by
    // ≈ 0.54 mm at each end; 0.60 mm is used, a slightly larger courtyard.
    const Coord cx = kSoicRowSpanNm / 2;
    const Coord body_half_w = 1'950'000;  // 3.9 mm / 2
    f.body = Box{{cx - body_half_w, -(half - 1) * kSoicPitchNm - 600'000}, {cx + body_half_w, 600'000}};
    return f;
}

const std::vector<FootprintDef>& builtin_footprints() {
    static const std::vector<FootprintDef> lib = make_builtins();
    return lib;
}

const FootprintDef* find_footprint(std::string_view id) noexcept {
    const auto& lib = builtin_footprints();
    auto it = std::ranges::find_if(lib, [&](const FootprintDef& f) { return iequals(f.id, id); });
    return it == lib.end() ? nullptr : &*it;
}

// ---------------------------------------------------------------------------
// Pads vs. rules
// ---------------------------------------------------------------------------

// Growth cap: two neighbours of diameter D at pitch p leave a gap p − D, which
// must stay ≥ clearance, so D ≤ p − clearance (2.14 mm for LabDIY at 2.54 mm).
// SMD lands are returned as is: min_pad_diameter guarantees an annular ring
// around a hand-drilled hole, which an SMD land does not have.
Coord effective_pad_diameter(const PadDef& pad, const DesignRules& rules, Coord neighbour_pitch) noexcept {
    if (!pad.plated || pad.is_smd()) return pad.diameter;
    const Coord cap = neighbour_pitch - rules.clearance;  // largest legal diameter between neighbours
    const Coord target = std::min(rules.min_pad_diameter, cap);
    return std::max(pad.diameter, target);
}

}  // namespace pcb::footprint
