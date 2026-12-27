// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file gerber_writer.cpp
// @brief RS-274X serialization (see gerber_writer.hpp) and the single-line
//        stroke font used for silkscreen text.
//
// Units: every coordinate written is an integer number of nm, which under
// %FSLAX46Y46*% + %MOMM*% is exactly its value in units of 1e-6 mm.
#include "export/gerber_writer.hpp"

#include <array>
#include <cstdlib>
#include <stdexcept>
#include <utility>

namespace pcb::exporter {

namespace {

/// @brief Stroke glyph: polylines separated by ';', points "xy" separated by
///        ','; x ∈ 0..4, y ∈ 0..6 (y up, baseline at 0). Upper-case, digits
///        and the lower-case letters used by SI value suffixes (k, m, n, u,
///        p, f, r) — "1m" (milli) and "1M" (mega) must stay distinct.
[[nodiscard]] std::string_view glyph(char c) noexcept {
    switch (c) {
        case '0': return "00,40,46,06,00;00,46";
        case '1': return "15,26,20;10,30";
        case '2': return "05,16,36,45,44,00,40";
        case '3': return "05,16,36,45,44,33,13;33,42,41,30,10,01";
        case '4': return "30,36,02,42";
        case '5': return "46,06,03,33,42,41,30,00";
        case '6': return "45,36,16,05,01,10,30,41,42,33,03";
        case '7': return "06,46,20";
        case '8': return "13,04,05,16,36,45,44,33,13,02,01,10,30,41,42,33";
        case '9': return "01,10,30,41,45,36,16,05,04,13,43";
        case 'A': return "00,04,26,44,40;03,43";
        case 'B': return "00,06,36,45,44,33,03;33,42,41,30,00";
        case 'C': return "45,36,16,05,01,10,30,41";
        case 'D': return "00,06,26,44,42,20,00";
        case 'E': return "40,00,06,46;03,33";
        case 'F': return "00,06,46;03,33";
        case 'G': return "45,36,16,05,01,10,30,41,43,23";
        case 'H': return "00,06;40,46;03,43";
        case 'I': return "10,30;20,26;16,36";
        case 'J': return "46,41,30,10,01";
        case 'K': return "00,06;46,02;14,40";
        case 'L': return "06,00,40";
        case 'M': return "00,06,23,46,40";
        case 'N': return "00,06,40,46";
        case 'O': return "10,01,05,16,36,45,41,30,10";
        case 'P': return "00,06,36,45,44,33,03";
        case 'Q': return "10,01,05,16,36,45,41,30,10;22,40";
        case 'R': return "00,06,36,45,44,33,03;23,40";
        case 'S': return "45,36,16,05,04,13,33,42,41,30,10,01";
        case 'T': return "06,46;26,20";
        case 'U': return "06,01,10,30,41,46";
        case 'V': return "06,20,46";
        case 'W': return "06,00,23,40,46";
        case 'X': return "00,46;06,40";
        case 'Y': return "06,23,46;23,20";
        case 'Z': return "06,46,00,40";
        case 'k': return "00,06;34,01;12,40";
        case 'm': return "00,04;03,14,23,20;23,34,43,40";
        case 'n': return "00,04;03,14,34,43,40";
        case 'u': return "04,01,10,30,41;44,40";
        case 'p': return "00,04,34,43,42,31,01";
        case 'f': return "20,25,36,46;13,33";
        case 'r': return "00,04;02,24,44";
        case ':': return "21,22;24,25";
        case '.': return "20,21";
        case ',': return "21,10";
        case '-': return "13,33";
        case '+': return "13,33;22,24";
        case '/': return "00,46";
        case '_': return "00,40";
        case '(': return "36,25,21,30";
        case ')': return "16,25,21,10";
        case ' ': return "";
        default:  return "05,16,36,45,44,23,22;20,21";  // '?'
    }
}

/// Lower-case letters without a glyph of their own are drawn upper-case
/// (detected by falling through to the default '?' glyph).
[[nodiscard]] char normalise(char c) noexcept {
    if (c >= 'a' && c <= 'z' && glyph(c) == glyph('\x01')) return static_cast<char>(c - 'a' + 'A');
    return c;
}

}  // namespace

std::string format_mm6(Coord nm) {
    const bool neg = nm < 0;
    const std::uint64_t v = neg ? static_cast<std::uint64_t>(-(nm + 1)) + 1 : static_cast<std::uint64_t>(nm);
    std::string frac = std::to_string(v % 1'000'000);
    frac.insert(0, 6 - frac.size(), '0');
    return (neg ? "-" : "") + std::to_string(v / 1'000'000) + "." + frac;
}

GerberWriter::GerberWriter(std::string file_function, std::string title)
    : function_{std::move(file_function)}, title_{std::move(title)} {}

int GerberWriter::aperture(char shape, Coord a, Coord b) {
    if (a <= 0 || b <= 0) throw std::invalid_argument("GerberWriter: aperture size must be positive");
    const auto key = std::tuple{shape, a, b};
    if (const auto it = apertures_.find(key); it != apertures_.end()) return it->second;
    const int d = 10 + static_cast<int>(apertures_.size());
    apertures_.emplace(key, d);
    definitions_.push_back("%ADD" + std::to_string(d) + (shape == 'C' ? "C," + format_mm6(a)
                                                                      : "R," + format_mm6(a) + "X" + format_mm6(b)) +
                           "*%\n");
    return d;
}

int GerberWriter::circle_aperture(Coord diameter_nm) { return aperture('C', diameter_nm, diameter_nm); }
int GerberWriter::rect_aperture(Coord w_nm, Coord h_nm) { return aperture('R', w_nm, h_nm); }

void GerberWriter::select(int d) {
    if (d == current_) return;  // the selection is modal: only emit changes
    body_ += "D" + std::to_string(d) + "*\n";
    current_ = d;
}

void GerberWriter::coord(char op, Point p) {
    body_ += "X" + std::to_string(p.x) + "Y" + std::to_string(p.y) + "D0" + op + "*\n";
}

void GerberWriter::flash(int d, Point p) {
    select(d);
    coord('3', p);
}

void GerberWriter::draw(int d, std::span<const Point> pts) {
    if (pts.size() < 2) return;
    select(d);
    coord('2', pts.front());
    for (std::size_t i = 1; i < pts.size(); ++i) coord('1', pts[i]);
}

void GerberWriter::circle(int d, Point c, Coord r) {
    select(d);
    coord('2', {c.x + r, c.y});
    // Multi-quadrant mode (G75, set in the header): start == end is a full
    // 360° arc. I/J = centre − start.
    body_ += "G03X" + std::to_string(c.x + r) + "Y" + std::to_string(c.y) + "I" + std::to_string(-r) + "J0D01*\nG01*\n";
}

void GerberWriter::region(std::span<const Point> contour) {
    if (contour.size() < 3) throw std::invalid_argument("GerberWriter: a region needs >= 3 vertices");
    body_ += "G36*\n";
    coord('2', contour.front());
    for (std::size_t i = 1; i < contour.size(); ++i) coord('1', contour[i]);
    if (contour.back() != contour.front()) coord('1', contour.front());  // contours must be closed
    body_ += "G37*\n";
}

Coord GerberWriter::text_width(std::string_view text, Coord height_nm) noexcept {
    if (text.empty()) return 0;
    const Coord unit = height_nm / 6;
    return static_cast<Coord>(text.size()) * 6 * unit - 2 * unit;
}

void GerberWriter::text(int d, Point origin, Coord height_nm, std::string_view text, bool vertical) {
    const Coord unit = height_nm / 6;  // one font unit; a cell is 4 units + 2 spacing
    Coord along = 0;
    for (const char raw : text) {
        const std::string_view g = glyph(normalise(raw));
        std::vector<Point> stroke;
        for (std::size_t i = 0; i <= g.size(); ++i) {
            if (i == g.size() || g[i] == ';') {
                if (stroke.size() == 1) stroke.push_back(stroke.front());  // a dot
                draw(d, stroke);
                stroke.clear();
                continue;
            }
            if (g[i] == ',') continue;
            const Coord u = along + (g[i] - '0') * unit, v = (g[i + 1] - '0') * unit;
            stroke.push_back(vertical ? Point{origin.x - v, origin.y + u} : Point{origin.x + u, origin.y + v});
            ++i;
        }
        along += 6 * unit;
    }
}

std::string GerberWriter::str() const {
    std::string s;
    s += "G04 " + (title_.empty() ? function_ : title_) + "*\n";
    s += "%TF.GenerationSoftware,ltspice-to-pcb,router,4C.2*%\n";
    s += "%TF.FileFunction," + function_ + "*%\n";
    s += "%MOMM*%\n%FSLAX46Y46*%\n%IPPOS*%\n%LPD*%\n";
    s += "G01*\nG75*\n";  // linear interpolation by default, multi-quadrant arcs
    for (const std::string& d : definitions_) s += d;
    s += body_;
    s += "M02*\n";
    return s;
}

}  // namespace pcb::exporter
