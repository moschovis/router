// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file gerber_writer.hpp
// @brief RS-274X (extended Gerber) serializer for one PCB layer (Phase 4C.2).
//
// Photoplotter model
//   A Gerber file is the program of a vector photoplotter: it selects an
//   aperture (a light-stop of a given shape and size, "Dnn*"), then either
//   FLASHES it once at a point ("D03*", a pad) or DRAWS with it while moving
//   ("D02*" = move with the shutter closed, "D01*" = expose along a line or
//   arc). Regions ("G36*" … "G37*") are filled contours, independent of the
//   current aperture: this is how copper pours are plotted. Every primitive
//   here is dark ("%LPD*%"): on copper layers dark = copper kept after
//   etching; on silkscreen dark = ink.
//
// Units, format and exactness
//   * "%MOMM*%": millimetres. "%FSLAX46Y46*%": absolute coordinates, leading
//     zeros omitted, 4 integer + 6 decimal digits. One unit of the integer
//     written in the file is therefore 1e-6 mm = 1 nm — exactly pcb::Coord.
//     Coordinates are written as the integer nm value itself: no division,
//     no rounding, no truncation (|x| < 10 m fits the 4 integer digits).
//   * Aperture sizes are written as decimal mm with all 6 decimals, again
//     the exact nm value ("1.800000").
//   * Board frame, y up, origin at the board's lower-left corner — the same
//     frame as the placer, router and pour; Gerber's y axis also points up,
//     so nothing is mirrored here. (B.Cu is viewed from the top as usual in
//     Gerber: CAM tools mirror bottom layers themselves when needed.)
//
// Aperture dictionary
//   Apertures are deduplicated by (shape, size) and numbered from D10 in
//   order of first use (D00–D09 are reserved by the standard). Definitions
//   must precede their use, so the writer buffers the body and emits the
//   dictionary in the header when str() is called. O(1) amortised per
//   lookup (std::map over at most a few dozen apertures).
//
// Text
//   Gerber has no fonts. Text is stroked with a built-in single-line vector
//   font (4 × 6 unit cells), so silkscreen labels are plain D01 draws.
//
// Callers / dependencies
//   export/fabrication_exporter.cpp (copper, outline, silkscreen) and tests.
//   Depends on model/types.hpp only.
#pragma once

#include "model/types.hpp"

#include <cstdint>
#include <map>
#include <span>
#include <string>
#include <string_view>
#include <tuple>
#include <vector>

namespace pcb::exporter {

/// @brief Exact "mm with 6 decimals" rendering of a nm value: 1'800'000 →
///        "1.800000", −2'540'000 → "-2.540000". O(1).
[[nodiscard]] std::string format_mm6(Coord nm);

/// @brief Builds one RS-274X layer file in memory.
class GerberWriter {
public:
    /// @param file_function X2 file function, e.g. "Copper,L1,Bot",
    ///        "Profile,NP", "Legend,Top" (written as %TF.FileFunction).
    /// @param title Free comment line (G04) identifying the layer.
    explicit GerberWriter(std::string file_function, std::string title = {});

    /// @brief Circular aperture of diameter `diameter_nm` (> 0).
    /// @return Its D code (≥ 10), shared by equal requests.
    int circle_aperture(Coord diameter_nm);
    /// @brief Rectangular aperture w × h (> 0), centred on the flash point.
    /// @return Its D code (≥ 10).
    int rect_aperture(Coord w_nm, Coord h_nm);

    /// @brief Flashes aperture `d` at p ("D03"). O(1).
    void flash(int d, Point p);
    /// @brief Strokes the polyline with aperture `d` (D02 to the first point,
    ///        D01 to each further one). Fewer than 2 points: nothing. O(n).
    void draw(int d, std::span<const Point> pts);
    /// @brief Strokes a full circle of radius r around c with aperture `d`
    ///        (multi-quadrant G75, counter-clockwise G03, I/J offsets). O(1).
    void circle(int d, Point c, Coord r);
    /// @brief Filled region: G36, the closed contour (closed automatically
    ///        if the last point differs from the first), G37. ≥ 3 points. O(n).
    void region(std::span<const Point> contour);
    /// @brief Strokes `text` with aperture `d`; the cell of each character is
    ///        `height_nm` tall and 4/6 of that wide plus 2/6 spacing, the
    ///        string's bottom-left corner at `origin`. Unknown characters
    ///        are drawn as '?'. `vertical`: turned 90° counter-clockwise about
    ///        `origin`, so it reads bottom to top. O(characters).
    void text(int d, Point origin, Coord height_nm, std::string_view text, bool vertical = false);
    /// @return Stroked width of `text` at `height_nm` (nm). O(1).
    [[nodiscard]] static Coord text_width(std::string_view text, Coord height_nm) noexcept;

    /// @brief The complete file: header, aperture dictionary, body, "M02*".
    [[nodiscard]] std::string str() const;

    /// @return Number of apertures defined.
    [[nodiscard]] std::size_t aperture_count() const noexcept { return apertures_.size(); }

private:
    int  aperture(char shape, Coord a, Coord b);
    void select(int d);
    void coord(char op, Point p);  // "X..Y..D0op*"

    std::string                                   function_;
    std::string                                   title_;
    std::map<std::tuple<char, Coord, Coord>, int> apertures_;  // (shape, a, b) → D code
    std::vector<std::string>                      definitions_;
    std::string                                   body_;
    int                                           current_ = -1;
};

}  // namespace pcb::exporter
