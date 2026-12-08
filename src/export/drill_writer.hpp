// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file drill_writer.hpp
// @brief Excellon (NC drill) file writer (Phase 4C.2).
//
// CNC drill model
//   An Excellon file drives a CNC drill: a header ("M48" … "%") declares the
//   tools (T<n>C<diameter>), the body selects a tool and lists the hits
//   ("X…Y…") drilled with it, "M30" ends the program. A tool change costs
//   the machine time (spindle stop, bit swap, re-zeroing), so hits are
//   grouped per tool, and tools are numbered by a fixed convention for this
//   project so operators can preload bits:
//     T01 = 0.80 mm  (component leads, wire jumper holes)
//     T02 = 3.20 mm  (M3 corner mounting holes, non-plated)
//     T03… = any other diameter, ascending.
//   A tool is declared only if it has hits.
//
// Units & number format
//   "METRIC,LZ": millimetres. Every number is written with an explicit
//   decimal point, so the zero-suppression flag never has to be applied by
//   the reader (the classic source of 10× / 1000× misplaced holes). The
//   value is the exact nm count printed in mm with trailing zeros removed and
//   no padding zeros ("X12.7Y-3.81"); it is exact to 1 nm. Board frame,
//   y up, origin at the board's lower-left corner — as the Gerber layers.
//
// Deduplication
//   A hole at a position that already has one (two jumpers sharing an end,
//   a jumper ending on a component lead) is drilled once: the diameter
//   added first wins and the duplicate is counted in duplicates_dropped().
//   O(log H) per hole.
//
// Plated and non-plated holes go into the same file (one drill run); the
// plating flag is kept per hole and reported in the header comments.
//
// Callers / dependencies
//   export/fabrication_exporter.cpp, tests. Depends on model/types.hpp.
#pragma once

#include "model/types.hpp"

#include <cstddef>
#include <map>
#include <string>
#include <vector>

namespace pcb::exporter {

/// @brief Exact mm rendering with an explicit decimal point and no padding
///        or trailing zeros: 12'700'000 → "12.7", 3'000'000 → "3.0",
///        −810'000 → "-0.81". O(1).
[[nodiscard]] std::string format_mm_trim(Coord nm);

/// @brief Collects holes and writes one Excellon file.
class DrillWriter {
public:
    static constexpr Coord kLeadDrill = 800'000;     ///< T01
    static constexpr Coord kMountDrill = 3'200'000;  ///< T02

    /// @brief Adds a hole (ignored if `diameter_nm` ≤ 0, deduplicated by
    ///        position). @return true if it was added as a new hit.
    bool add_hole(Point p, Coord diameter_nm, bool plated = true);

    /// @brief Tool table: diameter → tool number (T01/T02 fixed, others ≥ 3).
    [[nodiscard]] std::map<Coord, int> tools() const;
    /// @return Hits per diameter.
    [[nodiscard]] std::size_t hit_count(Coord diameter_nm) const;
    [[nodiscard]] std::size_t hole_count() const noexcept { return holes_.size(); }
    [[nodiscard]] std::size_t duplicates_dropped() const noexcept { return duplicates_; }

    /// @brief The complete file. O(H log H).
    [[nodiscard]] std::string str() const;

private:
    struct Hole {
        Coord diameter;
        bool  plated;
    };
    std::map<Point, Hole> holes_;  // ordered by (x, y): deterministic output
    std::size_t           duplicates_ = 0;
};

}  // namespace pcb::exporter
