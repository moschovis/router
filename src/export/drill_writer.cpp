// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file drill_writer.cpp
// @brief Excellon serialization (see drill_writer.hpp). Units: nm in, exact
//        decimal mm out.
#include "export/drill_writer.hpp"

#include <cstdint>
#include <cstdio>

namespace pcb::exporter {

std::string format_mm_trim(Coord nm) {
    const bool neg = nm < 0;
    const std::uint64_t v = neg ? static_cast<std::uint64_t>(-(nm + 1)) + 1 : static_cast<std::uint64_t>(nm);
    std::string frac = std::to_string(v % 1'000'000);
    frac.insert(0, 6 - frac.size(), '0');
    while (frac.size() > 1 && frac.back() == '0') frac.pop_back();  // keep ≥ 1 decimal
    return (neg ? "-" : "") + std::to_string(v / 1'000'000) + "." + frac;
}

bool DrillWriter::add_hole(Point p, Coord diameter_nm, bool plated) {
    if (diameter_nm <= 0) return false;
    if (!holes_.emplace(p, Hole{diameter_nm, plated}).second) {
        ++duplicates_;
        return false;
    }
    return true;
}

std::map<Coord, int> DrillWriter::tools() const {
    std::map<Coord, int> t;
    for (const auto& [p, h] : holes_) t.emplace(h.diameter, 0);
    int next = 3;
    for (auto& [d, n] : t) n = d == kLeadDrill ? 1 : d == kMountDrill ? 2 : next++;
    return t;
}

std::size_t DrillWriter::hit_count(Coord diameter_nm) const {
    std::size_t n = 0;
    for (const auto& [p, h] : holes_) n += h.diameter == diameter_nm ? 1 : 0;
    return n;
}

std::string DrillWriter::str() const {
    const std::map<Coord, int> t = tools();
    // Tools in T-number order.
    std::map<int, Coord> by_number;
    for (const auto& [d, n] : t) by_number.emplace(n, d);

    std::string s = "M48\n";
    s += "; DRILL file, ltspice-to-pcb router 4C.2\n";
    std::size_t plated = 0;
    for (const auto& [p, h] : holes_) plated += h.plated ? 1 : 0;
    s += "; holes: " + std::to_string(holes_.size()) + " (" + std::to_string(plated) + " plated, " +
         std::to_string(holes_.size() - plated) + " non-plated)\n";
    s += "FMAT,2\nMETRIC,LZ\n";
    char buf[16];
    for (const auto& [n, d] : by_number) {
        // T01C0.800: Excellon tools are conventionally given with 3 decimals;
        // all project drills are whole µm, so this is exact (checked below).
        std::snprintf(buf, sizeof buf, "T%02dC", n);
        const Coord um = d / 1000;
        std::string mm = std::to_string(um / 1000) + ".";
        std::string frac = std::to_string(um % 1000);
        frac.insert(0, 3 - frac.size(), '0');
        s += buf + mm + frac;
        if (d % 1000 != 0) s += "; inexact: " + format_mm_trim(d) + " mm";  // sub-µm drills do not exist
        s += "\n";
    }
    s += "%\nG90\nG05\n";
    for (const auto& [n, d] : by_number) {
        std::snprintf(buf, sizeof buf, "T%02d\n", n);
        s += buf;
        for (const auto& [p, h] : holes_)
            if (h.diameter == d) s += "X" + format_mm_trim(p.x) + "Y" + format_mm_trim(p.y) + "\n";
    }
    s += "M30\n";
    return s;
}

}  // namespace pcb::exporter
