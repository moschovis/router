// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file occupancy.cpp
// @brief Halo stencils and usage counters for negotiated congestion (see
//        occupancy.hpp for the clearance geometry).
#include "router/occupancy.hpp"

#include "grid/grid_builder.hpp"

#include <algorithm>
#include <limits>

namespace pcb::router {

using grid::GridPos;

namespace {
/// @brief ⌈v/2⌉ for v ≥ 0.
Coord half_up(Coord v) noexcept { return (v + 1) / 2; }
}  // namespace

/// @brief All grid offsets strictly closer than R = ⌈√(D² + step²/2)⌉.
/// @param min_dist Required centre distance D (nm). @param step Grid step (nm).
/// @return The stencil; size O((R/step)²).
Occupancy::Stencil Occupancy::make_stencil(Coord min_dist, Coord step) {
    // R = ⌈√(D² + step²/2)⌉ (βλ. header). Τα κελιά με απόσταση < R από τον κόμβο
    // απαγορεύονται· σε απόσταση ακριβώς R επιτρέπονται.
    const Wide d2 = Wide{min_dist} * min_dist + (Wide{step} * step + 1) / 2;
    Wide r = grid::GridBuilder::isqrt(d2);
    if (r * r < d2) ++r;
    const Wide r2 = r * r;
    const auto n = static_cast<std::int32_t>((r + step - 1) / step);
    Stencil st;
    for (std::int32_t dy = -n; dy <= n; ++dy)
        for (std::int32_t dx = -n; dx <= n; ++dx) {
            const Wide ex = Wide{dx} * step, ey = Wide{dy} * step;
            if (ex * ex + ey * ey < r2) st.push_back({dx, dy});
        }
    return st;
}

Occupancy::Occupancy(const Board& board, grid::Grid3D& grid, Coord step) : grid_{grid} {
    const DesignRules& r = board.rules();
    const Coord hw = half_up(r.track_width), hv = half_up(r.via_diameter);
    radii_ = {2 * hw + r.clearance, hw + r.clearance + hv, 2 * hv + r.clearance};

    tt_ = make_stencil(radii_.track_track, step);
    tv_ = make_stencil(radii_.track_via, step);
    vv_ = make_stencil(radii_.via_via, step);

    const std::size_t n = grid.size();
    usage_.assign(n, 0);
    halo_track_.assign(n, 0);
    halo_via_.assign(n, 0);
    stamp_track_.assign(n, 0);
    stamp_via_.assign(n, 0);
}

void Occupancy::clear() noexcept {
    std::fill(usage_.begin(), usage_.end(), std::uint16_t{0});
    std::fill(halo_track_.begin(), halo_track_.end(), std::uint16_t{0});
    std::fill(halo_via_.begin(), halo_via_.end(), std::uint16_t{0});
}

// Same epoch trick as SearchState: the stamp arrays de-duplicate one net's
// overlapping halos without ever being cleared (except on wrap-around).
void Occupancy::next_token() noexcept {
    if (++token_ == 0) {
        std::fill(stamp_track_.begin(), stamp_track_.end(), 0u);
        std::fill(stamp_via_.begin(), stamp_via_.end(), 0u);
        token_ = 1;
    }
}

/// @brief Adds `delta` to every in-bounds cell of the stencil around c on c's
///        layer, counting each cell at most once per add() call (stamp).
void Occupancy::stamp(CellIndex c, const Stencil& st, std::vector<std::uint16_t>& halo,
                      std::vector<std::uint32_t>& stamps, int delta) {
    const GridPos p = grid_.pos(c);
    const auto W = static_cast<std::int32_t>(grid_.width());
    const auto H = static_cast<std::int32_t>(grid_.height());
    const std::uint32_t base = c.value() - static_cast<std::uint32_t>(p.y) * grid_.stride_y() -
                               static_cast<std::uint32_t>(p.x);  // αρχή του layer
    for (const Offset o : st) {
        const std::int32_t x = p.x + o.dx, y = p.y + o.dy;
        if (x < 0 || y < 0 || x >= W || y >= H) continue;
        const std::uint32_t i = base + static_cast<std::uint32_t>(y) * grid_.stride_y() + static_cast<std::uint32_t>(x);
        if (stamps[i] == token_) continue;  // ήδη μετρημένο για αυτό το net
        stamps[i] = token_;
        halo[i] = static_cast<std::uint16_t>(static_cast<int>(halo[i]) + delta);
    }
}

void Occupancy::add(const NetRoute& r, int delta) {
    next_token();  // one epoch per route: the net is counted once per cell
    // A via forbids other nets' tracks within w/2+c+v/2 and their vias within
    // v+c; a track node forbids tracks within w+c and vias within w/2+c+v/2.
    for (const CellIndex c : r.cells) {
        usage_[c.index()] = static_cast<std::uint16_t>(static_cast<int>(usage_[c.index()]) + delta);
        const bool via = std::binary_search(r.via_cells.begin(), r.via_cells.end(), c);
        if (via) {
            stamp(c, tv_, halo_track_, stamp_track_, delta);  // tracks άλλων γύρω από το via
            stamp(c, vv_, halo_via_, stamp_via_, delta);
        } else {
            stamp(c, tt_, halo_track_, stamp_track_, delta);
            stamp(c, tv_, halo_via_, stamp_via_, delta);      // vias άλλων γύρω από το track
        }
    }
}

std::size_t Occupancy::conflicts(const NetRoute& r) const noexcept {
    std::size_t n = 0;
    for (const CellIndex c : r.cells) {
        const bool via = std::binary_search(r.via_cells.begin(), r.via_cells.end(), c);
        n += (via ? halo_via_[c.index()] : halo_track_[c.index()]) > 1;
    }
    return n;
}

void Occupancy::conflict_cells(const NetRoute& r, std::vector<CellIndex>& out) const {
    for (const CellIndex c : r.cells) {
        const bool via = std::binary_search(r.via_cells.begin(), r.via_cells.end(), c);
        if ((via ? halo_via_[c.index()] : halo_track_[c.index()]) > 1) out.push_back(c);
    }
}

}  // namespace pcb::router
