// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file grid3d.cpp
// @brief Grid3D construction / flat-index arithmetic and the SearchState
//        epoch reset (see grid3d.hpp for the memory layout).
#include "grid/grid3d.hpp"

#include <algorithm>
#include <cassert>
#include <limits>
#include <stdexcept>

namespace pcb::grid {

Grid3D::Grid3D(std::uint32_t width, std::uint32_t height, std::uint32_t layers)
    : w_{width}, h_{height}, l_{layers} {
    // Έλεγχος σε 64 bit πριν από οποιονδήποτε πολλαπλασιασμό σε 32 bit.
    const std::uint64_t n = std::uint64_t{width} * height * layers;
    if (n == 0) throw std::length_error("Grid3D: zero dimension");
    if (n > std::numeric_limits<std::uint32_t>::max() - 1)  // max() = CellIndex::invalid()
        throw std::length_error("Grid3D: W*H*L does not fit in 32 bits; use a coarser step");
    cells_.resize(static_cast<std::size_t>(n));
}

CellIndex Grid3D::index(const GridPos& p) const noexcept {
    assert(in_bounds(p));
    // Όλα τα ενδιάμεσα < W·H·L ≤ 2³²-2, άρα δεν υπερχειλίζουν σε uint32_t.
    const auto x = static_cast<std::uint32_t>(p.x);
    const auto y = static_cast<std::uint32_t>(p.y);
    const auto z = static_cast<std::uint32_t>(p.layer.index());
    return CellIndex{z * stride_z() + y * w_ + x};
}

GridPos Grid3D::pos(CellIndex i) const noexcept {
    assert(i.valid() && i.index() < cells_.size());
    const std::uint32_t v     = i.value();
    const std::uint32_t plane = stride_z();
    const std::uint32_t z     = v / plane;
    const std::uint32_t rest  = v - z * plane;  // = v mod (W·H)
    return {static_cast<std::int32_t>(rest % w_), static_cast<std::int32_t>(rest / w_),
            LayerId::from_index(z)};
}

void Grid3D::reset_costs() noexcept {
    for (GridCell& c : cells_) {
        c.present_cost = 0.0f;
        c.history_cost = 0;
    }
}

// O(1) epoch reset: bump the token so every stored entry becomes stale.
void SearchState::begin_search() noexcept {
    if (++token_ == 0) {
        // Wrap: σπάνιο (κάθε 2³²-1 αναζητήσεις). Πλήρες καθάρισμα και ξεκίνημα από 1,
        // γιατί token 0 σημαίνει "ποτέ".
        std::fill(entries_.begin(), entries_.end(), Entry{});
        token_ = 1;
    }
}

}  // namespace pcb::grid
