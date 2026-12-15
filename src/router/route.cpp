// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file route.cpp
// @brief Route bookkeeping: via detection and cell de-duplication.
#include "router/route.hpp"

#include <algorithm>

namespace pcb::router {

using grid::CellFlag;

bool through_pin_hop(const Grid3D& g, CellIndex a, CellIndex b, NetId net) noexcept {
    const auto& ca = g.at(a);
    const auto& cb = g.at(b);
    return ca.has(CellFlag::ThroughHole) && cb.has(CellFlag::ThroughHole) && ca.owner == net && cb.owner == net;
}

void finalize_route(const Grid3D& g, NetRoute& r) {
    r.cells.clear();
    r.via_cells.clear();
    r.vias = 0;
    for (const auto& seg : r.segments) {
        r.cells.insert(r.cells.end(), seg.begin(), seg.end());
        for (std::size_t k = 1; k < seg.size(); ++k) {
            if (g.pos(seg[k]).layer == g.pos(seg[k - 1]).layer) continue;
            if (through_pin_hop(g, seg[k - 1], seg[k], r.net)) continue;
            ++r.vias;
            r.via_cells.push_back(seg[k - 1]);
            r.via_cells.push_back(seg[k]);
        }
    }
    for (auto* v : {&r.cells, &r.via_cells}) {
        std::sort(v->begin(), v->end());
        v->erase(std::unique(v->begin(), v->end()), v->end());
    }
}

}  // namespace pcb::router
