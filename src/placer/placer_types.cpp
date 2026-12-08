// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file placer_types.cpp
// @brief Geometry of placed components, corner keepouts and the board-level
//        overlap / HPWL metrics (see placer_types.hpp for conventions).
#include "placer/placer_types.hpp"

#include <algorithm>
#include <unordered_map>

namespace pcb::placer {

std::string_view to_string(Rotation90 r) noexcept { return r == Rotation90::Deg0 ? "Deg0" : "Deg90"; }

std::string_view to_string(BoardEdge e) noexcept {
    switch (e) {
        case BoardEdge::West:  return "West";
        case BoardEdge::East:  return "East";
        case BoardEdge::South: return "South";
        case BoardEdge::North: return "North";
    }
    return "?";
}

// ---------------------------------------------------------------------------
// PlacedComponent
// ---------------------------------------------------------------------------

const footprint::FootprintDef& PlacedComponent::footprint() const {
    if (!component.footprint) throw PlacerError("component " + component.ref + " has no resolved footprint");
    return *component.footprint;
}

Rect<std::int64_t> PlacedComponent::local_extent() const {
    return rotate_box(footprint().extent(), to_footprint_rotation(rotation));
}

Rect<std::int64_t> PlacedComponent::bounding_box() const {
    const Rect<std::int64_t> l = local_extent();
    return {l.min + origin, l.max + origin};
}

std::vector<Point2D<std::int64_t>> PlacedComponent::absolute_pad_positions() const {
    const footprint::FootprintDef& fp = footprint();
    const footprint::Rotation90 r = to_footprint_rotation(rotation);
    std::vector<Point2D<std::int64_t>> out;
    out.reserve(fp.pads.size());
    // Rotate about pad 1 (the local origin), then translate: the order matters,
    // because origin is defined as the absolute position of pad 1.
    for (const footprint::PadDef& p : fp.pads) out.push_back(footprint::rotate(p.pos, r) + origin);
    return out;
}

// ---------------------------------------------------------------------------
// Configuration
// ---------------------------------------------------------------------------

PlacerConfig PlacerConfig::for_rules(const footprint::DesignRules& rules) {
    PlacerConfig c;
    c.edge_clearance_nm = rules.edge_clearance;
    return c;
}

std::vector<Circle<std::int64_t>> corner_mounting_keepouts(std::int64_t w, std::int64_t h, std::int64_t edge) {
    const std::int64_t radius = kMountingKeepoutDiameterNm / 2;  // 3.00 mm
    const std::int64_t r = radius + edge;                        // centre inset from each edge
    return {{{r, r}, radius}, {{w - r, r}, radius}, {{r, h - r}, radius}, {{w - r, h - r}, radius}};
}

// ---------------------------------------------------------------------------
// PlacedBoard
// ---------------------------------------------------------------------------

bool PlacedBoard::has_overlaps() const {
    std::vector<Rect<std::int64_t>> boxes;
    boxes.reserve(components.size());
    for (const PlacedComponent& c : components) boxes.push_back(c.bounding_box());
    for (std::size_t i = 0; i < boxes.size(); ++i) {
        for (const Circle<std::int64_t>& k : keepouts)
            if (rect_enters_circle(boxes[i], k)) return true;
        for (std::size_t j = i + 1; j < boxes.size(); ++j)
            if (interiors_overlap(boxes[i], boxes[j])) return true;
    }
    return false;
}

bool PlacedBoard::all_within(std::int64_t margin) const {
    return std::ranges::all_of(components, [&](const PlacedComponent& c) {
        const Rect<std::int64_t> b = c.bounding_box();
        return b.min.x >= margin && b.min.y >= margin && b.max.x <= width_nm - margin &&
               b.max.y <= height_nm - margin;
    });
}

std::int64_t PlacedBoard::calculate_hpwl_nm() const {
    // One running bounding box per net, grown pad by pad: O(total pads), no
    // per-net pad lists needed.
    std::unordered_map<spice::NetId, Rect<std::int64_t>> net_box;
    for (const PlacedComponent& c : components) {
        if (!c.component.footprint) continue;
        const auto& pads = c.component.footprint->pads;
        const std::vector<Point2D<std::int64_t>> pos = c.absolute_pad_positions();
        for (std::size_t i = 0; i < pads.size(); ++i) {
            const spice::NetId net = c.component.net_of_pad(pads[i].pin);
            if (!net.valid()) continue;  // unconnected pad
            const Rect<std::int64_t> pt{pos[i], pos[i]};
            auto [it, inserted] = net_box.try_emplace(net, pt);
            if (!inserted) it->second = it->second.united(pt);
        }
    }
    std::int64_t total = 0;
    // A single-pad net has a zero-size box and correctly contributes 0.
    for (const auto& [net, b] : net_box) total += b.width() + b.height();
    return total;
}

std::string PlacedBoard::net_name(spice::NetId net) const {
    if (net.valid() && net.index() < net_names.size() && !net_names[net.index()].empty())
        return net_names[net.index()];
    return "N" + std::to_string(net.valid() ? net.index() : 0);
}

const PlacedComponent* PlacedBoard::find(std::string_view ref) const noexcept {
    for (const PlacedComponent& c : components)
        if (spice::iequals(c.component.ref, ref)) return &c;
    return nullptr;
}

}  // namespace pcb::placer
