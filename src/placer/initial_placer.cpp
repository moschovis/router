// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file initial_placer.cpp
// @brief Perimeter anchoring + centre-out grid fill with exact legality
//        checks (see initial_placer.hpp for the algorithm).
#include "placer/initial_placer.hpp"

#include "placer/decoupling.hpp"

#include <algorithm>
#include <array>
#include <cstdio>
#include <cstdlib>
#include <optional>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace pcb::placer {

namespace {

using Pt  = Point2D<std::int64_t>;
using Box = Rect<std::int64_t>;

constexpr std::int64_t P = kPlacementPitch;

/// @brief "12.70" for 12'700'000 nm (error messages only).
[[nodiscard]] std::string mm_str(std::int64_t v) {
    char buf[32];
    std::snprintf(buf, sizeof buf, "%.2f", static_cast<double>(v) / 1e6);
    return buf;
}

/// @brief Nearest multiple of the pitch (half rounds up), correct for negatives.
[[nodiscard]] std::int64_t snap_nearest(std::int64_t v) noexcept { return floor_div(v + P / 2, P) * P; }

[[nodiscard]] Box translated(const Box& b, Pt o) noexcept { return {b.min + o, b.max + o}; }

/// @brief Mutable placement state: board, keepouts and extents placed so far.
class Layout {
public:
    Layout(std::int64_t w, std::int64_t h, std::int64_t edge, std::int64_t gap, std::vector<Circle<std::int64_t>> k)
        : w_{w}, h_{h}, edge_{edge}, gap_{gap}, keepouts_{std::move(k)} {}

    /// @brief The pose's absolute extent is legal (see file header). O(n + k).
    [[nodiscard]] bool legal(const Box& a) const noexcept {
        if (a.min.x < edge_ || a.min.y < edge_ || a.max.x > w_ - edge_ || a.max.y > h_ - edge_) return false;
        for (const Circle<std::int64_t>& k : keepouts_)
            if (rect_enters_circle(a, k)) return false;
        // Growing the candidate by the gap and testing interior overlap means
        // "the free space between the two extents is < gap" on both axes.
        const Box grown = a.inflated(gap_);
        return std::ranges::none_of(placed_, [&](const Box& b) { return interiors_overlap(grown, b); });
    }
    void occupy(const Box& a) { placed_.push_back(a); }

    [[nodiscard]] std::int64_t width() const noexcept { return w_; }
    [[nodiscard]] std::int64_t height() const noexcept { return h_; }
    [[nodiscard]] std::int64_t edge() const noexcept { return edge_; }
    [[nodiscard]] const std::vector<Circle<std::int64_t>>& keepouts() const noexcept { return keepouts_; }

private:
    std::int64_t                      w_, h_, edge_, gap_;
    std::vector<Circle<std::int64_t>> keepouts_;
    std::vector<Box>                  placed_;
};

/// @brief Local extent of a footprint at a placer rotation.
[[nodiscard]] Box local_extent(const footprint::FootprintDef& fp, Rotation90 r) {
    return rotate_box(fp.extent(), to_footprint_rotation(r));
}

/// @brief Rotation that lays the pad row parallel to `edge` (see header).
[[nodiscard]] Rotation90 edge_rotation(const footprint::FootprintDef& fp, BoardEdge edge) noexcept {
    const Box pads = fp.pads_bbox();
    const bool row_along_x = pads.width() >= pads.height();  // single pad: treat as along x
    const bool horizontal_edge = edge == BoardEdge::North || edge == BoardEdge::South;
    // Deg0 keeps the row's axis; Deg90 swaps x and y.
    return (row_along_x == horizontal_edge) ? Rotation90::Deg0 : Rotation90::Deg90;
}

/// @brief Grid positions 0, P, ..., limit in ascending order. Sweeping each
///        edge from its low end packs connectors tightly (first fit): a sweep
///        from the middle would strand half an edge on each side of the first
///        connector and waste room a second long header needs.
[[nodiscard]] std::vector<std::int64_t> sweep(std::int64_t limit) {
    std::vector<std::int64_t> v;
    for (std::int64_t p = 0; p <= limit; p += P) v.push_back(p);
    return v;
}

/// @return Local position of a pad at a placer rotation. The pad must exist.
[[nodiscard]] Pt local_pad(const footprint::FootprintDef& fp, std::uint32_t pin, Rotation90 r) {
    return footprint::rotate(fp.find_pad(pin)->pos, to_footprint_rotation(r));
}

/// @brief Legal pose of a decoupling capacitor closest to its supply pin:
///        minimises the Manhattan distance between its pad `pin` and `target`
///        over all grid origins within ±12 grid units and both rotations.
///        Ties: smaller Euclidean distance, then scan order (deterministic).
/// @return The pose, or nullopt if nothing nearby is free. O(1250 · n).
[[nodiscard]] std::optional<std::pair<Pt, Rotation90>> seat_near(const Layout& L, const footprint::FootprintDef& fp,
                                                                 std::uint32_t pin, Pt target) {
    constexpr std::int64_t kReach = 12;
    std::optional<std::pair<Pt, Rotation90>> best;
    std::tuple<std::int64_t, Wide> best_key;
    for (const Rotation90 r : {Rotation90::Deg0, Rotation90::Deg90}) {
        const Box ext = local_extent(fp, r);
        const Pt pad = local_pad(fp, pin, r);
        // SMD supply pins lie off the 2.54 mm grid: snap the origin, not the pad.
        const Pt base{snap_nearest(target.x - pad.x), snap_nearest(target.y - pad.y)};
        for (std::int64_t dy = -kReach; dy <= kReach; ++dy)
            for (std::int64_t dx = -kReach; dx <= kReach; ++dx) {
                const Pt o{base.x + dx * P, base.y + dy * P};
                const Pt at = o + pad;
                const std::tuple key{std::abs(at.x - target.x) + std::abs(at.y - target.y), dist2(at, target)};
                if (best && !(key < best_key)) continue;  // cheap test first
                if (!L.legal(translated(ext, o))) continue;
                best = {o, r};
                best_key = key;
            }
    }
    return best;
}

/// @brief Tries to put an anchored part against one edge. @return The origin, if legal.
[[nodiscard]] std::optional<Pt> anchor_on_edge(const Layout& L, const Box& ext, BoardEdge edge) {
    const std::int64_t e = L.edge();
    // Snug coordinate perpendicular to the edge: the grid position that brings
    // the extent closest to the outline without violating edge clearance.
    // ceil on the low edges, floor on the high edges => always on the safe side.
    switch (edge) {
        case BoardEdge::West:
        case BoardEdge::East: {
            const std::int64_t x = edge == BoardEdge::West ? ceil_div(e - ext.min.x, P) * P
                                                           : floor_div(L.width() - e - ext.max.x, P) * P;
            for (const std::int64_t y : sweep(L.height()))
                if (L.legal(translated(ext, {x, y}))) return Pt{x, y};
            break;
        }
        case BoardEdge::South:
        case BoardEdge::North: {
            const std::int64_t y = edge == BoardEdge::South ? ceil_div(e - ext.min.y, P) * P
                                                            : floor_div(L.height() - e - ext.max.y, P) * P;
            for (const std::int64_t x : sweep(L.width()))
                if (L.legal(translated(ext, {x, y}))) return Pt{x, y};
            break;
        }
    }
    return std::nullopt;
}

}  // namespace

InitialPlacer::InitialPlacer(footprint::DesignRules rules, PlacerConfig config)
    : rules_{rules}, config_{std::move(config)}, gap_{min_component_gap_nm(rules)} {}

PlacedBoard InitialPlacer::place(const footprint::MappedDesign& design, BoardSize size) const {
    const std::int64_t W = size.width_nm, H = size.height_nm;
    if (W <= 0 || H <= 0 || W % P != 0 || H % P != 0)
        throw PlacerError("board size " + mm_str(W) + " x " + mm_str(H) +
                          " mm must be positive multiples of 2.54 mm");

    std::vector<std::string> unresolved;
    for (const auto& m : design.components)
        if (!m.footprint) unresolved.push_back(m.ref);
    if (!unresolved.empty()) {
        std::string list;
        for (const auto& r : unresolved) list += (list.empty() ? "" : ", ") + r;
        throw PlacerError("cannot place: no footprint for " + list);
    }

    // -- 0. Keepouts ---------------------------------------------------------
    std::vector<Circle<std::int64_t>> keepouts;
    if (config_.enable_mounting_holes) keepouts = corner_mounting_keepouts(W, H, config_.edge_clearance_nm);
    keepouts.insert(keepouts.end(), config_.user_keepouts.begin(), config_.user_keepouts.end());

    Layout L{W, H, config_.edge_clearance_nm, gap_, keepouts};
    const auto& comps = design.components;
    std::vector<std::optional<PlacedComponent>> placed(comps.size());

    auto fail = [&](const footprint::MappedComponent& m, std::string_view what) {
        throw PlacerError("board " + mm_str(W) + " x " + mm_str(H) + " mm is too small: cannot " +
                          std::string{what} + " " + m.ref + " (" + m.footprint->id +
                          ") without overlapping another part or a keepout");
    };

    std::vector<std::size_t> anchored, interior;
    for (std::size_t i = 0; i < comps.size(); ++i)
        (comps[i].is_perimeter_anchored ? anchored : interior).push_back(i);

    // -- 1. Perimeter anchoring, longest first ---------------------------------
    auto longest = [&](std::size_t i) {
        const Box e = comps[i].footprint->extent();
        return std::max(e.width(), e.height());
    };
    std::ranges::stable_sort(anchored, [&](std::size_t a, std::size_t b) { return longest(a) > longest(b); });

    std::vector<std::int64_t> lengths;
    for (const std::size_t i : anchored) lengths.push_back(edge_length_needed(*comps[i].footprint, rules_));
    const std::vector<BoardEdge> planned = balance_edges(lengths);

    std::array<std::int64_t, 4> used{};  // edge length in use on W, E, S, N
    for (std::size_t k = 0; k < anchored.size(); ++k) {
        const std::size_t i = anchored[k];
        const footprint::MappedComponent& m = comps[i];
        std::array<BoardEdge, 4> order{BoardEdge::West, BoardEdge::East, BoardEdge::South, BoardEdge::North};
        std::ranges::stable_sort(order, [&](BoardEdge a, BoardEdge b) {
            if ((a == planned[k]) != (b == planned[k])) return a == planned[k];
            return used[static_cast<std::size_t>(a)] < used[static_cast<std::size_t>(b)];
        });
        bool done = false;
        for (const BoardEdge edge : order) {
            const Rotation90 rot = edge_rotation(*m.footprint, edge);
            const Box ext = local_extent(*m.footprint, rot);
            if (const auto o = anchor_on_edge(L, ext, edge)) {
                L.occupy(translated(ext, *o));
                placed[i] = PlacedComponent{m, *o, rot, edge};
                used[static_cast<std::size_t>(edge)] += lengths[k];
                done = true;
                break;
            }
        }
        if (!done) fail(m, "anchor");
    }

    // -- 2./3. Interior parts, largest first, centre-out -------------------------
    auto area = [&](std::size_t i) {
        const Box e = comps[i].footprint->extent();
        return Wide{e.width()} * e.height();
    };
    std::ranges::stable_sort(interior, [&](std::size_t a, std::size_t b) { return area(a) > area(b); });

    // Grid points sorted by squared distance from the board centre; ties are
    // broken top-to-bottom, then left-to-right, so the order is total and the
    // result does not depend on the sort implementation.
    std::vector<Pt> grid;
    for (std::int64_t y = 0; y <= H; y += P)
        for (std::int64_t x = 0; x <= W; x += P) grid.push_back({x, y});
    const Pt centre{W / 2, H / 2};
    std::ranges::sort(grid, [&](Pt a, Pt b) {
        const Wide da = dist2(a, centre), db = dist2(b, centre);
        if (da != db) return da < db;
        if (a.y != b.y) return a.y > b.y;
        return a.x < b.x;
    });

    const auto place_interior = [&](std::size_t i) {
        const footprint::MappedComponent& m = comps[i];
        const std::array<Rotation90, 2> rots{Rotation90::Deg0, Rotation90::Deg90};
        std::array<Box, 2> ext{};
        std::array<Pt, 2>  centre_offset{};
        for (int r = 0; r < 2; ++r) {
            ext[r] = local_extent(*m.footprint, rots[r]);
            // Origin = grid point − (extent centre snapped to the grid), so the
            // origin stays on the 2.54 mm grid while the body is centred.
            const Pt c = ext[r].center();
            centre_offset[r] = {snap_nearest(c.x), snap_nearest(c.y)};
        }
        bool done = false;
        for (const Pt gp : grid) {
            for (int r = 0; r < 2 && !done; ++r) {
                const Pt o = gp - centre_offset[r];
                const Box a = translated(ext[r], o);
                if (L.legal(a)) {
                    L.occupy(a);
                    placed[i] = PlacedComponent{m, o, rots[r], std::nullopt};
                    done = true;
                }
            }
            if (done) break;
        }
        if (!done) fail(m, "place");
    };

    // ICs that own decoupling capacitors, each followed by its capacitors.
    const std::vector<DecouplingPair> pairs = find_decoupling_pairs(design);
    for (const std::size_t i : interior) {
        if (std::ranges::none_of(pairs, [&](const DecouplingPair& p) { return p.ic == i; })) continue;
        place_interior(i);
        const PlacedComponent& ic = *placed[i];
        for (const DecouplingPair& p : pairs) {
            if (p.ic != i) continue;
            const Pt pin = ic.origin + local_pad(ic.footprint(), p.ic_pad, ic.rotation);
            const footprint::FootprintDef& fp = *comps[p.cap].footprint;
            if (const auto pose = seat_near(L, fp, p.cap_pad, pin)) {
                L.occupy(translated(local_extent(fp, pose->second), pose->first));
                placed[p.cap] = PlacedComponent{comps[p.cap], pose->first, pose->second, std::nullopt};
            }  // else: nothing free nearby, placed like any other part below
        }
    }
    for (const std::size_t i : interior)
        if (!placed[i]) place_interior(i);

    PlacedBoard board;
    board.width_nm  = W;
    board.height_nm = H;
    board.keepouts  = L.keepouts();
    board.net_names = design.net_names;
    board.mounting_hole_count = config_.enable_mounting_holes ? 4 : 0;  // corners come first
    board.components.reserve(comps.size());
    for (auto& p : placed) board.components.push_back(std::move(*p));  // all set, or we threw
    return board;
}

}  // namespace pcb::placer
