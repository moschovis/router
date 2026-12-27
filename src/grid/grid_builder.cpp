// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file grid_builder.cpp
// @brief Board -> RoutingGrid rasterisation: edge keepout mask, pad clearance
//        dilation, via exclusion zones and pad access nodes. See
//        grid_builder.hpp for the geometry and the marking rules.
#include "grid/grid_builder.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <variant>

namespace pcb::grid {

namespace {

/// @brief ⌈a/2⌉ for a ≥ 0 (half a width, rounded to the safe side).
constexpr Coord half_up(Coord a) noexcept { return a / 2 + a % 2; }

/// @brief Squared point–segment distance. double is used because values reach
///        ~10¹⁸ nm²; the error is ~10⁻⁴ nm and cannot flip the comparison with m².
double seg_dist2(double px, double py, Point a, Point b) noexcept {
    const double ax = double(a.x), ay = double(a.y);
    const double dx = double(b.x) - ax, dy = double(b.y) - ay;
    const double L2 = dx * dx + dy * dy;
    double t = L2 > 0 ? ((px - ax) * dx + (py - ay) * dy) / L2 : 0.0;
    t = std::clamp(t, 0.0, 1.0);
    const double qx = ax + t * dx - px, qy = ay + t * dy - py;
    return qx * qx + qy * qy;
}

/// @brief Edge keepout mask: 1 for every node (x, y) outside the polygon or
///        closer than m to one of its edges. O(W·H·E) for E edges.
std::vector<std::uint8_t> keepout_mask(const GridTransform& xf, Wide w, Wide h,
                                       const std::vector<Point>& poly, Coord m) {
    std::vector<std::uint8_t> mask(static_cast<std::size_t>(w * h), 0);
    const std::size_t n = poly.size();

    // (α) Εκτός πολυγώνου: even-odd ανά γραμμή του grid.
    std::vector<double> xs;
    for (Wide y = 0; y < h; ++y) {
        const Coord Y = xf.to_nm_y(y);
        xs.clear();
        for (std::size_t i = 0; i < n; ++i) {
            const Point a = poly[i], b = poly[(i + 1) % n];
            if ((a.y <= Y) == (b.y <= Y)) continue;
            xs.push_back(double(a.x) + double(Y - a.y) * double(b.x - a.x) / double(b.y - a.y));
        }
        std::sort(xs.begin(), xs.end());
        for (Wide x = 0; x < w; ++x) {
            const double X = double(xf.to_nm_x(x));
            const auto right = xs.end() - std::upper_bound(xs.begin(), xs.end(), X);
            if (right % 2 == 0) mask[static_cast<std::size_t>(y * w + x)] = 1;
        }
    }

    // (β) Ζώνη πλάτους m γύρω από κάθε πλευρά.
    const double m2 = double(m) * double(m);
    for (std::size_t i = 0; i < n; ++i) {
        const Point a = poly[i], b = poly[(i + 1) % n];
        const Wide x0 = std::max<Wide>(0, xf.floor_x(std::min(a.x, b.x) - m));
        const Wide x1 = std::min<Wide>(w - 1, xf.ceil_x(std::max(a.x, b.x) + m));
        const Wide y0 = std::max<Wide>(0, xf.floor_y(std::min(a.y, b.y) - m));
        const Wide y1 = std::min<Wide>(h - 1, xf.ceil_y(std::max(a.y, b.y) + m));
        for (Wide y = y0; y <= y1; ++y)
            for (Wide x = x0; x <= x1; ++x)
                if (seg_dist2(double(xf.to_nm_x(x)), double(xf.to_nm_y(y)), a, b) < m2)
                    mask[static_cast<std::size_t>(y * w + x)] = 1;
    }
    return mask;
}

/// @return true if q lies inside the polygon (even-odd rule) or closer than m
///         to it. One vertex = a point, two = a line. O(E).
bool near_polygon(const std::vector<Point>& poly, Point q, Coord m) noexcept {
    const double m2 = double(m) * double(m);
    bool inside = false;
    for (std::size_t i = 0; i < poly.size(); ++i) {
        const Point a = poly[i], b = poly[(i + 1) % poly.size()];
        if (seg_dist2(double(q.x), double(q.y), a, b) < m2) return true;
        if ((a.y <= q.y) != (b.y <= q.y) &&
            double(q.x) < double(a.x) + double(q.y - a.y) * double(b.x - a.x) / double(b.y - a.y))
            inside = !inside;
    }
    return inside;
}

/// @brief Intersects an index range with the grid bounds.
CellRange clamp(CellRange r, const Grid3D& g) noexcept {
    r.x0 = std::max<Wide>(r.x0, 0);
    r.y0 = std::max<Wide>(r.y0, 0);
    r.x1 = std::min<Wide>(r.x1, Wide{g.width()} - 1);
    r.y1 = std::min<Wide>(r.y1, Wide{g.height()} - 1);
    return r;
}

GridPos at(Wide x, Wide y, std::size_t layer) noexcept {
    return {static_cast<std::int32_t>(x), static_cast<std::int32_t>(y), LayerId::from_index(layer)};
}

/// @brief Applies the marking rules to one node. `core` = on the pad's copper,
///        `through` = the pad is a through-hole one.
///        A second, different net turns the node into an Obstacle.
void mark(GridCell& c, NetId net, bool core, bool through) noexcept {
    if (!net.valid()) {  // pad χωρίς net: σκέτο εμπόδιο
        c.set(CellFlag::Obstacle);
        return;
    }
    if (core) c.set(CellFlag::Pin);
    if (!c.owner.valid()) c.owner = net;
    else if (c.owner != net) c.set(CellFlag::Obstacle);  // δύο nets διεκδικούν τον κόμβο
    if (core && through && c.owner == net) c.set(CellFlag::ThroughHole);
}

/// @brief Calls fn(x, y) for every node whose centre is inside shape ⊕ e
///        (closed). Rectangles: the box inflated by e (a conservative
///        superset of the true round-cornered dilation). Circles: radius
///        r + e (+ chord margin when e > 0), scanned row by row with the exact
///        integer span |dx| ≤ ⌊√(R² − dy²)⌋. O(area / step²).
///        Pads with an outline use that instead of the rectangle: every node
///        within e + radius of the convex polygon (+ the chord margin, for
///        the rounded corners).
template <typename Fn>
void for_each_covered(const GridTransform& xf, const Grid3D& g, const Pad& pad,
                      Coord e, Fn&& fn) {
    const PadShape& shape = pad.shape;
    if (const std::vector<Point>& hull = pad.outline.hull; hull.size() >= 3) {
        const Coord r0 = pad.outline.radius + e;
        const Coord R = r0 + (e > 0 ? GridBuilder::chord_margin(r0, xf.step()) : 0);
        const double R2 = static_cast<double>(R) * static_cast<double>(R);
        Box bb{hull[0], hull[0]};
        for (const Point& p : hull) bb = bb.united(Box{p, p});
        const CellRange r = GridBuilder::cover(xf, g, bb, R);
        for (Wide y = r.y0; y <= r.y1; ++y)
            for (Wide x = r.x0; x <= r.x1; ++x) {
                const Point q{xf.to_nm_x(x), xf.to_nm_y(y)};
                bool inside = true, near = false;
                for (std::size_t i = 0; i < hull.size() && !near; ++i) {
                    const Point a = hull[i], b = hull[(i + 1) % hull.size()];
                    if (Wide{b.x - a.x} * (q.y - a.y) - Wide{b.y - a.y} * (q.x - a.x) < 0) inside = false;
                    near = seg_dist2(double(q.x), double(q.y), a, b) <= R2;
                }
                if (inside || near) fn(x, y);
            }
        return;
    }
    if (const Box* box = std::get_if<Box>(&shape)) {
        // Το box ⊕ e λογίζεται ως ορθογώνιο (υπερσύνολο του Minkowski sum με
        // στρογγυλεμένες γωνίες): λίγο συντηρητικό στις γωνίες, ποτέ μικρότερο.
        const CellRange r = GridBuilder::cover(xf, g, *box, e);
        for (Wide y = r.y0; y <= r.y1; ++y)
            for (Wide x = r.x0; x <= r.x1; ++x) fn(x, y);
        return;
    }
    const Disk& d = std::get<Disk>(shape);
    const Coord R = d.radius + e + (e > 0 ? GridBuilder::chord_margin(d.radius + e, xf.step()) : 0);
    // Γραμμή-γραμμή: για κάθε y, |dx| ≤ ⌊√(R² − dy²)⌋. Ακέραια, άρα ακριβές.
    const Wide y0 = std::max<Wide>(xf.ceil_y(d.center.y - R), 0);
    const Wide y1 = std::min<Wide>(xf.floor_y(d.center.y + R), Wide{g.height()} - 1);
    for (Wide y = y0; y <= y1; ++y) {
        const Wide dy = xf.to_nm_y(y) - d.center.y;
        const Wide rem = R * R - dy * dy;
        if (rem < 0) continue;
        const Wide dx = GridBuilder::isqrt(rem);
        const Wide x0 = std::max<Wide>(xf.ceil_x(d.center.x - dx), 0);
        const Wide x1 = std::min<Wide>(xf.floor_x(d.center.x + dx), Wide{g.width()} - 1);
        for (Wide x = x0; x <= x1; ++x) fn(x, y);
    }
}

}  // namespace

GridBuilder::GridBuilder(const Board& board, GridOptions opt)
    : board_{board}, step_{opt.step.value_or(board.rules().grid_step)} {
    if (step_ <= 0) throw std::invalid_argument("GridBuilder: grid step must be > 0");
}

Wide GridBuilder::isqrt(Wide n) noexcept {
    if (n <= 0) return 0;
    auto r = static_cast<Wide>(std::sqrt(static_cast<double>(n)));
    // Το double μπορεί να απέχει ±1 για n > 2⁵³· διόρθωση χωρίς υπερχείλιση.
    while (r > 0 && r > n / r) --r;
    while (r + 1 <= n / (r + 1)) ++r;
    return r;
}

Coord GridBuilder::edge_track_margin(const DesignRules& r, Coord step) noexcept {
    const Wide m = r.edge_clearance + half_up(r.track_width);
    const Wide d2 = m * m + (Wide{step} * step + 1) / 2;
    Wide s = isqrt(d2);
    if (s * s < d2) ++s;
    return s;
}

Coord GridBuilder::edge_via_margin(const DesignRules& r) noexcept {
    return r.edge_clearance + half_up(r.via_diameter);
}

std::vector<Point> GridBuilder::outline_vertices(const Board& b) {
    const auto poly = b.outline_polygon();
    if (poly.size() >= 3) return {poly.begin(), poly.end()};
    const Box& o = b.outline();
    return {o.min, {o.max.x, o.min.y}, o.max, {o.min.x, o.max.y}};
}

Coord GridBuilder::chord_margin(Coord radius, Coord step) noexcept {
    if (radius <= 0) return 0;
    const double R = static_cast<double>(radius);
    const double half_chord2 = static_cast<double>(step) * static_cast<double>(step) / 2.0;
    const double sag = half_chord2 >= R * R ? R : R - std::sqrt(R * R - half_chord2);
    return static_cast<Coord>(std::ceil(sag)) + 1;  // +1 nm για στρογγυλεύσεις του double
}

CellRange GridBuilder::cover(const GridTransform& xf, const Grid3D& g, const Box& box,
                             Coord e) noexcept {
    // Πρώτος κόμβος ≥ min−e (ceil) και τελευταίος ≤ max+e (floor): ακριβώς οι
    // κόμβοι μέσα στο κλειστό διάστημα. Η αριθμητική είναι σε int64, άρα αρνητικοί
    // δείκτες είναι απλώς αρνητικοί αριθμοί που κόβονται στο clamp.
    const CellRange r{xf.ceil_x(box.min.x - e), xf.ceil_y(box.min.y - e),
                      xf.floor_x(box.max.x + e), xf.floor_y(box.max.y + e)};
    return clamp(r, g);
}

RoutingGrid GridBuilder::build() const {
    const Board& b = board_;
    const Box& outline = b.outline();
    const DesignRules& rules = b.rules();
    if (b.layer_count() == 0) throw std::invalid_argument("GridBuilder: board has no layers");
    if (outline.width() < 0 || outline.height() < 0)
        throw std::invalid_argument("GridBuilder: invalid board outline");

    // Κόμβοι 0..N-1 με τον τελευταίο ≤ max: N = ⌊size/step⌋ + 1.
    const Wide w = outline.width() / step_ + 1;
    const Wide h = outline.height() / step_ + 1;
    if (w > Wide{UINT32_MAX} || h > Wide{UINT32_MAX})
        throw std::length_error("GridBuilder: grid too large; use a coarser step");

    RoutingGrid rg{GridTransform{outline.min, step_},
                   Grid3D{static_cast<std::uint32_t>(w), static_cast<std::uint32_t>(h),
                          static_cast<std::uint32_t>(b.layer_count())},
                   {}};
    Grid3D& g = rg.grid;
    const GridTransform& xf = rg.xf;
    const std::size_t L = g.layers();

    const Coord half_track = half_up(rules.track_width);
    const Coord pad_e = rules.clearance + half_track;
    const Coord via_e = rules.clearance + half_up(rules.via_diameter);

    // 1. Περίγραμμα: εκτός πολυγώνου ή μέσα στο περιθώριο → Obstacle / ViaForbidden.
    const std::vector<Point> poly = outline_vertices(b);
    const auto edge_band = [&](Coord m, CellFlag flag) {
        const std::vector<std::uint8_t> mask = keepout_mask(xf, w, h, poly, m);
        for (std::size_t z = 0; z < L; ++z)
            for (Wide y = 0; y < h; ++y)
                for (Wide x = 0; x < w; ++x)
                    if (mask[static_cast<std::size_t>(y * w + x)]) g.at(at(x, y, z)).set(flag);
    };
    edge_band(edge_track_margin(rules, step_), CellFlag::Obstacle);
    edge_band(edge_via_margin(rules), CellFlag::ViaForbidden);

    // 1b. Keepouts: rule areas and unplated holes, dilated like the outline by
    //     half the track / via, and for a hole also by the clearance. A via
    //     has copper on every layer, so one forbidden layer forbids it.
    for (const Keepout& k : b.keepouts()) {
        const auto mark_area = [&](Coord e, auto&& fn) {
            const Coord r = k.radius + e + (k.hole ? rules.clearance : 0);
            const Coord m = r + GridBuilder::chord_margin(r, step_);
            Box bb{k.polygon[0], k.polygon[0]};
            for (const Point& p : k.polygon) bb = bb.united(Box{p, p});
            const CellRange c = cover(xf, g, bb, m);
            for (Wide y = c.y0; y <= c.y1; ++y)
                for (Wide x = c.x0; x <= c.x1; ++x)
                    if (near_polygon(k.polygon, {xf.to_nm_x(x), xf.to_nm_y(y)}, m)) fn(x, y);
        };
        if (k.tracks)
            mark_area(half_track, [&](Wide x, Wide y) {
                for (std::size_t z = 0; z < L; ++z)
                    if (k.layers.test(LayerId::from_index(z))) g.at(at(x, y, z)).set(CellFlag::Obstacle);
            });
        if (k.vias)
            mark_area(half_up(rules.via_diameter), [&](Wide x, Wide y) {
                for (std::size_t z = 0; z < L; ++z) g.at(at(x, y, z)).set(CellFlag::ViaForbidden);
            });
    }

    // 2. Pads: πρώτα clearance και core σε κάθε layer του pad.
    for (const Pad& pad : b.pads()) {
        const bool through = pad.is_through_hole();
        for (std::size_t z = 0; z < L; ++z) {
            if (!pad.on_layer(LayerId::from_index(z))) continue;
            for_each_covered(xf, g, pad, pad_e,
                             [&](Wide x, Wide y) { mark(g.at(at(x, y, z)), pad.net, false, through); });
            for_each_covered(xf, g, pad, 0,
                             [&](Wide x, Wide y) { mark(g.at(at(x, y, z)), pad.net, true, through); });
        }
        // Via: ένα via πιάνει όλα τα layers, άρα η απαγόρευση ισχύει παντού.
        for_each_covered(xf, g, pad, via_e, [&](Wide x, Wide y) {
            for (std::size_t z = 0; z < L; ++z) g.at(at(x, y, z)).set(CellFlag::ViaForbidden);
        });
    }

    // 3. Access κόμβοι: μετά από όλα τα pads, ώστε καμία σύγκρουση να μην τους κλείσει.
    rg.pad_access.assign(b.pad_count(), CellIndex::invalid());
    for (const Pad& pad : b.pads()) {
        Wide x = std::clamp<Wide>(xf.round_x(pad.position.x), 0, w - 1);
        Wide y = std::clamp<Wide>(xf.round_y(pad.position.y), 0, h - 1);
        // An SMD pad whose origin is too close to other copper (the tip of the
        // next pad of a solder jumper, the board edge) is entered at the
        // nearest free node of its copper instead. A hole has one position.
        if (pad.net.valid() && !pad.is_through_hole()) {
            for (std::size_t z = 0; z < L; ++z) {
                if (!pad.on_layer(LayerId::from_index(z)) || !g.at(at(x, y, z)).has(CellFlag::Obstacle)) continue;
                Wide best = -1, bx = x, by = y;
                for_each_covered(xf, g, pad, 0, [&](Wide px, Wide py) {
                    const GridCell& c = g.at(at(px, py, z));
                    if (c.owner != pad.net || c.has(CellFlag::Obstacle)) return;
                    const Wide d = (px - x) * (px - x) + (py - y) * (py - y);
                    if (best < 0 || d < best) best = d, bx = px, by = py;
                });
                x = bx, y = by;
                break;
            }
        }
        bool first = true;
        for (std::size_t z = 0; z < L; ++z) {
            if (!pad.on_layer(LayerId::from_index(z))) continue;
            GridCell& c = g.at(at(x, y, z));
            c.set(CellFlag::Pin);
            if (pad.net.valid()) {
                if (c.owner != pad.net) c.clear(CellFlag::ThroughHole);  // οπή άλλου net
                c.owner = pad.net;
                c.clear(CellFlag::Obstacle);
                if (pad.is_through_hole()) c.set(CellFlag::ThroughHole);
            }
            if (first) rg.pad_access[pad.id.index()] = g.index(at(x, y, z));
            first = false;
        }
    }
    return rg;
}

}  // namespace pcb::grid
