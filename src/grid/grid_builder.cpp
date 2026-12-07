// SPDX-License-Identifier: TBD (MIT ή Apache-2.0, βλ. spec §3.1)
#include "grid/grid_builder.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <variant>

namespace pcb::grid {

namespace {

/// ⌈a/2⌉ για a ≥ 0.
constexpr Coord half_up(Coord a) noexcept { return a / 2 + a % 2; }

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

/// Τι γράφεται σε έναν κόμβο. `core` = πάνω στον χαλκό του pad.
void mark(GridCell& c, NetId net, bool core) noexcept {
    if (!net.valid()) {  // pad χωρίς net: σκέτο εμπόδιο
        c.set(CellFlag::Obstacle);
        return;
    }
    if (core) c.set(CellFlag::Pin);
    if (!c.owner.valid()) c.owner = net;
    else if (c.owner != net) c.set(CellFlag::Obstacle);  // δύο nets διεκδικούν τον κόμβο
}

/// Καλεί fn(x, y) για κάθε κόμβο με κέντρο μέσα στο σχήμα ⊕ e (κλειστό).
template <typename Fn>
void for_each_covered(const GridTransform& xf, const Grid3D& g, const PadShape& shape,
                      Coord e, Fn&& fn) {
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

    // 1. Περιθώριο από το περίγραμμα. Νόμιμοι κόμβοι: όσοι απέχουν ≥ m από κάθε
    //    πλευρά, δηλαδή δείκτες [⌈m/step⌉, last − ⌈m/step⌉] (last = δείκτης του
    //    τελευταίου κόμβου, που μπορεί να απέχει < step από το max).
    auto edge_band = [&](Coord m, CellFlag flag) {
        const Wide lo_x = ceil_div(m, step_);
        const Wide lo_y = ceil_div(m, step_);
        const Wide hi_x = xf.floor_x(outline.max.x - m);
        const Wide hi_y = xf.floor_y(outline.max.y - m);
        for (std::size_t z = 0; z < L; ++z)
            for (Wide y = 0; y < h; ++y)
                for (Wide x = 0; x < w; ++x)
                    if (x < lo_x || x > hi_x || y < lo_y || y > hi_y)
                        g.at(at(x, y, z)).set(flag);
    };
    edge_band(rules.edge_clearance + half_track, CellFlag::Obstacle);
    edge_band(rules.edge_clearance + half_up(rules.via_diameter), CellFlag::ViaForbidden);

    // 2. Pads: πρώτα clearance και core σε κάθε layer του pad.
    for (const Pad& pad : b.pads()) {
        for (std::size_t z = 0; z < L; ++z) {
            if (!pad.on_layer(LayerId::from_index(z))) continue;
            for_each_covered(xf, g, pad.shape, pad_e,
                             [&](Wide x, Wide y) { mark(g.at(at(x, y, z)), pad.net, false); });
            for_each_covered(xf, g, pad.shape, 0,
                             [&](Wide x, Wide y) { mark(g.at(at(x, y, z)), pad.net, true); });
        }
        // Via: ένα via πιάνει όλα τα layers, άρα η απαγόρευση ισχύει παντού.
        for_each_covered(xf, g, pad.shape, via_e, [&](Wide x, Wide y) {
            for (std::size_t z = 0; z < L; ++z) g.at(at(x, y, z)).set(CellFlag::ViaForbidden);
        });
    }

    // 3. Access κόμβοι: μετά από όλα τα pads, ώστε καμία σύγκρουση να μην τους κλείσει.
    rg.pad_access.assign(b.pad_count(), CellIndex::invalid());
    for (const Pad& pad : b.pads()) {
        const Wide x = std::clamp<Wide>(xf.round_x(pad.position.x), 0, w - 1);
        const Wide y = std::clamp<Wide>(xf.round_y(pad.position.y), 0, h - 1);
        bool first = true;
        for (std::size_t z = 0; z < L; ++z) {
            if (!pad.on_layer(LayerId::from_index(z))) continue;
            GridCell& c = g.at(at(x, y, z));
            c.set(CellFlag::Pin);
            if (pad.net.valid()) {
                c.owner = pad.net;
                c.clear(CellFlag::Obstacle);
            }
            if (first) rg.pad_access[pad.id.index()] = g.index(at(x, y, z));
            first = false;
        }
    }
    return rg;
}

}  // namespace pcb::grid
