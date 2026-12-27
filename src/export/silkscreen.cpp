// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file silkscreen.cpp
// @brief Implementation of layout_silkscreen(): collects the obstacles, trims
//        the outlines and places the labels greedily (method and order in
//        silkscreen.hpp). Integer nm, board frame, y up.
#include "export/silkscreen.hpp"

#include "footprint/footprint_db.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <utility>

namespace pcb::exporter {

namespace {

constexpr Coord kMaxInsetNm = 600'000;  ///< how far an outline side may move off its pads
constexpr Coord kMinDashNm  = 500'000;  ///< shorter leftovers of an outline are dropped
constexpr Coord kDotRadiusNm = 200'000;
constexpr Coord kLabelGapNm  = 250'000;  ///< body to its label
constexpr Coord kSlideNm     = 635'000;  ///< step of a label along a body side

/// @brief Something that silk must not touch.
struct Item {
    Box  box{};  ///< the shape, or the bounds of the disk
    bool round = false;
};
/// "No part": a label that may not lie on any body.
constexpr std::size_t kNobody = static_cast<std::size_t>(-1);
/// "Any part": a label that may lie on every body.
constexpr std::size_t kAnyPart = kNobody - 1;

/// @return true if `b` comes nearer than `gap` to the item. A box corner is
///         treated as square, which errs on the safe side. O(1).
[[nodiscard]] bool touches(const Item& it, const Box& b, Coord gap) noexcept {
    if (!it.round) return placer::interiors_overlap(it.box.inflated(gap), b);
    return placer::rect_enters_circle(b, Disk{it.box.center(), it.box.width() / 2 + gap});
}

/// @return Number of characters of a UTF-8 string ("1µ" has two). O(length).
[[nodiscard]] Coord characters(std::string_view s) noexcept {
    return static_cast<Coord>(std::ranges::count_if(s, [](char c) { return (static_cast<unsigned char>(c) & 0xC0U) != 0x80U; }));
}

/// @return A thin box around an axis-parallel line.
[[nodiscard]] Box line_box(const SilkLine& l) noexcept { return Box::from_corners(l.a, l.b).inflated(l.width / 2); }

/// @brief Removes from the axis-parallel line a–b the parts that come too close
///        to an item; pieces shorter than kMinDashNm are dropped. O(I log I).
void trim(Point a, Point b, Coord width, const std::vector<Item>& items, std::vector<SilkLine>& out) {
    const bool horizontal = a.y == b.y;
    Coord lo = horizontal ? std::min(a.x, b.x) : std::min(a.y, b.y);
    const Coord hi = horizontal ? std::max(a.x, b.x) : std::max(a.y, b.y);
    const Coord level = horizontal ? a.y : a.x;
    const Coord gap = kSilkClearanceNm + width / 2;

    std::vector<std::pair<Coord, Coord>> cuts;
    for (const Item& it : items) {
        const Point c = it.box.center();
        const Coord off = std::abs(level - (horizontal ? c.y : c.x));
        const Coord mid = horizontal ? c.x : c.y;
        if (it.round) {
            const Coord r = it.box.width() / 2 + gap;
            if (off >= r) continue;
            // Half chord of the enlarged disk at this level, rounded up.
            const double chord = std::sqrt(static_cast<double>(r) * static_cast<double>(r) -
                                           static_cast<double>(off) * static_cast<double>(off));
            const Coord h = static_cast<Coord>(chord) + 1;
            cuts.emplace_back(mid - h, mid + h);
        } else {
            const Box g = it.box.inflated(gap);
            if (level <= (horizontal ? g.min.y : g.min.x) || level >= (horizontal ? g.max.y : g.max.x)) continue;
            cuts.emplace_back(horizontal ? g.min.x : g.min.y, horizontal ? g.max.x : g.max.y);
        }
    }
    std::ranges::sort(cuts);
    const auto keep = [&](Coord from, Coord to) {
        if (to - from < kMinDashNm) return;
        out.push_back(horizontal ? SilkLine{{from, level}, {to, level}, width} : SilkLine{{level, from}, {level, to}, width});
    };
    for (const auto& [from, to] : cuts) {
        if (from > lo) keep(lo, std::min(from, hi));
        lo = std::max(lo, to);
        if (lo >= hi) return;
    }
    keep(lo, hi);
}

/// @brief Builds the layout; one instance per board.
class Planner {
public:
    Planner(const placer::PlacedBoard& placed, const footprint::DesignRules& rules,
            const std::vector<router::WireJumper>& jumpers, int copper_layers)
        : placed_{placed}, rules_{rules}, jumpers_{jumpers}, copper_layers_{copper_layers} {}

    [[nodiscard]] SilkLayout run() {
        const std::size_t n = placed_.components.size();
        const std::size_t holes = std::min(placed_.mounting_hole_count, placed_.keepouts.size());
        out_.components.resize(n);
        out_.holes.resize(holes);
        out_.jumpers.resize(jumpers_.size());
        openings();
        for (std::size_t k = 0; k < holes; ++k) {
            const Disk ring{placed_.keepouts[k].center, kHoleSilkRadiusNm};
            out_.holes[k].circles.push_back(ring);
            add_disk({ring.center, ring.radius + kSilkStrokeNm / 2});
        }
        for (std::size_t k = 0; k < jumpers_.size(); ++k) wire(k);
        for (std::size_t i = 0; i < n; ++i) outline(i);
        for (std::size_t i = 0; i < n; ++i) dots(i);

        // Labels. References first: without one a part cannot be identified.
        for (std::size_t i = 0; i < n; ++i) {
            const footprint::MappedComponent& c = placed_.components[i].component;
            out_.components[i].reference.text = c.ref;
            out_.components[i].value.text = c.value;
            out_.components[i].reference.centre = out_.components[i].value.centre = bodies_[i].center();
            (void)beside(out_.components[i].reference, bodies_[i]);
        }
        for (std::size_t i = 0; i < n; ++i)
            if (SilkLabel& r = out_.components[i].reference; !r.on_silk) (void)inside(r, i);
        for (std::size_t k = 0; k < jumpers_.size(); ++k) {
            SilkLabel& r = out_.jumpers[k].reference;
            const Box span = Box::from_corners(jumpers_[k].pad1, jumpers_[k].pad2);
            r.text = jumpers_[k].ref;
            r.centre = span.center();
            // Beyond the ends of the wire, the label has to clear the lands.
            const Coord along = land(jumpers_[k]) / 2, across = kJumperSilkStrokeNm / 2;
            const Point grow = jumpers_[k].is_horizontal ? Point{along, across} : Point{across, along};
            const Box wire{span.min - grow, span.max + grow};
            // A wire may run below a part; its label is then read before that
            // part is soldered, and wires go in first anyway.
            if (!beside(r, wire)) (void)beside(r, wire, true);
        }
        for (std::size_t i = 0; i < n; ++i) {
            SilkLabel& v = out_.components[i].value;
            if (!v.text.empty() && !inside(v, i)) (void)beside(v, bodies_[i]);
        }
        for (std::size_t k = 0; k < holes; ++k) {
            SilkLabel& r = out_.holes[k].reference;
            r.text = "H" + std::to_string(k + 1);
            r.centre = placed_.keepouts[k].center;
            (void)beside(r, Disk{r.centre, kHoleSilkRadiusNm + kSilkStrokeNm / 2}.bbox());
        }
        return std::move(out_);
    }

private:
    void add_box(const Box& b) { items_.push_back({b, false}); }
    void add_disk(const Disk& d) { items_.push_back({d.bbox(), true}); }

    /// Mask openings of all pads, and the body of every part.
    void openings() {
        for (const placer::PlacedComponent& c : placed_.components) {
            const footprint::FootprintDef& fp = c.footprint();
            const footprint::Rotation90 turn = placer::to_footprint_rotation(c.rotation);
            const Box body = placer::rotate_box(fp.body, turn);
            bodies_.push_back({body.min + c.origin, body.max + c.origin});
            const std::vector<Point> at = c.absolute_pad_positions();
            for (std::size_t i = 0; i < fp.pads.size(); ++i) {
                const footprint::PadDef& p = fp.pads[i];
                if (p.is_smd()) {
                    if (copper_layers_ == 1) continue;  // lands on the solder side
                    const bool swap = footprint::swaps_axes(turn);
                    add_box(Box::centered(at[i], swap ? p.height_nm : p.width_nm, swap ? p.width_nm : p.height_nm));
                } else {
                    const Coord d = p.plated ? footprint::effective_pad_diameter(p, rules_) : p.drill;
                    add_disk({at[i], (d + 1) / 2});
                }
            }
        }
        for (const router::WireJumper& j : jumpers_)
            for (const Point p : {j.pad1, j.pad2}) add_disk({p, land(j) / 2});
    }

    [[nodiscard]] Coord land(const router::WireJumper& j) const noexcept {
        return j.pad_diameter_nm > 0 ? j.pad_diameter_nm : rules_.min_pad_diameter;
    }

    /// The wire bridge between, not over, its two lands.
    void wire(std::size_t k) {
        const router::WireJumper& j = jumpers_[k];
        const Coord back = land(j) / 2 + kSilkClearanceNm + kJumperSilkStrokeNm / 2;
        const auto sign = [](Coord v) -> Coord { return v > 0 ? 1 : (v < 0 ? -1 : 0); };
        const Point dir{sign(j.pad2.x - j.pad1.x), sign(j.pad2.y - j.pad1.y)};
        const Coord length = std::max(std::abs(j.pad2.x - j.pad1.x), std::abs(j.pad2.y - j.pad1.y));
        if (length <= 2 * back) return;
        std::vector<SilkLine>& lines = out_.jumpers[k].lines;
        // Trimmed like an outline: a long wire may pass over other pads.
        trim({j.pad1.x + dir.x * back, j.pad1.y + dir.y * back}, {j.pad2.x - dir.x * back, j.pad2.y - dir.y * back},
             kJumperSilkStrokeNm, items_, lines);
        for (const SilkLine& l : lines) add_box(line_box(l));
    }

    /// Body outline of part i: sides pulled off the part's own pads, then trimmed.
    void outline(std::size_t i) {
        Box b = bodies_[i];
        const placer::PlacedComponent& c = placed_.components[i];
        const Coord gap = kSilkClearanceNm + kSilkStrokeNm / 2;
        const std::vector<Point> at = c.absolute_pad_positions();
        const Box full = b;
        for (std::size_t k = 0; k < at.size(); ++k) {
            const footprint::PadDef& p = c.footprint().pads[k];
            if (p.is_smd()) continue;  // gull wing lands lie beside the body
            const Coord r = footprint::effective_pad_diameter(p, rules_) / 2 + gap;
            // Only pads centred outside the body or on its border push a side in.
            const bool beside_y = at[k].y > full.min.y && at[k].y < full.max.y;
            const bool beside_x = at[k].x > full.min.x && at[k].x < full.max.x;
            const auto raise = [](Coord& side, Coord to, Coord limit) { if (to > side && to - limit <= kMaxInsetNm) side = to; };
            const auto lower = [](Coord& side, Coord to, Coord limit) { if (to < side && limit - to <= kMaxInsetNm) side = to; };
            if (beside_y && at[k].x <= full.min.x) raise(b.min.x, at[k].x + r, full.min.x);
            if (beside_y && at[k].x >= full.max.x) lower(b.max.x, at[k].x - r, full.max.x);
            if (beside_x && at[k].y <= full.min.y) raise(b.min.y, at[k].y + r, full.min.y);
            if (beside_x && at[k].y >= full.max.y) lower(b.max.y, at[k].y - r, full.max.y);
        }
        std::vector<SilkLine>& lines = out_.components[i].lines;
        const std::array<Point, 5> loop{b.min, Point{b.max.x, b.min.y}, b.max, Point{b.min.x, b.max.y}, b.min};
        const Box board = Box{{0, 0}, {placed_.width_nm, placed_.height_nm}}.inflated(-kSilkEdgeNm);
        for (std::size_t k = 0; k + 1 < loop.size(); ++k) {
            // A connector may reach over the board edge: keep the part on the board.
            const bool horizontal = loop[k].y == loop[k + 1].y;
            const Coord level = horizontal ? loop[k].y : loop[k].x;
            if (horizontal ? (level < board.min.y || level > board.max.y) : (level < board.min.x || level > board.max.x))
                continue;
            const auto inside_board = [&](Point p) {
                return Point{std::clamp(p.x, board.min.x, board.max.x), std::clamp(p.y, board.min.y, board.max.y)};
            };
            trim(inside_board(loop[k]), inside_board(loop[k + 1]), kSilkStrokeNm, items_, lines);
        }
        // After all four sides: the sides of one outline may meet.
        for (const SilkLine& l : lines) add_box(line_box(l));
    }

    /// Polarity / pin 1 dots, next to the square pads: outside the body if
    /// possible, so that they can be seen with the part in place.
    void dots(std::size_t i) {
        const placer::PlacedComponent& c = placed_.components[i];
        const std::vector<Point> at = c.absolute_pad_positions();
        const Point mid = bodies_[i].center();
        for (std::size_t k = 0; k < at.size(); ++k) {
            const footprint::PadDef& p = c.footprint().pads[k];
            if (!p.is_pin1_square) continue;
            const Coord dot = kDotRadiusNm + kSilkStrokeNm / 2;
            const Coord hw = p.is_smd() ? std::max(p.width_nm, p.height_nm) / 2
                                        : footprint::effective_pad_diameter(p, rules_) / 2;
            // Directions pointing away from the body first.
            const Coord sx = at[k].x <= mid.x ? -1 : 1, sy = at[k].y <= mid.y ? -1 : 1;
            const std::array<Point, 8> dirs{{{sx, sy}, {sx, 0}, {0, sy}, {sx, -sy}, {-sx, sy}, {0, -sy}, {-sx, 0}, {-sx, -sy}}};
            const auto place = [&](std::size_t host) {
                for (const Coord extra : {Coord{0}, Coord{300'000}, Coord{600'000}, Coord{900'000}}) {
                    const Coord d = hw + dot + kSilkClearanceNm + 50'000 + extra;
                    for (const Point u : dirs) {
                        const Coord s = u.x != 0 && u.y != 0 ? d * 3 / 4 : d;  // diagonal: cos 45° = 0.71
                        const Disk q{{at[k].x + u.x * s, at[k].y + u.y * s}, kDotRadiusNm};
                        if (!free(Disk{q.center, dot}.bbox(), host)) continue;
                        out_.components[i].circles.push_back(q);
                        add_disk({q.center, dot});
                        return true;
                    }
                }
                return false;
            };
            if (!place(kNobody)) (void)place(i);
        }
    }

    /// @return true if silk may be printed in `b`: on the board, clear of every
    ///         item and not under a part other than `host`.
    [[nodiscard]] bool free(const Box& b, std::size_t host) const noexcept {  // host kAnyPart: on any body
        if (b.min.x < kSilkEdgeNm || b.min.y < kSilkEdgeNm || b.max.x > placed_.width_nm - kSilkEdgeNm ||
            b.max.y > placed_.height_nm - kSilkEdgeNm)
            return false;
        for (std::size_t i = 0; i < bodies_.size(); ++i)
            if (host != kAnyPart && i != host && placer::interiors_overlap(bodies_[i], b)) return false;
        return std::ranges::none_of(items_, [&](const Item& it) { return touches(it, b, kSilkClearanceNm); });
    }

    /// Accepts the label as it stands if its area is free.
    [[nodiscard]] bool accept(SilkLabel& l, std::size_t host) {
        const Box b = silk_label_box(l);
        if (!free(b, host)) return false;
        l.on_silk = true;
        add_box(b);
        return true;
    }

    /// @brief First free place next to `body`: above, below, right, left, each
    ///        slid along the side from its middle. `under_parts`: the label may
    ///        lie on the bodies of parts.
    [[nodiscard]] bool beside(SilkLabel& l, const Box& body, bool under_parts = false) {
        const SilkLabel before = l;
        const std::size_t host = under_parts ? kAnyPart : kNobody;
        for (const Coord height : {kSilkTextHeightNm, kSilkSmallTextNm})
            for (const bool vertical : {false, true}) {
                l.height = height;
                l.vertical = vertical;
                l.centre = {0, 0};
                const Box t = silk_label_box(l);
                const Coord dx = body.width() / 2 + kLabelGapNm + t.width() / 2;
                const Coord dy = body.height() / 2 + kLabelGapNm + t.height() / 2;
                const Point m = body.center();
                // The text may stand out over the end of a side, but must overlap it.
                const Coord reach = std::max(body.width() / 2 + t.width() / 4, body.height() / 2 + t.height() / 4);
                for (Coord slide = 0; slide <= reach; slide += kSlideNm)
                    for (const Coord s : {slide, -slide}) {
                        if (slide <= body.width() / 2 + t.width() / 4)
                            for (const Coord y : {m.y + dy, m.y - dy}) {
                                l.centre = {m.x + s, y};
                                if (accept(l, host)) return true;
                            }
                        if (slide <= body.height() / 2 + t.height() / 4)
                            for (const Coord x : {m.x + dx, m.x - dx}) {
                                l.centre = {x, m.y + s};
                                if (accept(l, host)) return true;
                            }
                    }
            }
        l = before;
        return false;
    }

    /// @brief First free place on the body of part i, along its longer side first.
    [[nodiscard]] bool inside(SilkLabel& l, std::size_t i) {
        const SilkLabel before = l;
        const Box& body = bodies_[i];
        const bool tall = body.height() > body.width();
        for (const Coord height : {kSilkTextHeightNm, kSilkSmallTextNm})
            for (const bool vertical : {tall, !tall}) {
                l.height = height;
                l.vertical = vertical;
                l.centre = {0, 0};
                const Box t = silk_label_box(l);
                const Coord rx = (body.width() - t.width()) / 2, ry = (body.height() - t.height()) / 2;
                if (rx < 0 || ry < 0) continue;
                for (Coord sy = 0; sy <= ry; sy += kSlideNm)
                    for (Coord sx = 0; sx <= rx; sx += kSlideNm)
                        for (const Point s : {Point{sx, sy}, Point{-sx, sy}, Point{sx, -sy}, Point{-sx, -sy}}) {
                            l.centre = body.center() + s;
                            if (accept(l, i)) return true;
                        }
            }
        l = before;
        return false;
    }

    const placer::PlacedBoard&              placed_;
    const footprint::DesignRules&           rules_;
    const std::vector<router::WireJumper>&  jumpers_;
    int                                     copper_layers_;
    SilkLayout                              out_;
    std::vector<Item>                       items_;
    std::vector<Box>                        bodies_;  ///< per component, board frame
};

}  // namespace

Box silk_label_box(const SilkLabel& label) noexcept {
    const Coord stroke = silk_text_stroke(label.height);
    const Coord along = characters(label.text) * label.height + stroke;
    // Letters such as "µ", "g" and "/" reach below the base line.
    const bool deep = label.text.find_first_of("gjpqy,;/\\()[]{}|_$@\xC2\xCE") != std::string::npos;
    const Coord across = label.height + stroke + (deep ? label.height * 7 / 10 : 0);
    return Box::centered(label.centre, label.vertical ? across : along, label.vertical ? along : across);
}

SilkLayout layout_silkscreen(const placer::PlacedBoard& placed, const footprint::DesignRules& rules,
                             const std::vector<router::WireJumper>& jumpers, int copper_layers) {
    return Planner{placed, rules, jumpers, copper_layers}.run();
}

}  // namespace pcb::exporter
