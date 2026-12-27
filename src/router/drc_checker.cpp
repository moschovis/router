// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file drc_checker.cpp
// @brief Feature extraction, sweep-and-prune clearance check and Union-Find
//        connectivity of the independent post-route DRC (see drc_checker.hpp
//        for the physical model, units and complexity).
//        Units: board frame, integer nm, y up; distances in double nm.
#include "router/drc_checker.hpp"

#include "footprint/footprint_db.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdio>
#include <limits>
#include <map>
#include <stdexcept>
#include <tuple>
#include <utility>

namespace pcb::router {

namespace {

/// Radius of a diameter, rounded UP: the checked copper is never smaller
/// than the manufactured copper (same convention as BoardBridge::half_up).
[[nodiscard]] constexpr Coord half_up(Coord d) noexcept { return (d + 1) / 2; }

[[nodiscard]] const char* layer_name(std::size_t index, int layer_count) noexcept {
    if (layer_count == 1) return "B.Cu";  // single-sided boards are etched on the solder side
    return index == 0 ? "F.Cu" : "B.Cu";
}

[[nodiscard]] std::string fmt_mm(double nm) {
    char buf[48];
    std::snprintf(buf, sizeof buf, "%.3f", nm / 1e6);
    return buf;
}

[[nodiscard]] std::string fmt_pt(Point p) {
    return "(" + fmt_mm(static_cast<double>(p.x)) + ", " + fmt_mm(static_cast<double>(p.y)) + ") mm";
}

/// Exact orientation sign of (a, b, c): products of < 2^31 nm deltas fit int64.
[[nodiscard]] int orient(Point a, Point b, Point c) noexcept {
    const Wide v = (Wide{b.x} - a.x) * (Wide{c.y} - a.y) - (Wide{b.y} - a.y) * (Wide{c.x} - a.x);
    return (v > 0) - (v < 0);
}

/// Closest point of segment [a, b] to p, and the distance (double nm).
[[nodiscard]] double point_segment(Point p, Point a, Point b, Point& closest) noexcept {
    const double ax = static_cast<double>(a.x), ay = static_cast<double>(a.y);
    const double dx = static_cast<double>(b.x) - ax, dy = static_cast<double>(b.y) - ay;
    const double px = static_cast<double>(p.x) - ax, py = static_cast<double>(p.y) - ay;
    const double l2 = dx * dx + dy * dy;
    const double t = l2 == 0.0 ? 0.0 : std::clamp((px * dx + py * dy) / l2, 0.0, 1.0);
    const double cx = ax + t * dx, cy = ay + t * dy;
    closest = {static_cast<Coord>(std::llround(cx)), static_cast<Coord>(std::llround(cy))};
    return std::hypot(static_cast<double>(p.x) - cx, static_cast<double>(p.y) - cy);
}

/// Segment-segment distance plus the closest point on [a0, a1]. A proper
/// crossing (or a touch: collinear / endpoint-on-segment) gives 0.
[[nodiscard]] double closest_segments(Point a0, Point a1, Point b0, Point b1, Point& on_a) noexcept {
    const int o1 = orient(a0, a1, b0), o2 = orient(a0, a1, b1);
    const int o3 = orient(b0, b1, a0), o4 = orient(b0, b1, a1);
    if (o1 * o2 < 0 && o3 * o4 < 0) {
        // Proper crossing: the intersection point (rounded) is the location.
        const double ax = static_cast<double>(a0.x), ay = static_cast<double>(a0.y);
        const double rx = static_cast<double>(a1.x) - ax, ry = static_cast<double>(a1.y) - ay;
        const double sx = static_cast<double>(b1.x - b0.x), sy = static_cast<double>(b1.y - b0.y);
        const double den = rx * sy - ry * sx;  // ≠ 0: o1·o2 < 0 excludes parallel segments
        const double t = ((static_cast<double>(b0.x) - ax) * sy - (static_cast<double>(b0.y) - ay) * sx) / den;
        on_a = {static_cast<Coord>(std::llround(ax + t * rx)), static_cast<Coord>(std::llround(ay + t * ry))};
        return 0.0;
    }
    // Otherwise the minimum is attained at an endpoint of one of the two.
    Point c{};
    double best = point_segment(a0, b0, b1, c);
    on_a = a0;
    if (const double d = point_segment(a1, b0, b1, c); d < best) {
        best = d;
        on_a = a1;
    }
    if (const double d = point_segment(b0, a0, a1, c); d < best) {
        best = d;
        on_a = c;
    }
    if (const double d = point_segment(b1, a0, a1, c); d < best) {
        best = d;
        on_a = c;
    }
    return best;
}

/// Union-Find with path halving + union by rank: O(α(n)) amortised per call.
class DisjointSet {
public:
    explicit DisjointSet(std::size_t n) : parent_(n), rank_(n, 0) {
        for (std::size_t i = 0; i < n; ++i) parent_[i] = i;
    }
    std::size_t find(std::size_t x) noexcept {
        while (parent_[x] != x) {
            parent_[x] = parent_[parent_[x]];  // path halving
            x = parent_[x];
        }
        return x;
    }
    void unite(std::size_t a, std::size_t b) noexcept {
        a = find(a);
        b = find(b);
        if (a == b) return;
        if (rank_[a] < rank_[b]) std::swap(a, b);
        parent_[b] = a;
        if (rank_[a] == rank_[b]) ++rank_[a];
    }

private:
    std::vector<std::size_t>   parent_;
    std::vector<std::uint8_t>  rank_;
};

/// Distance from segment [a, b] to the closed box (0 if the segment enters
/// it), plus the closest point on the segment. O(1): inside test, then the
/// four edges through closest_segments().
[[nodiscard]] double box_segment(const Box& box, Point a, Point b, Point& on_seg) noexcept {
    for (const Point p : {a, b})
        if (box.contains(p)) {
            on_seg = p;
            return 0.0;
        }
    const Point c[4] = {box.min, {box.max.x, box.min.y}, box.max, {box.min.x, box.max.y}};
    double best = std::numeric_limits<double>::infinity();
    for (int k = 0; k < 4; ++k) {
        Point loc{};
        const double d = closest_segments(a, b, c[k], c[(k + 1) % 4], loc);
        if (d < best) {
            best = d;
            on_seg = loc;
        }
    }
    return best;  // 0 when the segment crosses an edge
}

/// Gap between two closed boxes: Euclidean distance if apart, otherwise
/// minus the smaller overlap depth (a short's "overlap"). Location: centre of
/// the gap / overlap region. O(1).
[[nodiscard]] double box_box(const Box& p, const Box& q, Point& loc) noexcept {
    const Wide dx = std::max(Wide{p.min.x} - q.max.x, Wide{q.min.x} - p.max.x);  // > 0: apart along x
    const Wide dy = std::max(Wide{p.min.y} - q.max.y, Wide{q.min.y} - p.max.y);
    loc = {(std::max(p.min.x, q.min.x) + std::min(p.max.x, q.max.x)) / 2,
           (std::max(p.min.y, q.min.y) + std::min(p.max.y, q.max.y)) / 2};
    if (dx <= 0 && dy <= 0) return static_cast<double>(std::max(dx, dy));  // overlap (≤ 0)
    return std::hypot(static_cast<double>(std::max<Wide>(dx, 0)), static_cast<double>(std::max<Wide>(dy, 0)));
}

/// One copper (or obstacle) feature: a capsule around the axis [a, b], or an
/// axis-aligned rectangle (SMD land; then r == 0 and a == b == its centre).
struct Feature {
    enum class Type : std::uint8_t { Track, Via, Pad, JumperPad, Obstacle } type = Type::Track;
    Point       a{}, b{};       ///< axis (a == b for disks), nm
    Coord       r = 0;          ///< copper radius around the axis, nm
    bool        is_rect = false;  ///< true: the copper is `rect`, not a capsule
    Box         rect{};           ///< SMD land (board frame, nm) when is_rect
    LayerMask   layers{};       ///< copper layers the feature occupies
    int         net = -1;       ///< index into net_names, −1 = netless
    std::size_t owner = 0;      ///< polyline id for tracks (deduplication), else own index
    std::string name;           ///< "track IN", "pad U1.3", ...
    Coord       min_x = 0, max_x = 0;  ///< x-extent of the copper (sweep key)

    [[nodiscard]] bool conductive() const noexcept { return type != Type::Obstacle; }
};

/// Gap between the copper of two features (≤ 0: touching / overlapping) and
/// the location on A's side. Dispatches capsule/capsule, rect/capsule and
/// rect/rect. O(1).
[[nodiscard]] double feature_gap(const Feature& A, const Feature& B, Point& loc) noexcept {
    if (A.is_rect && B.is_rect) return box_box(A.rect, B.rect, loc);
    if (A.is_rect) return box_segment(A.rect, B.a, B.b, loc) - static_cast<double>(B.r);
    if (B.is_rect) return box_segment(B.rect, A.a, A.b, loc) - static_cast<double>(A.r);
    const double axis = closest_segments(A.a, A.b, B.a, B.b, loc);
    return axis - static_cast<double>(A.r) - static_cast<double>(B.r);
}

/// Pin of a component pad (connectivity check), parallel to a pad feature.
struct PinRef {
    std::string ref, pin;
    int         net = -1;
    Point       pos{};
    std::size_t feature = 0;
};

}  // namespace

// ---------------------------------------------------------------------------
// DrcReport
// ---------------------------------------------------------------------------

std::size_t DrcReport::short_count() const noexcept {
    return static_cast<std::size_t>(std::ranges::count_if(
        violations, [](const DrcViolation& v) { return v.kind == DrcViolationKind::Short; }));
}

std::vector<std::string> DrcReport::summary_lines(std::size_t max_details) const {
    std::vector<std::string> out;
    if (passed()) {
        out.push_back("DRC passed: 0 violations, " + std::to_string(connected_net_count) + "/" +
                      std::to_string(net_count) + " nets fully connected (" + std::to_string(pin_count) +
                      " pins, " + std::to_string(feature_count) + " copper features, " +
                      std::to_string(pair_count) + " pairs checked)");
        return out;
    }
    out.push_back("DRC FAILED: " + std::to_string(violations.size()) + " violation(s) (" +
                  std::to_string(short_count()) + " short(s)), " + std::to_string(unconnected_pins.size()) +
                  " unconnected pin(s), " + std::to_string(floating_ics.size()) + " floating IC(s); " +
                  std::to_string(connected_net_count) + "/" + std::to_string(net_count) + " nets fully connected");
    // Floating ICs first: they are always listed (a whole part, not a detail).
    for (const FloatingIc& f : floating_ics) out.push_back(f.message);
    std::size_t n = 0;
    for (const UnconnectedPin& u : unconnected_pins) {
        if (n++ >= max_details) break;
        out.push_back(u.message);
    }
    for (const DrcViolation& v : violations) {
        if (n++ >= max_details) break;
        out.push_back(v.message);
    }
    const std::size_t total = violations.size() + unconnected_pins.size();
    if (total > max_details) out.push_back("... (+" + std::to_string(total - max_details) + " more DRC findings)");
    return out;
}

// ---------------------------------------------------------------------------
// DrcChecker
// ---------------------------------------------------------------------------

double DrcChecker::segment_distance(Point a0, Point a1, Point b0, Point b1) noexcept {
    Point unused{};
    return closest_segments(a0, a1, b0, b1, unused);
}

DrcReport DrcChecker::verify(const placer::PlacedBoard& placed, const footprint::DesignRules& rules,
                             const std::vector<RoutePath>& paths, const std::vector<WireJumper>& jumpers,
                             int layer_count) {
    if (layer_count != 1 && layer_count != 2) throw std::invalid_argument("DrcChecker: layer count must be 1 or 2");
    const LayerMask all = LayerMask::first_n(static_cast<std::size_t>(layer_count));
    const double clearance = static_cast<double>(rules.clearance);
    const double tol = static_cast<double>(kDrcToleranceNm);

    // -- Nets by name: the one key shared by pads, routes and jumpers ----------
    std::vector<std::string> net_names;
    std::map<std::string, int, std::less<>> net_index;
    const auto net_of = [&](const std::string& name) -> int {
        if (name.empty()) return -1;
        auto [it, inserted] = net_index.try_emplace(name, static_cast<int>(net_names.size()));
        if (inserted) net_names.push_back(name);
        return it->second;
    };

    std::vector<Feature> f;
    std::vector<PinRef> pins;

    // -- Pads and keepouts: exactly the lands BoardBridge hands the router -----
    // (effective_pad_diameter, keepout disks, M3 NPTH), so the DRC checks the
    // copper that is manufactured. The layer set is then narrowed to ours.
    const Board board = BoardBridge::to_board(placed, rules, layer_count);
    for (const Pad& p : board.pads()) {
        Feature x;
        x.a = x.b = p.position;
        if (const Disk* d = std::get_if<Disk>(&p.shape)) {
            x.r = d->radius;
        } else {
            // Rectangular SMD land: checked as the exact rectangle.
            x.is_rect = true;
            x.rect = p.bbox();
        }
        // THT pads and keepouts span every layer; an SMD land only its mount
        // layer (to_board's mask), so it never bridges layers.
        for (std::uint32_t l = 0; l < static_cast<std::uint32_t>(layer_count); ++l)
            if (p.on_layer(LayerId::from_index(l))) x.layers.set(LayerId::from_index(l));
        if (!p.plated || !p.net.valid()) {
            // Netless copper (an unconnected pin) is still copper: keep it
            // as a conductor with no net; NPTH / keepouts are obstacles.
            x.type = p.plated ? Feature::Type::Pad : Feature::Type::Obstacle;
            x.name = p.plated ? "pad " + p.pin.component + "." + p.pin.name
                   : p.pin.component.starts_with("KEEPOUT") ? "keepout " + p.pin.component.substr(7)
                                                            : "hole " + p.pin.component + "." + p.pin.name;
        } else {
            x.type = Feature::Type::Pad;
            x.net = net_of(board.net(p.net).name());
            x.name = "pad " + p.pin.component + "." + p.pin.name;
            pins.push_back({p.pin.component, p.pin.name, x.net, p.position, f.size()});
        }
        f.push_back(std::move(x));
    }

    // -- Tracks and vias ---------------------------------------------------------
    const Coord track_r = half_up(rules.track_width);
    const Coord via_r = half_up(rules.via_diameter);
    std::size_t polyline_id = 0;
    for (const RoutePath& path : paths) {
        const int net = net_of(path.net_name);
        for (const TrackPolyline& t : path.tracks) {
            if (t.layer.index() >= static_cast<std::size_t>(layer_count))
                throw std::invalid_argument("DrcChecker: track of net '" + path.net_name + "' on layer " +
                                            std::to_string(t.layer.index()) + " of a " +
                                            std::to_string(layer_count) + "-layer board");
            const std::size_t owner = ++polyline_id;
            for (std::size_t k = 0; k + 1 < t.points.size(); ++k) {
                Feature x;
                x.type = Feature::Type::Track;
                x.a = t.points[k];
                x.b = t.points[k + 1];
                x.r = track_r;
                x.layers = LayerMask::single(t.layer);
                x.net = net;
                x.owner = owner;
                x.name = std::string{"track "} + path.net_name;
                f.push_back(std::move(x));
            }
            if (t.points.size() == 1) {  // degenerate polyline: still a dot of copper
                Feature x;
                x.a = x.b = t.points[0];
                x.r = track_r;
                x.layers = LayerMask::single(t.layer);
                x.net = net;
                x.owner = owner;
                x.name = std::string{"track "} + path.net_name;
                f.push_back(std::move(x));
            }
        }
        for (const Point v : path.vias) {
            Feature x;
            x.type = Feature::Type::Via;
            x.a = x.b = v;
            x.r = via_r;
            x.layers = all;  // the plated barrel joins every copper layer
            x.net = net;
            x.name = std::string{"via "} + path.net_name;
            f.push_back(std::move(x));
        }
    }

    // -- Wire-jumper pads: plated holes; the wire joins the pair ----------------
    std::vector<std::pair<std::size_t, std::size_t>> jumper_links;
    for (const WireJumper& j : jumpers) {
        const int net = net_of(j.net_name);
        const Coord land = j.pad_diameter_nm > 0 ? j.pad_diameter_nm : rules.min_pad_diameter;
        std::size_t idx[2] = {0, 0};
        int k = 0;
        for (const Point p : {Point{j.pad1.x, j.pad1.y}, Point{j.pad2.x, j.pad2.y}}) {
            Feature x;
            x.type = Feature::Type::JumperPad;
            x.a = x.b = p;
            x.r = half_up(land);
            x.layers = all;
            x.net = net;
            x.name = "jumper " + j.ref + "." + std::to_string(k + 1);
            idx[k++] = f.size();
            f.push_back(std::move(x));
        }
        jumper_links.emplace_back(idx[0], idx[1]);
    }

    for (std::size_t i = 0; i < f.size(); ++i) {
        f[i].owner = f[i].owner != 0 ? f[i].owner : polyline_id + 1 + i;  // unique id for non-tracks
        f[i].min_x = f[i].is_rect ? f[i].rect.min.x : std::min(f[i].a.x, f[i].b.x) - f[i].r;
        f[i].max_x = f[i].is_rect ? f[i].rect.max.x : std::max(f[i].a.x, f[i].b.x) + f[i].r;
    }

    DrcReport rep;
    rep.feature_count = f.size();
    DisjointSet dsu(f.size());
    for (const auto& [a, b] : jumper_links) dsu.unite(a, b);

    // Worst violation per (owner pair, kind): two overlapping polylines give
    // one finding, not one per segment pair, while distinct overlaps of
    // distinct tracks each keep their own coordinates.
    std::map<std::tuple<std::size_t, std::size_t, DrcViolationKind>, DrcViolation> worst;
    const auto record = [&](std::size_t oa, std::size_t ob, DrcViolation v) {
        if (oa > ob) std::swap(oa, ob);
        auto [it, inserted] = worst.try_emplace({oa, ob, v.kind}, v);
        if (!inserted && v.gap_nm < it->second.gap_nm) it->second = std::move(v);
    };
    const auto net_label = [&](int n) { return n < 0 ? std::string{} : net_names[static_cast<std::size_t>(n)]; };

    // -- 1. Sweep-and-prune over x, exact pair tests ------------------------------
    std::vector<std::size_t> order(f.size());
    for (std::size_t i = 0; i < order.size(); ++i) order[i] = i;
    std::ranges::sort(order, [&](std::size_t a, std::size_t b) { return f[a].min_x < f[b].min_x; });
    const Coord reach = rules.clearance + kDrcToleranceNm;  // farther apart than this: nothing to report or unite
    for (std::size_t oi = 0; oi < order.size(); ++oi) {
        const Feature& A = f[order[oi]];
        for (std::size_t oj = oi + 1; oj < order.size(); ++oj) {
            const Feature& B = f[order[oj]];
            if (B.min_x > A.max_x + reach) break;  // sorted: no later feature can be closer in x
            if ((A.layers.bits() & B.layers.bits()) == 0) continue;  // different layers never interact
            if (!A.conductive() && !B.conductive()) continue;        // obstacle vs obstacle
            const bool same_net = A.net >= 0 && A.net == B.net;
            if (A.owner == B.owner) {
                dsu.unite(order[oi], order[oj]);  // consecutive segments of one polyline
                continue;
            }
            ++rep.pair_count;
            Point loc{};
            const double gap = feature_gap(A, B, loc);
            const bool touching = gap <= 0.0;
            if (touching && A.conductive() && B.conductive()) dsu.unite(order[oi], order[oj]);
            if (same_net) continue;

            // Netless copper pads (unconnected pins) vs other copper: a real
            // clearance rule, but not a short between two named nets.
            DrcViolation v;
            const unsigned common = A.layers.bits() & B.layers.bits();
            v.layer = layer_name(static_cast<std::size_t>(std::countr_zero(common)), layer_count);
            v.net_a = net_label(A.net);
            v.net_b = net_label(B.net);
            v.feature_a = A.name;
            v.feature_b = B.name;
            v.location = loc;
            v.gap_nm = static_cast<Coord>(std::floor(gap));
            v.required_nm = rules.clearance;
            const auto who = [&] {
                std::string s = v.feature_a + (v.net_a.empty() || A.type == Feature::Type::Track ||
                                                       A.type == Feature::Type::Via
                                                   ? ""
                                                   : " (" + v.net_a + ")");
                s += " / " + v.feature_b;
                if (!v.net_b.empty() && B.type != Feature::Type::Track && B.type != Feature::Type::Via)
                    s += " (" + v.net_b + ")";
                return s;
            };
            if (!A.conductive() || !B.conductive()) {
                if (gap >= clearance - tol) continue;
                v.kind = DrcViolationKind::Obstacle;
                v.message = std::string{"Obstacle clearance on "} + v.layer + ": " + who() + " at " +
                            fmt_pt(loc) + ": gap " + fmt_mm(gap) + " mm < " + fmt_mm(clearance) + " mm";
            } else if (touching && A.net >= 0 && B.net >= 0) {
                v.kind = DrcViolationKind::Short;
                v.message = std::string{"Short on "} + v.layer + ": " + who() + " (nets " + v.net_a + " / " +
                            v.net_b + ") at " + fmt_pt(loc) + ": overlap " + fmt_mm(-gap) + " mm";
            } else {
                if (gap >= clearance - tol) continue;
                v.kind = DrcViolationKind::Clearance;
                v.message = std::string{"Clearance on "} + v.layer + ": " + who() + " at " + fmt_pt(loc) +
                            ": gap " + fmt_mm(std::max(gap, 0.0)) + " mm < " + fmt_mm(clearance) + " mm";
            }
            record(A.owner, B.owner, std::move(v));
        }
    }

    // -- 2. Board edge: tracks keep edge_clearance from their copper edge, vias
    //       from their ring (GridBuilder::edge_track_margin / edge_via_margin).
    const double W = static_cast<double>(placed.width_nm), H = static_cast<double>(placed.height_nm);
    const double edge = static_cast<double>(rules.edge_clearance);
    for (const Feature& x : f) {
        if (x.type != Feature::Type::Track && x.type != Feature::Type::Via) continue;
        const double lo_x = static_cast<double>(std::min(x.a.x, x.b.x)), hi_x = static_cast<double>(std::max(x.a.x, x.b.x));
        const double lo_y = static_cast<double>(std::min(x.a.y, x.b.y)), hi_y = static_cast<double>(std::max(x.a.y, x.b.y));
        // For a segment inside an axis-aligned rectangle the nearest edge is
        // reached at an endpoint: the extreme coordinates decide.
        const double d = std::min({lo_x, W - hi_x, lo_y, H - hi_y}) - static_cast<double>(x.r);
        if (d >= edge - tol) continue;
        DrcViolation v;
        v.kind = DrcViolationKind::EdgeClearance;
        v.layer = layer_name(static_cast<std::size_t>(std::countr_zero(x.layers.bits())), layer_count);
        v.net_a = net_label(x.net);
        v.feature_a = x.name;
        v.feature_b = "board edge";
        const double ds[4] = {lo_x, W - hi_x, lo_y, H - hi_y};
        const int side = static_cast<int>(std::min_element(ds, ds + 4) - ds);
        const bool use_a = side == 0 ? x.a.x <= x.b.x : side == 1 ? x.a.x >= x.b.x : side == 2 ? x.a.y <= x.b.y
                                                                                                : x.a.y >= x.b.y;
        v.location = use_a ? x.a : x.b;
        v.gap_nm = static_cast<Coord>(std::floor(d));
        v.required_nm = rules.edge_clearance;
        v.message = std::string{"Edge clearance on "} + v.layer + ": " + x.name + " at " + fmt_pt(v.location) +
                    ": " + fmt_mm(std::max(d, 0.0)) + " mm from the outline < " + fmt_mm(edge) + " mm";
        record(x.owner, 0, std::move(v));  // owner 0 = the outline
    }

    for (auto& [key, v] : worst) rep.violations.push_back(std::move(v));
    std::ranges::sort(rep.violations, [](const DrcViolation& a, const DrcViolation& b) {
        return std::tie(a.kind, a.net_a, a.net_b, a.location.x, a.location.y) <
               std::tie(b.kind, b.net_a, b.net_b, b.location.x, b.location.y);
    });

    // -- 3. Connectivity per net -----------------------------------------------
    std::map<int, std::vector<const PinRef*>> by_net;
    for (const PinRef& p : pins) by_net[p.net].push_back(&p);
    for (const auto& [net, list] : by_net) {
        if (list.size() < 2) continue;  // a 1-pin net needs no copper
        ++rep.net_count;
        rep.pin_count += list.size();
        std::map<std::size_t, std::size_t> group_size;  // DSU root → pins
        for (const PinRef* p : list) ++group_size[dsu.find(p->feature)];
        if (group_size.size() == 1) {
            ++rep.connected_net_count;
            continue;
        }
        std::size_t main_root = 0, best = 0, best_count = 0;
        for (const auto& [root, n] : group_size) {
            if (n > best) {
                best = n;
                main_root = root;
                best_count = 1;
            } else if (n == best) {
                ++best_count;
            }
        }
        const bool unique_main = best_count == 1;
        for (const PinRef* p : list) {
            if (unique_main && dsu.find(p->feature) == main_root) continue;
            UnconnectedPin u;
            u.ref = p->ref;
            u.pin = p->pin;
            u.net = net_names[static_cast<std::size_t>(net)];
            u.position = p->pos;
            u.message = "Unconnected pin: " + u.ref + " pin " + u.pin + " on net " + u.net + " at " + fmt_pt(u.position);
            rep.unconnected_pins.push_back(std::move(u));
        }
    }
    std::ranges::sort(rep.unconnected_pins, [](const UnconnectedPin& a, const UnconnectedPin& b) {
        return std::tie(a.net, a.ref, a.pin) < std::tie(b.net, b.ref, b.pin);
    });

    // -- 4. Floating ICs: copper pads, none on a net -------------------------------
    // The pin check above only sees pads WITH a net, so an IC whose symbol
    // had no pins (missing .asy) would otherwise pass as "nothing to connect".
    for (const placer::PlacedComponent& c : placed.components) {
        const footprint::MappedComponent& m = c.component;
        const char f0 = m.ref.empty() ? '\0' : static_cast<char>(m.ref.front() | 0x20);  // ASCII lower-case
        if (m.category != spice::ComponentCategory::IC && f0 != 'u' && f0 != 'x') continue;
        const footprint::FootprintDef& fp = c.footprint();
        std::size_t copper = 0, connected = 0;
        for (const footprint::PadDef& pd : fp.pads) {
            if (!pd.plated) continue;
            ++copper;
            if (m.net_of_pad(pd.pin).valid()) ++connected;
        }
        if (copper < 2 || connected > 0) continue;
        FloatingIc fi;
        fi.ref = m.ref;
        fi.footprint_id = fp.id;
        fi.pad_count = copper;
        fi.position = c.origin;
        fi.message = "IC " + m.ref + " has 0 mapped pins (symbol .asy missing or unmapped): " +
                     std::to_string(copper) + " pads of " + fp.id + " carry no net";
        rep.floating_ics.push_back(std::move(fi));
    }
    return rep;
}

}  // namespace pcb::router
