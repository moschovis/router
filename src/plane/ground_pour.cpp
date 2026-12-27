// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file ground_pour.cpp
// @brief Ground pour engine (Phase 4C.1): exact cutouts, conservative raster
//        flood, thermal spokes, connectivity and island pruning.
//
// Algorithm (N raster nodes, G GND pads, C fill components)
//   1. Ground net: exact config name, else "GND" in any case.
//   2. Cutouts (exact shapes, see PourCutout): foreign tracks and pads with
//      pour_clearance; netless pads (keepouts, M3 holes, NPTH) with
//      pour_clearance; GND pads with thermal_gap (the relief's annulus).
//   3. Raster: a node is filled iff its square lies inside the boundary
//      (outline − edge_clearance) and its centre is MORE than
//      keep_away + s·√2/2 from every cutout shape. The half diagonal makes
//      the test conservative: the farthest point of the square is exactly
//      s·√2/2 from its centre, so a filled square never comes closer than
//      keep_away to the obstacle. Each cutout only touches the nodes of its
//      inflated bounding box: O(Σ bbox cells) instead of O(N · cutouts).
//   4. Spokes: per GND pad and cardinal direction, walk the raster nodes on
//      the axis from the far side of the gap outwards (≤ max_spoke_reach)
//      until the first filled node; the spoke runs from the pad edge to that
//      node's centre, so it overlaps a fill square by half a cell (a
//      guaranteed copper joint). The spoke rectangle is then checked against
//      every exact non-gap cutout with keep-away + width/2 and against the
//      boundary; a failing spoke is omitted, the other three stay. If some
//      pads end up with fewer than kMinThermalSpokes firm ones, the pour is
//      generated once more with those pads joined solidly (no gap).
//   5. Components: 4-connected BFS over filled nodes (two squares sharing an
//      edge are one piece of copper; diagonal neighbours touch in a single
//      point only and are NOT a connection). O(N).
//   6. Union-find over {components, GND pads, GND polylines}: spokes join
//      pad ↔ component; a GND polyline joins a component wherever a filled
//      node's centre lies on the track's copper (the square then overlaps
//      it); polylines join pads / each other where their copper overlaps.
//      A component whose set contains no GND pad is an isolated island.
//      Islands (if enabled) and components smaller than min_island_area are
//      erased; spokes landing in erased copper are dropped; connectivity is
//      recomputed on what remains and unreachable GND pads are reported.
//      O(N + G + T² α) for T GND track segments.
#include "plane/ground_pour.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <charconv>
#include <cmath>
#include <numeric>
#include <set>
#include <stdexcept>
#include <utility>

namespace pcb::plane {

namespace {

[[nodiscard]] double point_seg(Point p, Point a, Point b) {
    const double ax = static_cast<double>(a.x), ay = static_cast<double>(a.y);
    const double dx = static_cast<double>(b.x) - ax, dy = static_cast<double>(b.y) - ay;
    const double px = static_cast<double>(p.x) - ax, py = static_cast<double>(p.y) - ay;
    const double l2 = dx * dx + dy * dy;
    const double t = l2 == 0 ? 0.0 : std::clamp((px * dx + py * dy) / l2, 0.0, 1.0);
    return std::hypot(px - t * dx, py - t * dy);
}

[[nodiscard]] int orient(Point a, Point b, Point c) {
    const Wide v = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
    return (v > 0) - (v < 0);
}

/// Distance between segments (0 if they properly cross). O(1).
[[nodiscard]] double seg_seg(Point a, Point b, Point c, Point d) {
    if (orient(a, b, c) * orient(a, b, d) < 0 && orient(c, d, a) * orient(c, d, b) < 0) return 0.0;
    return std::min({point_seg(a, c, d), point_seg(b, c, d), point_seg(c, a, b), point_seg(d, a, b)});
}

[[nodiscard]] double point_box(Point p, const Box& r) {
    const double dx = static_cast<double>(std::max({r.min.x - p.x, Coord{0}, p.x - r.max.x}));
    const double dy = static_cast<double>(std::max({r.min.y - p.y, Coord{0}, p.y - r.max.y}));
    return std::hypot(dx, dy);
}

/// Segment ↔ rectangle distance (0 if they intersect). O(1).
[[nodiscard]] double seg_box(Point a, Point b, const Box& r) {
    if (r.contains(a) || r.contains(b)) return 0.0;
    const std::array<Point, 4> c{r.min, Point{r.max.x, r.min.y}, r.max, Point{r.min.x, r.max.y}};
    double d = 1e300;
    for (int i = 0; i < 4; ++i) d = std::min(d, seg_seg(a, b, c[i], c[(i + 1) % 4]));
    return d;
}

/// Segment ↔ cutout shape distance. O(1).
[[nodiscard]] double seg_shape(Point a, Point b, const PourCutout& c) {
    if (c.rect) return seg_box(a, b, *c.rect);
    return std::max(0.0, seg_seg(a, b, c.a, c.b) - static_cast<double>(c.radius_nm));
}

[[nodiscard]] Box shape_bbox(const PourCutout& c) {
    if (c.rect) return *c.rect;
    return Box::from_corners(c.a, c.b).inflated(c.radius_nm);
}

[[nodiscard]] PourCutout from_pad(const Pad& p, CutoutKind kind, Coord keep) {
    PourCutout c;
    c.kind = kind;
    c.owner = p.pin.component + "-" + p.pin.name;
    c.a = c.b = p.position;
    c.keep_away_nm = keep;
    if (const Disk* d = std::get_if<Disk>(&p.shape)) {
        c.a = c.b = d->center;
        c.radius_nm = d->radius;
    } else {
        c.rect = std::get<Box>(p.shape);
    }
    return c;
}

[[nodiscard]] bool iequals(std::string_view x, std::string_view y) {
    return x.size() == y.size() && std::equal(x.begin(), x.end(), y.begin(), [](char p, char q) {
               return std::tolower(static_cast<unsigned char>(p)) == std::tolower(static_cast<unsigned char>(q));
           });
}

[[nodiscard]] std::optional<NetId> ground_net(const Board& board, const PourConfig& cfg) {
    if (auto n = board.find_net(cfg.ground_net_name)) return n;
    for (const Net& n : board.nets())
        if (iequals(n.name(), cfg.ground_net_name) || iequals(n.name(), "GND"))
            return n.id();
    return std::nullopt;
}

/// Minimal union-find with path halving.
struct Dsu {
    std::vector<std::size_t> p;
    explicit Dsu(std::size_t n) : p(n) { std::iota(p.begin(), p.end(), std::size_t{0}); }
    std::size_t find(std::size_t x) {
        while (p[x] != x) x = p[x] = p[p[x]];
        return x;
    }
    void unite(std::size_t a, std::size_t b) { p[find(a)] = find(b); }
};

struct Seg { Point a, b; std::size_t poly; };

/// @brief The algorithm of the file header for a given set of solid pads.
/// @param solid Indices (among the GND pads, in board order) without relief.
[[nodiscard]] GroundPourResult pour(const Board& board, std::span<const router::RoutePath> tracks,
                                    const footprint::DesignRules& rules, const PourConfig& config,
                                    const std::set<std::size_t>& solid);

}  // namespace

double PourCutout::distance(Point p) const noexcept {
    if (rect) return point_box(p, *rect);
    return std::max(0.0, point_seg(p, a, b) - static_cast<double>(radius_nm));
}

GroundPourResult GroundPourEngine::generate(const Board& board, const footprint::DesignRules& rules,
                                            const PourConfig& config) {
    return generate(board, std::span<const router::RoutePath>{}, rules, config);
}

GroundPourResult GroundPourEngine::generate(const Board& board, std::span<const router::RoutePath> tracks,
                                            const footprint::DesignRules& rules, const PourConfig& config) {
    if (config.grid_step_nm <= 0) throw std::invalid_argument("GroundPourEngine: grid step must be positive");
    GroundPourResult out = pour(board, tracks, rules, config, {});
    std::set<std::size_t> starved;
    for (std::size_t g = 0; g < out.thermal_pads.size(); ++g)
        if (static_cast<std::size_t>(std::ranges::count_if(out.thermal_pads[g].spokes, &ThermalSpoke::firm)) < kMinThermalSpokes)
            starved.insert(g);
    return starved.empty() ? out : pour(board, tracks, rules, config, starved);
}

namespace {

GroundPourResult pour(const Board& board, std::span<const router::RoutePath> tracks,
                      const footprint::DesignRules& rules, const PourConfig& config,
                      const std::set<std::size_t>& solid) {
    GroundPourResult out;
    // 1. Ground net.
    const std::optional<NetId> gnd = ground_net(board, config);
    if (!gnd) return out;
    out.has_ground_net = true;
    out.ground_net_id = static_cast<std::int64_t>(gnd->index());
    out.ground_net_name = std::string{board.net(*gnd).name()};

    const LayerId layer{0};  // single-sided: the pour lies on B.Cu, the board's only copper layer
    const Coord half_w = (rules.track_width + 1) / 2;  // rounded up: never under-estimate copper
    const bool reliefs = config.generate_thermal_reliefs;
    const auto has_relief = [&](std::size_t g) { return reliefs && !solid.contains(g); };

    // 2. Cutouts and GND copper.
    std::vector<const Pad*> gnd_pads;
    for (const Pad& p : board.pads()) {
        const bool keepout = !p.net.valid();  // keepouts, M3 holes, NPTH: mechanical obstacles
        if (!keepout && !p.on_layer(layer)) continue;
        if (keepout) out.cutouts.push_back(from_pad(p, CutoutKind::Keepout, rules.pour_clearance));
        else if (p.net == *gnd) {
            gnd_pads.push_back(&p);
            if (has_relief(gnd_pads.size() - 1)) out.cutouts.push_back(from_pad(p, CutoutKind::ThermalGap, rules.thermal_gap));
        } else out.cutouts.push_back(from_pad(p, CutoutKind::Pad, rules.pour_clearance));
    }
    std::vector<Seg> gnd_segs;
    std::size_t gnd_polys = 0;
    for (const router::RoutePath& r : tracks) {
        const bool is_gnd = board.find_net(r.net_name) == gnd;
        for (const router::TrackPolyline& t : r.tracks) {
            if (t.layer != layer) continue;
            for (std::size_t i = 1; i < t.points.size(); ++i) {
                if (is_gnd) {
                    gnd_segs.push_back({t.points[i - 1], t.points[i], gnd_polys});
                    continue;
                }
                PourCutout c;
                c.kind = CutoutKind::Track;
                c.owner = "net " + r.net_name;
                c.a = t.points[i - 1];
                c.b = t.points[i];
                c.radius_nm = half_w;
                c.keep_away_nm = rules.pour_clearance;
                out.cutouts.push_back(std::move(c));
            }
            if (is_gnd) ++gnd_polys;
        }
    }

    // 3. Raster.
    const Coord s = config.grid_step_nm;
    const double hd = static_cast<double>(s) * std::sqrt(0.5);  // half diagonal of a square
    const Box& o = board.outline();
    out.boundary_nm = o.inflated(-rules.edge_clearance);
    PourRaster& R = out.raster;
    R.origin = o.min;
    R.step = s;
    R.nx = static_cast<int>(o.width() / s) + 1;
    R.ny = static_cast<int>(o.height() / s) + 1;
    R.fill.assign(static_cast<std::size_t>(R.nx) * R.ny, 0);
    const auto idx = [&](int i, int j) { return static_cast<std::size_t>(j) * R.nx + i; };
    const Coord half_s = (s + 1) / 2;  // rounded up: the square must lie inside the boundary
    for (int j = 0; j < R.ny; ++j)
        for (int i = 0; i < R.nx; ++i) {
            const Point n = R.node(i, j);
            const Box& b = out.boundary_nm;
            if (n.x - half_s >= b.min.x && n.x + half_s <= b.max.x && n.y - half_s >= b.min.y && n.y + half_s <= b.max.y)
                R.fill[idx(i, j)] = 1;
        }
    const auto node_range = [&](const Box& bb, int& i0, int& i1, int& j0, int& j1) {
        i0 = std::max(0, static_cast<int>(floor_div(bb.min.x - R.origin.x, s)));
        j0 = std::max(0, static_cast<int>(floor_div(bb.min.y - R.origin.y, s)));
        i1 = std::min(R.nx - 1, static_cast<int>(ceil_div(bb.max.x - R.origin.x, s)));
        j1 = std::min(R.ny - 1, static_cast<int>(ceil_div(bb.max.y - R.origin.y, s)));
    };
    for (const PourCutout& c : out.cutouts) {
        const double reach = static_cast<double>(c.keep_away_nm) + hd;
        int i0, i1, j0, j1;
        node_range(shape_bbox(c).inflated(c.keep_away_nm + static_cast<Coord>(std::ceil(hd))), i0, i1, j0, j1);
        for (int j = j0; j <= j1; ++j)
            for (int i = i0; i <= i1; ++i)
                if (c.distance(R.node(i, j)) <= reach) R.fill[idx(i, j)] = 0;
    }

    // 4. Thermal spokes.
    struct PendingSpoke { std::size_t pad; ThermalSpoke spoke; std::size_t node; };
    std::vector<PendingSpoke> spokes;
    const Coord spoke_half = (rules.thermal_spoke_width + 1) / 2;
    for (std::size_t g = 0; g < gnd_pads.size(); ++g) {
        if (!has_relief(g)) continue;
        const Pad& p = *gnd_pads[g];
        const Point c = p.position;
        const Disk* disk = std::get_if<Disk>(&p.shape);
        const Box pb = p.bbox();
        static constexpr std::array<std::pair<int, int>, 4> kDirs{{{1, 0}, {0, 1}, {-1, 0}, {0, -1}}};
        for (int k = 0; k < 4; ++k) {
            const auto [dx, dy] = kDirs[static_cast<std::size_t>(k)];
            // Copper extent of the pad along the axis.
            const Coord e = disk ? disk->radius
                                 : (dx > 0 ? pb.max.x - c.x : dx < 0 ? c.x - pb.min.x : dy > 0 ? pb.max.y - c.y : c.y - pb.min.y);
            const Point start{c.x + dx * e, c.y + dy * e};
            // Raster line of the axis: the node row/column nearest the centre.
            // |offset| ≤ s/2 < spoke width/2, so that square overlaps the spoke.
            const bool horiz = dx != 0;
            const Coord perp_rel = horiz ? c.y - R.origin.y : c.x - R.origin.x;
            const int perp = static_cast<int>(floor_div(perp_rel + s / 2, s));
            const Coord along0 = horiz ? c.x - R.origin.x : c.y - R.origin.y;
            const Coord lo = e + rules.thermal_gap, hi = lo + config.max_spoke_reach_nm;
            std::optional<std::pair<int, Coord>> hit;  // node index along the axis, distance from centre
            const int sgn = horiz ? dx : dy;
            for (int q = static_cast<int>(sgn > 0 ? ceil_div(along0 + lo, s) : floor_div(along0 - lo, s));; q += sgn) {
                const Coord dist = sgn * (q * s - along0);
                if (dist > hi || q < 0 || q >= (horiz ? R.nx : R.ny)) break;
                const int i = horiz ? q : perp, j = horiz ? perp : q;
                if (R.at(i, j)) { hit = {{q, dist}}; break; }
            }
            if (!hit) continue;  // no pour within reach: omit the spoke
            const Point end{c.x + dx * hit->second, c.y + dy * hit->second};
            // Exact validation against foreign copper, keepouts and the boundary.
            bool ok = out.boundary_nm.contains(start) && out.boundary_nm.contains(end);
            const Box sb = Box::from_corners(start, end).inflated(spoke_half);
            ok = ok && out.boundary_nm.contains(sb.min) && out.boundary_nm.contains(sb.max);
            for (const PourCutout& cut : out.cutouts) {
                if (!ok) break;
                if (cut.kind == CutoutKind::ThermalGap) continue;  // same net
                ok = seg_shape(start, end, cut) >= static_cast<double>(spoke_half + cut.keep_away_nm);
            }
            if (!ok) continue;  // this spoke would violate a clearance: omit it, keep the others
            const int i = horiz ? hit->first : perp, j = horiz ? perp : hit->first;
            // Firm: a patch of pour one spoke wide and deep behind the landing node.
            bool firm = true;
            const int side = static_cast<int>(ceil_div(spoke_half, s)), deep = static_cast<int>(ceil_div(rules.thermal_spoke_width, s));
            for (int u = 0; u <= deep; ++u)
                for (int v = -side; v <= side; ++v) firm = firm && R.at(i + dx * u + dy * v, j + dy * u + dx * v);
            spokes.push_back({g, ThermalSpoke{start, end, rules.thermal_spoke_width, 90 * k, firm}, idx(i, j)});
        }
    }

    // 5. Components.
    std::vector<int> comp(R.fill.size(), -1);
    std::vector<std::int64_t> comp_size;
    {
        std::vector<std::size_t> stack;
        for (std::size_t n0 = 0; n0 < R.fill.size(); ++n0) {
            if (!R.fill[n0] || comp[n0] >= 0) continue;
            const int id = static_cast<int>(comp_size.size());
            comp_size.push_back(0);
            comp[n0] = id;
            stack.push_back(n0);
            while (!stack.empty()) {
                const std::size_t n = stack.back();
                stack.pop_back();
                ++comp_size.back();
                const int i = static_cast<int>(n % R.nx), j = static_cast<int>(n / R.nx);
                for (const auto& [di, dj] : {std::pair{1, 0}, std::pair{-1, 0}, std::pair{0, 1}, std::pair{0, -1}}) {
                    if (!R.at(i + di, j + dj)) continue;
                    const std::size_t m = idx(i + di, j + dj);
                    if (comp[m] < 0) { comp[m] = id; stack.push_back(m); }
                }
            }
        }
    }
    const std::size_t C = comp_size.size(), G = gnd_pads.size();

    // 6. Connectivity over the surviving components (alive[c]).
    std::vector<char> alive(C, 1);
    const auto connect = [&](Dsu& d) {
        for (const PendingSpoke& sp : spokes)
            if (alive[static_cast<std::size_t>(comp[sp.node])]) d.unite(C + sp.pad, static_cast<std::size_t>(comp[sp.node]));
        for (std::size_t g = 0; g < G; ++g)
            if (!has_relief(g)) {  // solid connection: fill squares centred inside the pad copper
                const PourCutout pc = from_pad(*gnd_pads[g], CutoutKind::Pad, 0);
                int i0, i1, j0, j1;
                node_range(shape_bbox(pc).inflated(s), i0, i1, j0, j1);
                for (int j = j0; j <= j1; ++j)
                    for (int i = i0; i <= i1; ++i)
                        if (R.at(i, j) && alive[static_cast<std::size_t>(comp[idx(i, j)])] && pc.distance(R.node(i, j)) <= 0)
                            d.unite(C + g, static_cast<std::size_t>(comp[idx(i, j)]));
            }
        const double hw = static_cast<double>(half_w);
        for (const Seg& sg : gnd_segs) {
            const std::size_t poly = C + G + sg.poly;
            int i0, i1, j0, j1;
            node_range(Box::from_corners(sg.a, sg.b).inflated(half_w), i0, i1, j0, j1);
            for (int j = j0; j <= j1; ++j)
                for (int i = i0; i <= i1; ++i)
                    if (R.at(i, j) && alive[static_cast<std::size_t>(comp[idx(i, j)])] &&
                        point_seg(R.node(i, j), sg.a, sg.b) <= hw)
                        d.unite(poly, static_cast<std::size_t>(comp[idx(i, j)]));
            for (std::size_t g = 0; g < G; ++g)
                if (seg_shape(sg.a, sg.b, from_pad(*gnd_pads[g], CutoutKind::Pad, 0)) <= hw) d.unite(poly, C + g);
        }
        for (std::size_t x = 0; x < gnd_segs.size(); ++x)
            for (std::size_t y = x + 1; y < gnd_segs.size(); ++y)
                if (gnd_segs[x].poly != gnd_segs[y].poly &&
                    seg_seg(gnd_segs[x].a, gnd_segs[x].b, gnd_segs[y].a, gnd_segs[y].b) <= 2 * hw)
                    d.unite(C + G + gnd_segs[x].poly, C + G + gnd_segs[y].poly);
    };
    {
        Dsu d(C + G + gnd_polys);
        connect(d);
        std::vector<char> root_has_pad(C + G + gnd_polys, 0);
        for (std::size_t g = 0; g < G; ++g) root_has_pad[d.find(C + g)] = 1;
        const Wide cell = Wide{s} * s;
        for (std::size_t c = 0; c < C; ++c) {
            if (!root_has_pad[d.find(c)]) {  // floating antenna
                if (config.remove_isolated_islands) { alive[c] = 0; ++out.isolated_islands_removed; continue; }
            }
            if (comp_size[c] * cell < config.min_island_area_nm2) { alive[c] = 0; ++out.small_regions_removed; }
        }
    }
    for (std::size_t n = 0; n < R.fill.size(); ++n)
        if (R.fill[n] && !alive[static_cast<std::size_t>(comp[n])]) R.fill[n] = 0;

    Dsu d(C + G + gnd_polys);
    connect(d);
    std::vector<char> root_has_pour(C + G + gnd_polys, 0);
    for (std::size_t c = 0; c < C; ++c)
        if (alive[c]) {
            root_has_pour[d.find(c)] = 1;
            out.total_pour_area_nm2 += comp_size[c] * Wide{s} * s;
        }

    // Report.
    for (std::size_t g = 0; g < G; ++g) {
        const Pad& p = *gnd_pads[g];
        const std::string name = p.pin.component + "-" + p.pin.name;
        if (!root_has_pour[d.find(C + g)]) out.disconnected_gnd_pad_names.push_back(name);
        if (!reliefs) continue;
        ThermalReliefPad t;
        t.component_ref = p.pin.component;
        int pin = -1;
        const auto [ptr, ec] = std::from_chars(p.pin.name.data(), p.pin.name.data() + p.pin.name.size(), pin);
        t.pin_number = (ec == std::errc{} && ptr == p.pin.name.data() + p.pin.name.size()) ? pin : -1;
        t.center_nm = p.position;
        t.drill_diameter_nm = p.drill;
        const Box pb = p.bbox();
        t.pad_diameter_nm = std::max(pb.width(), pb.height());
        t.gap_nm = rules.thermal_gap;
        t.spoke_width_nm = rules.thermal_spoke_width;
        t.solid = !has_relief(g);
        for (const PendingSpoke& sp : spokes)
            if (sp.pad == g && alive[static_cast<std::size_t>(comp[sp.node])]) t.spokes.push_back(sp.spoke);
        if (!t.spokes.empty()) ++out.thermal_pad_count;
        out.thermal_pads.push_back(std::move(t));
    }
    std::ranges::sort(out.disconnected_gnd_pad_names);
    out.disconnected_gnd_pad_count = static_cast<int>(out.disconnected_gnd_pad_names.size());
    return out;
}

}  // namespace

}  // namespace pcb::plane
