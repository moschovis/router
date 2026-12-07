// Tests για A* και PathFinder.
#include "grid/grid_builder.hpp"
#include "router/astar.hpp"
#include "router/optimizer.hpp"
#include "router/pathfinder.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <new>
#include <unordered_map>
#include <unordered_set>
#include <vector>

using namespace pcb;
using namespace pcb::grid;
using namespace pcb::router;


// Μετρητής δεσμεύσεων: ελέγχει ότι το A* δεν δεσμεύει μνήμη μετά το warm-up.
static std::size_t g_allocs = 0;
void* operator new(std::size_t n) {
    ++g_allocs;
    if (void* p = std::malloc(n ? n : 1)) return p;
    throw std::bad_alloc{};
}
void operator delete(void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }

static int failures = 0;
#define CHECK(cond)                                                              \
    do {                                                                         \
        if (!(cond)) { std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); ++failures; } \
    } while (0)

// Board 10 × 8 mm, 2 layers, βήμα 0.1 mm → grid 101 × 81 × 2.
static Board make_board() {
    Board b{Box::from_corners({0, 0}, {mm(10), mm(8)})};
    b.add_layer("F.Cu");
    b.add_layer("B.Cu");
    return b;
}

static PadId smd(Board& b, NetId n, const char* comp, const char* pin, double x, double y,
                 double w = 1.0, double h = 1.0) {
    const Point c{mm(x), mm(y)};
    return b.add_pad({.pin = {comp, pin}, .position = c, .shape = Box::centered(c, mm(w), mm(h)),
                      .layers = LayerMask::single(LayerId{0}), .net = n});
}

// Νόμιμο βήμα: ορθογώνιο/διαγώνιο στο ίδιο layer ή via στο ίδιο (x, y).
static bool legal_step(const Grid3D& g, CellIndex a, CellIndex b) {
    const GridPos p = g.pos(a), q = g.pos(b);
    const int dx = std::abs(p.x - q.x), dy = std::abs(p.y - q.y);
    const int dz = std::abs(int(p.layer.index()) - int(q.layer.index()));
    if (dz == 0) return (dx + dy == 1) || (dx == 1 && dy == 1);
    return dz == 1 && dx == 0 && dy == 0;
}

// Η διαδρομή είναι συνεχής, περάσιμη και συνδέει όλα τα pads του net.
static void check_route(const Board& b, const RoutingGrid& rg, const NetRoute& r) {
    CHECK(r.routed);
    std::unordered_map<std::uint32_t, std::vector<std::uint32_t>> adj;
    for (const auto& seg : r.segments) {
        CHECK(!seg.empty());
        for (std::size_t k = 0; k < seg.size(); ++k) {
            CHECK(rg.grid.at(seg[k]).passable_for(r.net));
            if (k == 0) continue;
            CHECK(legal_step(rg.grid, seg[k - 1], seg[k]));
            adj[seg[k - 1].value()].push_back(seg[k].value());
            adj[seg[k].value()].push_back(seg[k - 1].value());
        }
    }
    const auto pads = b.net(r.net).pads();
    std::unordered_set<std::uint32_t> seen{rg.pad_access[pads[0].index()].value()};
    std::vector<std::uint32_t> stack(seen.begin(), seen.end());
    while (!stack.empty()) {
        const std::uint32_t c = stack.back();
        stack.pop_back();
        for (const std::uint32_t n : adj[c])
            if (seen.insert(n).second) stack.push_back(n);
    }
    for (const PadId p : pads) CHECK(seen.count(rg.pad_access[p.index()].value()) == 1);
}


// Κόμβοι διαφορετικών nets στο ίδιο layer απέχουν τουλάχιστον όσο ορίζουν οι
// κανόνες (track–track, track–via, via–via). Επιστρέφει τις παραβιάσεις.
static std::size_t node_clearance_violations(const RoutingGrid& rg, const Occupancy& occ,
                                              const RouteResult& res) {
    const auto& rad = occ.radii();
    std::size_t bad = 0;
    for (std::size_t i = 0; i < res.routes.size(); ++i)
        for (std::size_t j = i + 1; j < res.routes.size(); ++j) {
            const NetRoute& A = res.routes[i];
            const NetRoute& B = res.routes[j];
            for (const CellIndex a : A.cells)
                for (const CellIndex b : B.cells) {
                    const GridPos pa = rg.grid.pos(a), pb = rg.grid.pos(b);
                    if (pa.layer != pb.layer) continue;
                    const bool va = std::binary_search(A.via_cells.begin(), A.via_cells.end(), a);
                    const bool vb = std::binary_search(B.via_cells.begin(), B.via_cells.end(), b);
                    const Coord need = va && vb ? rad.via_via : (va || vb ? rad.track_via : rad.track_track);
                    const Point qa = rg.xf.to_nm(pa), qb = rg.xf.to_nm(pb);
                    if (dist2(qa, qb) < Wide{need} * need) ++bad;
                }
        }
    return bad;
}

// 1. 2-pin trace: ευθεία + διαγώνιες, ελάχιστο πλήθος βημάτων (octile).
static void test_two_pin() {
    Board b = make_board();
    const NetId n = b.add_net("N1");
    smd(b, n, "R1", "1", 2.0, 2.0);
    smd(b, n, "R2", "1", 6.0, 5.0);
    RoutingGrid rg = GridBuilder{b}.build();
    PathFinder pf{b, rg};
    const RouteResult res = pf.run();

    CHECK(res.success() && res.iterations == 1);
    CHECK(res.routes.size() == 1);
    check_route(b, rg, res.routes[0]);
    CHECK(res.routes[0].segments.size() == 1);
    // (20,20) → (60,50): max(40, 30) = 40 βήματα → 41 κελιά, όλα στο layer 0.
    CHECK(res.routes[0].segments[0].size() == 41);
    CHECK(res.routes[0].vias == 0);
}

// 2. 3-pin trace: multi-source επέκταση του δέντρου.
static void test_three_pin() {
    Board b = make_board();
    const NetId n = b.add_net("N1");
    smd(b, n, "U1", "1", 2.0, 2.0);
    smd(b, n, "U1", "2", 8.0, 2.0);
    smd(b, n, "U1", "3", 5.0, 6.0);
    RoutingGrid rg = GridBuilder{b}.build();
    PathFinder pf{b, rg};
    const RouteResult res = pf.run();

    CHECK(res.success());
    CHECK(res.routes.size() == 1 && res.routes[0].segments.size() == 2);
    check_route(b, rg, res.routes[0]);
    // Το 3ο pin συνδέεται στο πλησιέστερο σημείο του δέντρου, όχι σε pad: το
    // δέντρο είναι φθηνότερο από δύο ανεξάρτητες συνδέσεις από το pin 1.
    std::size_t total = 0;
    for (const auto& s : res.routes[0].segments) total += s.size() - 1;
    CHECK(total < 60 + 50);
}

// 3. Δύο nets που διασταυρώνονται: το ένα πρέπει να κάνει via hop στο B.Cu.
//    Τα pads ακουμπούν στις άκρες του board, άρα κανένα δεν περνά "γύρω" στο F.Cu.
static void test_crossing_via() {
    Board b = make_board();
    const NetId a = b.add_net("A"), c = b.add_net("B");
    smd(b, a, "J1", "1", 0.8, 4.0);
    smd(b, a, "J2", "1", 9.2, 4.0);
    smd(b, c, "J3", "1", 5.0, 0.8);
    smd(b, c, "J4", "1", 5.0, 7.2);
    RoutingGrid rg = GridBuilder{b}.build();
    PathFinder pf{b, rg};
    const RouteResult res = pf.run();

    CHECK(res.success());
    CHECK(res.conflicts == 0 && res.iterations > 1);  // χρειάστηκε negotiation
    CHECK(res.routes.size() == 2);
    std::size_t vias = 0;
    for (const NetRoute& r : res.routes) {
        check_route(b, rg, r);
        vias += r.vias;
    }
    CHECK(vias >= 2);  // κάτω από το άλλο net και πίσω
    for (std::uint32_t i = 0; i < rg.grid.size(); ++i) CHECK(pf.usage(CellIndex{i}) <= 1);

    // Κανένα κοινό κελί και κανένα via σε ViaForbidden κελί.
    std::unordered_set<std::uint32_t> cells_a;
    for (const CellIndex x : res.routes[0].cells) cells_a.insert(x.value());
    for (const CellIndex x : res.routes[1].cells) CHECK(cells_a.count(x.value()) == 0);
    for (const NetRoute& r : res.routes)
        for (const auto& seg : r.segments)
            for (std::size_t k = 1; k < seg.size(); ++k)
                if (rg.grid.pos(seg[k]).layer != rg.grid.pos(seg[k - 1]).layer) {
                    CHECK(!rg.grid.at(seg[k]).has(CellFlag::ViaForbidden));
                    CHECK(!rg.grid.at(seg[k - 1]).has(CellFlag::ViaForbidden));
                }

    // Clearance (όχι μόνο κοινά κελιά): track–track ≥ 0.45 mm, track–via ≥ 0.625 mm.
    CHECK(node_clearance_violations(rg, pf.occupancy(), res) == 0);

    // Ο optimizer κρατά το clearance και τη συνδεσιμότητα.
    RouteResult opt = res;
    const OptimizerStats st = optimize_routes(rg, pf.occupancy(), opt);
    CHECK(st.cost_after <= st.cost_before && st.vias_after <= st.vias_before);
    CHECK(node_clearance_violations(rg, pf.occupancy(), opt) == 0);
    for (const NetRoute& r : opt.routes) check_route(b, rg, r);
}

// 3b. Δύο nets περνούν από τον ίδιο στενό διάδρομο (0.8 mm, ανάμεσα σε δύο
//     through-hole "τοίχους" χωρίς net που φτάνουν ως τις άκρες, σε όλα τα layers).
//     Χωρίς clearance θα έμεναν σε απόσταση 0.4 mm. Πρέπει να απέχουν ≥ w + c.
static void test_parallel_clearance() {
    Board b = make_board();
    const NetId a = b.add_net("A"), c = b.add_net("B");
    const auto wall = [&](const char* name, double y, double h) {
        const Point ctr{mm(5), mm(y)};
        b.add_pad({.pin = {name, "1"}, .position = ctr, .shape = Box::centered(ctr, mm(1), mm(h)),
                   .layers = LayerMask::first_n(2)});
    };
    wall("W1", 1.6, 3.2);  // y 0 … 3.2   → ελεύθεροι κόμβοι από y = 3.6
    wall("W2", 6.4, 3.2);  // y 4.8 … 8.0 → ελεύθεροι κόμβοι έως y = 4.4
    smd(b, a, "J1", "1", 1.0, 3.8, 0.3, 0.3);
    smd(b, a, "J2", "1", 9.0, 3.8, 0.3, 0.3);
    smd(b, c, "J3", "1", 2.0, 4.2, 0.3, 0.3);
    smd(b, c, "J4", "1", 8.0, 4.2, 0.3, 0.3);
    RoutingGrid rg = GridBuilder{b}.build();
    PathFinder pf{b, rg};
    const RouteResult res = pf.run();
    CHECK(res.success());
    for (const NetRoute& r : res.routes) check_route(b, rg, r);
    CHECK(pf.occupancy().radii().track_track == mm(0.45));
    CHECK(node_clearance_violations(rg, pf.occupancy(), res) == 0);

    // Και τα δύο περνούν από τη στήλη x = 5 (μέσα στον διάδρομο).
    for (const NetRoute& r : res.routes) {
        bool through = false;
        for (const CellIndex x : r.cells) through |= rg.grid.pos(x).x == 50;
        CHECK(through);
    }
}

// Optimizer: staircase → διαγώνιος, περιττό ζεύγος vias, 90° γωνία με εμπόδιο.
static void test_optimizer() {
    Board b = make_board();
    const NetId n = b.add_net("N");
    RoutingGrid rg = GridBuilder{b}.build();
    const auto C = [&](int x, int y, int z) { return rg.grid.index({x, y, LayerId::from_index(std::size_t(z))}); };

    // (α) staircase →↑→↑… από (20,20) έως (30,30) με μια άσκοπη βουτιά στο B.Cu.
    NetRoute r;
    r.net = n;
    r.routed = true;
    std::vector<CellIndex> seg{C(20, 20, 0)};
    for (int k = 0; k < 10; ++k) {
        const GridPos p = rg.grid.pos(seg.back());
        seg.push_back(C(p.x + 1, p.y, 0));
        if (k == 4) { seg.push_back(C(p.x + 1, p.y, 1)); seg.push_back(C(p.x + 1, p.y + 1, 1));
                      seg.push_back(C(p.x + 1, p.y + 1, 0)); continue; }
        seg.push_back(C(p.x + 1, p.y + 1, 0));
    }
    CHECK(rg.grid.pos(seg.back()) == (GridPos{30, 30, LayerId{0}}));
    r.segments.push_back(seg);
    finalize_route(rg.grid, r);
    CHECK(r.vias == 2);

    RouteResult res;
    res.routes.push_back(r);
    Occupancy occ{b, rg.grid, rg.xf.step()};
    occ.add(res.routes[0], +1);
    const OptimizerStats st = optimize_routes(rg, occ, res);
    const auto& out = res.routes[0].segments[0];
    CHECK(out.front() == C(20, 20, 0) && out.back() == C(30, 30, 0));
    CHECK(out.size() == 11);              // 10 διαγώνια βήματα
    CHECK(res.routes[0].vias == 0 && st.vias_before == 2 && st.vias_after == 0);
    CHECK(st.cost_after < st.cost_before);

    // (β) 90° γωνία (20,40) → (30,40) → (30,45) με εμπόδιο στην εσωτερική πλευρά:
    //     δεν χωρά μεγάλο shortcut, αλλά η γωνία γίνεται 45°.
    for (int x = 20; x <= 28; ++x)
        for (int y = 41; y <= 45; ++y) rg.grid.at(C(x, y, 0)).set(CellFlag::Obstacle);
    NetRoute L;
    L.net = n;
    L.routed = true;
    std::vector<CellIndex> ls;
    for (int x = 20; x <= 30; ++x) ls.push_back(C(x, 40, 0));
    for (int y = 41; y <= 45; ++y) ls.push_back(C(30, y, 0));
    L.segments.push_back(ls);
    finalize_route(rg.grid, L);
    RouteResult res2;
    res2.routes.push_back(L);
    Occupancy occ2{b, rg.grid, rg.xf.step()};
    occ2.add(res2.routes[0], +1);
    const OptimizerStats st2 = optimize_routes(rg, occ2, res2);
    const auto& o2 = res2.routes[0].segments[0];
    CHECK(o2.front() == C(20, 40, 0) && o2.back() == C(30, 45, 0));
    CHECK(st2.cost_after < st2.cost_before);
    bool right_angle = false;
    for (std::size_t k = 1; k + 1 < o2.size(); ++k) {
        const GridPos p = rg.grid.pos(o2[k - 1]), q = rg.grid.pos(o2[k]), t = rg.grid.pos(o2[k + 1]);
        const int d1x = q.x - p.x, d1y = q.y - p.y, d2x = t.x - q.x, d2y = t.y - q.y;
        if (d1x * d2x + d1y * d2y == 0) right_angle = true;
        CHECK(rg.grid.at(o2[k]).passable_for(n));
        CHECK(legal_step(rg.grid, o2[k - 1], o2[k]));
    }
    CHECK(!right_angle);
}

// 4. A*: corner cutting, μη προσβάσιμο target, σταθερή χωρητικότητα heap.
static void test_astar_basics() {
    Grid3D g{5, 5, 1};
    const auto at = [&](int x, int y) { return g.index({x, y, LayerId{0}}); };
    AStar astar{g};
    std::vector<CellIndex> path;

    // Εμπόδια στο (1,0) και (0,1): η διαγώνιος (0,0)→(1,1) κόβει γωνία, απαγορεύεται.
    g.at(at(1, 0)).set(CellFlag::Obstacle);
    g.at(at(0, 1)).set(CellFlag::Obstacle);
    const CellIndex s[] = {at(0, 0)}, t[] = {at(4, 4)};
    CHECK(!astar.search(NetId{0}, s, t, path) && path.empty());

    g.at(at(0, 1)).clear(CellFlag::Obstacle);
    CHECK(astar.search(NetId{0}, s, t, path) == at(4, 4));
    CHECK(path.front() == at(0, 0) && path.back() == at(4, 4));
    CHECK(path[1] == at(0, 1));  // όχι διαγώνια στο (1,1)

    const std::size_t cap = astar.heap_capacity();
    for (int i = 0; i < 100; ++i) (void)astar.search(NetId{0}, s, t, path);
    CHECK(astar.heap_capacity() == cap);
}

// ---------------------------------------------------------------------------
// Edge keepout
// ---------------------------------------------------------------------------

static double seg_dist(double px, double py, double ax, double ay, double bx, double by) {
    const double dx = bx - ax, dy = by - ay, L2 = dx * dx + dy * dy;
    const double t = L2 > 0 ? std::clamp(((px - ax) * dx + (py - ay) * dy) / L2, 0.0, 1.0) : 0.0;
    return std::hypot(ax + t * dx - px, ay + t * dy - py);
}
static double seg_seg_dist(double ax, double ay, double bx, double by, double cx, double cy, double dx, double dy) {
    return std::min({seg_dist(ax, ay, cx, cy, dx, dy), seg_dist(bx, by, cx, cy, dx, dy),
                     seg_dist(cx, cy, ax, ay, bx, by), seg_dist(dx, dy, ax, ay, bx, by)});
}

/// Ελάχιστη απόσταση (nm) των tracks/vias του route από το περίγραμμα. Ελέγχει
/// τα ευθύγραμμα τμήματα ανάμεσα στους κόμβους, όχι μόνο τους κόμβους.
struct EdgeDist { double track = 1e300, via = 1e300; };
static EdgeDist edge_distance(const Board& b, const RoutingGrid& rg, const NetRoute& r) {
    const std::vector<Point> poly = GridBuilder::outline_vertices(b);
    EdgeDist d;
    for (const auto& seg : r.segments)
        for (std::size_t k = 0; k < seg.size(); ++k) {
            const Point p = rg.xf.to_nm(rg.grid.pos(seg[k]));
            const Point q = rg.xf.to_nm(rg.grid.pos(seg[k == 0 ? 0 : k - 1]));
            const bool via = std::binary_search(r.via_cells.begin(), r.via_cells.end(), seg[k]);
            for (std::size_t i = 0; i < poly.size(); ++i) {
                const Point a = poly[i], c = poly[(i + 1) % poly.size()];
                d.track = std::min(d.track, seg_seg_dist(double(q.x), double(q.y), double(p.x), double(p.y),
                                                         double(a.x), double(a.y), double(c.x), double(c.y)));
                if (via) d.via = std::min(d.via, seg_dist(double(p.x), double(p.y), double(a.x), double(a.y),
                                                          double(c.x), double(c.y)));
            }
        }
    return d;
}

// 5. Trace που "αγκαλιάζει" την άκρη: ένας τοίχος χωρίς net αφήνει μόνο ένα
//    στενό πέρασμα δίπλα στην κάτω άκρη. Το track πρέπει να μείνει ≥ edge + w/2.
static void test_edge_hugging() {
    Board b = make_board();
    const NetId n = b.add_net("N");
    // Τοίχος y 1.1 … 8.0 (ακουμπά την πάνω άκρη), σε όλα τα layers. Η ζώνη του
    // φτάνει ως y = 0.775, το edge keepout ως 0.629: μένει μόνο η σειρά y = 0.7 mm.
    const Point wc{mm(5), mm(4.55)};
    b.add_pad({.pin = {"W", "1"}, .position = wc, .shape = Box::centered(wc, mm(1), mm(6.9)),
               .layers = LayerMask::first_n(2)});
    smd(b, n, "J1", "1", 1.5, 2.5, 0.5, 0.5);
    smd(b, n, "J2", "1", 8.5, 2.5, 0.5, 0.5);
    RoutingGrid rg = GridBuilder{b}.build();
    PathFinder pf{b, rg};
    RouteResult res = pf.run();
    CHECK(res.success());
    check_route(b, rg, res.routes[0]);

    const double need_track = double(b.rules().edge_clearance + b.rules().track_width / 2);  // 0.625 mm
    const double need_via = double(b.rules().edge_clearance + b.rules().via_diameter / 2);   // 0.8 mm
    EdgeDist d = edge_distance(b, rg, res.routes[0]);
    CHECK(d.track >= need_track);
    CHECK(d.track < mm(0.75));  // πέρασε πράγματι δίπλα στην άκρη
    CHECK(d.via >= need_via);

    (void)optimize_routes(rg, pf.occupancy(), res);  // και μετά τον optimizer
    check_route(b, rg, res.routes[0]);
    d = edge_distance(b, rg, res.routes[0]);
    CHECK(d.track >= need_track && d.via >= need_via);
}

// 6. L-shaped board: η συντομότερη διαδρομή κόβει την εσωτερική (κοίλη) γωνία.
//    Και τα τμήματα κοντά στην κορυφή πρέπει να κρατούν το περιθώριο.
static void test_concave_outline() {
    Board b;
    b.add_layer("F.Cu");
    b.add_layer("B.Cu");
    b.set_outline_polygon({{0, 0}, {mm(10), 0}, {mm(10), mm(4)}, {mm(4), mm(4)}, {mm(4), mm(8)}, {0, mm(8)}});
    const NetId n = b.add_net("N");
    smd(b, n, "J1", "1", 8.5, 2.0, 0.5, 0.5);
    smd(b, n, "J2", "1", 2.0, 6.5, 0.5, 0.5);
    RoutingGrid rg = GridBuilder{b}.build();
    PathFinder pf{b, rg};
    RouteResult res = pf.run();
    CHECK(res.success());
    check_route(b, rg, res.routes[0]);
    (void)optimize_routes(rg, pf.occupancy(), res);
    check_route(b, rg, res.routes[0]);

    const EdgeDist d = edge_distance(b, rg, res.routes[0]);
    CHECK(d.track >= double(b.rules().edge_clearance + b.rules().track_width / 2));
    CHECK(d.track < mm(0.75));  // περνά δίπλα στη γωνία (4, 4)
    CHECK(d.via >= double(b.rules().edge_clearance + b.rules().via_diameter / 2));
}

// 7. Το εσωτερικό loop του A* δεν δεσμεύει μνήμη (μετά το warm-up), ακόμη και
//    με vias, congestion και πολλές πηγές/targets.
static void test_astar_zero_alloc() {
    Grid3D g{200, 150, 2};
    for (int y = 0; y < 140; ++y) g.at(g.index({100, y, LayerId{0}})).set(CellFlag::Obstacle);  // τοίχος στο F.Cu
    std::vector<std::uint16_t> via_halo(g.size(), 0), track_halo(g.size(), 0);
    for (std::uint32_t i = 0; i < g.size(); i += 7) via_halo[i] = 1;
    for (std::uint32_t i = 0; i < g.size(); i += 5) track_halo[i] = 1;

    SearchCosts costs;
    costs.preferred[0] = Direction::Horizontal;  // και με direction bias
    costs.preferred[1] = Direction::Vertical;
    AStar astar{g, costs};
    astar.set_congestion(track_halo, via_halo, 0.5f);
    std::vector<CellIndex> path;
    const CellIndex src[] = {g.index({5, 5, LayerId{0}}), g.index({5, 100, LayerId{0}})};
    const CellIndex dst[] = {g.index({190, 20, LayerId{0}}), g.index({190, 130, LayerId{1}})};
    CHECK(astar.search(NetId{0}, src, dst, path).valid());  // warm-up: heap/path μεγαλώνουν εδώ
    const std::size_t before = g_allocs;
    std::size_t found = 0;
    for (int i = 0; i < 50; ++i) found += astar.search(NetId{0}, src, dst, path).valid();
    CHECK(found == 50);
    CHECK(g_allocs == before);
    if (g_allocs != before) std::printf("  A* allocated %zu times in 50 searches\n", g_allocs - before);
}

// 7b. Βελτιστότητα του layer-aware heuristic: σε τυχαία grids με εμπόδια,
//     ViaForbidden, direction bias και διάφορα κόστη via, το κόστος της
//     διαδρομής του A* πρέπει να ισούται με αυτό ενός brute-force Dijkstra.
//     Με ζώνες pin escape: το πολύ (wrong_way − 1) · 2r ανά πηγή ακριβότερη.
//     `zone` (W·H, προαιρετικό): κελιά escape, όπου η κίνηση δεν έχει bias.
static double move_cost(const Grid3D& g, const SearchCosts& c, CellIndex a, CellIndex b,
                        const std::vector<char>* zone = nullptr) {
    const GridPos p = g.pos(a), q = g.pos(b);
    if (p.layer != q.layer) return c.via;
    const bool esc = zone && (*zone)[std::size_t(p.y) * g.width() + std::size_t(p.x)];
    const auto mv = esc ? SearchCosts::Moves{c.ortho, c.ortho, c.diag} : c.moves(p.layer.index());
    if (p.x != q.x && p.y != q.y) return mv.d;
    return p.x != q.x ? mv.h : mv.v;
}

static double dijkstra(const Grid3D& g, const SearchCosts& c, std::span<const CellIndex> src,
                       std::span<const CellIndex> dst, const std::vector<char>* zone = nullptr) {
    std::vector<double> dist(g.size(), INFINITY);
    std::vector<char> is_dst(g.size(), 0);
    for (CellIndex t : dst) is_dst[t.index()] = 1;
    using QE = std::pair<double, std::uint32_t>;
    std::vector<QE> pq;
    const auto push = [&](double d, CellIndex i) {
        if (d < dist[i.index()]) { dist[i.index()] = d; pq.push_back({d, i.value()}); std::push_heap(pq.begin(), pq.end(), std::greater<>{}); }
    };
    for (CellIndex s : src) push(0.0, s);
    const auto open = [&](std::int32_t x, std::int32_t y, std::size_t z) {
        return x >= 0 && y >= 0 && x < std::int32_t(g.width()) && y < std::int32_t(g.height()) &&
               g.at(g.index({x, y, LayerId{static_cast<std::uint8_t>(z)}})).passable_for(NetId{0});
    };
    while (!pq.empty()) {
        std::pop_heap(pq.begin(), pq.end(), std::greater<>{});
        const auto [d, ci] = pq.back();
        pq.pop_back();
        const CellIndex cur{ci};
        if (d > dist[ci]) continue;
        if (is_dst[ci]) return d;
        const GridPos p = g.pos(cur);
        const std::size_t z = p.layer.index();
        const auto at = [&](std::int32_t x, std::int32_t y, std::size_t zz) { return g.index({x, y, LayerId{static_cast<std::uint8_t>(zz)}}); };
        for (int dx = -1; dx <= 1; ++dx)
            for (int dy = -1; dy <= 1; ++dy) {
                if (!dx && !dy) continue;
                if (!open(p.x + dx, p.y + dy, z)) continue;
                if (dx && dy && (!c.allow_diagonal || !open(p.x + dx, p.y, z) || !open(p.x, p.y + dy, z))) continue;
                const CellIndex n = at(p.x + dx, p.y + dy, z);
                push(d + move_cost(g, c, cur, n, zone), n);
            }
        for (int dz : {-1, 1}) {
            const auto nz = static_cast<std::int64_t>(z) + dz;
            if (nz < 0 || nz >= std::int64_t(g.layers()) || !open(p.x, p.y, std::size_t(nz))) continue;
            const CellIndex n = at(p.x, p.y, std::size_t(nz));
            if (g.at(cur).has(CellFlag::ViaForbidden) || g.at(n).has(CellFlag::ViaForbidden)) continue;
            push(d + c.via, n);
        }
    }
    return INFINITY;
}

static void test_astar_optimal_with_bias() {
    std::uint32_t seed = 12345;
    const auto rnd = [&](std::uint32_t n) { seed = seed * 1664525u + 1013904223u; return (seed >> 8) % n; };
    std::size_t trials = 0, mismatches = 0, unreachable = 0, esc_trials = 0, esc_optimal = 0;
    double esc_max_gap = 0;
    for (const bool escape : {false, true})
    for (const float ww : {1.0f, 1.25f, 1.5f, 3.0f})
        for (const float via : {0.0f, 5.0f, 20.0f})
            for (const bool diag : {true, false})
                for (int rep = 0; rep < 6; ++rep) {
                    Grid3D g{40, 30, 2};
                    for (std::uint32_t i = 0; i < g.size(); ++i) {
                        const std::uint32_t r = rnd(100);
                        if (r < 22) g.at(CellIndex{i}).set(CellFlag::Obstacle);
                        else if (r < 40) g.at(CellIndex{i}).set(CellFlag::ViaForbidden);
                    }
                    SearchCosts c;
                    c.wrong_way = ww;
                    c.via = via;
                    c.allow_diagonal = diag;
                    c.preferred[0] = Direction::Horizontal;
                    c.preferred[1] = Direction::Vertical;
                    c.escape_radius = 3;
                    const auto free_cell = [&](int layer) {
                        for (;;) {
                            const std::uint32_t z = layer >= 0 ? std::uint32_t(layer) : rnd(2);
                            const CellIndex i = g.index({std::int32_t(rnd(40)), std::int32_t(rnd(30)), LayerId{static_cast<std::uint8_t>(z)}});
                            if (g.at(i).passable_for(NetId{0})) return i;
                        }
                    };
                    // Targets συχνά μόνο σε ένα layer (SMD), πηγές σε οποιοδήποτε.
                    const int tl = rep % 3 == 2 ? -1 : rep % 2;
                    std::vector<CellIndex> src{free_cell(-1)}, dst{free_cell(tl), free_cell(tl)};
                    if (rep % 2) src.push_back(free_cell(-1));

                    AStar astar{g, c};
                    std::vector<char> zone;
                    if (escape) {
                        std::vector<CellIndex> pins = src;
                        pins.insert(pins.end(), dst.begin(), dst.end());
                        astar.set_terminals(pins);
                        zone.assign(std::size_t(g.width()) * g.height(), 0);
                        for (CellIndex t : pins) {
                            const GridPos tp = g.pos(t);
                            for (std::int32_t y = 0; y < std::int32_t(g.height()); ++y)
                                for (std::int32_t x = 0; x < std::int32_t(g.width()); ++x)
                                    if (std::abs(x - tp.x) + std::abs(y - tp.y) <= c.escape_radius)
                                        zone[std::size_t(y) * g.width() + std::size_t(x)] = 1;
                        }
                    }
                    const std::vector<char>* zp = escape ? &zone : nullptr;
                    std::vector<CellIndex> path;
                    const CellIndex found = astar.search(NetId{0}, src, dst, path);
                    const double best = dijkstra(g, c, src, dst, zp);
                    ++trials;
                    if (!found.valid()) {
                        unreachable += std::isinf(best);
                        if (!std::isinf(best)) ++mismatches;
                        continue;
                    }
                    double cost = 0;
                    for (std::size_t k = 1; k < path.size(); ++k) cost += move_cost(g, c, path[k - 1], path[k], zp);
                    if (escape) {
                        // Bounded suboptimality (βλ. astar.hpp): ποτέ φθηνότερο από
                        // το βέλτιστο, ποτέ ακριβότερο από το φράγμα.
                        const double bound = (ww - 1.0) * c.ortho * 2.0 * c.escape_radius * double(src.size());
                        ++esc_trials;
                        esc_optimal += cost <= best + 1e-3;
                        esc_max_gap = std::max(esc_max_gap, cost - best);
                        if (cost < best - 1e-3 || cost > best + bound + 1e-3) {
                            ++mismatches;
                            std::printf("  escape: A* %.4f vs Dijkstra %.4f, bound %.2f\n", cost, best, bound);
                        }
                    } else if (std::fabs(cost - best) > 1e-3 * std::max(1.0, best)) {
                        ++mismatches;
                        std::printf("  A* %.4f vs Dijkstra %.4f (ww %.2f via %.0f diag %d)\n", cost, best, ww, via, diag);
                    }
                }
    std::printf("  A* optimality: %zu trials (%zu unreachable), %zu mismatches; with pin escape %zu/%zu optimal, "
                "max excess %.2f\n", trials, unreachable, mismatches, esc_optimal, esc_trials, esc_max_gap);
    CHECK(mismatches == 0);
    CHECK(unreachable < trials / 2);
}

// 8. Layer direction bias: F.Cu οριζόντιο, B.Cu κάθετο. Ένα μακρύ κάθετο net
//    (28 mm) διασταυρώνεται με ένα οριζόντιο. Με bias το κάθετο net πρέπει να
//    κάνει την κάθετη διαδρομή του στο B.Cu, παρά το κόστος των 2 vias.
struct LayerSteps { std::size_t vertical[2] = {0, 0}, horizontal[2] = {0, 0}; };
static LayerSteps count_steps(const RoutingGrid& rg, const NetRoute& r) {
    LayerSteps s;
    for (const auto& seg : r.segments)
        for (std::size_t k = 1; k < seg.size(); ++k) {
            const GridPos p = rg.grid.pos(seg[k - 1]), q = rg.grid.pos(seg[k]);
            if (p.layer != q.layer) continue;
            const std::size_t z = p.layer.index();
            if (p.x == q.x) ++s.vertical[z];
            else if (p.y == q.y) ++s.horizontal[z];
        }
    return s;
}

static double vertical_share_on_bcu(float wrong_way) {
    Board b{Box::from_corners({0, 0}, {mm(10), mm(30)})};
    b.add_layer("F.Cu", Direction::Horizontal);
    b.add_layer("B.Cu", Direction::Vertical);
    const NetId h = b.add_net("H"), v = b.add_net("V");
    smd(b, h, "J1", "1", 0.8, 15.0);
    smd(b, h, "J2", "1", 9.2, 15.0);
    smd(b, v, "J3", "1", 5.0, 1.0);
    smd(b, v, "J4", "1", 5.0, 29.0);
    RoutingGrid rg = GridBuilder{b}.build();
    PathFinderOptions o;
    o.costs.wrong_way = wrong_way;
    PathFinder pf{b, rg, o};
    RouteResult res = pf.run();
    CHECK(res.success());
    CHECK(node_clearance_violations(rg, pf.occupancy(), res) == 0);
    (void)optimize_routes(rg, pf.occupancy(), res, {.costs = pf.costs()});
    CHECK(node_clearance_violations(rg, pf.occupancy(), res) == 0);
    for (const NetRoute& r : res.routes) check_route(b, rg, r);

    const LayerSteps sv = count_steps(rg, res.routes[1]);  // net V
    const LayerSteps sh = count_steps(rg, res.routes[0]);  // net H
    const double total_v = double(sv.vertical[0] + sv.vertical[1]);
    CHECK(total_v > 0);
    if (wrong_way > 1.0f) {
        // Το οριζόντιο net μένει στο οριζόντιο layer.
        CHECK(sh.horizontal[0] >= 4 * sh.horizontal[1]);
    }
    return total_v > 0 ? double(sv.vertical[1]) / total_v : 0.0;
}

static void test_direction_bias() {
    // Κόστη: κάθετο βήμα στο F.Cu = 1.5, στο B.Cu = 1, διαγώνιο σε layer με
    // προτίμηση √2 · 1.25, via αμετάβλητο (10).
    SearchCosts c;
    c.wrong_way = 1.5f;
    c.preferred[0] = Direction::Horizontal;
    c.preferred[1] = Direction::Vertical;
    const auto m0 = c.moves(0), m1 = c.moves(1), m2 = c.moves(2);
    CHECK(m0.h == 1.0f && m0.v == 1.5f && m1.h == 1.5f && m1.v == 1.0f);
    CHECK(std::fabs(m0.d - 1.41421356f * 1.25f) < 1e-5f && m0.d == m1.d);
    CHECK(m2.h == 1.0f && m2.v == 1.0f && m2.d == c.diag);  // layer χωρίς προτίμηση
    c.wrong_way = 1.0f;
    CHECK(c.moves(0).v == 1.0f && c.moves(0).d == c.diag);  // 1 = κανένα bias

    const double with_bias = vertical_share_on_bcu(1.5f);
    const double without = vertical_share_on_bcu(1.0f);
    std::printf("  direction bias: vertical travel of net V on B.Cu %.0f%% (bias 1.5) vs %.0f%% (bias off)\n",
                100 * with_bias, 100 * without);
    CHECK(with_bias >= 0.8);
    CHECK(with_bias > without + 0.3);
}

int main() {
    test_two_pin();
    test_three_pin();
    test_crossing_via();
    test_parallel_clearance();
    test_optimizer();
    test_astar_basics();
    test_edge_hugging();
    test_concave_outline();
    test_astar_zero_alloc();
    test_astar_optimal_with_bias();
    test_direction_bias();
    if (failures == 0) std::printf("router_test: all tests passed\n");
    return failures == 0 ? 0 : 1;
}
