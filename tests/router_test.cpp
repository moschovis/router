// Tests για A* και PathFinder.
#include "grid/grid_builder.hpp"
#include "router/astar.hpp"
#include "router/pathfinder.hpp"

#include <cstdio>
#include <cstdlib>
#include <unordered_map>
#include <unordered_set>
#include <vector>

using namespace pcb;
using namespace pcb::grid;
using namespace pcb::router;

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

int main() {
    test_two_pin();
    test_three_pin();
    test_crossing_via();
    test_astar_basics();
    if (failures == 0) std::printf("router_test: all tests passed\n");
    return failures == 0 ? 0 : 1;
}
