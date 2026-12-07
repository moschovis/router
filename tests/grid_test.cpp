// Tests για Grid3D, SearchState, GridTransform και GridBuilder.
#include "grid/grid3d.hpp"
#include "grid/grid_builder.hpp"

#include <cstdio>

using namespace pcb;
using namespace pcb::grid;

static int failures = 0;
#define CHECK(cond)                                                              \
    do {                                                                         \
        if (!(cond)) { std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); ++failures; } \
    } while (0)

// Board 10 × 8 mm, αρχή (0,0), 2 layers, προεπιλεγμένοι κανόνες:
// track 0.25 → ⌈w/2⌉ = 125 µm, clearance 0.2 → pad_e = 0.325 mm, edge 0.5 mm.
static Board make_board() {
    Board b{Box::from_corners({0, 0}, {mm(10), mm(8)})};
    b.add_layer("F.Cu");
    b.add_layer("B.Cu");
    return b;
}
static GridPos P(Wide x, Wide y, std::size_t z) {
    return {static_cast<std::int32_t>(x), static_cast<std::int32_t>(y), LayerId::from_index(z)};
}

// 1. nm ↔ grid και indexing
static void test_conversion() {
    const GridTransform xf{{mm(1), mm(-2)}, mm(0.1)};
    CHECK(xf.floor_x(mm(1.25)) == 2 && xf.ceil_x(mm(1.25)) == 3 && xf.round_x(mm(1.25)) == 3);
    CHECK(xf.floor_x(mm(1.2)) == 2 && xf.ceil_x(mm(1.2)) == 2 && xf.round_x(mm(1.2)) == 2);
    // Αρνητικές διαφορές (σημείο πριν το origin): η `/` θα έδινε 0, το σωστό είναι -1.
    CHECK(xf.floor_x(mm(0.99)) == -1 && xf.ceil_x(mm(0.99)) == 0 && xf.round_x(mm(0.99)) == 0);
    CHECK(xf.round_x(mm(0.94)) == -1);
    CHECK(xf.floor_y(mm(-2.05)) == -1 && xf.round_y(mm(-2.05)) == 0);  // μισό → πάνω
    CHECK(xf.to_nm(P(3, 4, 0)) == (Point{mm(1.3), mm(-1.6)}));
    for (Wide i = -50; i <= 50; ++i) {  // round-trip για κάθε κόμβο
        CHECK(xf.round_x(xf.to_nm_x(i)) == i);
        CHECK(xf.floor_y(xf.to_nm_y(i)) == i && xf.ceil_y(xf.to_nm_y(i)) == i);
    }

    const Grid3D g{7, 5, 2};
    CHECK(g.size() == 70 && g.stride_y() == 7 && g.stride_z() == 35);
    CHECK(g.index(P(3, 2, 1)).value() == 1 * 35 + 2 * 7 + 3);
    for (std::uint32_t i = 0; i < g.size(); ++i)
        CHECK(g.index(g.pos(CellIndex{i})).value() == i);
    CHECK(!g.in_bounds(-1, 0, 0) && !g.in_bounds(7, 0, 0) && !g.in_bounds(0, 0, 2));

    bool threw = false;
    try { Grid3D huge{70'000, 70'000, 2}; } catch (const std::length_error&) { threw = true; }
    CHECK(threw);
}

// O(1) reset του A*
static void test_search_state() {
    SearchState s{10};
    CHECK(!s.visited(CellIndex{3}));
    s.begin_search();
    s.visit(CellIndex{3}, 1.5f, CellIndex{2});
    CHECK(s.visited(CellIndex{3}) && s.g(CellIndex{3}) == 1.5f && s.parent(CellIndex{3}) == CellIndex{2});
    s.begin_search();  // νέα αναζήτηση: τίποτα επισκεφθέν, χωρίς καθάρισμα
    CHECK(!s.visited(CellIndex{3}) && s.g(CellIndex{3}) > 1e30f && !s.parent(CellIndex{3}));

    // Wrap του token: πλήρες καθάρισμα, και μια παλιά εγγραφή δεν "ξαναζωντανεύει".
    s.debug_set_token(0xFFFF'FFFEu);
    s.begin_search();
    s.visit(CellIndex{5}, 2.0f, CellIndex{});
    s.begin_search();  // wrap → token 1
    CHECK(s.current_token() == 1 && !s.visited(CellIndex{5}));
}

// 2. SMD pad στο layer 0 δεν πιάνει τίποτα στο layer 1
static void test_smd_single_layer() {
    Board b = make_board();
    const NetId n = b.add_net("N1");
    const Point c{mm(5), mm(4)};
    const PadId p = b.add_pad({.pin = {"R1", "1"}, .position = c,
                               .shape = Box::centered(c, mm(1), mm(0.6)),
                               .layers = LayerMask::single(LayerId{0}), .net = n});
    const RoutingGrid rg = GridBuilder{b}.build();
    const Grid3D& g = rg.grid;

    CHECK(g.at(P(50, 40, 0)).has(CellFlag::Pin) && g.at(P(50, 40, 0)).owner == n);
    std::size_t owned_l1 = 0, pins_l1 = 0;
    for (const GridCell& cell : g.layer_cells(LayerId{1})) {
        owned_l1 += cell.owner.valid();
        pins_l1 += cell.has(CellFlag::Pin);
    }
    CHECK(owned_l1 == 0 && pins_l1 == 0);
    // Το via όμως πιάνει όλα τα layers: απαγορεύεται και στο layer 1 πάνω από το pad.
    CHECK(g.at(P(50, 40, 1)).has(CellFlag::ViaForbidden));
    CHECK(rg.pad_access[p.index()] == g.index(P(50, 40, 0)));
}

// 3. Through-hole pin πιάνει και τα 2 layers
static void test_through_hole() {
    Board b = make_board();
    const NetId n = b.add_net("N1");
    const Point c{mm(3), mm(3)};
    b.add_pad({.pin = {"J1", "1"}, .position = c, .shape = Disk{c, mm(0.85)},
               .layers = LayerMask::first_n(2), .net = n});
    const Grid3D g = GridBuilder{b}.build().grid;
    for (std::size_t z = 0; z < 2; ++z) {
        CHECK(g.at(P(30, 30, z)).has(CellFlag::Pin) && g.at(P(30, 30, z)).owner == n);
        CHECK(g.at(P(38, 30, z)).has(CellFlag::Pin));        // 0.8 mm ≤ r = 0.85
        CHECK(!g.at(P(39, 30, z)).has(CellFlag::Pin));       // 0.9 mm > 0.85
        CHECK(g.at(P(41, 30, z)).owner == n);                 // 1.1 ≤ 0.85+0.325+margin
        CHECK(!g.at(P(42, 30, z)).owner.valid());             // 1.2 > 1.175+margin
        CHECK(g.at(P(30, 30, z)).passable_for(n) && !g.at(P(30, 30, z)).passable_for(NetId{7}));
    }
}

// 4. Clearance με ceil επέκταση, χωρίς underflow
static void test_clearance_bounds() {
    Board b = make_board();
    b.rules().track_width = 250'001;  // ⌈250001/2⌉ = 125001 → e = 325001
    const GridTransform xf{{0, 0}, mm(0.1)};
    const Grid3D g{101, 81, 2};

    // Box [1.0, 2.0] mm, e = 0.325 mm: κόμβοι από ⌈0.675/0.1⌉=7 έως ⌊2.325/0.1⌋=23.
    CellRange r = GridBuilder::cover(xf, g, Box::from_corners({mm(1), mm(1)}, {mm(2), mm(2)}), mm(0.325));
    CHECK(r.x0 == 7 && r.x1 == 23 && r.y0 == 7 && r.y1 == 23);
    // Όριο ακριβώς πάνω σε κόμβο: το κλειστό διάστημα τον περιλαμβάνει (ασφαλές).
    r = GridBuilder::cover(xf, g, Box::from_corners({mm(1), mm(1)}, {mm(2), mm(2)}), mm(0.3));
    CHECK(r.x0 == 7 && r.x1 == 23);

    // Pad στη γωνία (0,0): η επέκταση πάει σε αρνητικούς δείκτες → clamp στο 0.
    r = GridBuilder::cover(xf, g, Box::from_corners({0, 0}, {mm(0.2), mm(0.2)}), mm(0.325));
    CHECK(r.x0 == 0 && r.y0 == 0 && r.x1 == 5 && r.y1 == 5);
    // Τελείως έξω από το board: κενό, όχι wrap σε τεράστιους unsigned δείκτες.
    CHECK(GridBuilder::cover(xf, g, Box::from_corners({mm(-5), mm(-5)}, {mm(-4), mm(-4)}), mm(0.3)).empty());
    CHECK(GridBuilder::cover(xf, g, Box::from_corners({mm(20), mm(1)}, {mm(21), mm(2)}), mm(0.3)).empty());

    CHECK(GridBuilder::isqrt(99) == 9 && GridBuilder::isqrt(100) == 10);
    CHECK(GridBuilder::isqrt(INT64_MAX) == 3'037'000'499);
    const Coord m = GridBuilder::chord_margin(mm(0.45), mm(0.1));  // ≈ 5.59 µm
    CHECK(m >= 5'590 && m <= 5'600);

    // Pad στη γωνία του πραγματικού board: build χωρίς assert/UB (ASan/UBSan).
    const NetId n = b.add_net("N");
    b.add_pad({.pin = {"X", "1"}, .position = {0, 0}, .shape = Disk{{0, 0}, mm(0.5)},
               .layers = LayerMask::first_n(2), .net = n});
    b.add_pad({.pin = {"X", "2"}, .position = {mm(10), mm(8)},
               .shape = Box::centered({mm(10), mm(8)}, mm(1), mm(1)),
               .layers = LayerMask::single(LayerId{1}), .net = n});
    const RoutingGrid rg = GridBuilder{b}.build();
    CHECK(rg.grid.at(P(0, 0, 0)).owner == n);
    CHECK(rg.grid.at(P(100, 80, 1)).has(CellFlag::Pin));
}

// Περιθώριο από το περίγραμμα και συγκρούσεις μεταξύ nets
static void test_edge_and_conflicts() {
    Board b = make_board();
    const NetId a = b.add_net("A"), c = b.add_net("C");
    // Δύο pads με κενό 0.4 mm (< 2·0.325): οι ζώνες clearance επικαλύπτονται.
    const Point pa{mm(4), mm(4)}, pc{mm(4.9), mm(4)};
    const PadId ida = b.add_pad({.pin = {"U1", "1"}, .position = pa, .shape = Box::centered(pa, mm(0.5), mm(0.5)),
                                 .layers = LayerMask::single(LayerId{0}), .net = a});
    b.add_pad({.pin = {"U1", "2"}, .position = pc, .shape = Box::centered(pc, mm(0.5), mm(0.5)),
               .layers = LayerMask::single(LayerId{0}), .net = c});
    const RoutingGrid rg = GridBuilder{b}.build();
    const Grid3D& g = rg.grid;

    // Edge: m = ⌈√(0.625² + 0.1²/2)⌉ ≈ 0.629 mm → πρώτος νόμιμος κόμβος 7 (0.7 mm).
    CHECK(GridBuilder::edge_track_margin(b.rules(), mm(0.1)) == 628'988);  // ⌈√(625000² + 100000²/2)⌉ = ⌈628987.3⌉
    CHECK(g.at(P(6, 40, 0)).has(CellFlag::Obstacle) && !g.at(P(7, 40, 0)).has(CellFlag::Obstacle));
    CHECK(g.at(P(94, 40, 1)).has(CellFlag::Obstacle) && !g.at(P(93, 40, 1)).has(CellFlag::Obstacle));
    CHECK(g.at(P(50, 74, 1)).has(CellFlag::Obstacle) && !g.at(P(50, 73, 1)).has(CellFlag::Obstacle));
    CHECK(g.at(P(50, 6, 0)).has(CellFlag::Obstacle) && !g.at(P(50, 7, 0)).has(CellFlag::Obstacle));
    // Via: 0.5 + 0.3 = 0.8 mm → κόμβος 7 απαγορευμένος, 8 επιτρεπτός (απόσταση ακριβώς 0.8).
    CHECK(g.at(P(7, 40, 0)).has(CellFlag::ViaForbidden) && !g.at(P(8, 20, 0)).has(CellFlag::ViaForbidden));

    // Ανάμεσα στα pads (x = 4.45 mm → κόμβοι 44, 45): κανένα net δεν περνά.
    CHECK(!g.at(P(44, 40, 0)).passable_for(a) && !g.at(P(44, 40, 0)).passable_for(c));
    CHECK(!g.at(P(45, 40, 0)).passable_for(a) && !g.at(P(45, 40, 0)).passable_for(c));
    // Τα access κόμβοι μένουν ανοιχτά για το δικό τους net.
    CHECK(g.at(rg.pad_access[ida.index()]).passable_for(a));
    CHECK(g.at(P(49, 40, 0)).passable_for(c) && !g.at(P(49, 40, 0)).passable_for(a));
    // Το layer 1 είναι ελεύθερο κάτω από τα SMD pads.
    CHECK(g.at(P(44, 40, 1)).passable_for(a) && g.at(P(44, 40, 1)).passable_for(c));
}

// Πολυγωνικό περίγραμμα (L-shape): εκτός πολυγώνου και κοντά στην εσωτερική
// γωνία = Obstacle, ενώ το bbox θα τα άφηνε ελεύθερα.
static void test_polygon_outline() {
    Board b;
    b.add_layer("F.Cu");
    b.add_layer("B.Cu");
    // (0,0) (10,0) (10,4) (4,4) (4,8) (0,8): λείπει το πάνω-δεξί τεταρτημόριο.
    b.set_outline_polygon({{0, 0}, {mm(10), 0}, {mm(10), mm(4)}, {mm(4), mm(4)}, {mm(4), mm(8)}, {0, mm(8)}, {0, 0}});
    CHECK(b.outline_polygon().size() == 6);  // η επανάληψη της πρώτης κορυφής αφαιρείται
    CHECK(b.outline() == Box::from_corners({0, 0}, {mm(10), mm(8)}));
    const Grid3D g = GridBuilder{b}.build().grid;

    CHECK(g.at(P(70, 60, 0)).has(CellFlag::Obstacle));    // στο "κομμένο" τεταρτημόριο
    CHECK(!g.at(P(70, 20, 0)).has(CellFlag::Obstacle));   // μέσα, μακριά από άκρες
    CHECK(!g.at(P(20, 60, 1)).has(CellFlag::Obstacle));
    // Κάτω από την πλευρά y = 4 (x > 4): κόμβος y = 34 (0.6 mm) εμπόδιο, y = 33 ελεύθερος.
    CHECK(g.at(P(70, 34, 0)).has(CellFlag::Obstacle) && !g.at(P(70, 33, 0)).has(CellFlag::Obstacle));
    // Εσωτερική γωνία (4,4): (3.6, 3.6) απέχει 0.566 mm < 0.629 → εμπόδιο· (3.5, 3.5) 0.707 → ελεύθερο.
    CHECK(g.at(P(36, 36, 0)).has(CellFlag::Obstacle) && !g.at(P(35, 35, 0)).has(CellFlag::Obstacle));
}

int main() {
    static_assert(sizeof(GridCell) == 12);
    test_conversion();
    test_search_state();
    test_smd_single_layer();
    test_through_hole();
    test_clearance_bounds();
    test_edge_and_conflicts();
    test_polygon_outline();
    std::puts(failures ? "FAILED" : "OK");
    return failures ? 1 : 0;
}
