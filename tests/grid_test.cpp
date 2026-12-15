// Tests για Grid3D, SearchState, GridTransform και GridBuilder, και για μικτά
// boards THT + SMD σε όλη τη διαδρομή DSN → grid → PathFinder → SES.
#include "dsn/dsn_parser.hpp"
#include "export/ses_exporter.hpp"
#include "grid/grid3d.hpp"
#include "grid/grid_builder.hpp"
#include "router/optimizer.hpp"
#include "router/pathfinder.hpp"
#include "sexpr.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <sstream>
#include <string>
#include <variant>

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

// ---------------------------------------------------------------------------
// Μικτό board THT + SMD, από DSN
// ---------------------------------------------------------------------------

// 40 × 30 mm. U1 = DIP-8 (THT), U2 = SOIC-8 στο front, U3 = SOIC-8 στο back,
// R1/R2 = 0805 στο front, C1 = 0805 στο back, T* = test points ενός SMD pad.
// Τα T3/T4 (back) είναι πάνω και κάτω από την αριστερή στήλη pads του U2.
static dsn::ParseResult mixed_board(const std::string& nets) {
    static const std::string head = R"DSN((pcb mixed.dsn
  (parser (string_quote ") (space_in_quoted_tokens on))
  (resolution um 10) (unit um)
  (structure
    (layer F.Cu (type signal)) (layer B.Cu (type signal))
    (boundary (rect pcb 0 0 40000 30000))
    (via "Via[0-1]_600:300_um")
    (rule (width 250) (clearance 200)))
  (placement
    (component DIP-8 (place U1 10000 15000 front 0))
    (component SOIC-8 (place U2 22000 15000 front 0) (place U3 32000 15000 back 0))
    (component C0805 (place R1 16000 24000 front 0) (place R2 10000 24000 front 0)
                     (place C1 27000 6000 back 0))
    (component TP (place T1 3000 20000 front 0) (place T2 3000 10000 back 0)
                  (place T3 19525 9000 back 0) (place T4 19525 21000 back 0)))
  (library
    (image DIP-8
      (pin ThRect 1 -3810 3810) (pin ThRound 2 -3810 1270)
      (pin ThRound 3 -3810 -1270) (pin ThRound 4 -3810 -3810)
      (pin ThRound 5 3810 -3810) (pin ThRound 6 3810 -1270)
      (pin ThRound 7 3810 1270) (pin ThRound 8 3810 3810))
    (image SOIC-8
      (pin SoicPad 1 -2475 1905) (pin SoicPad 2 -2475 635)
      (pin SoicPad 3 -2475 -635) (pin SoicPad 4 -2475 -1905)
      (pin SoicPad 5 2475 -1905) (pin SoicPad 6 2475 -635)
      (pin SoicPad 7 2475 635) (pin SoicPad 8 2475 1905))
    (image C0805 (pin ChipPad 1 -950 0) (pin ChipPad 2 950 0))
    (image TP (pin TestPad 1 0 0))
    (padstack ThRect (shape (rect F.Cu -800 -800 800 800)) (shape (rect B.Cu -800 -800 800 800)))
    (padstack ThRound (shape (circle F.Cu 1600)) (shape (circle B.Cu 1600)))
    (padstack SoicPad (shape (rect F.Cu -975 -300 975 300)))
    (padstack ChipPad (shape (rect F.Cu -500 -650 500 650)))
    (padstack TestPad (shape (rect F.Cu -500 -500 500 500)))
    (padstack "Via[0-1]_600:300_um" (shape (circle F.Cu 600)) (shape (circle B.Cu 600))))
  (network )DSN";
    return dsn::parse_dsn(head + nets + "))");
}

// Ενισχυτής οργάνων (U1) → buffer (U2, front) → έξοδος (U3, back).
static const std::string kAmpNets =
    "(net INP (pins R1-2 U1-3)) (net RG1 (pins U1-1 R2-1)) (net RG2 (pins U1-8 R2-2))"
    "(net VO (pins U1-6 U2-3)) (net FB (pins U2-1 U2-2 U3-3)) (net OUT (pins U3-1 U3-2 C1-1))"
    "(net V+ (pins U1-7 U2-8 U3-8)) (net V- (pins U1-4 U2-4 U3-4)) (net GND (pins U1-5 C1-2 R1-1))";

// Καλεί fn(x, y, core) για κάθε κόμβο με απόσταση ≤ e από τον χαλκό του pad.
template <typename Fn>
static void for_zone(const RoutingGrid& rg, const Pad& pad, Coord e, Fn&& fn) {
    const CellRange r = GridBuilder::cover(rg.xf, rg.grid, pad.bbox(), e);
    for (Wide y = r.y0; y <= r.y1; ++y)
        for (Wide x = r.x0; x <= r.x1; ++x) {
            const Point q{rg.xf.to_nm_x(x), rg.xf.to_nm_y(y)};
            if (const Disk* d = std::get_if<Disk>(&pad.shape)) {
                if (dist2(q, d->center) > Wide{d->radius + e} * (d->radius + e)) continue;
                fn(x, y, d->contains(q));
            } else {
                const Box& b = std::get<Box>(pad.shape);
                fn(x, y, q.x >= b.min.x && q.x <= b.max.x && q.y >= b.min.y && q.y <= b.max.y);
            }
        }
}

// Κάθε pad δεσμεύει (core + clearance) ακριβώς τα layers όπου έχει χαλκό.
static void test_mixed_layers() {
    const dsn::ParseResult pr = mixed_board(kAmpNets);
    CHECK(pr.warnings.empty());
    const Board& b = pr.board;
    const RoutingGrid rg = GridBuilder{b}.build();
    const Coord e = b.rules().clearance + b.rules().track_width / 2;
    const NetId foreign{9999};  // net που δεν έχει κανένα pad

    CHECK(b.pad_count() == 8 + 8 + 8 + 6 + 4);
    std::size_t tht = 0, smd_front = 0, smd_back = 0;
    for (const Pad& pad : b.pads()) {
        const std::string& ref = pad.pin.component;
        const bool is_tht = ref == "U1";
        const bool back = ref == "U3" || ref == "C1" || ref == "T2" || ref == "T3" || ref == "T4";
        CHECK(pad.is_through_hole() == is_tht);
        CHECK(pad.on_layer(LayerId{0}) == (is_tht || !back));
        CHECK(pad.on_layer(LayerId{1}) == (is_tht || back));
        ++(is_tht ? tht : back ? smd_back : smd_front);

        std::size_t core_nodes = 0, bad_core = 0, not_blocked = 0, leaked = 0;
        for_zone(rg, pad, e, [&](Wide x, Wide y, bool core) {
            core_nodes += core;
            for (std::size_t z = 0; z < 2; ++z) {
                const GridCell& c = rg.grid.at(P(x, y, z));
                if (pad.on_layer(LayerId::from_index(z))) {
                    not_blocked += c.passable_for(foreign);
                    if (core && pad.net) bad_core += !c.has(CellFlag::Pin) || !c.passable_for(pad.net);
                } else {  // απέναντι layer: τελείως ελεύθερο για tracks
                    leaked += c.has(CellFlag::Pin) || c.has(CellFlag::Obstacle) || c.owner.valid();
                }
            }
        });
        CHECK(core_nodes > 0 && bad_core == 0 && not_blocked == 0 && leaked == 0);
    }
    CHECK(tht == 8 && smd_front == 13 && smd_back == 13);
}

// Ένα track στο B.Cu περνά ευθεία κάτω από τα 4 αριστερά pads του SOIC U2.
static void test_route_under_smd() {
    const dsn::ParseResult pr = mixed_board("(net UNDER (pins T3-1 T4-1))");
    const Board& b = pr.board;
    RoutingGrid rg = GridBuilder{b}.build();
    const router::RouteResult res = router::PathFinder{b, rg}.run();
    CHECK(res.success() && res.routes.size() == 1);
    if (!res.success() || res.routes.size() != 1) return;
    const router::NetRoute& r = res.routes[0];
    CHECK(r.vias == 0 && r.cells.size() == 121);  // 12 mm, ευθεία
    for (const CellIndex c : r.cells) CHECK(rg.grid.pos(c).layer == LayerId{1});
    for (const char* pin : {"1", "2", "3", "4"}) {
        const Box box = b.pad(*b.find_pad("U2", pin)).bbox();
        const bool under = std::any_of(r.cells.begin(), r.cells.end(), [&](CellIndex c) {
            const Point q = rg.xf.to_nm(rg.grid.pos(c));
            return q.x >= box.min.x && q.x <= box.max.x && q.y >= box.min.y && q.y <= box.max.y;
        });
        CHECK(under);
    }
}

// Ένα THT pad συνδέεται από F.Cu, από B.Cu, ή ενώνει τα δύο χωρίς via.
static void test_tht_entry() {
    for (const std::size_t z : {std::size_t{0}, std::size_t{1}}) {
        const dsn::ParseResult pr = mixed_board(z == 0 ? "(net N (pins T1-1 U1-2))" : "(net N (pins T2-1 U1-3))");
        RoutingGrid rg = GridBuilder{pr.board}.build();
        const router::RouteResult res = router::PathFinder{pr.board, rg}.run();
        CHECK(res.success() && res.routes.size() == 1 && res.routes[0].vias == 0);
        if (!res.success()) continue;
        for (const CellIndex c : res.routes[0].cells) CHECK(rg.grid.pos(c).layer == LayerId::from_index(z));
    }
    const dsn::ParseResult pr = mixed_board("(net N (pins T1-1 U1-2 T2-1))");  // front – THT – back
    RoutingGrid rg = GridBuilder{pr.board}.build();
    const router::RouteResult res = router::PathFinder{pr.board, rg}.run();
    CHECK(res.success() && res.routes[0].vias == 0);
    const ses::NetGeometry geo = ses::simplify_route(rg, res.routes[0]);
    CHECK(geo.vias.empty());
    bool on[2] = {false, false};
    for (const ses::WirePath& w : geo.wires) on[w.layer.index()] = true;
    CHECK(on[0] && on[1]);
}

// Δύο SMD pads του ίδιου net, το ένα ακριβώς κάτω από το άλλο (front / back):
// δεν υπάρχει οπή, άρα η σύνδεση χρειάζεται πραγματικό via, έξω από τα pads.
static void test_stacked_smd_needs_via() {
    const dsn::ParseResult pr = dsn::parse_dsn(R"DSN((pcb stacked.dsn (unit um)
  (structure (layer F.Cu) (layer B.Cu) (boundary (rect pcb 0 0 10000 8000)) (rule (width 250) (clearance 200)))
  (placement (component TP (place T1 5000 4000 front 0) (place T2 5000 4000 back 0)))
  (library (image TP (pin Pad 1 0 0)) (padstack Pad (shape (rect F.Cu -500 -500 500 500))))
  (network (net N (pins T1-1 T2-1)))))DSN");
    RoutingGrid rg = GridBuilder{pr.board}.build();
    router::PathFinder pf{pr.board, rg};
    router::RouteResult res = pf.run();
    CHECK(res.success() && res.routes.size() == 1);
    if (res.routes.size() != 1) return;
    (void)router::optimize_routes(rg, pf.occupancy(), res);
    CHECK(res.routes[0].vias == 1);
    const ses::NetGeometry geo = ses::simplify_route(rg, res.routes[0]);
    CHECK(geo.vias.size() == 1);
    for (const Point& v : geo.vias)  // Chebyshev ≥ μισό pad + ακτίνα via + clearance
        CHECK(std::max(std::abs(v.x - mm(5)), std::abs(v.y - mm(4))) >= mm(0.5 + 0.3 + 0.2));
}

// Απόσταση (nm) σημείου από τον χαλκό ενός pad, 0 μέσα του.
static double pad_distance(const Pad& pad, double x, double y) {
    if (const Disk* d = std::get_if<Disk>(&pad.shape))
        return std::max(0.0, std::hypot(x - double(d->center.x), y - double(d->center.y)) - double(d->radius));
    const Box& b = std::get<Box>(pad.shape);
    return std::hypot(std::max({double(b.min.x) - x, x - double(b.max.x), 0.0}),
                      std::max({double(b.min.y) - y, y - double(b.max.y), 0.0}));
}

// DsnParser → GridBuilder → PathFinder → optimizer → SesExporter, και έλεγχος
// του χαλκού που γράφτηκε στο SES απέναντι στα pads (όχι μέσω του grid).
static void test_mixed_full_flow() {
    const dsn::ParseResult pr = mixed_board(kAmpNets);
    const Board& b = pr.board;
    RoutingGrid rg = GridBuilder{b}.build();
    router::PathFinder pf{b, rg};
    router::RouteResult res = pf.run();
    CHECK(res.success() && res.conflicts == 0 && res.unroutable.empty());
    CHECK(res.routes.size() == 9);
    (void)router::optimize_routes(rg, pf.occupancy(), res);
    for (const router::NetRoute& r : res.routes) CHECK(pf.occupancy().conflicts(r) == 0);

    std::ostringstream out;
    ses::SesOptions opt;
    opt.via_padstack = pr.via_padstack;
    const ses::SesStats st = ses::write_ses(out, b, rg, res, opt);
    CHECK(st.nets == 9 && st.vias >= 1);  // FB: U2 (front) ↔ U3 (back)

    const test_sexpr::Node root = test_sexpr::parse(out.str());
    const test_sexpr::Node* routes = root.child("routes");
    const test_sexpr::Node* network = routes ? routes->child("network_out") : nullptr;
    CHECK(network && network->children("net").size() == 9);
    if (!network) return;

    const double clearance = double(b.rules().clearance) - 1.0;  // 1 nm για στρογγύλευση
    const double half_w = double(b.rules().track_width) / 2, via_r = double(b.rules().via_diameter) / 2;
    const auto nm = [](const test_sexpr::Node& n) {
        long long v = 0;
        CHECK(test_sexpr::to_int(n.atom, v));
        return double(v) * 100.0;  // (resolution um 10)
    };
    std::size_t violations = 0;
    for (const test_sexpr::Node* net : network->children("net")) {
        const auto id = b.find_net(net->kids[1].atom);
        CHECK(id.has_value());
        if (!id) continue;
        std::vector<bool> reached(b.pad_count(), false);
        for (const test_sexpr::Node* w : net->children("wire")) {
            const auto& k = w->child("path")->kids;  // path LAYER WIDTH x y x y ...
            const LayerId layer = *b.find_layer(k[1].atom);
            for (std::size_t i = 3; i + 3 < k.size(); i += 2) {
                const double x0 = nm(k[i]), y0 = nm(k[i + 1]), x1 = nm(k[i + 2]), y1 = nm(k[i + 3]);
                const int n = 1 + int(std::hypot(x1 - x0, y1 - y0) / 20'000);  // δείγμα ανά ≤ 20 µm
                for (const Pad& pad : b.pads()) {
                    if (!pad.on_layer(layer)) continue;
                    for (int s = 0; s <= n; ++s) {
                        const double d = pad_distance(pad, x0 + (x1 - x0) * s / n, y0 + (y1 - y0) * s / n);
                        if (pad.net != *id) violations += d < half_w + clearance;
                        else if (d == 0.0) reached[pad.id.index()] = true;
                    }
                }
            }
        }
        for (const test_sexpr::Node* v : net->children("via"))
            for (const Pad& pad : b.pads())  // το via έχει χαλκό σε όλα τα layers
                if (pad.net != *id) violations += pad_distance(pad, nm(v->kids[2]), nm(v->kids[3])) < via_r + clearance;
        for (const PadId p : b.net(*id).pads()) CHECK(reached[p.index()]);
    }
    CHECK(violations == 0);
}

/// Three 0.3 x 1.2 mm pads in a row at 0.65 mm pitch, turned by 45 degrees.
static Board turned_row(bool outlines) {
    Board b = make_board();
    const double c = std::sqrt(0.5);
    for (int i = 0; i < 3; ++i) {
        const double along = (i - 1) * 0.65;
        Pad p;
        p.pin = {"U1", std::to_string(i + 1)};
        p.position = {mm(5 + along * c), mm(4 + along * c)};
        std::vector<Point> hull;
        for (const auto& [u, v] : {std::pair{-0.15, -0.6}, {0.15, -0.6}, {0.15, 0.6}, {-0.15, 0.6}})
            hull.push_back({p.position.x + mm((u - v) * c), p.position.y + mm((u + v) * c)});
        Box bb{hull[0], hull[0]};
        for (const Point& q : hull) bb = bb.united(Box{q, q});
        p.shape = bb;
        if (outlines) p.outline = {convex_hull(hull), 0};
        p.layers = LayerMask::single(LayerId{0});
        p.net = b.add_net("N" + std::to_string(i));
        b.add_pad(std::move(p));
    }
    return b;
}

// 6b. An IC at 45 degrees: the boxes around its pads overlap, the pads do not.
static void test_turned_pads() {
    for (const bool outlines : {false, true}) {
        const Board b = turned_row(outlines);
        const RoutingGrid rg = GridBuilder{b}.build();
        // A track can leave the middle pad along its own axis, up-left.
        bool open = true;
        for (int k = 1; k <= 12; ++k) {
            const GridPos a = rg.grid.pos(rg.pad_access[1]);
            open &= rg.grid.at(rg.grid.index({a.x - k, a.y + k, a.layer})).passable_for(NetId{1});
        }
        CHECK(open == outlines);
    }
    // Every node kept free for pad 2 really has the clearance to pads 1 and 3.
    const Board b = turned_row(true);
    const RoutingGrid rg = GridBuilder{b}.build();
    const double need = static_cast<double>(b.rules().clearance + b.rules().track_width / 2);
    for (std::uint32_t i = 0; i < rg.grid.stride_z(); ++i) {
        const CellIndex c{i};
        if (!rg.grid.at(c).passable_for(NetId{1})) continue;
        const Point q = rg.xf.to_nm(rg.grid.pos(c));
        for (const std::size_t k : {std::size_t{0}, std::size_t{2}}) {
            const std::vector<Point>& h = b.pads()[k].outline.hull;
            double d = 1e18;
            for (std::size_t e = 0; e < h.size(); ++e) {
                const Point s = h[e], t = h[(e + 1) % h.size()];
                const double dx = double(t.x - s.x), dy = double(t.y - s.y);
                const double f = std::clamp((double(q.x - s.x) * dx + double(q.y - s.y) * dy) / (dx * dx + dy * dy), 0.0, 1.0);
                d = std::min(d, std::hypot(double(q.x - s.x) - f * dx, double(q.y - s.y) - f * dy));
            }
            CHECK(d >= need);
        }
    }
}

// 6c. An SMD pad whose centre is too close to other copper is entered at the
//     nearest free node of its copper (solder jumpers, arrow-shaped pads).
static void test_crowded_pad_access() {
    Board b = make_board();
    Pad p;
    p.layers = LayerMask::single(LayerId{0});
    p.pin = {"JP1", "1"};
    p.position = {mm(4.3), mm(4)};
    p.shape = Box::from_corners({mm(3.8), mm(3.3)}, {mm(4.8), mm(4.7)});
    p.net = b.add_net("A");
    b.add_pad(p);
    p.pin = {"JP1", "2"};
    p.position = {mm(5.1), mm(4)};  // KiCad puts the origin near the gap
    p.shape = Box::from_corners({mm(5.0), mm(3.3)}, {mm(6.2), mm(4.7)});
    p.net = b.add_net("B");
    b.add_pad(p);
    const RoutingGrid rg = GridBuilder{b}.build();
    const GridPos a = rg.grid.pos(rg.pad_access[1]);
    CHECK(a == rg.grid.pos(rg.grid.index(P(52, 40, 0))));  // 4.8 + 0.325 mm, rounded up
    CHECK(rg.grid.at(rg.pad_access[1]).passable_for(NetId{1}) && rg.grid.at(rg.pad_access[1]).has(CellFlag::Pin));
}

// 6d. Copper keeps half a track plus the clearance from an unplated hole, and
//     half a track from a rule area; a wire keepout lets vias pass.
static void test_keepouts() {
    Board b = make_board();
    b.add_keepout({{{mm(3), mm(4)}}, mm(1), LayerMask::first_n(2), true, true, true});
    b.add_keepout({{{mm(6), mm(3)}, {mm(8), mm(3)}, {mm(8), mm(5)}, {mm(6), mm(5)}}, 0,
                   LayerMask::single(LayerId{0}), true, false, false});
    const RoutingGrid rg = GridBuilder{b}.build();
    const auto blocked = [&](Wide x, Wide y, std::size_t z) {
        return rg.grid.at(rg.grid.index(P(x, y, z))).has(CellFlag::Obstacle);
    };
    const auto no_via = [&](Wide x, Wide y) {
        return rg.grid.at(rg.grid.index(P(x, y, 0))).has(CellFlag::ViaForbidden);
    };
    CHECK(blocked(30, 40, 0) && blocked(30, 40, 1) && blocked(43, 40, 0) && !blocked(44, 40, 0));  // 1.325 mm
    CHECK(no_via(44, 40) && !no_via(46, 40));                                                        // 1.5 mm
    CHECK(blocked(70, 40, 0) && !blocked(70, 40, 1) && !no_via(70, 40));
    CHECK(blocked(59, 40, 0) && !blocked(58, 40, 0) && !blocked(82, 40, 0));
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
    test_mixed_layers();
    test_turned_pads();
    test_crowded_pad_access();
    test_keepouts();
    test_route_under_smd();
    test_tht_entry();
    test_stacked_smd_needs_via();
    test_mixed_full_flow();
    std::puts(failures ? "FAILED" : "OK");
    return failures ? 1 : 0;
}
