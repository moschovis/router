// End-to-end: DSN → grid → PathFinder → SES, και έλεγχος του SES που παράγεται.
#include "app/pipeline.hpp"
#include "dsn/dsn_lexer.hpp"
#include "export/ses_exporter.hpp"
#include "grid/grid_builder.hpp"
#include "router/pathfinder.hpp"
#include "sexpr.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <set>
#include <sstream>
#include <string>
#include <vector>

using namespace pcb;

static int failures = 0;
#define CHECK(cond)                                                              \
    do {                                                                         \
        if (!(cond)) { std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); ++failures; } \
    } while (0)

// Board 30 × 20 mm σε στυλ KiCad (um, y προς τα πάνω, άρα αρνητικά y).
//   N1:             R1-1 (F.Cu, SMD) ↔ R2-1 (B.Cu, SMD)   → χρειάζεται via
//   "Net-(R1-Pad2)": R1-2, R2-2 και J1-1 (through-hole)   → 3-pin δέντρο
constexpr std::string_view kDsn = R"DSN(
(pcb "C:\boards\e2e.dsn"
  (parser (string_quote ") (space_in_quoted_tokens on) (host_cad "KiCad's Pcbnew"))
  (resolution um 10)
  (unit um)
  (structure
    (layer F.Cu (type signal) (property (index 0)))
    (layer B.Cu (type signal) (property (index 1)))
    (boundary (path pcb 0  0 0  30000 0  30000 -20000  0 -20000  0 0))
    (via "Via[0-1]_600:300_um")
    (rule (width 250) (clearance 200))
  )
  (placement
    (component Res (place R1 8000 -6000 front 0) (place R2 22000 -6000 back 0))
    (component Conn (place J1 15000 -15000 front 0))
  )
  (library
    (image Res
      (pin SmdPad 1 -1500 0)
      (pin SmdPad 2 1500 0)
    )
    (image Conn (pin ThPad 1 0 0))
    (padstack SmdPad (shape (rect F.Cu -500 -500 500 500)) (attach off))
    (padstack ThPad (shape (circle F.Cu 1700)) (shape (circle B.Cu 1700)) (attach off))
    (padstack "Via[0-1]_600:300_um"
      (shape (circle F.Cu 600)) (shape (circle B.Cu 600)) (attach off))
  )
  (network
    (net N1 (pins R1-1 R2-1))
    (net "Net-(R1-Pad2)" (pins R1-2 R2-2 J1-1))
  )
)
)DSN";

using test_sexpr::Node;

// -- Tests ------------------------------------------------------------------

static void test_simplify() {
    grid::RoutingGrid rg;
    rg.xf = grid::GridTransform{{0, 0}, mm(0.1)};
    rg.grid = grid::Grid3D{10, 10, 2};
    const auto C = [&](int x, int y, int z) { return rg.grid.index({x, y, LayerId::from_index(std::size_t(z))}); };

    router::NetRoute r;
    r.net = NetId{0};
    r.routed = true;
    r.segments.push_back({C(0, 0, 0), C(1, 0, 0), C(2, 0, 0), C(3, 0, 0),  // →
                          C(3, 1, 0), C(3, 2, 0),                          // ↑
                          C(4, 3, 0), C(5, 4, 0),                          // ↗
                          C(5, 4, 1), C(5, 5, 1)});                        // via, ↑ στο B.Cu
    const ses::NetGeometry g = ses::simplify_route(rg, r);

    CHECK(g.wires.size() == 2);
    if (g.wires.size() == 2) {
        const std::vector<Point> w0{{0, 0}, {mm(0.3), 0}, {mm(0.3), mm(0.2)}, {mm(0.5), mm(0.4)}};
        CHECK(g.wires[0].layer == LayerId{0} && g.wires[0].points == w0);
        const std::vector<Point> w1{{mm(0.5), mm(0.4)}, {mm(0.5), mm(0.5)}};
        CHECK(g.wires[1].layer == LayerId{1} && g.wires[1].points == w1);
    }
    CHECK(g.vias.size() == 1 && g.vias[0] == (Point{mm(0.5), mm(0.4)}));
    const double expect = mm(0.3) + mm(0.2) + 2 * std::sqrt(2.0) * mm(0.1) + mm(0.1);
    CHECK(std::fabs(g.length_nm - expect) < 1.0);

    CHECK(ses::quote("GND") == "GND");
    CHECK(ses::quote("Net-(R1-Pad2)") == "\"Net-(R1-Pad2)\"");
    CHECK(ses::quote("") == "\"\"");
}

/// Replaces the first `from` in the text; the test fails if there is none.
static std::string replaced(std::string text, std::string_view from, std::string_view to) {
    const std::size_t at = text.find(from);
    CHECK(at != std::string::npos);
    return at == std::string::npos ? text : text.replace(at, from.size(), to);
}

// Net classes: each net is drawn in its own width; a class that does not fit
// on the board falls back to the default rules and says so.
static void test_net_classes() {
    const auto with_class = [](std::string_view rule) {
        return replaced(std::string{kDsn}, "(pins R1-2 R2-2 J1-1))",
                        "(pins R1-2 R2-2 J1-1)) (class kicad_default N1 (rule (width 250) (clearance 200)))"
                        " (class Power \"Net-(R1-Pad2)\" (rule " + std::string{rule} + "))");
    };
    const auto widths = [](const std::string& ses, std::string_view net) {
        std::set<std::string> w;
        const Node root = test_sexpr::parse(ses);
        const Node* routes = root.child("routes");
        const Node* out = routes ? routes->child("network_out") : nullptr;
        if (out == nullptr) return w;
        for (const Node* n : out->children("net"))
            if (n->kids.at(1).atom == net)
                for (const Node* wire : n->children("wire")) w.insert(wire->child("path")->kids.at(2).atom);
        return w;
    };
    const auto warned = [](const app::PipelineResult& r, std::string_view text) {
        return std::ranges::any_of(r.warnings, [&](const std::string& w) { return w.find(text) != std::string::npos; });
    };

    std::ostringstream fits;
    const app::PipelineResult a = app::run_pipeline(with_class("(width 800) (clearance 300)"), fits);
    CHECK(a.complete() && !warned(a, "net class"));
    CHECK(widths(fits.str(), "N1") == std::set<std::string>{"2500"});  // 0.1 um units
    CHECK(widths(fits.str(), "Net-(R1-Pad2)") == std::set<std::string>{"8000"});

    // 9 mm wide tracks cannot leave pads that are 3 mm apart.
    std::ostringstream tight;
    const app::PipelineResult b = app::run_pipeline(with_class("(width 9000) (clearance 200)"), tight);
    CHECK(b.complete() && warned(b, "drawn 250 um wide instead: Net-(R1-Pad2)"));
    CHECK(widths(tight.str(), "Net-(R1-Pad2)") == std::set<std::string>{"2500"});
}

// A mounting hole on the straight line between two pads: the track goes round.
static void test_mounting_hole() {
    const std::string dsn = replaced(
        replaced(std::string{kDsn}, "(component Conn", "(component M3 (place H1 15000 -6000 front 0))\n (component Conn"),
        "(image Conn", "(image M3 (keepout \"\" (circle F.Cu 3200)) (keepout \"\" (circle B.Cu 3200)))\n (image Conn");
    std::ostringstream out;
    CHECK(app::run_pipeline(dsn, out).complete());
    const Node root = test_sexpr::parse(out.str());
    const Node* nets = root.child("routes") ? root.child("routes")->child("network_out") : nullptr;
    CHECK(nets != nullptr);
    if (nets == nullptr) return;
    std::size_t segments = 0;
    for (const Node* net : nets->children("net"))
        for (const Node* wire : net->children("wire")) {
            const std::vector<Node>& k = wire->child("path")->kids;  // path LAYER WIDTH x y x y ...
            for (std::size_t i = 3; i + 3 < k.size(); i += 2, ++segments) {
                const double x = std::stod(k[i].atom) - 150000, y = std::stod(k[i + 1].atom) + 60000;
                const double dx = std::stod(k[i + 2].atom) - 150000 - x, dy = std::stod(k[i + 3].atom) + 60000 - y;
                const double t = std::clamp(-(x * dx + y * dy) / (dx * dx + dy * dy), 0.0, 1.0);
                CHECK(std::hypot(x + t * dx, y + t * dy) >= 16000 + 2000 + 1250);  // hole + clearance + half track
            }
        }
    CHECK(segments > 2);
}

// Ten nets between pads on a 1.27 mm lattice. The default negotiation ends with
// conflicts after all its iterations although a solution exists; the
// slow one, which the pipeline then tries, finds the solution.
static void test_negotiation_deadlock() {
    constexpr int kPads[][2] = {  // lattice x, y; two pads per net
        {3, 1}, {4, 4}, {5, 5}, {1, 6}, {5, 1}, {6, 6}, {1, 2}, {5, 3}, {6, 5}, {1, 1},
        {3, 3}, {4, 6}, {3, 4}, {4, 2}, {6, 2}, {1, 3}, {4, 1}, {2, 1}, {5, 4}, {2, 3}};
    std::string places, nets;
    Board b{Box::from_corners({0, 0}, {mm(8.89), mm(8.89)})};
    b.add_layer("F.Cu", Direction::Horizontal);
    b.add_layer("B.Cu", Direction::Vertical);
    for (std::size_t i = 0; i < std::size(kPads); ++i) {
        const std::string n = std::to_string(i / 2), ref = "P" + std::to_string(i);
        const int x = 1270 * kPads[i][0], y = 1270 * kPads[i][1];
        places += "(place " + ref + " " + std::to_string(x) + " " + std::to_string(y) + " front 0)";
        nets += i % 2 == 0 ? "(net N" + n + " (pins " + ref + "-1" : " " + ref + "-1))";
        Pad p;
        p.pin = {ref, "1"};
        p.position = {x * 1000, y * 1000};
        p.shape = Box{p.position, p.position}.inflated(mm(0.3));
        p.layers = LayerMask::single(LayerId{0});
        p.net = i % 2 == 0 ? b.add_net("N" + n) : *b.find_net("N" + n);
        b.add_pad(std::move(p));
    }
    grid::RoutingGrid rg = grid::GridBuilder{b}.build();
    const router::RouteResult plain = router::PathFinder{b, rg}.run();
    CHECK(plain.unroutable.empty() && plain.conflicts > 0);  // else this board tests nothing

    std::ostringstream out;
    const app::PipelineResult r = app::run_pipeline(
        "(pcb x (unit um) (structure (layer F.Cu) (layer B.Cu) (boundary (rect pcb 0 0 8890 8890))"
        " (rule (width 250) (clearance 200)))"
        " (placement (component One " + places + "))"
        " (library (image One (pin S 1 0 0)) (padstack S (shape (rect F.Cu -300 -300 300 300))))"
        " (network " + nets + "))", out);
    CHECK(r.nets_total == 10 && r.complete());
}

static void test_end_to_end() {
    std::ostringstream out;
    app::PipelineOptions opt;
    opt.session_name = "e2e.ses";
    const app::PipelineResult res = app::run_pipeline(kDsn, out, opt);
    const std::string ses = out.str();

    CHECK(res.complete());
    CHECK(res.nets_total == 2 && res.nets_routed == 2);
    CHECK(res.ses.nets == 2 && res.ses.wires >= 2 && res.ses.vias >= 1);
    CHECK(res.ses.length_nm > mm(14));  // R1 → R2 απέχουν τουλάχιστον 14 mm
    CHECK(res.grid_w == 301 && res.grid_h == 201 && res.grid_layers == 2);
    CHECK(!ses.empty());

    Node root;
    try { root = test_sexpr::parse(ses); } catch (const std::exception& e) {
        std::printf("FAIL: SES is not a valid S-expression: %s\n", e.what());
        ++failures;
        return;
    }
    CHECK(root.head() == "session" && root.kids.size() >= 2 && root.kids[1].atom == "e2e.ses");
    const Node* base = root.child("base_design");
    CHECK(base && base->kids.size() == 2 && base->kids[1].atom == "C:\\boards\\e2e.dsn");

    const Node* routes = root.child("routes");
    CHECK(routes != nullptr);
    if (!routes) return;
    const Node* resol = routes->child("resolution");
    CHECK(resol && resol->kids.size() == 3 && resol->kids[1].atom == "um" && resol->kids[2].atom == "10");

    // Via padstack δηλωμένο στο library_out, με το όνομα από το DSN.
    const Node* lib = routes->child("library_out");
    const Node* ps = lib ? lib->child("padstack") : nullptr;
    CHECK(ps && ps->kids.size() >= 2 && ps->kids[1].atom == "Via[0-1]_600:300_um");
    if (ps) CHECK(ps->children("shape").size() == 2);

    const Node* network = routes->child("network_out");
    CHECK(network != nullptr);
    if (!network) return;

    // Όρια σε μονάδες 0.1 µm: x ∈ [0, 300000], y ∈ [-200000, 0].
    const auto in_board = [](long long x, long long y) {
        return x >= 0 && x <= 300'000 && y >= -200'000 && y <= 0;
    };
    std::set<std::string> nets;
    std::size_t wires = 0, vias = 0;
    for (const Node* net : network->children("net")) {
        CHECK(net->kids.size() >= 2);
        nets.insert(net->kids[1].atom);
        for (const Node* w : net->children("wire")) {
            ++wires;
            const Node* path = w->child("path");
            CHECK(path != nullptr);
            if (!path) continue;
            const auto& k = path->kids;  // path LAYER WIDTH x y x y ...
            CHECK(k.size() >= 7 && (k.size() - 3) % 2 == 0);
            CHECK(k[1].atom == "F.Cu" || k[1].atom == "B.Cu");
            CHECK(k[2].atom == "2500");  // 250 µm
            std::vector<std::pair<long long, long long>> pts;
            for (std::size_t i = 3; i + 1 < k.size(); i += 2) {
                long long x = 0, y = 0;
                CHECK(test_sexpr::to_int(k[i].atom, x) && test_sexpr::to_int(k[i + 1].atom, y));
                CHECK(in_board(x, y));
                pts.emplace_back(x, y);
            }
            // Απλοποίηση: όχι μηδενικά τμήματα, όχι 3 συγγραμμικά διαδοχικά σημεία.
            for (std::size_t i = 1; i < pts.size(); ++i) CHECK(pts[i] != pts[i - 1]);
            for (std::size_t i = 2; i < pts.size(); ++i) {
                const long long ax = pts[i - 1].first - pts[i - 2].first, ay = pts[i - 1].second - pts[i - 2].second;
                const long long bx = pts[i].first - pts[i - 1].first, by = pts[i].second - pts[i - 1].second;
                CHECK(!(ax * by - ay * bx == 0 && ax * bx + ay * by > 0));
            }
        }
        for (const Node* v : net->children("via")) {
            ++vias;
            CHECK(v->kids.size() == 4 && v->kids[1].atom == "Via[0-1]_600:300_um");
            long long x = 0, y = 0;
            CHECK(v->kids.size() == 4 && test_sexpr::to_int(v->kids[2].atom, x) && test_sexpr::to_int(v->kids[3].atom, y) && in_board(x, y));
        }
    }
    CHECK((nets == std::set<std::string>{"N1", "Net-(R1-Pad2)"}));
    CHECK(wires == res.ses.wires && vias == res.ses.vias);
}

static void test_invalid_dsn() {
    std::ostringstream out;
    bool threw = false;
    try { (void)app::run_pipeline("(pcb x (structure (layer F.Cu)", out); }
    catch (const dsn::DsnError&) { threw = true; }
    CHECK(threw && out.str().empty());
}

int main() {
    test_simplify();
    test_end_to_end();
    test_net_classes();
    test_mounting_hole();
    test_negotiation_deadlock();
    test_invalid_dsn();
    if (failures == 0) std::printf("e2e_test: all tests passed\n");
    return failures == 0 ? 0 : 1;
}
