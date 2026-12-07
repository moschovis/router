// Real-world benchmark: τρέχει το CLI `autorouter` στο boards/sample.dsn και
// ελέγχει το .ses με ανεξάρτητο γεωμετρικό DRC (σε nm, πάνω στα πραγματικά
// σχήματα των pads), όχι με τα δεδομένα του grid του router.
//
// Χρήση (το ctest τα περνά αυτόματα):
//   benchmark_test <path/to/autorouter> <path/to/boards/sample.dsn>
#include "app/pipeline.hpp"
#include "dsn/dsn_parser.hpp"
#include "grid/grid_builder.hpp"
#include "sexpr.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <numeric>
#include <sstream>
#include <string>
#include <variant>
#include <vector>

using namespace pcb;
using test_sexpr::Node;

static int failures = 0;
#define CHECK(cond)                                                              \
    do {                                                                         \
        if (!(cond)) { std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); ++failures; } \
    } while (0)

// ---------------------------------------------------------------------------
// Γεωμετρία (double, nm)
// ---------------------------------------------------------------------------

struct P { double x, y; };
static double dot(P a, P b) { return a.x * b.x + a.y * b.y; }
static P sub(P a, P b) { return {a.x - b.x, a.y - b.y}; }
static double cross(P a, P b) { return a.x * b.y - a.y * b.x; }

static double pt_seg(P p, P a, P b) {
    const P ab = sub(b, a);
    const double L2 = dot(ab, ab);
    const double t = L2 > 0 ? std::clamp(dot(sub(p, a), ab) / L2, 0.0, 1.0) : 0.0;
    const P q{a.x + t * ab.x, a.y + t * ab.y};
    return std::hypot(p.x - q.x, p.y - q.y);
}
static bool seg_cross(P a, P b, P c, P d) {
    const double d1 = cross(sub(b, a), sub(c, a)), d2 = cross(sub(b, a), sub(d, a));
    const double d3 = cross(sub(d, c), sub(a, c)), d4 = cross(sub(d, c), sub(b, c));
    return ((d1 > 0) != (d2 > 0)) && ((d3 > 0) != (d4 > 0)) && d1 != 0 && d2 != 0 && d3 != 0 && d4 != 0;
}
static double seg_seg(P a, P b, P c, P d) {
    if (seg_cross(a, b, c, d)) return 0.0;
    return std::min({pt_seg(a, c, d), pt_seg(b, c, d), pt_seg(c, a, b), pt_seg(d, a, b)});
}
/// Απόσταση τμήματος από σχήμα pad (0 αν τέμνονται ή περιέχεται).
static double seg_shape(P a, P b, const PadShape& s) {
    if (const Disk* d = std::get_if<Disk>(&s)) {
        const P c{double(d->center.x), double(d->center.y)};
        return std::max(0.0, pt_seg(c, a, b) - double(d->radius));
    }
    const Box& r = std::get<Box>(s);
    const auto inside = [&](P p) {
        return p.x >= double(r.min.x) && p.x <= double(r.max.x) && p.y >= double(r.min.y) && p.y <= double(r.max.y);
    };
    if (inside(a) || inside(b)) return 0.0;
    const P c[4] = {{double(r.min.x), double(r.min.y)}, {double(r.max.x), double(r.min.y)},
                    {double(r.max.x), double(r.max.y)}, {double(r.min.x), double(r.max.y)}};
    double m = 1e300;
    for (int i = 0; i < 4; ++i) m = std::min(m, seg_seg(a, b, c[i], c[(i + 1) % 4]));
    return m;
}

// ---------------------------------------------------------------------------
// Γεωμετρία από το SES
// ---------------------------------------------------------------------------

struct Seg { LayerId layer; P a, b; };
struct SesNet {
    std::string    name;
    NetId          net;
    std::vector<Seg> segs;
    std::vector<P>   vias;
};

static std::string read_file(const std::filesystem::path& p) {
    std::ifstream in{p, std::ios::binary};
    return {std::istreambuf_iterator<char>{in}, std::istreambuf_iterator<char>{}};
}

static int run_command(const std::string& cmd) {
#ifdef _WIN32
    // Το cmd.exe αφαιρεί το πρώτο και το τελευταίο εισαγωγικό: ένα επιπλέον ζεύγος.
    return std::system(("\"" + cmd + "\"").c_str());
#else
    const int rc = std::system(cmd.c_str());
    return rc == -1 ? -1 : WEXITSTATUS(rc);
#endif
}

// ---------------------------------------------------------------------------

int main(int argc, char** argv) {
    namespace fs = std::filesystem;
    if (argc != 3) {
        std::fprintf(stderr, "usage: %s <autorouter executable> <board.dsn>\n", argv[0]);
        return 1;
    }
    const std::string exe = argv[1], dsn_path = argv[2];
    const fs::path out = fs::temp_directory_path() / "pcb_benchmark_sample.ses";
    fs::remove(out);

    // 1. Το CLI τρέχει end-to-end στο sample board.
    const std::string cmd = "\"" + exe + "\" \"" + dsn_path + "\" -o \"" + out.string() + "\"";
    std::printf("$ %s\n", cmd.c_str());
    std::fflush(stdout);
    const int rc = run_command(cmd);
    CHECK(rc == 0);  // 0 = όλα τα nets χωρίς conflicts
    CHECK(fs::exists(out));
    if (!fs::exists(out)) { std::printf("benchmark_test: FAILED\n"); return 1; }

    // 2. Το SES διαβάζεται χωρίς συντακτικά λάθη.
    const std::string ses = read_file(out);
    Node root;
    try { root = test_sexpr::parse(ses); } catch (const std::exception& e) {
        std::printf("FAIL: SES syntax: %s\n", e.what());
        return 1;
    }
    CHECK(root.head() == "session");

    const dsn::ParseResult parsed = dsn::parse_dsn_file(dsn_path);
    const Board& b = parsed.board;
    const DesignRules& r = b.rules();

    const Node* routes = root.child("routes");
    const Node* lib = routes ? routes->child("library_out") : nullptr;
    const Node* network = routes ? routes->child("network_out") : nullptr;
    CHECK(routes && lib && network);
    if (!network) return 1;
    const Node* ps = lib->child("padstack");
    CHECK(ps && ps->kids.size() >= 2 && ps->kids[1].atom == parsed.via_padstack);

    constexpr double kUnit = 100.0;  // (resolution um 10) → 100 nm
    std::vector<SesNet> nets;
    for (const Node* n : network->children("net")) {
        SesNet sn;
        sn.name = n->kids.at(1).atom;
        const auto id = b.find_net(sn.name);
        CHECK(id.has_value());
        if (!id) continue;
        sn.net = *id;
        for (const Node* w : n->children("wire")) {
            const Node* path = w->child("path");
            CHECK(path && path->kids.size() >= 7);
            if (!path || path->kids.size() < 7) continue;
            const auto layer = b.find_layer(path->kids[1].atom);
            long long width = 0;
            CHECK(layer && test_sexpr::to_int(path->kids[2].atom, width) && width * 100 == r.track_width);
            std::vector<P> pts;
            for (std::size_t i = 3; i + 1 < path->kids.size(); i += 2) {
                long long x = 0, y = 0;
                CHECK(test_sexpr::to_int(path->kids[i].atom, x) && test_sexpr::to_int(path->kids[i + 1].atom, y));
                pts.push_back({double(x) * kUnit, double(y) * kUnit});
            }
            for (std::size_t i = 1; i < pts.size(); ++i) sn.segs.push_back({layer.value_or(LayerId{0}), pts[i - 1], pts[i]});
        }
        for (const Node* v : n->children("via")) {
            long long x = 0, y = 0;
            CHECK(v->kids.size() == 4 && test_sexpr::to_int(v->kids[2].atom, x) && test_sexpr::to_int(v->kids[3].atom, y));
            sn.vias.push_back({double(x) * kUnit, double(y) * kUnit});
        }
        nets.push_back(std::move(sn));
    }

    // Όλα τα routable nets υπάρχουν στο SES.
    std::size_t routable = 0;
    for (const Net& n : b.nets()) routable += n.routable();
    CHECK(nets.size() == routable);

    // 3. Συνδεσιμότητα: τα pads κάθε net ενώνονται από wires/vias (union-find).
    for (const SesNet& sn : nets) {
        const auto pads = b.net(sn.net).pads();
        const std::size_t S = sn.segs.size(), V = sn.vias.size(), N = S + V + pads.size();
        std::vector<std::size_t> parent(N);
        std::iota(parent.begin(), parent.end(), std::size_t{0});
        const auto find = [&](std::size_t x) { while (parent[x] != x) x = parent[x] = parent[parent[x]]; return x; };
        const auto unite = [&](std::size_t x, std::size_t y) { parent[find(x)] = find(y); };
        constexpr double tol = 1.0;
        for (std::size_t i = 0; i < S; ++i) {
            for (std::size_t j = i + 1; j < S; ++j)
                if (sn.segs[i].layer == sn.segs[j].layer &&
                    seg_seg(sn.segs[i].a, sn.segs[i].b, sn.segs[j].a, sn.segs[j].b) < tol) unite(i, j);
            for (std::size_t v = 0; v < V; ++v)
                if (pt_seg(sn.vias[v], sn.segs[i].a, sn.segs[i].b) < tol) unite(i, S + v);
            for (std::size_t p = 0; p < pads.size(); ++p) {
                const Pad& pad = b.pad(pads[p]);
                if (pad.on_layer(sn.segs[i].layer) && seg_shape(sn.segs[i].a, sn.segs[i].b, pad.shape) < tol)
                    unite(i, S + V + p);
            }
        }
        for (std::size_t v = 0; v < V; ++v)
            for (std::size_t p = 0; p < pads.size(); ++p)
                if (seg_shape(sn.vias[v], sn.vias[v], b.pad(pads[p]).shape) < tol) unite(S + v, S + V + p);
        bool connected = true;
        for (std::size_t p = 1; p < pads.size(); ++p) connected &= find(S + V) == find(S + V + p);
        if (!connected) std::printf("  net %s is not connected\n", sn.name.c_str());
        CHECK(connected);
    }

    // 4. DRC: track–track, track–via, via–via ανάμεσα σε nets, και track/via–pad.
    const double w = double(r.track_width), c = double(r.clearance), vd = double(r.via_diameter);
    const double eps = 0.5;  // nm, για στρογγύλευση double
    std::size_t violations = 0;
    double min_tt = 1e300, min_tp = 1e300;
    const auto report = [&](const char* kind, const std::string& a, const std::string& bn, double d, double need) {
        if (d + eps >= need) return;
        if (++violations <= 20)
            std::printf("  DRC %s: %s vs %s  %.1f um < %.1f um\n", kind, a.c_str(), bn.c_str(), d / 1e3, need / 1e3);
    };
    for (std::size_t i = 0; i < nets.size(); ++i) {
        const SesNet& A = nets[i];
        for (std::size_t j = i + 1; j < nets.size(); ++j) {
            const SesNet& B = nets[j];
            for (const Seg& s : A.segs) {
                for (const Seg& t : B.segs)
                    if (s.layer == t.layer) {
                        const double d = seg_seg(s.a, s.b, t.a, t.b);
                        min_tt = std::min(min_tt, d);
                        report("track-track", A.name, B.name, d, w + c);
                    }
                for (const P& v : B.vias) report("track-via", A.name, B.name, pt_seg(v, s.a, s.b), w / 2 + c + vd / 2);
            }
            for (const P& v : A.vias) {
                for (const Seg& t : B.segs) report("via-track", A.name, B.name, pt_seg(v, t.a, t.b), w / 2 + c + vd / 2);
                for (const P& u : B.vias) report("via-via", A.name, B.name, std::hypot(v.x - u.x, v.y - u.y), vd + c);
            }
        }
        for (const Pad& pad : b.pads()) {
            if (pad.net == A.net) continue;
            const std::string pn = pad.pin.component + "-" + pad.pin.name;
            for (const Seg& s : A.segs)
                if (pad.on_layer(s.layer)) {
                    const double d = seg_shape(s.a, s.b, pad.shape);
                    min_tp = std::min(min_tp, d);
                    report("track-pad", A.name, pn, d, w / 2 + c);
                }
            for (const P& v : A.vias) report("via-pad", A.name, pn, seg_shape(v, v, pad.shape), vd / 2 + c);
        }
    }

    // Edge keepout: χαλκός ≥ edge_clearance από το περίγραμμα (tracks και vias).
    const std::vector<Point> poly = grid::GridBuilder::outline_vertices(b);
    const double e = double(r.edge_clearance);
    double min_edge = 1e300;
    for (const SesNet& sn : nets)
        for (std::size_t i = 0; i < poly.size(); ++i) {
            const P a{double(poly[i].x), double(poly[i].y)};
            const P z{double(poly[(i + 1) % poly.size()].x), double(poly[(i + 1) % poly.size()].y)};
            for (const Seg& s : sn.segs) {
                const double d = seg_seg(s.a, s.b, a, z);
                min_edge = std::min(min_edge, d - w / 2);
                report("track-edge", sn.name, "outline", d, w / 2 + e);
            }
            for (const P& v : sn.vias) report("via-edge", sn.name, "outline", pt_seg(v, a, z), vd / 2 + e);
        }
    CHECK(violations == 0);

    // 5. Μετρικές (in-process, ίδιος κώδικας με το CLI) και έλεγχος του optimizer.
    std::ostringstream sink;
    const std::string dsn_text = read_file(dsn_path);
    const app::PipelineResult res = app::run_pipeline(dsn_text, sink);
    CHECK(res.complete());
    CHECK(res.optimizer.cost_after <= res.optimizer.cost_before);
    CHECK(res.optimizer.vias_after <= res.optimizer.vias_before);

    std::size_t segs = 0, vias = 0;
    for (const SesNet& sn : nets) { segs += sn.segs.size(); vias += sn.vias.size(); }
    std::printf("benchmark: %zu nets, %zu segments, %zu vias, %.2f mm wire, %d iteration(s)\n", nets.size(), segs, vias,
                res.ses.length_nm / 1e6, res.iterations);
    std::printf("           route %.1f ms, optimize %.1f ms, total %.1f ms\n", res.times.route_ms,
                res.times.optimize_ms, res.times.total_ms());
    std::printf("           optimizer: %zu shortcuts, %zu miters, vias %zu -> %zu, cost %.1f -> %.1f\n",
                res.optimizer.shortcuts, res.optimizer.corners_mitered, res.optimizer.vias_before,
                res.optimizer.vias_after, res.optimizer.cost_before, res.optimizer.cost_after);
    std::printf("           min track-track %.1f um (need %.1f), min track-pad %.1f um (need %.1f), violations %zu\n",
                min_tt / 1e3, (w + c) / 1e3, min_tp / 1e3, (w / 2 + c) / 1e3, violations);
    std::printf("           min copper-edge %.1f um (need %.1f)\n", min_edge / 1e3, e / 1e3);

    fs::remove(out);
    if (failures == 0) std::printf("benchmark_test: all tests passed\n");
    return failures == 0 ? 0 : 1;
}
