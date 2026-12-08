// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file main.cpp
// @brief `autorouter` command-line tool: routes a KiCad Specctra DSN export
//        and writes a Specctra Session (.ses) for KiCad to import.
//
// autorouter <input.dsn> -o <output.ses> [--grid-res MM] [--max-iters N] [--edge-clearance MM]
//            [--wrong-way-penalty X] [--via-cost C] [--no-optimize]
//
// Lengths on the command line are in mm and converted to integer nm.
// All routing work is delegated to app::run_pipeline().
//
// Exit codes:
//   0  all nets routed without conflicts
//   1  error (arguments, I/O, invalid DSN)
//   2  the SES was written but routing is incomplete (unroutable nets or conflicts)
#include "app/pipeline.hpp"
#include "dsn/dsn_lexer.hpp"

#include <charconv>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>

namespace {

/// @brief Prints the command-line help to stderr.
void usage(const char* argv0) {
    std::fprintf(stderr,
                 "usage: %s <input.dsn> -o <output.ses> [--grid-res MM] [--max-iters N]\n"
                 "                 [--edge-clearance MM] [--wrong-way-penalty X] [--via-cost C]\n"
                 "                 [--no-optimize]\n"
                 "  --grid-res MM   grid step in mm (default: from DSN, else 0.1)\n"
                 "  --max-iters N   PathFinder iterations (default: 50)\n"
                 "  --edge-clearance MM  copper to board outline in mm (default: 0.5)\n"
                 "  --wrong-way-penalty X  cost multiplier for moves against a layer's preferred\n"
                 "                       direction (F.Cu horizontal, B.Cu vertical); 1 = off (default: 1.25)\n"
                 "  --via-cost C    cost of a layer change, in grid steps of track (default: 20)\n"
                 "  --no-optimize   skip post-route smoothing / via removal\n",
                 argv0);
}

/// @brief Parses a whole string as a number (no trailing characters).
/// @return The value, or nullopt if s is not exactly one number.
template <typename T>
std::optional<T> parse_number(std::string_view s) {
    T v{};
    const auto [p, ec] = std::from_chars(s.data(), s.data() + s.size(), v);
    if (ec != std::errc{} || p != s.data() + s.size()) return std::nullopt;
    return v;
}

}  // namespace

/// @brief CLI entry point. @return 0 complete, 1 error, 2 incomplete routing.
int main(int argc, char** argv) {
    namespace fs = std::filesystem;
    std::string input, output;
    pcb::app::PipelineOptions opt;

    for (int i = 1; i < argc; ++i) {
        const std::string_view a = argv[i];
        const auto value = [&]() -> std::optional<std::string_view> {
            if (i + 1 >= argc) return std::nullopt;
            return std::string_view{argv[++i]};
        };
        if (a == "-h" || a == "--help") { usage(argv[0]); return 0; }
        if (a == "-o") {
            const auto v = value();
            if (!v) { usage(argv[0]); return 1; }
            output = *v;
        } else if (a == "--grid-res") {
            const auto v = value();
            const auto mm = v ? parse_number<double>(*v) : std::nullopt;
            if (!mm || !(*mm > 0.0) || *mm > 100.0) {
                std::fprintf(stderr, "error: --grid-res expects a positive number of mm\n");
                return 1;
            }
            opt.grid_step = pcb::mm(*mm);
        } else if (a == "--edge-clearance") {
            const auto v = value();
            const auto mm = v ? parse_number<double>(*v) : std::nullopt;
            if (!mm || !(*mm >= 0.0) || *mm > 100.0) {
                std::fprintf(stderr, "error: --edge-clearance expects a number of mm >= 0\n");
                return 1;
            }
            opt.edge_clearance = pcb::mm(*mm);
        } else if (a == "--wrong-way-penalty") {
            const auto v = value();
            const auto f = v ? parse_number<double>(*v) : std::nullopt;
            if (!f || !(*f >= 1.0) || *f > 100.0) {
                std::fprintf(stderr, "error: --wrong-way-penalty expects a number >= 1\n");
                return 1;
            }
            opt.wrong_way = static_cast<float>(*f);
        } else if (a == "--via-cost") {
            const auto v = value();
            const auto f = v ? parse_number<double>(*v) : std::nullopt;
            if (!f || !(*f >= 0.0) || *f > 1e4) {
                std::fprintf(stderr, "error: --via-cost expects a number >= 0\n");
                return 1;
            }
            opt.via_cost = static_cast<float>(*f);
        } else if (a == "--max-iters") {
            const auto v = value();
            const auto n = v ? parse_number<int>(*v) : std::nullopt;
            if (!n || *n < 1) {
                std::fprintf(stderr, "error: --max-iters expects an integer >= 1\n");
                return 1;
            }
            opt.max_iterations = *n;
        } else if (a == "--no-optimize") {
            opt.optimize = false;
        } else if (!a.empty() && a[0] == '-') {
            std::fprintf(stderr, "error: unknown option '%s'\n", argv[i]);
            usage(argv[0]);
            return 1;
        } else if (input.empty()) {
            input = a;
        } else {
            std::fprintf(stderr, "error: more than one input file\n");
            return 1;
        }
    }
    if (input.empty() || output.empty()) { usage(argv[0]); return 1; }

    std::ifstream in{input, std::ios::binary};
    if (!in) { std::fprintf(stderr, "error: cannot open '%s'\n", input.c_str()); return 1; }
    const std::string dsn{std::istreambuf_iterator<char>{in}, std::istreambuf_iterator<char>{}};

    opt.session_name = fs::path{output}.filename().string();
    opt.design_name = fs::path{input}.filename().string();

    pcb::app::PipelineResult res;
    std::ostringstream ses;  // το αρχείο γράφεται μόνο αν το pipeline τελειώσει
    try {
        res = pcb::app::run_pipeline(dsn, ses, opt);
    } catch (const pcb::dsn::DsnError& e) {
        std::fprintf(stderr, "%s: error: %s\n", input.c_str(), e.what());  // το what() έχει γραμμή/στήλη
        return 1;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "error: %s\n", e.what());
        return 1;
    }

    std::ofstream out{output, std::ios::binary};
    out << ses.str();
    out.close();
    if (!out) { std::fprintf(stderr, "error: cannot write '%s'\n", output.c_str()); return 1; }

    for (const std::string& w : res.warnings) std::fprintf(stderr, "warning: %s\n", w.c_str());

    const auto& t = res.times;
    std::printf("grid        %u x %u x %u\n", res.grid_w, res.grid_h, res.grid_layers);
    std::printf("timing      parse %.1f ms | grid %.1f ms | route %.1f ms | optimize %.1f ms | export %.1f ms"
                " | total %.1f ms\n",
                t.parse_ms, t.grid_ms, t.route_ms, t.optimize_ms, t.export_ms, t.total_ms());
    std::printf("routed      %zu / %zu nets in %d iteration(s), %zu conflict cell(s)\n",
                res.nets_routed, res.nets_total, res.iterations, res.conflicts);
    std::printf("wires       %zu path(s), %zu segment(s), %.3f mm total length\n",
                res.ses.wires, res.ses.segments, res.ses.length_nm / 1e6);
    std::printf("vias        %zu\n", res.ses.vias);
    const auto& o = res.optimizer;
    if (o.nets > 0)
        std::printf("optimizer   %zu shortcut(s), %zu corner(s) mitered, vias %zu -> %zu, cost %.1f -> %.1f\n",
                    o.shortcuts, o.corners_mitered, o.vias_before, o.vias_after, o.cost_before, o.cost_after);
    for (const std::string& n : res.unroutable) std::printf("unroutable  %s\n", n.c_str());
    std::printf("output      %s\n", output.c_str());

    return res.complete() ? 0 : 2;
}
