// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file ses_exporter.cpp
// @brief Route simplification and Specctra Session writer (see ses_exporter.hpp).
#include "export/ses_exporter.hpp"

#include <algorithm>
#include <cmath>
#include <ostream>

namespace pcb::ses {

using grid::CellFlag;
using grid::CellIndex;
using grid::GridPos;

namespace {

/// (resolution um 10): one SES unit = 0.1 µm = 100 nm.
constexpr Coord kNmPerUnit = 100;

/// @brief nm -> SES units, rounded to nearest (half -> up), correct for negatives.
Wide to_units(Coord v) noexcept { return floor_div(2 * v + kNmPerUnit, 2 * kNmPerUnit); }

/// @return Euclidean length of a segment in nm.
double seg_len(Point a, Point b) noexcept {
    return std::hypot(static_cast<double>(a.x - b.x), static_cast<double>(a.y - b.y));
}

/// @brief Layer change inside a through-hole pin of the same net: the hole connects.
bool through_pin(const grid::Grid3D& g, CellIndex a, CellIndex b, NetId net) noexcept {
    const auto& ca = g.at(a);
    const auto& cb = g.at(b);
    return ca.has(CellFlag::Pin) && cb.has(CellFlag::Pin) && ca.owner == net && cb.owner == net;
}

}  // namespace

// ---------------------------------------------------------------------------
// Simplification
// ---------------------------------------------------------------------------

NetGeometry simplify_route(const grid::RoutingGrid& rg, const router::NetRoute& route) {
    const grid::Grid3D& g = rg.grid;
    NetGeometry out;
    out.net = route.net;
    if (!route.routed) return out;

    for (const auto& seg : route.segments) {
        if (seg.empty()) continue;
        WirePath cur{g.pos(seg[0]).layer, {rg.xf.to_nm(g.pos(seg[0]))}};
        int dir_x = 0, dir_y = 0;  // κατεύθυνση του τελευταίου τμήματος (0,0 = κανένα)

        const auto flush = [&] {
            if (cur.points.size() >= 2) out.wires.push_back(std::move(cur));
            cur = WirePath{};
        };

        for (std::size_t k = 1; k < seg.size(); ++k) {
            const GridPos p = g.pos(seg[k - 1]), q = g.pos(seg[k]);
            const Point   qn = rg.xf.to_nm(q);
            if (p.layer != q.layer) {
                if (!through_pin(g, seg[k - 1], seg[k], route.net)) out.vias.push_back(qn);
                flush();
                cur = WirePath{q.layer, {qn}};
                dir_x = dir_y = 0;
                continue;
            }
            const int dx = q.x - p.x, dy = q.y - p.y;
            if (dx == dir_x && dy == dir_y && cur.points.size() >= 2)
                cur.points.back() = qn;  // συγγραμμικό: επέκταση του τελευταίου τμήματος
            else
                cur.points.push_back(qn);
            dir_x = dx;
            dir_y = dy;
        }
        flush();
    }

    std::sort(out.vias.begin(), out.vias.end());
    out.vias.erase(std::unique(out.vias.begin(), out.vias.end()), out.vias.end());
    for (const WirePath& w : out.wires)
        for (std::size_t i = 1; i < w.points.size(); ++i) out.length_nm += seg_len(w.points[i - 1], w.points[i]);
    return out;
}

// ---------------------------------------------------------------------------
// Names
// ---------------------------------------------------------------------------

std::string default_via_padstack(const Board& board) {
    const auto um = [](Coord v) { return std::to_string((v + 500) / 1000); };
    const std::size_t last = board.layer_count() > 0 ? board.layer_count() - 1 : 0;
    return "Via[0-" + std::to_string(last) + "]_" + um(board.rules().via_diameter) + ":" +
           um(board.rules().via_drill) + "_um";
}

std::string quote(std::string_view name) {
    const bool plain = !name.empty() && std::none_of(name.begin(), name.end(), [](char c) {
        return c == ' ' || c == '\t' || c == '\n' || c == '\r' || c == '(' || c == ')' || c == '"';
    });
    if (plain) return std::string{name};
    std::string q;
    q.reserve(name.size() + 2);
    q += '"';
    for (const char c : name) q += c == '"' ? '\'' : c;  // το DSN δεν έχει escape για το quote
    q += '"';
    return q;
}

// ---------------------------------------------------------------------------
// Writing
// ---------------------------------------------------------------------------

SesStats write_ses(std::ostream& out, const Board& board, const grid::RoutingGrid& rg,
                   const router::RouteResult& result, const SesOptions& opt) {
    SesStats st;
    const std::string via = quote(opt.via_padstack.empty() ? default_via_padstack(board) : opt.via_padstack);
    const auto layer_name = [&](LayerId l) { return quote(board.layer(l).name); };

    out << "(session " << quote(opt.session_name) << "\n"
        << "  (base_design " << quote(opt.design_name) << ")\n"
        << "  (placement\n    (resolution um 10)\n  )\n"
        << "  (was_is\n  )\n"
        << "  (routes\n"
        << "    (resolution um 10)\n"
        << "    (parser\n"
        << "      (string_quote \")\n"
        << "      (space_in_quoted_tokens on)\n"
        << "      (host_cad " << quote(opt.host_cad) << ")\n"
        << "      (host_version " << quote(opt.host_version) << ")\n"
        << "    )\n";

    // library_out: το via padstack, ένας κύκλος ανά layer.
    out << "    (library_out\n      (padstack " << via << "\n";
    for (const Layer& l : board.layers())
        out << "        (shape\n          (circle " << quote(l.name) << " "
            << to_units(board.rules().via_diameter) << " 0 0)\n        )\n";
    out << "        (attach off)\n      )\n    )\n";

    const Wide width = to_units(board.rules().track_width);
    out << "    (network_out\n";
    for (const router::NetRoute& r : result.routes) {
        if (!r.routed) continue;
        const NetGeometry geo = simplify_route(rg, r);
        if (geo.wires.empty() && geo.vias.empty()) continue;
        ++st.nets;
        out << "      (net " << quote(board.net(r.net).name()) << "\n";
        for (const WirePath& w : geo.wires) {
            out << "        (wire\n          (path " << layer_name(w.layer) << " " << width;
            for (const Point& p : w.points) out << "\n            " << to_units(p.x) << " " << to_units(p.y);
            out << "\n          )\n        )\n";
            ++st.wires;
            st.segments += w.points.size() - 1;
        }
        for (const Point& v : geo.vias) {
            out << "        (via " << via << " " << to_units(v.x) << " " << to_units(v.y) << ")\n";
            ++st.vias;
        }
        st.length_nm += geo.length_nm;
        out << "      )\n";
    }
    out << "    )\n  )\n)\n";
    return st;
}

}  // namespace pcb::ses
