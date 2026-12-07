// SPDX-License-Identifier: TBD (MIT ή Apache-2.0, βλ. spec §3.1)
//
// Εξαγωγή αποτελέσματος routing σε Specctra Session (.ses), για το
// "File → Import → Specctra Session" του KiCad.
//
// ─── Μορφή ───────────────────────────────────────────────────────────────────
//   (session NAME
//     (base_design DESIGN)
//     (placement (resolution um 10))
//     (was_is)
//     (routes
//       (resolution um 10)
//       (parser (string_quote ") (space_in_quoted_tokens on) (host_cad ..) (host_version ..))
//       (library_out (padstack VIA (shape (circle LAYER D 0 0)) .. (attach off)))
//       (network_out
//         (net NAME
//           (wire (path LAYER WIDTH x1 y1 x2 y2 ...))
//           (via VIA x y)))))
//
// Το KiCad (specctra_import) διαβάζει τα routes από το (network_out ..), όχι από
// (network ..), και βρίσκει τα via padstacks στο (library_out ..): γι' αυτό
// γράφονται και τα δύο. Οι συντεταγμένες είναι ακέραιοι στη μονάδα του
// (resolution um 10) = 0.1 µm, στο σύστημα του DSN (y προς τα πάνω, όπως το
// κρατά ο parser), οπότε το KiCad τα τοποθετεί όπως τα έδωσε.
//
// ─── Απλοποίηση ──────────────────────────────────────────────────────────────
// Η διαδρομή του router είναι αλυσίδα κελιών. Διαδοχικά βήματα με την ίδια
// κατεύθυνση (ορθογώνια ή διαγώνια) ενώνονται σε ένα ευθύγραμμο τμήμα, οπότε
// κάθε (path ..) έχει μόνο τις γωνίες. Αλλαγή layer → τέλος του path και via
// στο (x, y) της αλλαγής, εκτός αν γίνεται μέσα σε through-hole pin του ίδιου
// net (η οπή του pad είναι ήδη η σύνδεση).
#pragma once

#include "grid/grid_builder.hpp"
#include "model/board.hpp"
#include "router/pathfinder.hpp"

#include <cstddef>
#include <iosfwd>
#include <string>
#include <string_view>
#include <vector>

namespace pcb::ses {

/// Ένα (path ..): πολυγωνική γραμμή σε ένα layer, μόνο με τις γωνίες της.
struct WirePath {
    LayerId            layer{};
    std::vector<Point> points;  ///< σε nm, ≥ 2 σημεία
};

struct NetGeometry {
    NetId                 net{};
    std::vector<WirePath> wires;
    std::vector<Point>    vias;           ///< μοναδικές θέσεις, σε nm
    double                length_nm = 0;  ///< συνολικό μήκος των wires
};

/// Κελιά → wires + vias, με συγχώνευση συγγραμμικών βημάτων.
[[nodiscard]] NetGeometry simplify_route(const grid::RoutingGrid& rg, const router::NetRoute& route);

struct SesOptions {
    std::string session_name = "routed";  ///< συνήθως το όνομα του .ses
    std::string design_name  = "design";  ///< το DSN από το οποίο προήλθε
    std::string via_padstack;             ///< κενό → default_via_padstack(rules)
    std::string host_cad     = "pcb_autorouter";
    std::string host_version = "0.1";
};

struct SesStats {
    std::size_t nets      = 0;  ///< nets με τουλάχιστον ένα wire ή via
    std::size_t wires     = 0;  ///< πλήθος (wire ..)
    std::size_t segments  = 0;  ///< ευθύγραμμα τμήματα μέσα στα paths
    std::size_t vias      = 0;
    double      length_nm = 0;
};

/// Όνομα via padstack σε στυλ KiCad, π.χ. "Via[0-1]_600:300_um".
[[nodiscard]] std::string default_via_padstack(const Board& board);

/// Βάζει εισαγωγικά αν το όνομα έχει κενά, παρενθέσεις ή είναι κενό.
[[nodiscard]] std::string quote(std::string_view name);

/// Γράφει το .ses. Περιλαμβάνει μόνο τα nets με routed == true.
SesStats write_ses(std::ostream& out, const Board& board, const grid::RoutingGrid& rg,
                   const router::RouteResult& result, const SesOptions& opt = {});

}  // namespace pcb::ses
