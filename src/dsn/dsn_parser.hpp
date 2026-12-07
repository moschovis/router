// SPDX-License-Identifier: TBD (MIT ή Apache-2.0, βλ. spec §3.1)
//
// Parser για το υποσύνολο του Specctra DSN που εξάγει το KiCad.
//
// Υποστηρίζονται:
//   (resolution UNIT N), (unit UNIT)        → κανονικοποίηση σε nm
//   (structure (layer ..) (boundary ..) (rule ..) (via ..) (grid ..))
//   (library (image ..) (padstack ..))       → pins και σχήματα pads
//   (placement (component IMG (place ..)))   → θέσεις εξαρτημάτων
//   (network (net NAME (pins ..)))           → nets
// Ό,τι άλλο (keepouts, wiring, class, polygons σε structure, κ.λπ.) προσπερνιέται
// με ταίριασμα παρενθέσεων, χωρίς λάθος.
//
// Σύστημα συντεταγμένων: κρατάμε το σύστημα του DSN (y προς τα πάνω), χωρίς flip.
// Ο SES writer θα γράφει στο ίδιο σύστημα, οπότε το KiCad τα βρίσκει όπως τα έδωσε.
#pragma once

#include "dsn/dsn_lexer.hpp"
#include "model/board.hpp"

#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace pcb::dsn {

struct ParseResult {
    Board                    board;
    /// Όνομα από το (pcb NAME ...): το KiCad γράφει τη διαδρομή του αρχείου.
    std::string              design_name;
    /// Padstack του (structure (via NAME)), π.χ. "Via[0-1]_600:300_um". Κενό αν λείπει.
    std::string              via_padstack;
    /// Μη μοιραία θέματα: προσεγγίσεις σχημάτων, άγνωστα pins σε nets κ.λπ.
    std::vector<std::string> warnings;
};

/// Διαβάζει DSN από μνήμη. Ρίχνει DsnError για συντακτικά λάθη.
[[nodiscard]] ParseResult parse_dsn(std::string_view text);

/// Διαβάζει DSN από αρχείο. Ρίχνει std::runtime_error αν δεν ανοίγει.
[[nodiscard]] ParseResult parse_dsn_file(const std::filesystem::path& path);

/// nm ανά μονάδα DSN: "inch", "mil", "cm", "mm", "um". nullopt για άγνωστη.
[[nodiscard]] std::optional<Coord> nm_per_unit(std::string_view unit) noexcept;

/// Μετατρέπει δεκαδικό αριθμό DSN (π.χ. "-1480.5") σε nm, με ακέραια αριθμητική
/// και στρογγύλευση στο πλησιέστερο nm. nullopt αν δεν είναι αριθμός ή υπερχειλίζει.
[[nodiscard]] std::optional<Coord> parse_length(std::string_view s, Coord nm_per_unit) noexcept;

}  // namespace pcb::dsn
