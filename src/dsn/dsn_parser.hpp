// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file dsn_parser.hpp
// @brief Parser for the subset of Specctra DSN that KiCad exports; builds a
//        pcb::Board (outline, layers, rules, placed pads, nets).
//
// Problem solved
//   Turns KiCad's "Export Specctra DSN" output into the router's in-memory
//   board: footprint images are instantiated at their placements (mirror for
//   the back side, rotate, translate) so every pad ends up in absolute board
//   coordinates.
//
// Supported:
//   (resolution UNIT N), (unit UNIT)        -> normalisation to nm
//   (structure (layer ..) (boundary ..) (rule ..) (via ..) (grid ..))
//   (library (image ..) (padstack ..))       -> pins and pad shapes
//   (placement (component IMG (place ..)))   -> component placements
//   (network (net NAME (pins ..)))           -> nets
//   (network (class NAME NET.. (circuit (use_via ..)) (rule ..)))  -> net classes
// Net classes: each net keeps its class track width (Net::track_width()). The
// board rules become the largest width, clearance and via of any class with a
// routable net: the router reserves one uniform spacing, so only the strictest
// class is safe for all. ParseResult::default_rules keeps the default class for
// boards that cannot be routed that way (see app/pipeline).
//   (keepout ..), (wire_keepout ..), (via_keepout ..) of the board and of
//   images                                   -> Board::keepouts()
// Keepouts: KiCad exports an unplated (mounting) hole as a circle keepout of
// its image. It also writes (keepout ..) for areas that forbid nothing
// (placement areas), so one around pads that must be connected is ignored,
// with a warning. Copper TEXT and graphics are not in KiCad's DSN at all: the
// router cannot see them.
// Pads at odd angles keep their convex hull (Pad::outline) where the bounding
// box fits badly, so the pads of an IC placed at 45° do not block each other.
// Everything else (wiring, planes, ...) is skipped by parenthesis matching,
// without error.
//
// Units & coordinate conventions
//   Integer nanometers (100'000 nm = 0.1 mm). The DSN coordinate system is
//   kept as is (y axis UP), with no flip; the SES writer uses the same system,
//   so KiCad gets the routes back exactly where it expects them.
//
// Callers / dependencies
//   app/pipeline.cpp, main.cpp and the tests. Depends on dsn_lexer.hpp and
//   model/board.hpp.
#pragma once

#include "dsn/dsn_lexer.hpp"
#include "model/board.hpp"

#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace pcb::dsn {

/// @brief Result of parsing one DSN file.
struct ParseResult {
    Board                    board;
    /// Name from (pcb NAME ...): KiCad writes the file path here.
    std::string              design_name;
    /// Padstack of (structure (via NAME)), e.g. "Via[0-1]_600:300_um". Empty if absent.
    std::string              via_padstack;
    /// Rules of (structure (rule ..)), i.e. KiCad's default class. Equal to
    /// board.rules() if no net class is stricter.
    DesignRules              default_rules;
    /// Non-fatal issues: approximated shapes, unknown pins in nets, etc.
    std::vector<std::string> warnings;
};

/// @brief Parses DSN text held in memory.
/// @param text Whole DSN file.
/// @return Board, design name, via padstack and non-fatal warnings.
/// @throws DsnError on syntax/structure errors (with line and column).
/// @note O(N) in the file size plus O(P) per net for pin lookups (hash map).
[[nodiscard]] ParseResult parse_dsn(std::string_view text);

/// @brief Reads and parses a DSN file.
/// @param path File path. @return As parse_dsn().
/// @throws std::runtime_error if the file cannot be opened; DsnError on bad content.
[[nodiscard]] ParseResult parse_dsn_file(const std::filesystem::path& path);

/// @brief Nanometers per DSN unit.
/// @param unit "inch", "mil", "cm", "mm" or "um".
/// @return nm per unit, or nullopt for an unknown unit.
[[nodiscard]] std::optional<Coord> nm_per_unit(std::string_view unit) noexcept;

/// @brief Converts a DSN decimal number (e.g. "-1480.5") to nm using integer
///        arithmetic only, rounding to the nearest nm — no binary floating
///        point, so "0.1" mm is exactly 100'000 nm.
/// @param s Decimal text. @param nm_per_unit Scale from nm_per_unit().
/// @return Length in nm, or nullopt if not a number or on overflow.
[[nodiscard]] std::optional<Coord> parse_length(std::string_view s, Coord nm_per_unit) noexcept;

}  // namespace pcb::dsn
