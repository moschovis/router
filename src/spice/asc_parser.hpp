// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file asc_parser.hpp
// @brief LTspice .asc schematic parser: builds a logical CircuitGraph.
//
// Units: LTspice schematic units, y down. Callers: footprint/component_mapper
// pipeline, tests, the future GUI. Depends on asc_lexer and circuit_graph.
//
// Pipeline:
//  1. decode + lex (asc_lexer.hpp)
//  2. collect WIRE / FLAG / IOPIN / SYMBOL(+SYMATTR) / TEXT records
//  3. resolve each symbol's pin offsets (see "Symbol discovery" below) and
//     apply the R0..R270 / M0..M270 transform
//  4. connectivity with a Disjoint-Set over every point of interest:
//       - both endpoints of a wire
//       - T-junctions: any wire endpoint / pin / flag lying strictly inside a
//         wire segment (collinear, between the endpoints)
//       - coincident points (pin on pin, flag on pin, ...)
//       - every FLAG with the same name (case-insensitive; "0", "GND",
//         "AGND", "DGND" and "COM" are all ground; "NC" joins nothing)
//  5. multi-unit consolidation (U1A + U1B -> U1) and net naming:
//       labeled nets keep their FLAG name ("0" for ground), unlabeled nets get
//       "N001", "N002", ... and single-pin nets "NC_01", ...
//
// Symbol discovery (Phase 6B), first match wins, all keyed by
// "<symbol>.asy" with '\' turned into '/' (LTspice writes "Opamps\LT1001"):
//   a. AscParseOptions::symbol_search_paths: <dir>/<symbol>.asy, then
//      <dir>/<basename>.asy (no recursion);
//   b. AscParseOptions::recursive_symbol_roots — parse_asc_file() puts the
//      .asc's own directory first — the same two direct paths, then a
//      recursive search of the tree (depth ≤ kMaxSymbolSearchDepth, at most
//      kMaxSymbolSearchEntries entries per root, so pointing at a huge
//      folder stays bounded) for a file named <basename>.asy; among several,
//      one whose path ends in <symbol>.asy wins, else the lexicographically
//      first (deterministic);
//   c. the built-in table of standard LTspice symbols (res, cap, opamp2,
//      NE555, 4N25, ...), whose pin offsets equal the .asy files LTspice 24
//      installs;
//   d. if search_ltspice_libraries: the standard LTspice library folders that
//      exist (ltspice_library_symbol_dirs(): %LOCALAPPDATA%\LTspice\lib\sym,
//      %USERPROFILE%\Documents\LTspiceXVII\lib\sym and ...\LTspice\lib\sym,
//      C:\Program Files\LTC\LTspiceXVII\lib\sym,
//      C:\Program Files\ADI\LTspice\lib\sym), searched
//      like b. They come AFTER the built-ins so a stock symbol never changes
//      with the installed LTspice version;
//   e. part-number fallback (Phase 6C): no .asy anywhere, but the symbol name,
//      or the Value / SpiceModel of an IC, names a common part that LTspice
//      does not ship (identify_part(): LM555, 78xx, 79xx, LM317, PC817, ...).
//      The pin frame of the closest stock symbol is assumed, with a warning.
//   f. op-amp fallback: no .asy anywhere, but the symbol is in LTspice's
//      "Opamps" folder or its name / Value / SpiceModel looks like an op-amp
//      part (looks_like_opamp_part(): "opamp" anywhere, or a prefix such as
//      tl07, tl08, tlc227, lm358, lm324, lm741, ne5532, ad8, lt1, mcp6,
//      opa, ...) or a comparator (LM311 / LM393 / LM339): the 5 opamp2 pins (In+, In-, V+, V-, OUT) are assumed, with a
//      warning, instead of leaving an IC with 0 pins (which would float on
//      the board). Other unknown symbols keep 0 pins and are reported; the
//      component mapper and the DRC then refuse such an IC (zero-pin guard).
// Where an assumed symbol is known in several pin frames (opamp2 and
// UniversalOpAmp2 differ by 64 units), the frame whose pins touch the most
// wires and labels of THIS schematic is taken (first one on a tie).
// Directory indexes are built lazily, once per parse and root, and only when
// a symbol is not found directly.
//
// Problems that do not prevent extraction (unknown symbols, dangling flags,
// duplicate designators, which are renamed "R1_2", ...) become CircuitGraph::warnings; only unreadable
// files raise AscError.
#pragma once

#include "spice/circuit_graph.hpp"

#include <filesystem>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace pcb::spice {

/// @brief Fatal parse error (only for unreadable files).
class AscError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

/// Recursion limit of the .asy search below a root (root = depth 0).
inline constexpr int kMaxSymbolSearchDepth = 4;
/// Directory entries visited per root before the search gives up (bounds
/// the cost when a schematic sits in a large folder such as the Desktop).
inline constexpr std::size_t kMaxSymbolSearchEntries = 50'000;

/// @brief Parser options.
struct AscParseOptions {
    /// Directories searched for "<symbol>.asy" (both the full relative path
    /// such as "Opamps/opamp2.asy" and the bare file name), not recursively.
    /// A .asy found here takes precedence over the built-in table.
    std::vector<std::filesystem::path> symbol_search_paths;
    /// Directories searched directly AND recursively (see "Symbol discovery");
    /// also ahead of the built-in table. parse_asc_file() prepends the
    /// schematic's own directory.
    std::vector<std::filesystem::path> recursive_symbol_roots;
    /// Also search the installed LTspice symbol libraries (after the
    /// built-in table). Tests that must not depend on the machine set false.
    bool search_ltspice_libraries = true;
};

/// @return The standard LTspice symbol library directories that exist on
///         this machine, in the order listed in the file header (empty on
///         non-Windows systems unless the same paths exist). O(4 stat calls).
[[nodiscard]] std::vector<std::filesystem::path> ltspice_library_symbol_dirs();

/// @return true if a symbol name, Value or SpiceModel text names an op-amp
///         part: contains "opamp", or (after any library folder) starts with
///         one of the prefixes tl06, tl07, tl08, tlc07, tlc08, tlc22, tlc27,
///         lm358, lm324, lm741, lm2902, lm2904, lm833, lm4562, ne5532, ne5534,
///         rc4558, op07, op27, op37, ad8, lt1, mcp6 or opa (case-insensitive). Prefix-only, so "10k" or "res" never match.
[[nodiscard]] bool looks_like_opamp_part(std::string_view text) noexcept;

/// @brief Parses .asc contents. Accepts raw bytes in any supported encoding
///        (ASCII/UTF-8, UTF-16LE/BE with or without BOM, Windows-1252).
/// @param raw_bytes File contents. @param options Symbol search paths.
/// @return The graph; problems are reported in CircuitGraph::warnings.
[[nodiscard]] CircuitGraph parse_asc(std::string_view raw_bytes, const AscParseOptions& options = {});

/// @brief Reads and parses a .asc file. The file's own directory is put
///        first in the recursive symbol roots (so sym/, symbols/ and any other
///        subfolder next to the schematic are searched).
/// @throws AscError if the file cannot be read.
[[nodiscard]] CircuitGraph parse_asc_file(const std::filesystem::path& path,
                                          AscParseOptions options = {});

// ---------------------------------------------------------------------------
// Symbol geometry (exposed for tests and later phases)
// ---------------------------------------------------------------------------

/// @brief One pin of a symbol definition.
struct SymbolPinDef {
    std::string   name;             ///< unique within the symbol ("GND", "GND#2", ...)
    SchPoint      offset;           ///< in the symbol's own frame (R0)
    std::uint32_t spice_order = 0;  ///< SpiceOrder attribute, 0 if absent
};

/// @brief Pin geometry and category of one LTspice symbol.
struct SymbolDef {
    std::string               name;      ///< lower-case base name, e.g. "opamp2"
    ComponentCategory         category = ComponentCategory::Unknown;
    std::string               prefix;    ///< SPICE prefix from the .asy ("R", "X", ...), may be empty
    std::vector<SymbolPinDef> pins;      ///< in SPICE order
    bool                      builtin = false;
    /// The category alone would auto-match the part, but a student must still
    /// look at it (e.g. a behavioural source becomes a 2-pin header).
    bool                      needs_review = false;
};

/// @brief Built-in definition for a standard LTspice symbol. Accepts library paths
/// ("Opamps\\opamp2") and is case-insensitive. nullptr if unknown.
/// @return The definition, or nullptr if unknown.
[[nodiscard]] const SymbolDef* find_builtin_symbol(std::string_view symbol_name) noexcept;

/// @brief Parses a .asy file (raw bytes). Pins are ordered by their SpiceOrder
///        attribute (file order if absent).
/// @return The definition, or nullopt if it defines no pins.
[[nodiscard]] std::optional<SymbolDef> parse_asy(std::string_view raw_bytes, std::string_view name);

/// @brief "R0".."R270", "M0".."M270" (case-insensitive). @return nullopt otherwise.
[[nodiscard]] std::optional<Orientation> parse_orientation(std::string_view text) noexcept;

/// @brief Maps a symbol-local offset to the schematic frame (before translation).
///        Rn rotates clockwise on screen (y down): R90 maps (x, y) -> (-y, x).
///        Mn mirrors x first, then rotates. Exact (swap/negate only).
[[nodiscard]] constexpr SchPoint transform_offset(SchPoint p, Orientation o) noexcept {
    switch (o) {
        case Orientation::R0:   return {p.x, p.y};
        case Orientation::R90:  return {-p.y, p.x};
        case Orientation::R180: return {-p.x, -p.y};
        case Orientation::R270: return {p.y, -p.x};
        case Orientation::M0:   return {-p.x, p.y};
        case Orientation::M90:  return {-p.y, -p.x};
        case Orientation::M180: return {p.x, -p.y};
        case Orientation::M270: return {p.y, p.x};
    }
    return p;
}

}  // namespace pcb::spice
