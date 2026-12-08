// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// LTspice .asc schematic parser: builds a logical CircuitGraph.
//
// Pipeline:
//  1. decode + lex (asc_lexer.hpp)
//  2. collect WIRE / FLAG / IOPIN / SYMBOL(+SYMATTR) / TEXT records
//  3. resolve each symbol's pin offsets: a .asy file from the search paths
//     (if given and found), otherwise the built-in table of standard LTspice
//     symbols; apply the R0..R270 / M0..M270 transform
//  4. connectivity with a Disjoint-Set over every point of interest:
//       - both endpoints of a wire
//       - T-junctions: any wire endpoint / pin / flag lying strictly inside a
//         wire segment (collinear, between the endpoints)
//       - coincident points (pin on pin, flag on pin, ...)
//       - every FLAG with the same name (case-insensitive; "0" == "GND")
//  5. multi-unit consolidation (U1A + U1B -> U1) and net naming:
//       labeled nets keep their FLAG name ("0" for ground), unlabeled nets get
//       "N001", "N002", ... and single-pin nets "NC_01", ...
//
// Problems that do not prevent extraction (unknown symbols, dangling flags,
// duplicate designators, ...) become CircuitGraph::warnings; only unreadable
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

class AscError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

struct AscParseOptions {
    /// Directories searched for "<symbol>.asy" (both the full relative path
    /// such as "Opamps/opamp2.asy" and the bare file name). A .asy found here
    /// takes precedence over the built-in table.
    std::vector<std::filesystem::path> symbol_search_paths;
};

/// Parses .asc contents. Accepts raw bytes in any supported encoding
/// (ASCII/UTF-8, UTF-16LE/BE with or without BOM, Windows-1252).
[[nodiscard]] CircuitGraph parse_asc(std::string_view raw_bytes, const AscParseOptions& options = {});

/// Reads and parses a .asc file. The file's own directory is appended to the
/// symbol search paths. Throws AscError if the file cannot be read.
[[nodiscard]] CircuitGraph parse_asc_file(const std::filesystem::path& path,
                                          AscParseOptions options = {});

// ---------------------------------------------------------------------------
// Symbol geometry (exposed for tests and later phases)
// ---------------------------------------------------------------------------

struct SymbolPinDef {
    std::string name;
    SchPoint    offset;  ///< in the symbol's own frame (R0)
};

struct SymbolDef {
    std::string               name;      ///< lower-case base name, e.g. "opamp2"
    ComponentCategory         category = ComponentCategory::Unknown;
    std::string               prefix;    ///< SPICE prefix from the .asy ("R", "X", ...), may be empty
    std::vector<SymbolPinDef> pins;      ///< in SPICE order
    bool                      builtin = false;
};

/// Built-in definition for a standard LTspice symbol. Accepts library paths
/// ("Opamps\\opamp2") and is case-insensitive. nullptr if unknown.
[[nodiscard]] const SymbolDef* find_builtin_symbol(std::string_view symbol_name) noexcept;

/// Parses a .asy file (raw bytes). Pins are ordered by their SpiceOrder
/// attribute (file order if absent). Returns nullopt if it defines no pins.
[[nodiscard]] std::optional<SymbolDef> parse_asy(std::string_view raw_bytes, std::string_view name);

[[nodiscard]] std::optional<Orientation> parse_orientation(std::string_view text) noexcept;

/// Maps a symbol-local offset to the schematic frame (before translation).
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
