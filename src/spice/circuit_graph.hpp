// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file circuit_graph.hpp
// @brief Logical circuit graph extracted from an LTspice schematic (.asc).
//
// This is the output of Phase 1 of the LTspice-to-PCB pipeline: a purely
// logical netlist (components, pins, nets) with no physical footprint data
// yet. Later phases map every SpiceComponent to a THT footprint (confirmed by
// the student in a GUI table when `confidence == NeedsReview`) and every
// external-I/O net to a 2.54 mm perimeter header.
//
// Units & coordinate conventions
//   LTspice schematic units (integers; the standard symbol grid is 16 units),
//   y grows DOWNWARDS (screen convention) — unlike the board model (nm, y up).
//   Nothing in this graph is physical yet.
//
// Callers / dependencies
//   Produced by spice/asc_parser; consumed by footprint/component_mapper and
//   the future GUI review table. Depends on model/types.hpp (StrongId).
#pragma once

#include "model/types.hpp"

#include <algorithm>
#include <compare>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace pcb::spice {

// ---------------------------------------------------------------------------
// Enumerations
// ---------------------------------------------------------------------------

/// @brief Electrical role of a component; drives footprint suggestion.
enum class ComponentCategory : std::uint8_t {
    Resistor,
    Capacitor,
    PolarizedCapacitor,
    Inductor,
    Diode,
    Transistor,
    IC,
    PowerSource,
    Connector,
    Unknown,
};

/// AutoMatched: a standard THT footprint can be chosen without asking.
/// NeedsReview: the student must confirm/select the package in the GUI.
enum class FootprintConfidence : std::uint8_t { AutoMatched, NeedsReview };

/// LTspice symbol orientation: rotations are clockwise on screen (y down),
/// M* mirror the x axis first and then rotate.
enum class Orientation : std::uint8_t { R0, R90, R180, R270, M0, M90, M180, M270 };

/// Direction of an IOPIN port.
enum class PortDirection : std::uint8_t { Input, Output, BiDirectional };

/// @return Stable display name of the category.
[[nodiscard]] constexpr std::string_view to_string(ComponentCategory c) noexcept {
    switch (c) {
        case ComponentCategory::Resistor:           return "Resistor";
        case ComponentCategory::Capacitor:          return "Capacitor";
        case ComponentCategory::PolarizedCapacitor: return "PolarizedCapacitor";
        case ComponentCategory::Inductor:           return "Inductor";
        case ComponentCategory::Diode:              return "Diode";
        case ComponentCategory::Transistor:         return "Transistor";
        case ComponentCategory::IC:                 return "IC";
        case ComponentCategory::PowerSource:        return "PowerSource";
        case ComponentCategory::Connector:          return "Connector";
        case ComponentCategory::Unknown:            return "Unknown";
    }
    return "?";
}

/// @return "AutoMatched" or "NeedsReview".
[[nodiscard]] constexpr std::string_view to_string(FootprintConfidence c) noexcept {
    return c == FootprintConfidence::AutoMatched ? "AutoMatched" : "NeedsReview";
}

/// @return The LTspice spelling ("R90", "M180", ...).
[[nodiscard]] constexpr std::string_view to_string(Orientation o) noexcept {
    switch (o) {
        case Orientation::R0:   return "R0";
        case Orientation::R90:  return "R90";
        case Orientation::R180: return "R180";
        case Orientation::R270: return "R270";
        case Orientation::M0:   return "M0";
        case Orientation::M90:  return "M90";
        case Orientation::M180: return "M180";
        case Orientation::M270: return "M270";
    }
    return "?";
}

/// @return The LTspice spelling ("In", "Out", "BiDir").
[[nodiscard]] constexpr std::string_view to_string(PortDirection d) noexcept {
    switch (d) {
        case PortDirection::Input:         return "In";
        case PortDirection::Output:        return "Out";
        case PortDirection::BiDirectional: return "BiDir";
    }
    return "?";
}

/// @brief Footprint confidence for a component whose symbol was recognized.
/// Standard THT passives and power sources/connectors are auto-matched;
/// active parts (ICs, transistors) always need the student's confirmation.
[[nodiscard]] constexpr FootprintConfidence default_confidence(ComponentCategory c) noexcept {
    switch (c) {
        case ComponentCategory::Resistor:
        case ComponentCategory::Capacitor:
        case ComponentCategory::PolarizedCapacitor:
        case ComponentCategory::Inductor:
        case ComponentCategory::Diode:
        case ComponentCategory::PowerSource:
        case ComponentCategory::Connector:
            return FootprintConfidence::AutoMatched;
        case ComponentCategory::Transistor:
        case ComponentCategory::IC:
        case ComponentCategory::Unknown:
            return FootprintConfidence::NeedsReview;
    }
    return FootprintConfidence::NeedsReview;
}

/// @brief Power sources and connectors leave the board: they become headers.
[[nodiscard]] constexpr bool is_external_category(ComponentCategory c) noexcept {
    return c == ComponentCategory::PowerSource || c == ComponentCategory::Connector;
}

// ---------------------------------------------------------------------------
// Small helpers (SPICE names are case-insensitive)
// ---------------------------------------------------------------------------

/// @brief ASCII-only tolower (locale-independent, constexpr).
[[nodiscard]] constexpr char ascii_lower(char c) noexcept {
    return (c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a') : c;
}

/// @brief ASCII case-insensitive equality (SPICE names ignore case). O(n).
[[nodiscard]] constexpr bool iequals(std::string_view a, std::string_view b) noexcept {
    if (a.size() != b.size()) return false;
    for (std::size_t i = 0; i < a.size(); ++i)
        if (ascii_lower(a[i]) != ascii_lower(b[i])) return false;
    return true;
}

/// Canonical SPICE ground net name.
inline constexpr std::string_view kGroundNetName = "0";

/// @brief "0", "GND", "AGND", "DGND" and "COM" (any case) are the ground net.
///        LTspice simulates AGND / DGND / COM as nets of their own; on a small
///        student board they are one copper pour, so they are merged (the
///        parser reports it).
[[nodiscard]] constexpr bool is_ground_name(std::string_view name) noexcept {
    return name == "0" || iequals(name, "GND") || iequals(name, "AGND") || iequals(name, "DGND") ||
           iequals(name, "COM");
}

/// @brief "NC" and "N/C" (any case) mark a pin as intentionally unconnected.
///        They are not net names: two NC labels must never join two pins.
[[nodiscard]] constexpr bool is_no_connect_name(std::string_view name) noexcept {
    return iequals(name, "NC") || iequals(name, "N/C");
}

// ---------------------------------------------------------------------------
// Strong types
// ---------------------------------------------------------------------------

struct SpiceNetTag {};
/// @brief Index into CircuitGraph::nets. Distinct from the board-level pcb::NetId.
using NetId = StrongId<SpiceNetTag>;

/// @brief Point in LTspice schematic coordinates (y down).
struct SchPoint {
    std::int32_t x = 0;
    std::int32_t y = 0;
    friend constexpr auto operator<=>(const SchPoint&, const SchPoint&) noexcept = default;
};

/// @brief Pin of a specific component, as listed in a net.
struct PinRef {
    std::string   component_ref;  ///< e.g. "R1", "U1"
    std::uint32_t pin_index = 0;  ///< SpicePin::index (1-based)
    friend auto operator<=>(const PinRef&, const PinRef&) = default;
};

// ---------------------------------------------------------------------------
// Graph entities
// ---------------------------------------------------------------------------

/// @brief One terminal of a schematic component.
struct SpicePin {
    std::uint32_t index = 0;     ///< 1-based position in SpiceComponent::pins (SPICE order)
    std::uint32_t spice_order = 0;  ///< the .asy SpiceOrder value (may have gaps); 0 if unknown
    std::string   name;          ///< pin name, e.g. "A", "In+", "C"
    std::string   unit;          ///< unit letter for consolidated multi-unit ICs ("A", "B"), else empty
    SchPoint      local_offset;  ///< offset in the symbol's own (untransformed) frame
    SchPoint      position;      ///< absolute schematic position after the transform
    std::string   net_name;      ///< assigned logical net
    NetId         net;           ///< index into CircuitGraph::nets
};

/// @brief One physical schematic component (multi-unit ICs already merged).
struct SpiceComponent {
    std::string              ref;     ///< reference designator, e.g. "R1"
    std::string              symbol;  ///< LTspice symbol name as written, e.g. "res", "Opamps\\opamp2"
    std::string              value;   ///< e.g. "10k", "4.7µ" (UTF-8, verbatim)
    ComponentCategory        category   = ComponentCategory::Unknown;
    FootprintConfidence      confidence = FootprintConfidence::NeedsReview;
    bool                     is_external_io = false;  ///< power source / connector
    SchPoint                 position;
    Orientation              orientation = Orientation::R0;
    std::vector<std::string> unit_refs;  ///< source units if consolidated ("U1A", "U1B"), else empty
    std::vector<SpicePin>    pins;

    /// @brief First pin with this name (and unit, if given). O(pins).
    /// @return The pin, or nullptr if none.
    [[nodiscard]] const SpicePin* find_pin(std::string_view pin_name,
                                           std::string_view unit = {}) const noexcept {
        for (const SpicePin& p : pins)
            if (p.name == pin_name && (unit.empty() || iequals(p.unit, unit))) return &p;
        return nullptr;
    }
};

/// @brief One electrical node of the schematic.
struct LogicalNet {
    NetId               id;
    std::string         name;
    bool                is_ground      = false;  ///< see is_ground_name()
    bool                is_external_io = false;  ///< connected to an IOPIN
    bool                is_labeled     = false;  ///< named by a FLAG (not auto-generated)
    std::vector<PinRef> pins;                    ///< sorted
};

/// @brief An IOPIN: a terminal that must reach a perimeter header on the PCB.
struct ExternalPort {
    std::string   net_name;
    PortDirection direction = PortDirection::BiDirectional;
    SchPoint      position;
};

/// @brief Non-fatal diagnostic. line == 0 when not tied to a specific source line.
struct ParseWarning {
    std::size_t line = 0;
    std::string message;
};

/// @brief The complete logical netlist of one schematic sheet.
struct CircuitGraph {
    std::vector<SpiceComponent> components;
    std::vector<LogicalNet>     nets;
    std::vector<ExternalPort>   external_ports;
    std::vector<std::string>    spice_directives;  ///< TEXT "!..." lines, e.g. ".tran 1m", ".subckt ..."
    std::vector<std::string>    subcircuit_names;  ///< names defined by .subckt directives
    std::vector<ParseWarning>   warnings;

    /// @brief Case-insensitive lookup by designator. O(components).
    [[nodiscard]] const SpiceComponent* find_component(std::string_view ref) const noexcept {
        auto it = std::ranges::find_if(components,
                                       [&](const SpiceComponent& c) { return iequals(c.ref, ref); });
        return it == components.end() ? nullptr : &*it;
    }
    /// @brief Lookup by name (case-insensitive); "GND" finds the ground net "0". O(nets).
    [[nodiscard]] const LogicalNet* find_net(std::string_view name) const noexcept {
        const std::string_view key = is_ground_name(name) ? kGroundNetName : name;
        auto it = std::ranges::find_if(nets, [&](const LogicalNet& n) { return iequals(n.name, key); });
        return it == nets.end() ? nullptr : &*it;
    }
    /// @brief O(1) access by id. @throws std::out_of_range for a bad id.
    [[nodiscard]] const LogicalNet& net(NetId id) const { return nets.at(id.index()); }

    /// @return Net name of a component pin, or empty if either does not exist.
    [[nodiscard]] std::string_view net_of(std::string_view ref, std::string_view pin_name,
                                          std::string_view unit = {}) const noexcept {
        const SpiceComponent* c = find_component(ref);
        if (c == nullptr) return {};
        const SpicePin* p = c->find_pin(pin_name, unit);
        return p == nullptr ? std::string_view{} : std::string_view{p->net_name};
    }
};

}  // namespace pcb::spice
