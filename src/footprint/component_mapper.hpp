// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file component_mapper.hpp
// @brief Phase 2B: LTspice logical components -> physical footprints (THT,
//        plus the SOIC-8 / SOIC-14 SMD op-amp packages of Phase 6B).
//
// The mapper turns every spice::SpiceComponent into a MappedComponent: a
// suggested FootprintDef plus a pad-number -> net binding. Pins are always
// bound BY NAME (e.g. diode "K" -> pad 1, "A" -> pad 2), never by the SPICE
// pin index, because LTspice and KiCad number many parts differently.
//
// Review lock: passives and power sources are AutoMatched; transistors, ICs
// and unrecognized symbols are NeedsReview until the caller supplies a
// ComponentOverride for them (the GUI's "confirm" action). The GUI keeps
// "Generate PCB" disabled while MappedDesign::has_unconfirmed_components().
//
// External I/O: nets of IOPIN ports that are not already reachable through a
// power-source header get synthesized perimeter pin headers (J<n>, at most 8
// pins each), labelled with the net names.
//
// Diode polarity rule (why names, not indices): LTspice's diode/LED symbols
// list the anode first (A = pin 1, K = pin 2), KiCad's footprints put the
// cathode on square pad 1. Binding by index would solder every diode in
// backwards; binding "K" -> pad 1 and "A" -> pad 2 matches the cathode band.
//
// Op-amps (Phases 6A / 6B)
//   Op-amp pins are bound by ROLE (In+, In-, V+, V-, OUT), never by SPICE
//   order. The package capacity comes from the part number in the Value or
//   symbol name (TLC2274 / LM324 / TL074 / TL084 -> 4 op-amps, TL072 / LM358
//   / NE5532 -> 2) or from the number of units drawn (U1A..U1D). DIP-8 and
//   SOIC-8 share one pinout per capacity, as do DIP-14 and SOIC-14:
//     single 8-pin : 2 In-, 3 In+, 4 V-, 6 OUT, 7 V+
//     dual   8-pin : A 1 OUT / 2 In- / 3 In+, B 5 In+ / 6 In- / 7 OUT, 4 V-, 8 V+
//     quad  14-pin : A 1/2/3, B 7/6/5, C 8 OUT / 9 In- / 10 In+,
//                    D 14 OUT / 13 In- / 12 In+, 4 V+, 11 V-
//   A footprint override that moves an op-amp to another of these packages
//   re-derives the map for it. For other TLC / TLV parts the last digit of the
//   type number gives the capacity (TLC2254, TLC27L4 -> 4); if it cannot be
//   derived ("TLC"), a warning asks for a datasheet check.
//
// Instrumentation amps (AD620/623/627, INA118/126/128/129/333)
//   Recognised by part number before the op-amps, on DIP-8 or SOIC-8:
//     1 RG, 2 -IN, 3 +IN, 4 -Vs, 5 REF, 6 OUT, 7 +Vs, 8 RG
//   Drawn with an op-amp symbol they have no RG and REF pins; the mapper then
//   warns that the gain is fixed at its minimum and that REF floats.
//   AD8220/8221/8226/8227 have their own pinout (SOIC-8 / MSOP parts):
//     1 -IN, 2 RG, 3 RG, 4 +IN, 5 -Vs, 6 REF, 7 OUT, 8 +Vs
//
// Parts recognised by number (Phase 6C, spice/part_names.hpp)
//   Their pins are bound by role name (several spellings each):
//     555 timers (DIP-8), PC817 (DIP-4) and 4N25 (DIP-6) optocouplers,
//     78xx / 79xx / LM317-type regulators (TO-220; 78Lxx / 79Lxx TO-92),
//     LM386 (DIP-8; LTspice's SpiceOrder is not its pad numbering),
//     LM311 (DIP-8), LM393 (dual op-amp pinout), LM339 (its own quad pinout).
//   Any other IC is bound by pad number: numeric pin names, else the .asy
//   SpiceOrder values, else the pin position, on the smallest DIP that fits.
//
// Transistors
//   Bound by lead name for the package: TO-92 E-B-C / S-G-D (C-B-E for the
//   BC3xx / BC5xx types), TO-220 B-C-E / G-D-S; choosing the other package in
//   the review re-derives the order. The bulk pin of nmos4 / pmos4 has no
//   lead on a discrete part and is left out (with a note if it was wired to
//   anything but the source).
//
// Multi-unit ICs drawn in part
//   Units share the supply pads. If only one unit has its supply pins wired,
//   the other units' open pins do not count as a conflict.
//
// Zero-pin IC guard (Phase 6B)
//   An IC ("U"/"X" designator or IC category) whose symbol geometry is
//   unknown (no .asy found, e.g. INA128) has 0 pins, so the netlist holds no
//   connection for it. The mapper reports "IC <ref> has 0 mapped pins
//   (symbol .asy missing or unmapped)" and keeps it NeedsReview even under
//   an override; router::DrcChecker independently fails a board with a
//   placed IC whose pads carry no net.
//
// SMD + LabDIY (Phase 6B)
//   map(graph, overrides, RulePreset::LabDIY) warns for every part on an SMD
//   footprint: 0.80 mm DIY traces exceed 0.60 mm SOIC lands.
//
// Units: none of its own (footprints are in nm, nets are logical).
// Callers / dependencies
//   future placer + GUI review table. Depends on spice/circuit_graph and
//   footprint/footprint_db.
#pragma once

#include "footprint/design_rules.hpp"
#include "footprint/footprint_db.hpp"
#include "spice/circuit_graph.hpp"

#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace pcb::footprint {

/// Caller/GUI decision for one component. Its mere presence in the
/// OverrideMap confirms the component (clears NeedsReview), provided the
/// resulting footprint and pin mapping are valid.
struct ComponentOverride {
    /// Footprint to use; nullopt keeps the mapper's suggestion.
    std::optional<std::string> footprint_id;
    /// Pin key -> pad number, merged over the suggested mapping. Keys are the
    /// SPICE pin name ("C", "In+") or "<unit>:<name>" for pins of a
    /// consolidated multi-unit IC ("B:OUT").
    std::map<std::string, std::uint32_t> pin_to_pad;
};

/// @brief Overrides keyed by reference designator (matched case-insensitively).
using OverrideMap = std::map<std::string, ComponentOverride, std::less<>>;

/// @brief Key used in ComponentOverride::pin_to_pad / MappedComponent::pin_to_pad:
///        the pin name, or "<unit>:<name>" for pins of merged multi-unit ICs.
[[nodiscard]] std::string pin_key(const spice::SpicePin& pin);

/// @brief One physical part: footprint suggestion, pad-to-net binding, review state.
struct MappedComponent {
    std::string ref;
    std::string value;
    std::string silkscreen_label;  ///< "R1: 10k", or "R1" when value is empty
    std::string symbol;            ///< LTspice symbol ("" for synthesized I/O headers)
    spice::ComponentCategory category = spice::ComponentCategory::Unknown;

    std::string                 footprint_id;  ///< empty if unresolved
    std::optional<FootprintDef> footprint;     ///< nullopt if unresolved
    spice::FootprintConfidence  confidence = spice::FootprintConfidence::NeedsReview;
    bool is_perimeter_anchored = false;
    bool is_generated_io_header = false;  ///< synthesized for IOPIN nets
    bool is_confirmed_by_override = false;

    std::map<std::uint32_t, spice::NetId> pad_nets;    ///< pad number -> net
    std::map<std::string, std::uint32_t>  pin_to_pad;  ///< pin key -> pad actually used
    std::map<std::uint32_t, std::string>  pad_labels;  ///< per-pad silkscreen text (headers)

    /// @return true if a footprint has been chosen.
    [[nodiscard]] bool is_resolved() const noexcept { return footprint.has_value(); }
    /// @return The pad's net, or invalid() if the pad is unbound (not connected).
    [[nodiscard]] spice::NetId net_of_pad(std::uint32_t pad) const noexcept {
        auto it = pad_nets.find(pad);
        return it == pad_nets.end() ? spice::NetId::invalid() : it->second;
    }
};

/// @brief A mapping diagnostic, tagged with the component it concerns.
struct MapWarning {
    std::string ref;  ///< component concerned, empty if global
    std::string message;
};

/// @brief The mapped board-to-be: all parts plus diagnostics.
struct MappedDesign {
    std::vector<MappedComponent> components;
    std::vector<MapWarning>      warnings;
    /// Net names indexed by spice::NetId::index() (copied from the
    /// CircuitGraph), so later stages can name nets without the graph.
    std::vector<std::string>     net_names;

    /// @brief The review lock: true while any part is NeedsReview. O(n).
    [[nodiscard]] bool has_unconfirmed_components() const noexcept;
    /// @return Designators still needing review, in component order. O(n).
    [[nodiscard]] std::vector<std::string> unconfirmed_refs() const;
    /// @return Part by designator (case-insensitive), or nullptr. O(n).
    [[nodiscard]] const MappedComponent* find(std::string_view ref) const noexcept;
};

/// @brief "REF: VALUE", or "REF" when the value is empty.
[[nodiscard]] std::string make_silkscreen_label(std::string_view ref, std::string_view value);

/// @brief Stateless mapper; map() is a pure function of its inputs (deterministic).
class ComponentMapper {
public:
    /// @brief Maps every component and synthesizes I/O headers.
    /// @param graph     Phase 1 netlist.
    /// @param overrides GUI decisions; presence confirms a component.
    /// @param preset    Manufacturing preset the board is made for, if known:
    ///                  LabDIY adds a warning for every SMD footprint.
    /// @return The mapped design. O(components · pins + overrides).
    /// @note Never throws on bad overrides: they become warnings and keep the lock.
    [[nodiscard]] MappedDesign map(const spice::CircuitGraph& graph, const OverrideMap& overrides = {},
                                   std::optional<RulePreset> preset = std::nullopt) const;
};

}  // namespace pcb::footprint
