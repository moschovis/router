// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// Phase 2B: LTspice logical components -> physical THT footprints.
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
#pragma once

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

/// Keyed by reference designator (matched case-insensitively).
using OverrideMap = std::map<std::string, ComponentOverride, std::less<>>;

/// Key used in ComponentOverride::pin_to_pad / MappedComponent::pin_to_pad.
[[nodiscard]] std::string pin_key(const spice::SpicePin& pin);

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

    [[nodiscard]] bool is_resolved() const noexcept { return footprint.has_value(); }
    /// invalid() if the pad is unbound (not connected).
    [[nodiscard]] spice::NetId net_of_pad(std::uint32_t pad) const noexcept {
        auto it = pad_nets.find(pad);
        return it == pad_nets.end() ? spice::NetId::invalid() : it->second;
    }
};

struct MapWarning {
    std::string ref;  ///< component concerned, empty if global
    std::string message;
};

struct MappedDesign {
    std::vector<MappedComponent> components;
    std::vector<MapWarning>      warnings;

    [[nodiscard]] bool has_unconfirmed_components() const noexcept;
    [[nodiscard]] std::vector<std::string> unconfirmed_refs() const;
    [[nodiscard]] const MappedComponent* find(std::string_view ref) const noexcept;
};

[[nodiscard]] std::string make_silkscreen_label(std::string_view ref, std::string_view value);

class ComponentMapper {
public:
    [[nodiscard]] MappedDesign map(const spice::CircuitGraph& graph,
                                   const OverrideMap& overrides = {}) const;
};

}  // namespace pcb::footprint
