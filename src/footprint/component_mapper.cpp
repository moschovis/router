// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file component_mapper.cpp
// @brief Footprint suggestion, name-based pin binding, override validation
//        and I/O header synthesis (see component_mapper.hpp).
#include "footprint/component_mapper.hpp"

#include <algorithm>
#include <set>
#include <utility>

namespace pcb::footprint {

namespace {

using spice::CircuitGraph;
using spice::ComponentCategory;
using spice::FootprintConfidence;
using spice::NetId;
using spice::SpiceComponent;
using spice::SpicePin;

using PinMap = std::map<std::string, std::uint32_t>;

[[nodiscard]] std::string lower(std::string_view s) {
    std::string out{s};
    for (char& c : out) c = spice::ascii_lower(c);
    return out;
}

/// "Opamps\\opamp2" -> "opamp2"
[[nodiscard]] std::string symbol_base(std::string_view symbol) {
    const std::size_t slash = symbol.find_last_of("\\/");
    return lower(slash == std::string_view::npos ? symbol : symbol.substr(slash + 1));
}

/// @brief A suggested footprint plus the complete pin-key -> pad mapping for it.
struct Suggestion {
    std::string              footprint_id;  // empty: none
    PinMap                   pin_map;
    std::vector<std::string> notes;         // become warnings
};

/// @return true if the component has a pin with this name.
[[nodiscard]] bool has_pin(const SpiceComponent& c, std::string_view name) {
    return std::ranges::any_of(c.pins, [&](const SpicePin& p) { return p.name == name; });
}

/// @brief Fallback mapping pin i -> pad i (SPICE order) for unknown pinouts.
[[nodiscard]] PinMap by_index(const SpiceComponent& c) {
    PinMap m;
    for (const SpicePin& p : c.pins) m.emplace(pin_key(p), p.index);
    return m;
}

/// @brief Explicit name -> pad table (the normal, polarity-safe path).
[[nodiscard]] PinMap by_name(std::initializer_list<std::pair<const char*, std::uint32_t>> names) {
    PinMap m;
    for (const auto& [n, pad] : names) m.emplace(n, pad);
    return m;
}

/// @brief Smallest DIP that has `pins` pads, or "" if none.
[[nodiscard]] std::string dip_for(std::size_t pins) {
    if (pins <= 8) return "DIP-8";
    if (pins <= 14) return "DIP-14";
    if (pins <= 16) return "DIP-16";
    return {};
}

/// @brief Electrical role of an op-amp symbol pin.
enum class OpampRole : std::uint8_t { None, InPlus, InMinus, VPlus, VMinus, Out };

/// @return The role of a pin name of LTspice's op-amp symbols. Matched
///         case-insensitively: the stock symbols spell "In+", "In-", "V+",
///         "V-", "OUT", but vendor .asy files also use "IN+", "Out", ...
[[nodiscard]] OpampRole opamp_role(std::string_view n) {
    const std::string l = lower(n);
    if (l == "in+") return OpampRole::InPlus;
    if (l == "in-") return OpampRole::InMinus;
    if (l == "v+") return OpampRole::VPlus;
    if (l == "v-") return OpampRole::VMinus;
    if (l == "out") return OpampRole::Out;
    return OpampRole::None;
}

/// @return true for the pin names of LTspice's op-amp symbols.
[[nodiscard]] bool is_opamp_pin(std::string_view n) { return opamp_role(n) != OpampRole::None; }

/// @return true if every pin is an op-amp pin and the inputs and output are
///         all present: the symbol IS an op-amp, whatever it is called
///         (opamp2, a vendor part such as Opamps\LT1001, a custom .asy).
[[nodiscard]] bool looks_like_opamp(const SpiceComponent& c) {
    if (c.pins.empty() || !std::ranges::all_of(c.pins, [](const SpicePin& p) { return is_opamp_pin(p.name); }))
        return false;
    const auto has = [&](OpampRole r) {
        return std::ranges::any_of(c.pins, [&](const SpicePin& p) { return opamp_role(p.name) == r; });
    };
    return has(OpampRole::InPlus) && has(OpampRole::InMinus) && has(OpampRole::Out);
}

/// @brief Unrecognised IC: smallest DIP, pins in SPICE order, plus a warning.
[[nodiscard]] Suggestion generic_ic(const SpiceComponent& c) {
    Suggestion s;
    s.footprint_id = dip_for(c.pins.size());
    if (s.footprint_id.empty()) {
        s.notes.push_back("IC with " + std::to_string(c.pins.size()) +
                          " pins has no built-in DIP footprint; choose one via override");
        return s;
    }
    s.pin_map = by_index(c);
    s.notes.push_back("unrecognized IC pinout for symbol '" + c.symbol + "': pins provisionally mapped to " +
                      s.footprint_id + " pads in SPICE order; verify against the datasheet");
    return s;
}

/// @brief Op-amps: LM741/TL071 (single), TL072/LM358 (dual), LM324/TL074 (quad).
///        For multi-unit parts every unit's V+/V- pin maps to the ONE shared
///        supply pad, which de-duplicates the supply connections.
[[nodiscard]] Suggestion opamp(const SpiceComponent& c) {
    if (!std::ranges::all_of(c.pins, [](const SpicePin& p) { return is_opamp_pin(p.name); }))
        return generic_ic(c);

    std::vector<std::string> units;  // in pin order (Phase 1 sorts them A, B, ...)
    for (const SpicePin& p : c.pins)
        if (std::ranges::find(units, p.unit) == units.end()) units.push_back(p.unit);

    Suggestion s;
    if (units.size() == 1 && units.front().empty()) {
        // Industry-standard single op-amp DIP-8 (LM741, TL071, NE5534, OP07):
        // 1 offset null, 2 In-, 3 In+, 4 V-, 5 offset null, 6 OUT, 7 V+, 8 NC.
        // Bound by ROLE, never by SPICE order (In+, In-, V+, V-, OUT would
        // otherwise land on pads 1..5 and swap the inputs with the nulls).
        s.footprint_id = "DIP-8";
        for (const SpicePin& p : c.pins) {
            std::uint32_t pad = 0;
            switch (opamp_role(p.name)) {
                case OpampRole::InMinus: pad = 2; break;
                case OpampRole::InPlus: pad = 3; break;
                case OpampRole::VMinus: pad = 4; break;
                case OpampRole::Out: pad = 6; break;
                case OpampRole::VPlus: pad = 7; break;
                case OpampRole::None: break;  // excluded by the all_of() check above
            }
            s.pin_map.emplace(p.name, pad);
        }
        const auto has_role = [&](OpampRole r) {
            return std::ranges::any_of(c.pins, [&](const SpicePin& p) { return opamp_role(p.name) == r; });
        };
        if (!has_role(OpampRole::VPlus) || !has_role(OpampRole::VMinus))
            s.notes.push_back("op-amp symbol '" + c.symbol +
                              "' has no supply pins: DIP-8 pads 4 (V-) and 7 (V+) stay unconnected");
        return s;
    }

    struct Side { std::uint32_t out, inm, inp; };
    std::vector<Side> sides;
    std::uint32_t vplus = 0, vminus = 0;
    if (units.size() == 2) {
        s.footprint_id = "DIP-8";
        sides = {{1, 2, 3}, {7, 6, 5}};
        vplus = 8;
        vminus = 4;
    } else if (units.size() == 4) {
        s.footprint_id = "DIP-14";
        sides = {{1, 2, 3}, {7, 6, 5}, {8, 9, 10}, {14, 13, 12}};
        vplus = 4;
        vminus = 11;
    } else {
        return generic_ic(c);
    }
    for (const SpicePin& p : c.pins) {
        const auto u = static_cast<std::size_t>(std::ranges::find(units, p.unit) - units.begin());
        std::uint32_t pad = 0;
        switch (opamp_role(p.name)) {
            case OpampRole::Out: pad = sides[u].out; break;
            case OpampRole::InMinus: pad = sides[u].inm; break;
            case OpampRole::InPlus: pad = sides[u].inp; break;
            case OpampRole::VPlus: pad = vplus; break;
            case OpampRole::VMinus:
            case OpampRole::None: pad = vminus; break;  // None excluded by the all_of() check above
        }
        s.pin_map.emplace(pin_key(p), pad);  // shared V+/V- of all units land on one pad
    }
    return s;
}

/// @brief Default footprint + pin map for a component (no overrides applied).
[[nodiscard]] Suggestion suggest(const SpiceComponent& c) {
    Suggestion s;
    if (c.pins.empty()) {
        s.notes.push_back("symbol '" + c.symbol +
                          "' has no known pins, so no footprint can be suggested; select one via override");
        return s;
    }
    const std::string base = symbol_base(c.symbol);
    auto set = [&](std::string id, PinMap m) {
        s.footprint_id = std::move(id);
        s.pin_map = std::move(m);
        return s;
    };

    // Standard LTspice symbols: bind by pin NAME.
    if (base == "res") return set("Resistor_Axial_P7.62mm", by_name({{"A", 1}, {"B", 2}}));
    if (base == "cap") return set("Cap_Radial_P2.54mm", by_name({{"A", 1}, {"B", 2}}));
    if (base == "polcap") return set("Cap_Electrolytic_P2.54mm", by_name({{"+", 1}, {"-", 2}}));
    if (base == "ind") return set("Inductor_Axial_P10.16mm", by_name({{"A", 1}, {"B", 2}}));
    // Diodes/LEDs: cathode "K" -> square pad 1, anode "A" -> pad 2, by NAME.
    // (LTspice's own order is A = 1, K = 2: binding by index would reverse them.)
    if (base == "diode" || base == "zener") return set("Diode_Axial_P7.62mm", by_name({{"K", 1}, {"A", 2}}));
    if (base == "led") return set("LED_5mm_P2.54mm", by_name({{"K", 1}, {"A", 2}}));
    if (base == "voltage" || base == "current")
        return set("PinHeader_1x02_P2.54mm", by_name({{"+", 1}, {"-", 2}}));
    if (base == "npn" || base == "pnp") return set("TO-92_Inline_P2.54mm", by_name({{"E", 1}, {"B", 2}, {"C", 3}}));
    if (base == "nmos" || base == "pmos") return set("TO-92_Inline_P2.54mm", by_name({{"S", 1}, {"G", 2}, {"D", 3}}));
    if (base == "opamp" || base == "opamp2" || base == "universalopamp2") return opamp(c);
    if (!c.unit_refs.empty() && std::ranges::all_of(c.pins, [](const SpicePin& p) { return is_opamp_pin(p.name); }))
        return opamp(c);
    // Named op-amp symbols (Opamps\LT1001, a vendor .asy, ...): a single
    // unit whose pins are exactly the op-amp roles. Before Phase 6A these
    // fell through to generic_ic() and were bound in SPICE order.
    if (looks_like_opamp(c)) return opamp(c);

    // Custom symbols (.asy from the search path): guess from the category.
    const std::size_t n = c.pins.size();
    switch (c.category) {
        case ComponentCategory::Resistor:
            if (n == 2) return set("Resistor_Axial_P7.62mm", by_index(c));
            break;
        case ComponentCategory::Capacitor:
            if (n == 2) return set("Cap_Radial_P2.54mm", by_index(c));
            break;
        case ComponentCategory::PolarizedCapacitor:
            if (n == 2)
                return set("Cap_Electrolytic_P2.54mm",
                           has_pin(c, "+") && has_pin(c, "-") ? by_name({{"+", 1}, {"-", 2}}) : by_index(c));
            break;
        case ComponentCategory::Inductor:
            if (n == 2) return set("Inductor_Axial_P10.16mm", by_index(c));
            break;
        case ComponentCategory::Diode:
            if (n == 2)
                return set("Diode_Axial_P7.62mm",
                           has_pin(c, "K") && has_pin(c, "A") ? by_name({{"K", 1}, {"A", 2}}) : by_index(c));
            break;
        case ComponentCategory::Transistor:
            if (n == 3) return set("TO-92_Inline_P2.54mm", by_index(c));
            break;
        case ComponentCategory::PowerSource:
            if (n == 2) return set("PinHeader_1x02_P2.54mm", by_index(c));
            break;
        case ComponentCategory::Connector:
            if (n <= static_cast<std::size_t>(kMaxPinHeaderPins))
                return set(make_pin_header_1xN(static_cast<int>(n)).id, by_index(c));
            break;
        case ComponentCategory::IC:
            return generic_ic(c);
        case ComponentCategory::Unknown:
            break;
    }
    s.notes.push_back("unrecognized symbol '" + c.symbol + "' (" + std::string{spice::to_string(c.category)} +
                      ", " + std::to_string(n) + " pins): select a footprint via override");
    return s;
}

/// @brief Case-insensitive override lookup; records which keys were used.
[[nodiscard]] const ComponentOverride* find_override(const OverrideMap& overrides, std::string_view ref,
                                                     std::set<std::string>& used) {
    for (const auto& [key, ov] : overrides) {
        if (spice::iequals(key, ref)) {
            used.insert(key);
            return &ov;
        }
    }
    return nullptr;
}

}  // namespace

// ---------------------------------------------------------------------------

std::string pin_key(const spice::SpicePin& pin) {
    return pin.unit.empty() ? pin.name : pin.unit + ":" + pin.name;
}

std::string make_silkscreen_label(std::string_view ref, std::string_view value) {
    std::string s{ref};
    if (!value.empty()) s.append(": ").append(value);
    return s;
}

bool MappedDesign::has_unconfirmed_components() const noexcept {
    return std::ranges::any_of(components, [](const MappedComponent& m) {
        return m.confidence == FootprintConfidence::NeedsReview;
    });
}

std::vector<std::string> MappedDesign::unconfirmed_refs() const {
    std::vector<std::string> out;
    for (const MappedComponent& m : components)
        if (m.confidence == FootprintConfidence::NeedsReview) out.push_back(m.ref);
    return out;
}

const MappedComponent* MappedDesign::find(std::string_view ref) const noexcept {
    auto it = std::ranges::find_if(components, [&](const MappedComponent& m) { return spice::iequals(m.ref, ref); });
    return it == components.end() ? nullptr : &*it;
}

MappedDesign ComponentMapper::map(const CircuitGraph& graph, const OverrideMap& overrides) const {
    MappedDesign d;
    d.net_names.reserve(graph.nets.size());
    for (const auto& n : graph.nets) d.net_names.push_back(n.name);
    auto warn = [&](std::string_view ref, std::string msg) { d.warnings.push_back({std::string{ref}, std::move(msg)}); };
    std::set<std::string> used_overrides;

    for (const SpiceComponent& c : graph.components) {
        MappedComponent m;
        m.ref = c.ref;
        m.value = c.value;
        m.silkscreen_label = make_silkscreen_label(c.ref, c.value);
        m.symbol = c.symbol;
        m.category = c.category;
        m.confidence = c.confidence;

        Suggestion s = suggest(c);
        for (std::string& note : s.notes) warn(c.ref, std::move(note));

        const ComponentOverride* ov = find_override(overrides, c.ref, used_overrides);
        bool ok = true;
        std::string fp_id = s.footprint_id;
        PinMap pin_map = std::move(s.pin_map);

        if (ov != nullptr) {
            if (ov->footprint_id) {
                if (const FootprintDef* f = find_footprint(*ov->footprint_id)) {
                    fp_id = f->id;
                    // Nothing suggested (e.g. custom symbol): start from SPICE order.
                    if (pin_map.empty()) pin_map = by_index(c);
                } else {
                    warn(c.ref, "override names unknown footprint '" + *ov->footprint_id + "'");
                    ok = false;
                }
            }
            for (const auto& [key, pad] : ov->pin_to_pad) {
                const bool exists = std::ranges::any_of(c.pins, [&](const SpicePin& p) { return pin_key(p) == key; });
                if (!exists) {
                    warn(c.ref, "override maps unknown pin '" + key + "'");
                    ok = false;
                    continue;
                }
                pin_map[key] = pad;
            }
        }

        const FootprintDef* fp = fp_id.empty() ? nullptr : find_footprint(fp_id);
        if (fp == nullptr) {
            if (ov != nullptr) warn(c.ref, "override does not select a footprint; component stays unresolved");
            m.confidence = FootprintConfidence::NeedsReview;
            d.components.push_back(std::move(m));
            continue;
        }
        m.footprint_id = fp->id;
        m.footprint = *fp;
        m.is_perimeter_anchored = fp->is_perimeter_anchored;

        for (const SpicePin& p : c.pins) {
            const std::string key = pin_key(p);
            auto it = pin_map.find(key);
            if (it == pin_map.end()) {
                warn(c.ref, "pin '" + key + "' is not mapped to any pad of " + fp->id);
                ok = false;
                continue;
            }
            const std::uint32_t pad = it->second;
            const PadDef* pd = fp->find_pad(pad);
            if (pd == nullptr || !pd->plated) {
                warn(c.ref, "pin '" + key + "' maps to pad " + std::to_string(pad) + ", which " + fp->id +
                                (pd == nullptr ? " does not have" : " has only as a non-plated hole"));
                ok = false;
                continue;
            }
            auto [bound, inserted] = m.pad_nets.emplace(pad, p.net);
            if (!inserted && bound->second != p.net) {
                warn(c.ref, "pad " + std::to_string(pad) + " would join nets '" + graph.net(bound->second).name +
                                "' and '" + p.net_name + "' (pin '" + key + "')");
                ok = false;
                continue;
            }
            m.pin_to_pad[key] = pad;
        }
        if (c.pins.empty())
            warn(c.ref, "no pins are known for symbol '" + c.symbol + "': the pads of " + fp->id +
                            " are left unconnected");

        if (m.is_perimeter_anchored)
            for (const auto& [pad, net] : m.pad_nets) m.pad_labels[pad] = graph.net(net).name;

        if (!ok) {
            m.confidence = FootprintConfidence::NeedsReview;
        } else if (ov != nullptr) {
            m.confidence = FootprintConfidence::AutoMatched;
            m.is_confirmed_by_override = true;
        }
        d.components.push_back(std::move(m));
    }

    for (const auto& [key, ov] : overrides) {
        (void)ov;
        if (!used_overrides.contains(key)) warn(key, "override for unknown component '" + key + "' ignored");
    }

    // -- Perimeter headers for IOPIN nets ------------------------------------------
    // Port order follows CircuitGraph::external_ports (file order), and refs are
    // the next free J<n>, so the output is deterministic for a given schematic.
    std::set<NetId> exposed;
    for (const MappedComponent& m : d.components)
        if (m.is_perimeter_anchored)
            for (const auto& [pad, net] : m.pad_nets) exposed.insert(net);

    std::vector<NetId> io_nets;
    for (const spice::ExternalPort& port : graph.external_ports) {
        const spice::LogicalNet* net = graph.find_net(port.net_name);
        if (net == nullptr) {
            warn({}, "I/O port '" + port.net_name + "' has no component pins; no header pin generated");
            continue;
        }
        if (exposed.contains(net->id) || std::ranges::find(io_nets, net->id) != io_nets.end()) continue;
        io_nets.push_back(net->id);
    }

    std::set<std::string> taken;
    for (const MappedComponent& m : d.components) taken.insert(lower(m.ref));
    int next_j = 1;
    for (std::size_t first = 0; first < io_nets.size(); first += kMaxPinHeaderPins) {
        const std::size_t count = std::min<std::size_t>(kMaxPinHeaderPins, io_nets.size() - first);
        while (taken.contains("j" + std::to_string(next_j))) ++next_j;
        MappedComponent h;
        h.ref = "J" + std::to_string(next_j++);
        taken.insert(lower(h.ref));
        h.category = ComponentCategory::Connector;
        h.footprint = make_pin_header_1xN(static_cast<int>(count));
        h.footprint_id = h.footprint->id;
        h.confidence = FootprintConfidence::AutoMatched;
        h.is_perimeter_anchored = true;
        h.is_generated_io_header = true;
        for (std::size_t k = 0; k < count; ++k) {
            const auto pad = static_cast<std::uint32_t>(k + 1);
            const spice::LogicalNet& net = graph.net(io_nets[first + k]);
            h.pad_nets.emplace(pad, net.id);
            h.pad_labels.emplace(pad, net.name);
            h.value += (k == 0 ? "" : "/") + net.name;
        }
        h.silkscreen_label = make_silkscreen_label(h.ref, h.value);
        d.components.push_back(std::move(h));
    }
    return d;
}

}  // namespace pcb::footprint
