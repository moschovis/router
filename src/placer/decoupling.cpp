// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file decoupling.cpp
// @brief Supply net / pin recognition and the balanced capacitor-to-IC
//        assignment (see decoupling.hpp for the rules and units).
#include "placer/decoupling.hpp"

#include "spice/part_names.hpp"

#include <algorithm>
#include <array>
#include <cstdlib>
#include <map>
#include <set>
#include <tuple>
#include <utility>

namespace pcb::placer {

namespace {

using footprint::MappedComponent;
using spice::ComponentCategory;
using spice::NetId;

[[nodiscard]] std::string lower(std::string_view s) {
    std::string out{s};
    for (char& c : out) c = spice::ascii_lower(c);
    return out;
}
[[nodiscard]] constexpr bool is_digit(char c) noexcept { return c >= '0' && c <= '9'; }

/// @brief "+5v", "-12v", "3v3", "5.0v", "+15": an optional sign, digits, and a
///        'v' — or, without the 'v', a mandatory sign (a bare "15" is a node
///        number, not a voltage).
[[nodiscard]] bool is_voltage_name(std::string_view s) noexcept {
    const bool sign = !s.empty() && (s.front() == '+' || s.front() == '-');
    if (sign) s.remove_prefix(1);
    std::size_t digits = 0, volts = 0;
    for (const char c : s) {
        if (is_digit(c)) ++digits;
        else if (spice::ascii_lower(c) == 'v') ++volts;
        else if (c != '.') return false;
    }
    return digits > 0 && is_digit(s.front()) && (volts == 1 || (volts == 0 && sign));
}

/// @brief One IC supply pad that capacitors can be assigned to.
struct SupplyPin {
    std::size_t   ic;
    std::uint32_t pad;
    NetId         net;
};

/// @return "V+" for the pin key "A:V+" (multi-unit ICs) or "V+#2".
[[nodiscard]] std::string_view bare_pin_name(std::string_view key) noexcept {
    if (const std::size_t colon = key.find(':'); colon != std::string_view::npos) key.remove_prefix(colon + 1);
    if (const std::size_t hash = key.find('#'); hash != std::string_view::npos && hash > 0) key = key.substr(0, hash);
    return key;
}

[[nodiscard]] bool is_linear_regulator(const MappedComponent& m) noexcept {
    return spice::is_regulator(spice::identify_part(m.value)) || spice::is_regulator(spice::identify_part(m.symbol));
}

}  // namespace

bool is_supply_net_name(std::string_view name) noexcept {
    if (spice::is_ground_name(name)) return false;
    static constexpr std::array<std::string_view, 10> kStems = {"vcc", "vdd", "vee", "vss",  "avdd",
                                                                "dvdd", "avcc", "dvcc", "vbat", "vsup"};
    const auto starts = [&](std::string_view s, std::string_view stem) {
        return s.size() >= stem.size() && spice::iequals(s.substr(0, stem.size()), stem);
    };
    std::string_view s = name;
    if (s.size() > 1 && (s.front() == '+' || s.front() == '-')) s.remove_prefix(1);  // "+VCC"
    if (std::ranges::any_of(kStems, [&](std::string_view stem) { return starts(s, stem); })) return true;
    for (const std::string_view exact : {"v+", "v-", "+v", "-v", "vs", "vs+", "vs-", "+vs", "-vs", "vpos", "vneg"})
        if (spice::iequals(name, exact)) return true;
    return is_voltage_name(name);
}

bool is_supply_pin_name(std::string_view name) noexcept {
    // The spellings of supply nets cover those of pins; plain voltages do not
    // occur as pin names, and "V1" / "VO" are not supplies.
    return !is_voltage_name(name) && is_supply_net_name(name);
}

std::vector<DecouplingPair> find_decoupling_pairs(const std::vector<const MappedComponent*>& comps,
                                                  const std::vector<std::string>& net_names) {
    const auto name_of = [&](NetId n) -> std::string_view {
        return n.valid() && n.index() < net_names.size() ? std::string_view{net_names[n.index()]} : std::string_view{};
    };
    const auto is_ground = [&](NetId n) { return spice::is_ground_name(name_of(n)); };

    // 1. IC supply pins.
    std::vector<SupplyPin> pins;
    for (std::size_t i = 0; i < comps.size(); ++i) {
        const MappedComponent& m = *comps[i];
        if (m.category != ComponentCategory::IC || m.is_perimeter_anchored) continue;
        const bool regulator = is_linear_regulator(m);
        std::set<std::uint32_t> pads;  // units share supply pads: list each once
        for (const auto& [key, pad] : m.pin_to_pad) {
            const std::string n = lower(bare_pin_name(key));
            const bool supply = regulator ? n == "in" || n == "vin" || n == "vi" || n == "input" || n == "out" ||
                                                n == "vout" || n == "vo" || n == "output"
                                          : is_supply_pin_name(n);
            if (supply) pads.insert(pad);
        }
        if (pads.empty())
            for (const auto& [pad, net] : m.pad_nets)
                if (is_supply_net_name(name_of(net))) pads.insert(pad);
        for (const std::uint32_t pad : pads)
            if (const NetId net = m.net_of_pad(pad); net.valid() && !is_ground(net)) pins.push_back({i, pad, net});
    }
    if (pins.empty()) return {};

    // 2. Supply nets.
    std::set<NetId> supply;
    for (const SupplyPin& p : pins) supply.insert(p.net);
    for (const MappedComponent* m : comps)
        for (const auto& [pad, net] : m->pad_nets)
            if (!is_ground(net) && (m->category == ComponentCategory::PowerSource || is_supply_net_name(name_of(net))))
                supply.insert(net);

    // 3. Capacitors, ceramics first (see "Pairing" in the header).
    std::vector<std::size_t> caps;
    for (std::size_t i = 0; i < comps.size(); ++i) {
        const MappedComponent& m = *comps[i];
        if (m.category != ComponentCategory::Capacitor && m.category != ComponentCategory::PolarizedCapacitor) continue;
        if (!m.footprint || m.footprint->pads.size() != 2 || m.is_perimeter_anchored || m.pad_nets.size() != 2) continue;
        const NetId a = m.pad_nets.begin()->second, b = m.pad_nets.rbegin()->second;
        if (a == b) continue;  // shorted: no function, no preferred place
        const auto rail_or_ground = [&](NetId n) { return is_ground(n) || supply.contains(n); };
        if (rail_or_ground(a) && rail_or_ground(b)) caps.push_back(i);
    }
    std::ranges::stable_partition(caps,
                                  [&](std::size_t i) { return comps[i]->category == ComponentCategory::Capacitor; });

    // 4. Deal them out.
    std::vector<std::size_t> on_pin(pins.size(), 0);
    std::map<std::size_t, std::size_t> on_ic;
    std::vector<DecouplingPair> out;
    for (const std::size_t i : caps) {
        std::size_t best = pins.size();
        std::uint32_t best_cap_pad = 0;
        std::tuple<std::size_t, std::size_t, std::size_t> best_key;
        for (const auto& [cap_pad, net] : comps[i]->pad_nets) {
            for (std::size_t k = 0; k < pins.size(); ++k) {
                if (pins[k].net != net) continue;
                const std::tuple key{on_pin[k], on_ic[pins[k].ic], k};
                if (best == pins.size() || key < best_key) {
                    best = k;
                    best_key = key;
                    best_cap_pad = cap_pad;
                }
            }
        }
        if (best == pins.size()) continue;  // a rail capacitor with no IC on its rails
        ++on_pin[best];
        ++on_ic[pins[best].ic];
        out.push_back({i, pins[best].ic, best_cap_pad, pins[best].pad, pins[best].net});
    }
    std::ranges::sort(out, {}, &DecouplingPair::cap);
    return out;
}

std::vector<DecouplingPair> find_decoupling_pairs(const footprint::MappedDesign& design) {
    std::vector<const MappedComponent*> comps;
    comps.reserve(design.components.size());
    for (const MappedComponent& m : design.components) comps.push_back(&m);
    return find_decoupling_pairs(comps, design.net_names);
}

std::vector<DecouplingPair> find_decoupling_pairs(const PlacedBoard& board) {
    std::vector<const MappedComponent*> comps;
    comps.reserve(board.components.size());
    for (const PlacedComponent& c : board.components) comps.push_back(&c.component);
    return find_decoupling_pairs(comps, board.net_names);
}

std::int64_t decoupling_distance_nm(const PlacedBoard& board, const DecouplingPair& pair) {
    const auto pad_at = [&](std::size_t comp, std::uint32_t pin) {
        const PlacedComponent& c = board.components.at(comp);
        const auto& pads = c.footprint().pads;
        const auto it = std::ranges::find(pads, pin, &footprint::PadDef::pin);
        if (it == pads.end()) throw PlacerError("decoupling pair names a pad " + c.component.ref + " does not have");
        return c.absolute_pad_positions()[static_cast<std::size_t>(it - pads.begin())];
    };
    const Point2D<std::int64_t> a = pad_at(pair.cap, pair.cap_pad), b = pad_at(pair.ic, pair.ic_pad);
    return std::abs(a.x - b.x) + std::abs(a.y - b.y);
}

}  // namespace pcb::placer
