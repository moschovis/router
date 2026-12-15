// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file component_mapper.cpp
// @brief Footprint suggestion, name-based pin binding, override validation
//        and I/O header synthesis (see component_mapper.hpp).
#include "footprint/component_mapper.hpp"

#include "spice/part_names.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <optional>
#include <set>
#include <utility>

namespace pcb::footprint {

namespace {

using spice::CircuitGraph;
using spice::ComponentCategory;
using spice::FootprintConfidence;
using spice::NetId;
using spice::PartFamily;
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

/// @brief What to print on the board for a part: its value or, for an IC drawn
///        without one, the part number its LTspice symbol is named after
///        ("OpAmps\\OP177A" -> "OP177A"). O(length).
/// @return "OPAMP" for LTspice's generic op-amps, which are not real parts.
[[nodiscard]] std::string printed_value(const SpiceComponent& c) {
    if (c.category != ComponentCategory::IC) return c.value;
    const auto generic = [](std::string_view name) {
        const std::string n = symbol_base(name);
        return n.starts_with("universalopamp") || n.starts_with("opamp");
    };
    if (!c.value.empty()) return generic(c.value) ? "OPAMP" : c.value;
    if (generic(c.symbol)) return "OPAMP";
    const std::size_t slash = c.symbol.find_last_of("\\/");
    return slash == std::string::npos ? c.symbol : c.symbol.substr(slash + 1);
}

/// @brief nm -> "0.80" (two decimals, exact for whole 10 µm values).
[[nodiscard]] std::string format_mm2(Coord nm) {
    const Coord hundredths = (nm + 5'000) / 10'000;
    std::string frac = std::to_string(hundredths % 100);
    if (frac.size() < 2) frac.insert(0, "0");
    return std::to_string(hundredths / 100) + "." + frac;
}

/// @brief A suggested footprint plus the complete pin-key -> pad mapping for it.
struct Suggestion {
    std::string              footprint_id;  // empty: none
    PinMap                   pin_map;
    std::vector<std::string> notes;         // become warnings
    std::set<std::string>    unbonded;      // pin keys with no lead on the real part (see transistor())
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

/// @return The pin name as a pad number ("7" -> 7), or 0 if it is not one.
[[nodiscard]] std::uint32_t numeric_name(std::string_view n) noexcept {
    std::uint32_t v = 0;
    const auto [end, ec] = std::from_chars(n.data(), n.data() + n.size(), v);
    return ec == std::errc{} && end == n.data() + n.size() ? v : 0;
}

/// @brief Pin -> pad for an IC of unknown pinout, from the best evidence in
///        the symbol: (1) pins named "1", "2", ... are pad numbers; (2) the
///        .asy SpiceOrder values, which may have gaps (an LTspice inverter
///        uses 1, 6, 8 of an 8-pin gate); (3) the pin position 1..N. Each is
///        used only if all pins have distinct values. O(pins log pins).
[[nodiscard]] PinMap by_pin_number(const SpiceComponent& c) {
    const auto distinct = [&](auto number) {
        std::set<std::uint32_t> seen;
        return std::ranges::all_of(c.pins, [&](const SpicePin& p) {
            const std::uint32_t v = number(p);
            return v >= 1 && v <= 40 && seen.insert(v).second;  // 40: largest DIP
        });
    };
    const auto name_no = [](const SpicePin& p) { return numeric_name(p.name); };
    const auto order = [](const SpicePin& p) { return p.spice_order; };
    if (!distinct(name_no) && !distinct(order)) return by_index(c);
    const bool named = distinct(name_no);
    PinMap m;
    for (const SpicePin& p : c.pins) m.emplace(pin_key(p), named ? name_no(p) : order(p));
    return m;
}

/// @brief Accepted spellings (lower case) of one pin role and its pad.
struct PinRole {
    std::uint32_t                           pad;
    std::initializer_list<std::string_view> names;
};

/// @brief Binds every pin by role name, whatever the symbol's author called it
///        ("RST", "Reset"). A "#2" suffix (repeated name) is ignored.
/// @return The map, or nullopt as soon as one pin has no role: a partly
///         understood symbol must not be bound by guesswork. O(pins · names).
[[nodiscard]] std::optional<PinMap> by_role(const SpiceComponent& c, std::initializer_list<PinRole> roles) {
    PinMap m;
    for (const SpicePin& p : c.pins) {
        std::string n = lower(p.name);
        if (const std::size_t hash = n.find('#'); hash != std::string::npos && hash > 0) n.resize(hash);
        const auto it = std::ranges::find_if(
            roles, [&](const PinRole& r) { return std::ranges::find(r.names, n) != r.names.end(); });
        if (it == roles.end()) return std::nullopt;
        m.emplace(pin_key(p), it->pad);
    }
    return m;
}

/// @return Family named by the Value, else by the symbol name.
[[nodiscard]] PartFamily part_family(const SpiceComponent& c) noexcept {
    const PartFamily f = spice::identify_part(c.value);
    return f != PartFamily::None ? f : spice::identify_part(c.symbol);
}

/// @brief Explicit name -> pad table (the normal, polarity-safe path).
[[nodiscard]] PinMap by_name(std::initializer_list<std::pair<const char*, std::uint32_t>> names) {
    PinMap m;
    for (const auto& [n, pad] : names) m.emplace(n, pad);
    return m;
}

/// @brief Smallest common DIP that has `pins` pads, or "" if none.
[[nodiscard]] std::string dip_for(std::size_t pins) {
    for (const std::size_t n : {8U, 14U, 16U, 18U, 20U, 24U, 28U})
        if (pins <= n) return "DIP-" + std::to_string(n);
    return {};
}

/// @brief Electrical role of an op-amp symbol pin.
enum class OpampRole : std::uint8_t { None, InPlus, InMinus, VPlus, VMinus, Out };

/// @return The role of a pin name of LTspice's op-amp symbols. Matched
///         case-insensitively: the stock symbols spell "In+", "In-", "V+",
///         "V-", "OUT" (opamp.asy: "invin", "noninvin", "out"), but vendor
///         .asy files also use "IN+", "VCC", "GND", ...
[[nodiscard]] OpampRole opamp_role(std::string_view n) {
    const std::string l = lower(n);
    const auto is = [&](std::initializer_list<std::string_view> names) {
        return std::ranges::find(names, l) != names.end();
    };
    if (is({"in+", "+in", "+", "vin+", "inp", "noninvin"})) return OpampRole::InPlus;
    if (is({"in-", "-in", "-", "vin-", "inn", "invin"})) return OpampRole::InMinus;
    if (is({"v+", "+v", "vcc", "vdd", "vs+", "+vs", "vcc+", "vdd+"})) return OpampRole::VPlus;
    if (is({"v-", "-v", "vee", "vss", "vs-", "-vs", "vcc-", "vdd-", "gnd"})) return OpampRole::VMinus;
    if (is({"out", "vout", "output"})) return OpampRole::Out;
    return OpampRole::None;
}

/// @return true for the pin names of LTspice's op-amp symbols.
[[nodiscard]] bool is_opamp_pin(std::string_view n) { return opamp_role(n) != OpampRole::None; }

/// @return true if every pin is an op-amp pin, no role occurs twice in a unit
///         (a "V-" next to a "GND" is a comparator's), and the inputs and
///         output are all present: the symbol IS an op-amp, whatever it is
///         called (opamp2, a vendor part such as Opamps\LT1001, a custom .asy).
[[nodiscard]] bool looks_like_opamp(const SpiceComponent& c) {
    if (c.pins.empty() || !std::ranges::all_of(c.pins, [](const SpicePin& p) { return is_opamp_pin(p.name); }))
        return false;
    std::set<std::pair<std::string, OpampRole>> seen;
    for (const SpicePin& p : c.pins)
        if (!seen.emplace(p.unit, opamp_role(p.name)).second) return false;
    const auto has = [&](OpampRole r) {
        return std::ranges::any_of(c.pins, [&](const SpicePin& p) { return opamp_role(p.name) == r; });
    };
    return has(OpampRole::InPlus) && has(OpampRole::InMinus) && has(OpampRole::Out);
}

/// @brief Unrecognised IC (logic gate, vendor .asy, ...): the smallest DIP
///        whose pads cover the pin numbers (TO-92 up to 3), pins bound by
///        by_pin_number(), plus a warning.
[[nodiscard]] Suggestion generic_ic(const SpiceComponent& c) {
    Suggestion s;
    PinMap map = by_pin_number(c);
    std::size_t pads = c.pins.size();
    for (const auto& [key, pad] : map) pads = std::max<std::size_t>(pads, pad);
    s.footprint_id = pads <= 3 ? "TO-92_Inline_P2.54mm" : dip_for(pads);
    if (s.footprint_id.empty()) {
        s.notes.push_back("IC with " + std::to_string(c.pins.size()) +
                          " pins has no built-in DIP footprint; choose one via override");
        return s;
    }
    s.pin_map = std::move(map);
    s.notes.push_back("unrecognized IC pinout for symbol '" + c.symbol + "': pins provisionally mapped to " +
                      s.footprint_id + " pads in SPICE order; verify against the datasheet");
    return s;
}

/// @return true if `s` starts with any of the prefixes (case-insensitive).
[[nodiscard]] bool starts_with_any(std::string_view s, std::initializer_list<std::string_view> prefixes) {
    const std::string l = lower(s);
    return std::ranges::any_of(prefixes, [&](std::string_view p) { return l.starts_with(p); });
}

/// @brief Op-amps per package from a TI "TLC"/"TLV" part number: the LAST
///        digit of the type number counts them (TLC2254 -> 4, TLC27L2 -> 2,
///        TLC081 -> 1). An L or M between digits is the bias grade and is part
///        of the number ("27L4"); letters after it are suffixes ("2274ACN").
/// @return 4, 2 or 1; 0 if `base` (lower case) is another family or its number
///         does not tell ("tlc", "tlc2460").
[[nodiscard]] std::size_t ti_package_units(std::string_view base) {
    if (!base.starts_with("tlc") && !base.starts_with("tlv")) return 0;
    // Chopper-stabilized SINGLE op-amps: the one family that breaks the rule.
    if (base.starts_with("tlc2652") || base.starts_with("tlc2654")) return 1;
    const auto digit = [&](std::size_t i) { return i < base.size() && base[i] >= '0' && base[i] <= '9'; };
    std::size_t end = 3;
    while (digit(end) || (end < base.size() && (base[end] == 'l' || base[end] == 'm') && digit(end - 1) && digit(end + 1)))
        ++end;
    if (end < 6) return 0;  // shorter than "084": not a complete op-amp number
    switch (base[end - 1]) {
        case '4': return 4;
        case '2': return 2;
        case '1': return 1;
        default: return 0;
    }
}

/// @brief Op-amps per package, read from the part number in the Value or the
///        symbol name ("TLC2274", "LM324N", "Opamps\\TL072"). 0 = unknown.
///        Matched by PREFIX, so suffixes (A, CN, IDR, ...) do not matter and
///        a value such as "10k" can never match. Why it matters: a single
///        unit of a QUAD part must still use the quad pinout (unit A on
///        DIP-14 pads 1/2/3, V+ 4, V- 11), not the single op-amp's 2/3/6.
[[nodiscard]] std::size_t opamp_package_units(const SpiceComponent& c) {
    const PartFamily family = part_family(c);
    if (family == PartFamily::ComparatorQuad) return 4;
    if (family == PartFamily::ComparatorDual) return 2;
    for (const std::string_view text : {std::string_view{c.value}, std::string_view{c.symbol}}) {
        const std::size_t slash = text.find_last_of("\\/");  // "Opamps\TL072" -> "TL072"
        const std::string_view base = slash == std::string_view::npos ? text : text.substr(slash + 1);
        if (starts_with_any(base, {"tlc2274", "tlc274", "tlc2264", "lm324", "lm2902", "lmv324", "tl074", "tl084",
                                   "tl064", "mcp6004", "mcp6024"}))
            return 4;
        if (starts_with_any(base, {"tlc2272", "tlc272", "tlc2262", "lm358", "lm2904", "lmv358", "tl072", "tl082",
                                   "tl062", "ne5532", "mcp6002", "mcp6022", "lm4558", "rc4558", "lm833", "lm4562"}))
            return 2;
        if (starts_with_any(base, {"lt1014", "lf347", "lm348", "lm837", "mc3403", "ad824", "opa4"})) return 4;
        if (starts_with_any(base, {"lt1013", "lt1057", "ad822", "ad712", "lf353", "lf412", "lm1458", "mc1458",
                                   "mc4558", "njm4558", "ca3240"}))
            return 2;
        // Burr-Brown: OPA2134 / OPA2277 are duals, OPA227 and OPA277 singles.
        if (starts_with_any(base, {"opa2"}) && base.size() >= 7 && base[6] >= '0' && base[6] <= '9') return 2;
        if (const std::size_t units = ti_package_units(lower(base)); units != 0) return units;
    }
    return 0;
}

/// @return The part number of an op-amp whose package capacity is unknown, ""
///         if it is known or no part number is given ("opamp2", "").
[[nodiscard]] std::string unknown_opamp_part(const SpiceComponent& c) {
    if (opamp_package_units(c) != 0) return {};
    for (const std::string& name : {symbol_base(c.value), symbol_base(c.symbol)}) {
        const std::string l = lower(name);
        const bool part_number = l.size() >= 4 && l[0] >= 'a' && l[0] <= 'z' &&
                                 std::ranges::any_of(l, [](char ch) { return ch >= '0' && ch <= '9'; });
        if (!part_number || starts_with_any(l, {"opamp", "universalopamp", "level"})) continue;
        // Single op-amps in the usual DIP-8 pinout.
        if (starts_with_any(l, {"lm741", "ua741", "tl071", "tl081", "tl061", "ne5534", "op07", "op27", "op37", "lf351",
                                "lf355", "lf356", "lf357", "lt1001", "lt1007", "lt1028", "lm308", "lm318", "ca3130",
                                "ca3140", "ad820", "opa134", "opa227", "opa277", "opa604"}))
            return {};
        return name;
    }
    return {};
}

/// @brief Op-amp pin map for a package with `package_pins` pads (8 or 14).
///
/// Pinouts (identical for DIP and SOIC — both number pads counter-clockwise):
///   single, 8 pins : 2 In-, 3 In+, 4 V-, 6 OUT, 7 V+ (1/5 offset null, 8 NC)
///   dual,   8 pins : A 1 OUT 2 In- 3 In+, B 5 In+ 6 In- 7 OUT, 4 V-, 8 V+
///   quad,  14 pins : A 1/2/3, B 7/6/5, C 8 OUT 9 In- 10 In+, D 14/13/12
///                    (OUT/In-/In+), 4 V+, 11 V-
///   LM339, 14 pins : outputs 1/2/14/13 with In-/In+ 6-7 / 4-5 / 8-9 /
///                    10-11, 3 VCC, 12 GND: NOT the quad op-amp pinout
/// Every unit's V+/V- maps to the ONE shared supply pad (de-duplication).
/// Units are placed by their LETTER (A → first op-amp, B → second, ...),
/// so a schematic that only draws U1A and U1C still lands on the right pads.
/// @param units_hint Op-amps per package from the part number (0 = unknown).
/// @return The map, or nullopt (plus a reason in `why`) if the units do not fit.
[[nodiscard]] std::optional<PinMap> opamp_pin_map(const SpiceComponent& c, std::size_t package_pins,
                                                  std::size_t units_hint, std::string& why) {
    std::vector<std::string> units;  // in pin order (Phase 1 sorts them A, B, ...)
    for (const SpicePin& p : c.pins)
        if (std::ranges::find(units, p.unit) == units.end()) units.push_back(p.unit);
    const auto unit_index = [&](const std::string& u) -> std::size_t {
        if (u.size() == 1 && spice::ascii_lower(u[0]) >= 'a' && spice::ascii_lower(u[0]) <= 'z')
            return static_cast<std::size_t>(spice::ascii_lower(u[0]) - 'a');
        return static_cast<std::size_t>(std::ranges::find(units, u) - units.begin());  // "" or odd names: order
    };
    std::size_t needed = 0;  // highest unit slot used + 1
    for (const std::string& u : units) needed = std::max(needed, unit_index(u) + 1);

    // Package capacity: a single op-amp only if nothing says otherwise.
    const bool single = package_pins == 8 && units_hint <= 1 && units.size() == 1 && needed == 1;
    struct Side { std::uint32_t out, inm, inp; };
    std::vector<Side> sides;
    std::uint32_t vplus = 0, vminus = 0;
    if (package_pins == 8 && !single) {
        sides = {{1, 2, 3}, {7, 6, 5}};
        vplus = 8;
        vminus = 4;
    } else if (package_pins == 14 && part_family(c) == PartFamily::ComparatorQuad) {
        sides = {{1, 6, 7}, {2, 4, 5}, {14, 8, 9}, {13, 10, 11}};
        vplus = 3;
        vminus = 12;
    } else if (package_pins == 14) {
        sides = {{1, 2, 3}, {7, 6, 5}, {8, 9, 10}, {14, 13, 12}};
        vplus = 4;
        vminus = 11;
    } else if (!single) {
        why = "no op-amp pinout for a " + std::to_string(package_pins) + "-pin package";
        return std::nullopt;
    }
    if (!single && needed > sides.size()) {
        why = std::to_string(needed) + " op-amp unit(s) do not fit a " + std::to_string(package_pins) +
              "-pin package (" + std::to_string(sides.size()) + " op-amps)";
        return std::nullopt;
    }

    PinMap m;
    for (const SpicePin& p : c.pins) {
        std::uint32_t pad = 0;
        const OpampRole role = opamp_role(p.name);
        if (single) {
            // Industry-standard single op-amp (LM741, TL071, NE5534, OP07).
            // Bound by ROLE, never by SPICE order (In+, In-, V+, V-, OUT would
            // otherwise land on pads 1..5 and swap the inputs with the nulls).
            switch (role) {
                case OpampRole::InMinus: pad = 2; break;
                case OpampRole::InPlus: pad = 3; break;
                case OpampRole::VMinus: pad = 4; break;
                case OpampRole::Out: pad = 6; break;
                case OpampRole::VPlus: pad = 7; break;
                case OpampRole::None: break;
            }
        } else {
            const Side& sd = sides[unit_index(p.unit)];
            switch (role) {
                case OpampRole::Out: pad = sd.out; break;
                case OpampRole::InMinus: pad = sd.inm; break;
                case OpampRole::InPlus: pad = sd.inp; break;
                case OpampRole::VPlus: pad = vplus; break;
                case OpampRole::VMinus: pad = vminus; break;
                case OpampRole::None: break;
            }
        }
        if (pad == 0) {
            why = "pin '" + pin_key(p) + "' is not an op-amp pin";
            return std::nullopt;
        }
        m.emplace(pin_key(p), pad);  // shared V+/V- of all units land on one pad
    }
    return m;
}

/// @brief Op-amps: LM741/TL071 (single), TL072/LM358 (dual), LM324/TL074/
///        TLC2274 (quad). The package is DIP-8 unless the part number or
///        the unit count asks for four op-amps, then DIP-14 (SOIC-8 /
///        SOIC-14 are offered through the review dropdown, same pinouts).
[[nodiscard]] Suggestion opamp(const SpiceComponent& c) {
    if (!std::ranges::all_of(c.pins, [](const SpicePin& p) { return is_opamp_pin(p.name); }))
        return generic_ic(c);

    std::set<std::string> units;
    for (const SpicePin& p : c.pins) units.insert(p.unit);
    const std::size_t hint = opamp_package_units(c);
    const bool quad = hint == 4 || units.size() > 2 ||
                      std::ranges::any_of(units, [](const std::string& u) {
                          return u.size() == 1 && (spice::ascii_lower(u[0]) == 'c' || spice::ascii_lower(u[0]) == 'd');
                      });
    Suggestion s;
    std::string why;
    std::optional<PinMap> m = opamp_pin_map(c, quad ? 14 : 8, hint, why);
    if (!m) {
        Suggestion g = generic_ic(c);
        g.notes.insert(g.notes.begin(), "op-amp " + c.ref + ": " + why);
        return g;
    }
    s.footprint_id = quad ? "DIP-14" : "DIP-8";
    s.pin_map = std::move(*m);
    if (units.size() == 1 && units.begin()->empty()) {
        const auto has_role = [&](OpampRole r) {
            return std::ranges::any_of(c.pins, [&](const SpicePin& p) { return opamp_role(p.name) == r; });
        };
        if (!has_role(OpampRole::VPlus) || !has_role(OpampRole::VMinus))
            s.notes.push_back("op-amp symbol '" + c.symbol + "' has no supply pins: the " + s.footprint_id +
                              " supply pads stay unconnected");
    }
    // An open-loop unit with floating inputs can oscillate and couple noise
    // into its neighbours through the shared supply, so say how to park it.
    if (hint > 1 && units.size() < hint)
        s.notes.push_back(std::to_string(hint) + "-op-amp package '" + c.value + "': " + std::to_string(units.size()) +
                          " unit(s) drawn, the unused op-amp pads stay unconnected; draw each unused unit as a "
                          "follower (OUT to In-, In+ to GND or mid-supply) to avoid oscillation and noise");
    if (const std::string part = unknown_opamp_part(c);
        hint == 0 && units.size() == 1 && !part.empty() && !starts_with_any(part, {"tlc", "tlv"}))
        s.notes.push_back("op-amp " + c.ref + ": package of '" + part + "' not known, the single op-amp pinout (2 In-, "
                          "3 In+, 4 V-, 6 OUT, 7 V+) is assumed; check it against the datasheet, a dual or quad part "
                          "needs its units named " + c.ref + "A, " + c.ref + "B");
    // "TLC" alone names a family with single, dual and quad parts whose supply
    // pads differ: a wrong guess puts the supply on a signal pin.
    if (hint == 0) {
        for (const std::string& name : {symbol_base(c.value), symbol_base(c.symbol)}) {
            if (!starts_with_any(name, {"tlc", "tlv"})) continue;
            s.notes.push_back("op-amp " + c.ref + ": the package (single/dual/quad) could not be determined from '" +
                              name + "', " + s.footprint_id + " is a guess; enter the full part number and check the "
                              "pinout against the datasheet (quad TLC: V+ is pad 4, V- is pad 11)");
            break;
        }
    }
    return s;
}

/// @brief An instrumentation amp family and how its gain resistor is chosen.
struct InstrumentationAmp {
    std::string_view prefix;      ///< lower-case part number prefix
    std::string_view open_gain;   ///< gain with the RG pads left open
    std::string_view rg_formula;  ///< gain resistor for a gain of G (datasheet)
    bool             ad8221_pinout = false;  ///< inputs on pads 1 / 4, RG on 2 / 3
};

/// @return The instrumentation amp named by the Value or the symbol, matched
///         by prefix (suffixes such as ANZ, PA do not matter), or nullptr.
[[nodiscard]] const InstrumentationAmp* find_instrumentation_amp(const SpiceComponent& c) {
    static constexpr InstrumentationAmp kParts[] = {
        {"ad620", "1", "49.4k/(G-1)"},  {"ad623", "1", "100k/(G-1)"}, {"ad627", "5", "200k/(G-5)"},
        {"ina118", "1", "50k/(G-1)"},   {"ina126", "5", "80k/(G-5)"}, {"ina128", "1", "50k/(G-1)"},
        {"ina129", "1", "49.4k/(G-1)"}, {"ina333", "1", "100k/(G-1)"},
        {"ad8220", "1", "49.4k/(G-1)", true}, {"ad8221", "1", "49.4k/(G-1)", true},
        {"ad8226", "1", "49.4k/(G-1)", true}, {"ad8227", "5", "80k/(G-5)", true},
    };
    for (const std::string& name : {symbol_base(c.value), symbol_base(c.symbol)})
        for (const InstrumentationAmp& part : kParts)
            if (name.starts_with(part.prefix)) return &part;
    return nullptr;
}

/// @return Pad of an instrumentation amp pin name, 0 if unknown. The op-amp
///         names (In+, In-, V+, V-, OUT) are a subset, so one table serves
///         both real INA symbols and a renamed universal op-amp.
[[nodiscard]] std::uint32_t instrumentation_amp_pad(std::string_view pin_name) {
    std::string n = lower(pin_name);
    // Datasheet text pasted into a symbol may carry U+2212 instead of '-'.
    constexpr std::string_view kMinusSign = "\xE2\x88\x92";
    for (std::size_t at = n.find(kMinusSign); at != std::string::npos; at = n.find(kMinusSign))
        n.replace(at, kMinusSign.size(), "-");
    static const std::map<std::string_view, std::uint32_t> kPads = {
        {"rg", 1},  {"rg1", 1}, {"-rg", 1},  {"rg-", 1},               // gain resistor, first end
        {"-in", 2}, {"in-", 2}, {"vin-", 2},                           // inverting input
        {"+in", 3}, {"in+", 3}, {"vin+", 3},                           // non-inverting input
        {"-vs", 4}, {"vs-", 4}, {"v-", 4},   {"-v", 4},                // negative supply
        {"vee", 4}, {"vss", 4}, {"gnd", 4},
        {"ref", 5},                                                    // output reference
        {"out", 6}, {"vout", 6}, {"vo", 6},                            // output
        {"+vs", 7}, {"vs+", 7}, {"v+", 7},   {"+v", 7},                // positive supply
        {"vcc", 7}, {"vdd", 7},
        {"rg2", 8}, {"+rg", 8}, {"rg+", 8},                            // gain resistor, second end
    };
    const auto it = kPads.find(n);
    return it == kPads.end() ? 0 : it->second;
}

/// @brief Instrumentation amps. AD620/623/627 and INA118/126/128/129/333 share
///        one 8-pin pinout: 1 RG, 2 -IN, 3 +IN, 4 -Vs, 5 REF, 6 OUT, 7 +Vs,
///        8 RG. AD8220/8221/8226/8227 have another: 1 -IN, 2 RG, 3 RG, 4 +IN,
///        5 -Vs, 6 REF, 7 OUT, 8 +Vs. The function thinks in the first one and
///        translates at the end. Pads 2/3/4/6/7 coincide with a single op-amp, which is
///        why a universal op-amp renamed "AD623" looks right while its gain
///        and reference pads silently float: those must be reported.
[[nodiscard]] Suggestion instrumentation_amp(const SpiceComponent& c, const InstrumentationAmp& part) {
    Suggestion s;
    s.footprint_id = "DIP-8";
    static constexpr std::array<std::uint32_t, 9> kAd8221 = {0, 2, 1, 4, 5, 6, 7, 8, 3};
    const auto real = [&](std::uint32_t pad) { return part.ad8221_pinout ? kAd8221[pad] : pad; };
    const auto no = [&](std::uint32_t pad) { return std::to_string(real(pad)); };
    std::set<std::uint32_t> pads;
    for (const SpicePin& p : c.pins) {
        const std::uint32_t pad = instrumentation_amp_pad(p.name);
        if (pad == 0) {
            Suggestion g = generic_ic(c);
            g.notes.insert(g.notes.begin(), "instrumentation amp " + c.ref + " (" + c.value + "): unknown pin name '" +
                                                p.name + "', so the standard 8-pin pinout was not applied");
            return g;
        }
        s.pin_map.emplace(pin_key(p), real(pad));
        pads.insert(pad);
    }

    const std::string who = "instrumentation amp " + c.ref + " (" + c.value + ")";
    const std::string fix_rg = "add the gain resistor RG = " + std::string{part.rg_formula} + " between pads " + no(1) + " and " + no(8);
    const std::string fix_ref = "tie REF to GND or mid-supply";
    const std::string open_gain = "gain = " + std::string{part.open_gain};
    const bool has_rg = pads.contains(1) && pads.contains(8);
    const bool has_ref = pads.contains(5);
    if (!has_ref && !pads.contains(1) && !pads.contains(8)) {
        s.notes.push_back(who + " drawn with an op-amp symbol: RG (pads " + no(1) + ", " + no(8) + ") and REF (pad " +
                          no(5) + ") are not in the schematic and stay unconnected, so " + open_gain + " and REF floats; " + fix_rg + " and " + fix_ref +
                          "; check that no op-amp-style feedback network is wired between OUT and -IN");
    } else {
        if (!has_rg)
            s.notes.push_back(who + ": the symbol does not have both RG pins (pads " + no(1) + ", " + no(8) + "), so " + open_gain + "; " +
                              fix_rg);
        if (!has_ref) s.notes.push_back(who + ": the symbol has no REF pin (pad " + no(5) + "), so REF floats; " + fix_ref);
    }
    if (!pads.contains(4) || !pads.contains(7))
        s.notes.push_back(who + ": the symbol lacks a supply pin; pads " + no(4) + " (-Vs) and " + no(7) +
                          " (+Vs) must both be connected");
    if (part.ad8221_pinout)
        s.notes.push_back(who + " is sold as SOIC-8 / MSOP only: choose the SOIC-8 footprint, or solder it on a DIP "
                          "adapter");
    return s;
}

/// @return true if the component is bound as an op-amp (all pins are op-amp
///         roles with inputs and output present, or a consolidated multi-unit
///         part whose pins are all op-amp roles).
[[nodiscard]] bool is_opamp_component(const SpiceComponent& c) {
    const std::string base = symbol_base(c.symbol);
    if (base == "opamp" || base == "opamp2" || base == "universalopamp2") return true;
    if (part_family(c) == PartFamily::ComparatorSingle) return false;  // LM311: see comparator_311()
    if (!c.unit_refs.empty() && !c.pins.empty() &&
        std::ranges::all_of(c.pins, [](const SpicePin& p) { return is_opamp_pin(p.name); }))
        return true;
    return looks_like_opamp(c);
}

/// @brief LM386 audio power amp on DIP-8. LTspice's LM386.asy lists the pins as
///        inn, inp, byp, g1, g8, out, vs, gnd: taken as pad numbers, that
///        would put the supply on the bypass pin. An op-amp symbol renamed
///        "LM386" is bound here too (a 386 has its output on pad 5, not 6).
[[nodiscard]] Suggestion audio_amp_386(const SpiceComponent& c) {
    auto m = by_role(c, {{1, {"g1", "gain1", "gain"}},
                         {2, {"inn", "in-", "-in", "-", "vin-", "invin"}},
                         {3, {"inp", "in+", "+in", "+", "vin+", "noninvin"}},
                         {4, {"gnd", "ground", "v-", "vss", "vee"}},
                         {5, {"out", "vout", "output"}},
                         {6, {"vs", "v+", "vcc", "vdd", "+vs", "vs+"}},
                         {7, {"byp", "bypass"}},
                         {8, {"g8", "gain8", "gain2"}}});
    if (!m) return generic_ic(c);
    Suggestion s;
    s.footprint_id = "DIP-8";
    s.pin_map = std::move(*m);
    return s;
}

/// @brief LM311 / LT1011: the output transistor is brought out on both ends
///        (7 = collector, 1 = emitter), so the pinout is not an op-amp's.
[[nodiscard]] Suggestion comparator_311(const SpiceComponent& c) {
    auto m = by_role(c, {{1, {"gnd", "emit", "emitter"}},
                         {2, {"in+", "+in", "+", "vin+", "noninvin"}},
                         {3, {"in-", "-in", "-", "vin-", "invin"}},
                         {4, {"v-", "vee", "-v", "vcc-", "vs-"}},
                         {5, {"bal", "balance"}},
                         {6, {"strobe", "strb", "bal/strb", "bal/strobe"}},
                         {7, {"out", "output", "col", "col out"}},
                         {8, {"v+", "vcc", "+v", "vcc+", "vs+"}}});
    if (!m) return generic_ic(c);
    Suggestion s;
    s.footprint_id = "DIP-8";
    s.pin_map = std::move(*m);
    if (std::ranges::none_of(s.pin_map, [](const auto& e) { return e.second == 1; }))
        s.notes.push_back("comparator " + c.ref + " drawn with an op-amp symbol: pad 1 (GND, the output emitter) is not "
                          "in the schematic and stays unconnected, so the output cannot switch; use a symbol with a GND "
                          "pin and tie it to GND or V-");
    return s;
}

/// @brief 555 timers on DIP-8 (the same pinout for every maker).
[[nodiscard]] Suggestion timer_555(const SpiceComponent& c) {
    auto m = by_role(c, {{1, {"gnd", "ground", "vss"}},
                         {2, {"trig", "trigger", "trg", "tr"}},
                         {3, {"out", "output", "q"}},
                         {4, {"rst", "reset", "res", "r", "/reset", "nreset", "_reset"}},
                         {5, {"cv", "cont", "control", "ctrl", "ctl", "con", "cvolt"}},
                         {6, {"thrs", "thr", "thres", "threshold", "thresh", "th"}},
                         {7, {"dis", "disch", "discharge", "dsch", "dch"}},
                         {8, {"vcc", "v+", "vdd", "vs", "+vcc"}}});
    if (!m) return generic_ic(c);
    Suggestion s;
    s.footprint_id = "DIP-8";
    s.pin_map = std::move(*m);
    return s;
}

/// @brief Optocouplers: LTspice orders the pins A, K, C, E(, B), while the
///        package counts round the body, so SPICE order would swap C and E.
[[nodiscard]] Suggestion optocoupler(const SpiceComponent& c, PartFamily family) {
    const bool six = family == PartFamily::Optocoupler6;
    const std::initializer_list<std::string_view> a = {"a", "anode", "+", "an"}, k = {"k", "cathode", "-", "cat"},
                                                  col = {"c", "collector", "col"}, e = {"e", "emitter", "em"};
    auto m = six ? by_role(c, {{1, a}, {2, k}, {3, {"nc"}}, {4, e}, {5, col}, {6, {"b", "base"}}})
                 : by_role(c, {{1, a}, {2, k}, {3, e}, {4, col}});
    if (!m) return generic_ic(c);
    Suggestion s;
    s.footprint_id = six ? "DIP-6" : "DIP-4";
    s.pin_map = std::move(*m);
    return s;
}

/// @brief Pads of a linear regulator in a package. The small TO-92 78Lxx has
///        its leads in the opposite order of the TO-220 78xx, so the map
///        depends on both. @return nullopt if a pin name is not IN/OUT/GND/ADJ.
[[nodiscard]] std::optional<PinMap> regulator_map(const SpiceComponent& c, PartFamily f, bool to92) {
    std::uint32_t in = 1, common = 2, out = 3;  // 78xx, LM2940 in TO-220
    if (f == PartFamily::RegulatorNegative || f == PartFamily::Regulator79L) {
        common = 1, in = 2, out = 3;
    } else if (f == PartFamily::RegulatorAdjustable) {
        common = 1, out = 2, in = 3;
    } else if (to92) {
        out = 1, common = 2, in = 3;  // 78Lxx
    }
    return by_role(c, {{in, {"in", "vin", "vi", "input", "i"}},
                       {out, {"out", "vout", "vo", "output", "o"}},
                       {common, {"gnd", "adj", "com", "ground", "adjust", "g", "vss", "ref"}}});
}

/// @brief 78xx / 79xx / LM317 / ... regulators: TO-220 (78L / 79L: TO-92).
[[nodiscard]] Suggestion regulator(const SpiceComponent& c, PartFamily f) {
    const bool to92 = f == PartFamily::Regulator78L || f == PartFamily::Regulator79L;
    Suggestion s;
    auto m = regulator_map(c, f, to92);
    if (!m) {
        if (c.pins.size() != 3) return generic_ic(c);
        m = by_index(c);
        s.notes.push_back("regulator " + c.ref + " (" + (c.value.empty() ? c.symbol : c.value) +
                          "): pin names other than IN / OUT / GND / ADJ, so pads 1..3 follow the SPICE order; verify "
                          "against the datasheet");
    }
    s.footprint_id = to92 ? "TO-92_Inline_P2.54mm" : "TO-220_Vertical_P2.54mm";
    s.pin_map = std::move(*m);
    return s;
}

/// @return true if the Value (or a part-named symbol) starts with any prefix.
[[nodiscard]] bool part_starts_with(const SpiceComponent& c, std::initializer_list<std::string_view> prefixes) {
    return starts_with_any(symbol_base(c.value), prefixes) || starts_with_any(symbol_base(c.symbol), prefixes);
}

/// @brief Transistors by lead NAME. Default lead orders:
///          TO-92  : E-B-C (2N3904, 2N2222), S-G-D (2N7000, BS170);
///                   C-B-E for the European BC3xx / BC5xx types;
///          TO-220 : B-C-E (TIP31, TIP122), G-D-S (IRF540, IRLZ44), G-C-E (IGBT).
///        A fourth pin (bulk of nmos4 / pmos4, substrate of npn4 / pnp4) has no
///        lead on a discrete part: the bulk is tied to the source inside. If
///        the schematic wires it elsewhere, the board cannot reproduce that,
///        which is reported; the pin does not block the part.
/// @param to220 The package to bind for.
[[nodiscard]] Suggestion transistor_for(const SpiceComponent& c, bool to220) {
    Suggestion s;
    s.footprint_id = to220 ? "TO-220_Vertical_P2.54mm" : "TO-92_Inline_P2.54mm";
    const auto find = [&](std::initializer_list<std::string_view> names) -> const SpicePin* {
        for (const SpicePin& p : c.pins)
            if (std::ranges::find(names, lower(p.name)) != names.end()) return &p;
        return nullptr;
    };
    const SpicePin *d = find({"d", "drain"}), *g = find({"g", "gate"}), *src = find({"s", "source"});
    const SpicePin *col = find({"c", "collector"}), *b = find({"b", "base"}), *e = find({"e", "emitter"});
    const auto bind = [&](const SpicePin* p1, const SpicePin* p2, const SpicePin* p3) {
        s.pin_map = {{pin_key(*p1), 1}, {pin_key(*p2), 2}, {pin_key(*p3), 3}};
    };
    const SpicePin *extra = nullptr, *tied = nullptr;
    if (d != nullptr && g != nullptr && src != nullptr) {
        if (to220) bind(g, d, src);
        else bind(src, g, d);
        extra = b;  // on a MOSFET, "B" is the bulk
        tied = src;
    } else if (col != nullptr && g != nullptr && e != nullptr) {
        bind(g, col, e);
    } else if (col != nullptr && b != nullptr && e != nullptr) {
        const bool cbe = part_starts_with(c, {"bc54", "bc55", "bc56", "bc32", "bc33", "bc51"});
        if (to220) bind(b, col, e);
        else if (cbe) bind(col, b, e);
        else bind(e, b, col);
        extra = src;  // "S" of npn4 / pnp4 is the substrate
    } else if (c.pins.size() == 3) {
        // SPICE lists C, B, E and D, G, S: reversed, that is the TO-92 order.
        for (const SpicePin& p : c.pins) s.pin_map.emplace(pin_key(p), 4 - p.index);
        s.notes.push_back("transistor " + c.ref + ": unknown pin names, bound from the SPICE order (C, B, E / D, G, S); "
                          "verify the lead order against the datasheet");
    } else {
        s = {};
        s.notes.push_back("unrecognized symbol '" + c.symbol + "' (Transistor, " + std::to_string(c.pins.size()) +
                          " pins): select a footprint via override");
        return s;
    }
    if (extra != nullptr) {
        s.unbonded.insert(pin_key(*extra));
        if (tied != nullptr && extra->net != tied->net)
            s.notes.push_back("transistor " + c.ref + ": the bulk pin is on net '" + extra->net_name +
                              "' but discrete MOSFETs tie it to the source ('" + tied->net_name +
                              "'); the board follows the discrete part");
    }
    if (lower(symbol_base(c.symbol)) == "njf" || lower(symbol_base(c.symbol)) == "pjf")
        s.notes.push_back("JFET " + c.ref + ": TO-92 lead orders differ between types (assumed S-G-D); verify against "
                          "the datasheet");
    return s;
}

/// @brief transistor_for() in the package the part number is sold in.
[[nodiscard]] Suggestion transistor(const SpiceComponent& c) {
    const bool power = part_starts_with(c, {"irf", "irl", "irlz", "fqp", "stp", "ipp", "buz", "tip", "bd24"});
    return transistor_for(c, power);
}

/// @brief Two-lead polarised parts: `plus` names go to pad `plus_pad`, the
///        others to the other pad. @return nullopt unless both ends are named.
[[nodiscard]] std::optional<PinMap> polar(const SpiceComponent& c, std::uint32_t plus_pad) {
    return by_role(c, {{plus_pad, {"+", "a", "anode", "p", "pos"}},
                       {3 - plus_pad, {"-", "k", "cathode", "n", "neg", "b"}}});
}

/// @return Pad count of the op-amp packages DIP-8 / SOIC-8 (8) and
///         DIP-14 / SOIC-14 (14), 0 for any other footprint.
[[nodiscard]] std::size_t opamp_package_pins(std::string_view footprint_id) {
    const std::string l = lower(footprint_id);
    if (l == "dip-8" || l == "soic-8") return 8;
    if (l == "dip-14" || l == "soic-14") return 14;
    return 0;
}

/// @return true for "U..." / "X..." designators or the IC category: parts
///         that are useless (and dangerous: a powered but floating IC) with
///         zero connected pins.
[[nodiscard]] bool is_ic_like(const SpiceComponent& c) {
    if (c.category == ComponentCategory::IC) return true;
    const char f = c.ref.empty() ? '\0' : spice::ascii_lower(c.ref.front());
    return f == 'u' || f == 'x';
}

/// @return true if any pad of the footprint is surface-mount.
[[nodiscard]] bool has_smd_pads(const FootprintDef& f) {
    return std::ranges::any_of(f.pads, [](const PadDef& p) { return p.is_smd(); });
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

    // Parts whose symbol says what they are. All bindings go by pin NAME and
    // accept both our built-in names and those of LTspice's own .asy files
    // (a schematic may come with a copy of diode.asy, whose pins are "+", "-").
    const PartFamily family = part_family(c);
    const PartFamily symbol_family = spice::identify_part(c.symbol);
    if (symbol_family == PartFamily::Potentiometer) {
        if (auto m = by_role(c, {{1, {"a", "1", "cw"}}, {2, {"c", "w", "wiper", "2", "s"}}, {3, {"b", "3", "ccw"}}}))
            return set("Potentiometer_Trimmer_P2.54mm", std::move(*m));
        if (c.pins.size() == 3) {
            s.notes.push_back("potentiometer " + c.ref + ": unknown pin names, bound in SPICE order; pad 2 is the wiper");
            return set("Potentiometer_Trimmer_P2.54mm", by_index(c));
        }
    }
    if (symbol_family == PartFamily::Crystal && c.pins.size() == 2) return set("Crystal_HC49_P5.08mm", by_index(c));
    if (base == "jumper" && c.pins.size() == 2) {
        s.notes.push_back("jumper " + c.ref + ": solder a wire link between its two pads");
        return set("Resistor_Axial_P7.62mm", by_index(c));
    }
    if (c.category == ComponentCategory::Transistor && c.pins.size() >= 3) return transistor(c);
    // Before the op-amps: an INA drawn with an op-amp symbol has op-amp pin
    // names, and would otherwise lose its RG and REF pads without a word.
    if (const InstrumentationAmp* part = find_instrumentation_amp(c)) return instrumentation_amp(c, *part);
    if (part_starts_with(c, {"lm386", "njm386", "jrc386"}) && c.pins.size() >= 5) return audio_amp_386(c);
    if (c.category == ComponentCategory::IC) {
        if (spice::is_regulator(family)) return regulator(c, family);
        if (family == PartFamily::Timer555) return timer_555(c);
        if (family == PartFamily::Optocoupler4 || family == PartFamily::Optocoupler6) return optocoupler(c, family);
        if (family == PartFamily::ComparatorSingle) return comparator_311(c);
    }
    // Stock op-amp symbols, consolidated multi-unit op-amps, and named op-amp
    // symbols (Opamps\LT1001, a vendor .asy, ...) whose pins are exactly the
    // op-amp roles. Before Phase 6A the named ones fell through to
    // generic_ic() and were bound in SPICE order.
    if (is_opamp_component(c)) return opamp(c);

    // Everything else, standard passives included: by category.
    const std::size_t n = c.pins.size();
    switch (c.category) {
        case ComponentCategory::Resistor:
            if (n == 2) return set("Resistor_Axial_P7.62mm", by_index(c));
            break;
        case ComponentCategory::Capacitor:
            if (n == 2 && base.find("polcap") == std::string::npos) return set("Cap_Radial_P2.54mm", by_index(c));
            [[fallthrough]];
        case ComponentCategory::PolarizedCapacitor:
            // Pad 1 is "+". LTspice's polcap.asy calls the plus pin "A".
            if (n == 2) return set("Cap_Electrolytic_P2.54mm", polar(c, 1).value_or(by_index(c)));
            break;
        case ComponentCategory::Inductor:
            if (n == 2) return set("Inductor_Axial_P10.16mm", by_index(c));
            break;
        case ComponentCategory::Diode:
            // Cathode -> square pad 1, anode -> pad 2. SPICE lists the anode
            // first, so binding by index would solder the diode in backwards:
            // without usable names the order is reversed on purpose.
            if (n == 2) {
                PinMap reversed;
                for (const SpicePin& p : c.pins) reversed.emplace(pin_key(p), 3 - p.index);
                return set(base.find("led") == 0 ? "LED_5mm_P2.54mm" : "Diode_Axial_P7.62mm",
                           polar(c, 2).value_or(std::move(reversed)));
            }
            break;
        case ComponentCategory::Transistor:
            break;
        case ComponentCategory::PowerSource:
            if (n == 2) {
                if (has_pin(c, "+") && has_pin(c, "-"))
                    return set("PinHeader_1x02_P2.54mm", by_name({{"+", 1}, {"-", 2}}));
                return set("PinHeader_1x02_P2.54mm", by_index(c));
            }
            if (n <= static_cast<std::size_t>(kMaxPinHeaderPins)) {
                s.notes.push_back("controlled source " + c.ref + " has no physical part: its " + std::to_string(n) +
                                  " pins are brought to a header");
                return set(make_pin_header_1xN(static_cast<int>(n)).id, by_index(c));
            }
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

MappedDesign ComponentMapper::map(const CircuitGraph& graph, const OverrideMap& overrides,
                                  std::optional<RulePreset> preset) const {
    MappedDesign d;
    d.net_names.reserve(graph.nets.size());
    for (const auto& n : graph.nets) d.net_names.push_back(n.name);
    auto warn = [&](std::string_view ref, std::string msg) { d.warnings.push_back({std::string{ref}, std::move(msg)}); };
    std::set<std::string> used_overrides;

    for (const SpiceComponent& c : graph.components) {
        MappedComponent m;
        m.ref = c.ref;
        m.value = printed_value(c);
        m.silkscreen_label = make_silkscreen_label(c.ref, m.value);
        m.symbol = c.symbol;
        m.category = c.category;
        m.confidence = c.confidence;

        Suggestion s = suggest(c);
        for (std::string& note : s.notes) warn(c.ref, std::move(note));
        if (m.value == "OPAMP")
            warn(c.ref, "generic op-amp " + c.ref + ": not a real part; choose one that works at this supply voltage "
                        "and has the pinout of the assigned footprint");

        const ComponentOverride* ov = find_override(overrides, c.ref, used_overrides);
        bool ok = true;
        std::string fp_id = s.footprint_id;
        PinMap pin_map = std::move(s.pin_map);

        if (ov != nullptr) {
            if (ov->footprint_id) {
                if (const FootprintDef* f = find_footprint(*ov->footprint_id)) {
                    fp_id = f->id;
                    const std::size_t pins = opamp_package_pins(f->id);
                    if (!c.pins.empty() && find_instrumentation_amp(c) != nullptr) {
                        // Instrumentation amps: DIP-8 and SOIC-8 share the
                        // suggested map. A longer package also has pads 1..8,
                        // so it would pass unnoticed with a wrong pinout.
                        if (pins != 8) {
                            warn(c.ref, "override " + f->id + ": instrumentation amps need an 8-pin package");
                            ok = false;
                        }
                    } else if (const bool to92 = f->id == "TO-92_Inline_P2.54mm", to220 = f->id == "TO-220_Vertical_P2.54mm";
                               (to92 || to220) && c.category == ComponentCategory::Transistor) {
                        // The same transistor has another lead order in the
                        // other package (E-B-C in TO-92, B-C-E in TO-220).
                        Suggestion t = transistor_for(c, to220);
                        if (!t.pin_map.empty()) {
                            pin_map = std::move(t.pin_map);
                            s.unbonded = std::move(t.unbonded);
                        }
                    } else if ((to92 || to220) && spice::is_regulator(part_family(c))) {
                        if (auto rm = regulator_map(c, part_family(c), to92)) pin_map = std::move(*rm);
                    } else if (pins != 0 && is_opamp_component(c)) {
                        // Op-amp moved to another package (DIP-8 <-> SOIC-8,
                        // DIP-14 <-> SOIC-14, or 8 <-> 14 pins): rebind by role
                        // for THAT package, since a dual's pads 4/8 are V-/V+
                        // but a quad's pad 4 is V+.
                        std::string why;
                        if (auto om = opamp_pin_map(c, pins, opamp_package_units(c), why)) {
                            pin_map = std::move(*om);
                        } else {
                            warn(c.ref, "override " + f->id + ": " + why);
                            ok = false;
                        }
                    }
                    // Nothing suggested (e.g. custom symbol): start from SPICE order.
                    if (pin_map.empty()) pin_map = by_pin_number(c);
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

        // Zero-pin IC guard: an IC whose symbol geometry was not found (no
        // .asy, e.g. INA128) has no pins, so nothing could ever connect it.
        // It must never pass silently — not even with a footprint override.
        const std::string zero_pin_error =
            "IC " + c.ref + " has 0 mapped pins (symbol .asy missing or unmapped)";
        const FootprintDef* fp = fp_id.empty() ? nullptr : find_footprint(fp_id);
        if (fp == nullptr) {
            if (ov != nullptr) warn(c.ref, "override does not select a footprint; component stays unresolved");
            if (is_ic_like(c) && c.pins.empty()) warn(c.ref, zero_pin_error);
            m.confidence = FootprintConfidence::NeedsReview;
            d.components.push_back(std::move(m));
            continue;
        }
        m.footprint_id = fp->id;
        m.footprint = *fp;
        m.is_perimeter_anchored = fp->is_perimeter_anchored;

        // An open pin: alone on an unlabeled net, i.e. drawn but not wired.
        const auto is_open = [&](NetId net) {
            const spice::LogicalNet& n = graph.net(net);
            return n.pins.size() == 1 && !n.is_labeled && !n.is_external_io;
        };
        for (const SpicePin& p : c.pins) {
            const std::string key = pin_key(p);
            auto it = pin_map.find(key);
            if (it == pin_map.end() && s.unbonded.contains(key)) continue;  // no lead on the real part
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
            if (!inserted && bound->second != p.net && (is_open(p.net) || is_open(bound->second))) {
                // Supply drawn on one unit of a multi-unit IC only: all units
                // share the physical pad, so the wired unit decides its net.
                if (is_open(bound->second)) bound->second = p.net;
            } else if (!inserted && bound->second != p.net) {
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
        if (is_ic_like(c) && fp->pads.size() >= 2 && m.pin_to_pad.empty()) {
            warn(c.ref, zero_pin_error);
            ok = false;  // keeps NeedsReview even under an override: the lock stays closed
        }
        // SMD under LabDIY: a 0.80 mm DIY track is wider than a 0.60 mm SOIC
        // land, and the 0.40 mm clearance leaves no channel between lands
        // 1.27 mm apart, so etching and soldering will very likely fail.
        if (preset == RulePreset::LabDIY && has_smd_pads(*fp)) {
            const DesignRules lab = DesignRules::for_preset(RulePreset::LabDIY);
            warn(c.ref, "SMD footprint " + fp->id + " with LabDIY rules: " + format_mm2(lab.track_width) +
                            " mm DIY traces are wider than the " + format_mm2(kSoicPadHNm) +
                            " mm SOIC pads; FabHouse rules are recommended");
        }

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
