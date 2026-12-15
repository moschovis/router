// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file decoupling.hpp
// @brief Finds the decoupling capacitors of a design and the IC supply pin
//        each one belongs to (Phase 6C).
//
// Problem solved
//   A decoupling capacitor only works next to the supply pin it serves: the
//   loop through a long track has enough inductance to isolate it at the
//   frequencies that matter. In the netlist, though, every capacitor between
//   VCC and ground looks the same, and wire length (HPWL) even pulls them
//   away: the VCC and GND nets already span the board, so a capacitor may sit
//   anywhere inside their bounding boxes at no cost. The placers therefore
//   need an explicit capacitor → supply pin assignment.
//
// Detection
//   * Supply nets: named like one (VCC, VDD, V+, +5V, ...), tied to a power
//     source's header, or wired to an IC supply pin. Ground is never one.
//   * Decoupling capacitor: a 2-pad Capacitor / PolarizedCapacitor whose pads
//     are on a supply net and ground, or on two different supply nets.
//   * IC supply pin: an IC pin named like one (V+, Vcc, -Vs, ...); for a
//     linear regulator its input and output, which need their capacitors
//     close for stability. An IC whose pin names say nothing (numeric names)
//     falls back to the net names.
//   A capacitor across a signal source (an input filter) is not paired,
//   because no IC has a supply pin on that net.
//
// Pairing
//   Capacitors are dealt out like cards, ceramics before electrolytics: each
//   goes to the IC supply pin that has the fewest so far (then to the IC with
//   the fewest, then to the first one). Three ICs and three 100 nF on one
//   rail thus get one each instead of one IC getting all three.
//
// Units: pad numbers and indices only; distances in nm (board frame, y up).
// Callers / dependencies
//   placer/initial_placer, placer/sa_optimizer, tests/placer_test,
//   tests/student_circuits_test. Depends on placer_types.hpp and
//   spice/part_names.hpp.
#pragma once

#include "footprint/component_mapper.hpp"
#include "placer/placer_types.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace pcb::placer {

/// @brief One capacitor assigned to one IC supply pin.
struct DecouplingPair {
    std::size_t   cap = 0;      ///< component index of the capacitor
    std::size_t   ic = 0;       ///< component index of the IC
    std::uint32_t cap_pad = 0;  ///< capacitor pad number on the shared rail
    std::uint32_t ic_pad = 0;   ///< IC supply pad number on the shared rail
    spice::NetId  rail;         ///< the shared supply net

    friend bool operator==(const DecouplingPair&, const DecouplingPair&) = default;
};

/// @return true for a net label that names a supply rail: VCC, VDD, VEE, VSS,
///         AVDD, DVDD, V+, V-, VBAT (with or without a suffix), or a voltage
///         such as "+5V", "-12V", "3V3", "+15". Case-insensitive. O(n).
[[nodiscard]] bool is_supply_net_name(std::string_view name) noexcept;

/// @return true for an IC pin name that is a supply pin (V+, Vcc, -Vs, AVDD, ...).
[[nodiscard]] bool is_supply_pin_name(std::string_view name) noexcept;

/// @brief Detects and pairs the decoupling capacitors (see file header).
/// @param components All parts; the indices in the result refer to this list.
/// @param net_names  Net names by spice::NetId index.
/// @return At most one pair per capacitor, in component order of the
///         capacitors. Deterministic. O(n · pads + caps · supply pins).
[[nodiscard]] std::vector<DecouplingPair> find_decoupling_pairs(
    const std::vector<const footprint::MappedComponent*>& components, const std::vector<std::string>& net_names);

/// @brief Overload for a mapped design.
[[nodiscard]] std::vector<DecouplingPair> find_decoupling_pairs(const footprint::MappedDesign& design);
/// @brief Overload for a placed board (same component order as the design).
[[nodiscard]] std::vector<DecouplingPair> find_decoupling_pairs(const PlacedBoard& board);

/// @return Manhattan distance between the paired pads on the board (nm), the
///         quantity the annealer minimises. O(pads).
[[nodiscard]] std::int64_t decoupling_distance_nm(const PlacedBoard& board, const DecouplingPair& pair);

}  // namespace pcb::placer
