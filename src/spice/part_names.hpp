// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file part_names.hpp
// @brief Recognises common student parts by their part number (Phase 6C).
//
// Problem solved
//   LTspice ships no symbol for the parts of a first electronics lab (LM7805,
//   LM555, PC817, LM339, ...), so students download one or rename another
//   symbol. The part NUMBER is then the only reliable evidence of the pinout.
//   Two stages need it: the .asc parser (which pin frame to assume when the
//   .asy is missing) and the component mapper (which pad each pin role uses).
//   Keeping the recogniser in one place guarantees they agree.
//
// Matching rule
//   Case-insensitive, on the text after the last '\' or '/', as
//   [manufacturer letters] + type number + [suffix]: "LM7805CT", "uA7805",
//   "L7805CV" and "7805" are one family. The digit after the type number is
//   checked, so "LT1317" is not an LM317 and "BC337" is not an LM337.
//
// Units: none (text only).
// Callers / dependencies
//   spice/asc_parser, footprint/component_mapper, tests. Standard library only.
#pragma once

#include <cstdint>
#include <string_view>

namespace pcb::spice {

/// @brief Families of parts that share one pinout. The comment gives the pads.
enum class PartFamily : std::uint8_t {
    None,              ///< not recognised
    Timer555,          ///< NE555, LM555, TLC555, ICM7555: 1 GND 2 TRIG 3 OUT 4 RESET 5 CV 6 THR 7 DIS 8 VCC
    Optocoupler4,      ///< PC817, EL817, TLP521: 1 A 2 K 3 E 4 C
    Optocoupler6,      ///< 4N25..4N38, MCT2: 1 A 2 K 3 NC 4 E 5 C 6 B
    RegulatorPositive, ///< 78xx, LM2940 (TO-220): 1 IN 2 GND 3 OUT
    RegulatorNegative, ///< 79xx, LM337 (TO-220): 1 GND/ADJ 2 IN 3 OUT
    RegulatorAdjustable, ///< LM317, LM338, LM350, LT108x, xx1117 (TO-220): 1 ADJ/GND 2 OUT 3 IN
    Regulator78L,      ///< 78Lxx (TO-92): 1 OUT 2 GND 3 IN
    Regulator79L,      ///< 79Lxx (TO-92): 1 GND 2 IN 3 OUT
    ComparatorSingle,  ///< LM311, LT1011: 1 GND 2 IN+ 3 IN- 4 V- 5 BAL 6 STROBE 7 OUT 8 V+
    ComparatorDual,    ///< LM393, LM2903: the dual op-amp pinout
    ComparatorQuad,    ///< LM339, LM2901: outputs 1, 2, 14, 13; 3 VCC, 12 GND
    Potentiometer,     ///< pot, potentiometer, trimpot: 1 end, 2 wiper, 3 end
    Crystal,           ///< xtal, crystal, quartz: two equivalent pads
};

/// @return The family named by a symbol name, Value or SpiceModel text, or
///         None. Never matches plain values such as "10k" or "100n". O(n).
[[nodiscard]] PartFamily identify_part(std::string_view text) noexcept;

/// @return true for every linear regulator family. O(1).
[[nodiscard]] constexpr bool is_regulator(PartFamily f) noexcept {
    return f == PartFamily::RegulatorPositive || f == PartFamily::RegulatorNegative ||
           f == PartFamily::RegulatorAdjustable || f == PartFamily::Regulator78L || f == PartFamily::Regulator79L;
}

/// @return true for the LM311 / LM393 / LM339 comparator families. O(1).
[[nodiscard]] constexpr bool is_comparator(PartFamily f) noexcept {
    return f == PartFamily::ComparatorSingle || f == PartFamily::ComparatorDual || f == PartFamily::ComparatorQuad;
}

}  // namespace pcb::spice
