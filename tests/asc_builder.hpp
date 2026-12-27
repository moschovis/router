// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file asc_builder.hpp
// @brief Test helper: writes LTspice `.asc` text from a parts list.
//
// Problem solved
//   End-to-end tests need many different schematics, and hand-computed WIRE /
//   FLAG coordinates are unreadable and easy to get wrong. The builder puts
//   each part on its own spot of the sheet and a net label on every pin, which
//   is also how students draw larger circuits.
//
//   The pin positions below are copied from the `.asy` files of LTspice 24,
//   NOT from the parser's table: a wrong coordinate in the parser leaves pins
//   unconnected here and fails the tests.
//
// Units: LTspice sheet coordinates, y down. Orientations: R0 and M180 (upside
// down: (x, y) -> (x, -y)), the usual way to draw a PNP / PMOS with its
// emitter / source on top.
// Callers: spice_parser_test, component_mapper_test, placer_test,
// gui_logic_test, student_circuits_test, verified_circuits_test. Standard library only.
#pragma once

#include <cstdlib>
#include <iostream>
#include <map>
#include <string>
#include <utility>
#include <vector>

namespace test_asc {

/// @brief Incremental `.asc` writer. All methods return *this for chaining.
class AscBuilder {
public:
    /// @brief Adds a part with a label on every pin.
    /// @param symbol Symbol as written in the SYMBOL line; its geometry is
    ///               looked up by the lower-case name without folder.
    /// @param name   InstName, @param value Value ("" = none).
    /// @param nets   One net per pin in the order of pins(); "" = left open.
    /// @param orient "R0" or "M180".
    AscBuilder& part(const std::string& symbol, const std::string& name, const std::string& value,
                     const std::vector<std::string>& nets, const std::string& orient = "R0") {
        const auto& geometry = pins(symbol);
        if (geometry.size() != nets.size()) die("wrong number of nets for " + name);
        const int x = 400 * (count_ % 16), y = 400 * (count_ / 16);
        ++count_;
        for (std::size_t i = 0; i < nets.size(); ++i) {
            if (nets[i].empty()) continue;
            const int py = orient == "M180" ? -geometry[i].second : geometry[i].second;
            text_ += "FLAG " + std::to_string(x + geometry[i].first) + ' ' + std::to_string(y + py) + ' ' + nets[i] + '\n';
        }
        text_ += "SYMBOL " + symbol + ' ' + std::to_string(x) + ' ' + std::to_string(y) + ' ' + orient + '\n';
        text_ += "SYMATTR InstName " + name + '\n';
        if (!value.empty()) text_ += "SYMATTR Value " + value + '\n';
        return *this;
    }

    /// @brief Adds a raw line (a TEXT directive, a floating WIRE, ...).
    AscBuilder& line(const std::string& l) {
        text_ += l + '\n';
        return *this;
    }

    /// @return The whole file.
    [[nodiscard]] std::string str() const { return "Version 4\nSHEET 1 6800 4000\n" + text_; }

    /// @return Pin positions of a stock symbol, in the net order part() uses.
    static const std::vector<std::pair<int, int>>& pins(const std::string& symbol) {
        static const std::map<std::string, std::vector<std::pair<int, int>>> kPins = {
            {"res", {{16, 16}, {16, 96}}},
            {"res2", {{16, 0}, {16, 64}}},
            {"cap", {{16, 0}, {16, 64}}},
            {"polcap", {{16, 0}, {16, 64}}},                                // +, -
            {"ind", {{16, 16}, {16, 96}}},
            {"ind2", {{16, 16}, {16, 96}}},
            {"diode", {{16, 0}, {16, 64}}},                                 // anode, cathode
            {"schottky", {{16, 0}, {16, 64}}},
            {"varactor", {{16, 0}, {16, 64}}},
            {"led", {{16, 0}, {16, 64}}},
            {"voltage", {{0, 16}, {0, 96}}},                                // +, -
            {"bv", {{0, 16}, {0, 96}}},
            {"bi", {{0, 0}, {0, 80}}},
            {"sw", {{0, 16}, {0, 96}, {-48, 80}, {-48, 32}}},
            {"npn", {{64, 0}, {0, 48}, {64, 96}}},                          // C, B, E
            {"pnp", {{64, 0}, {0, 48}, {64, 96}}},
            {"npn2", {{64, 0}, {0, 48}, {64, 96}}},
            {"pnp2", {{64, 0}, {0, 48}, {64, 96}}},
            {"nmos", {{48, 0}, {0, 80}, {48, 96}}},                         // D, G, S
            {"pmos", {{48, 0}, {0, 80}, {48, 96}}},
            {"nmos4", {{48, 0}, {0, 80}, {48, 96}, {48, 48}}},              // D, G, S, bulk
            {"pmos4", {{48, 0}, {0, 80}, {48, 96}, {48, 48}}},
            {"njf", {{48, 0}, {0, 64}, {48, 96}}},
            {"pjf", {{48, 0}, {0, 64}, {48, 96}}},
            {"pot", {{16, 16}, {16, 96}, {64, 64}}},                        // end, end, wiper
            {"xtal", {{16, 0}, {16, 64}}},
            {"opamp2", {{-32, 80}, {-32, 48}, {0, 32}, {0, 96}, {32, 64}}}, // In+, In-, V+, V-, OUT
            // GND, TRIG, OUT, RST, CV, THRS, DIS, Vcc
            {"ne555",
             {{-112, -96}, {-112, -32}, {-112, 32}, {-112, 96}, {112, 96}, {112, 32}, {112, -32}, {112, -96}}},
            {"4n25", {{-96, -64}, {-96, 32}, {96, -64}, {96, 0}, {96, 32}}},   // A, K, C, E, B
            {"pc817a", {{-96, -48}, {-96, 48}, {96, -48}, {96, 48}}},          // A, K, C, E
            // In SpiceOrder; the test writes the matching .asy next to the schematic.
            {"lm386", {{-64, -16}, {-64, 16}, {64, -16}, {-64, -48}, {64, -48}, {64, 48}, {64, 16}, {-64, 48}}},
            {"ad8221", {{-32, 80}, {-32, -48}, {-32, 48}, {-32, -80}, {0, 96}, {80, 64}, {144, 0}, {0, -96}}},
            {"ad623", {{-32, -48}, {-32, 80}, {-32, -80}, {0, 96}, {80, 64}, {144, 0}, {0, -96}, {-32, 48}}},
            {"lt1011", {{-16, 48}, {-32, 16}, {-32, -16}, {0, 48}, {16, -48}, {16, 48}, {48, 0}, {0, -48}}},
            {"lt1013", {{-32, 80}, {-32, 48}, {0, 32}, {0, 96}, {32, 64}}},
            // LTspice ships no 78xx / LM317; downloaded symbols use the frame
            // of its LT108x regulators: IN, GND or ADJ, OUT.
            {"regulator", {{-128, 0}, {0, 96}, {128, 0}}},
        };
        std::string key = symbol.substr(symbol.find_last_of("\\/") + 1);
        for (char& c : key) c = static_cast<char>(c >= 'A' && c <= 'Z' ? c - 'A' + 'a' : c);
        if (key.starts_with("78") || key.starts_with("79") || key == "lm317") key = "regulator";
        const auto it = kPins.find(key);
        if (it == kPins.end()) die("no geometry for symbol " + symbol);
        return it->second;
    }

private:
    [[noreturn]] static void die(const std::string& what) {
        std::cout << "AscBuilder: " << what << std::endl;
        std::exit(2);
    }

    std::string text_;
    int         count_ = 0;
};

}  // namespace test_asc
