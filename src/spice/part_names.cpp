// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file part_names.cpp
// @brief Part number matching (see part_names.hpp for the rule and pinouts).
//        Works on string_views without allocating, so it can be noexcept.
#include "spice/part_names.hpp"

#include <algorithm>
#include <array>
#include <initializer_list>
#include <optional>

namespace pcb::spice {

namespace {

[[nodiscard]] constexpr char lower(char c) noexcept {
    return (c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a') : c;
}
[[nodiscard]] constexpr bool is_digit(char c) noexcept { return c >= '0' && c <= '9'; }
[[nodiscard]] constexpr bool is_letter(char c) noexcept { return lower(c) >= 'a' && lower(c) <= 'z'; }

/// @brief Case-insensitive prefix test; `prefix` must be lower case.
[[nodiscard]] constexpr bool starts(std::string_view s, std::string_view prefix) noexcept {
    if (s.size() < prefix.size()) return false;
    for (std::size_t i = 0; i < prefix.size(); ++i)
        if (lower(s[i]) != prefix[i]) return false;
    return true;
}
[[nodiscard]] constexpr bool equals(std::string_view s, std::string_view t) noexcept {
    return s.size() == t.size() && starts(s, t);
}
[[nodiscard]] bool equals_any(std::string_view s, std::initializer_list<std::string_view> list) noexcept {
    return std::ranges::any_of(list, [&](std::string_view t) { return equals(s, t); });
}
[[nodiscard]] bool starts_any(std::string_view s, std::initializer_list<std::string_view> list) noexcept {
    return std::ranges::any_of(list, [&](std::string_view t) { return starts(s, t); });
}

/// @brief `s` starts with the type number `num` and the number ends there:
///        "317t" matches "317", "3170" does not.
[[nodiscard]] constexpr bool number_is(std::string_view s, std::string_view num) noexcept {
    return starts(s, num) && (s.size() == num.size() || !is_digit(s[num.size()]));
}

/// @brief 78xx / 79xx: "78" or "79", an optional current grade (L = 100 mA in
///        TO-92, M / S / T = larger packages with the TO-220 pinout), then a
///        standard output voltage or the generic "xx".
/// @return The family, or nullopt. The voltage list keeps "LT7870" out.
[[nodiscard]] std::optional<PartFamily> fixed_regulator(std::string_view num) noexcept {
    const bool positive = starts(num, "78"), negative = starts(num, "79");
    if (!positive && !negative) return std::nullopt;
    num.remove_prefix(2);
    bool small = false;
    if (!num.empty() && (lower(num[0]) == 'l' || lower(num[0]) == 'm' || lower(num[0]) == 's' || lower(num[0]) == 't')) {
        small = lower(num[0]) == 'l';
        num.remove_prefix(1);
    }
    static constexpr std::array<std::string_view, 14> kVolts = {"02", "03", "05", "06", "08", "09", "10",
                                                                "12", "15", "18", "20", "24", "33", "xx"};
    if (std::ranges::none_of(kVolts, [&](std::string_view v) { return number_is(num, v); })) return std::nullopt;
    if (small) return positive ? PartFamily::Regulator78L : PartFamily::Regulator79L;
    return positive ? PartFamily::RegulatorPositive : PartFamily::RegulatorNegative;
}

}  // namespace

PartFamily identify_part(std::string_view text) noexcept {
    if (const std::size_t slash = text.find_last_of("\\/"); slash != std::string_view::npos) text.remove_prefix(slash + 1);
    while (!text.empty() && (text.front() == ' ' || text.front() == '\t')) text.remove_prefix(1);
    // Only the first word: a Value may carry parameters ("PC817 Igain=1m").
    if (const std::size_t sp = text.find_first_of(" \t"); sp != std::string_view::npos) text = text.substr(0, sp);
    if (text.empty()) return PartFamily::None;

    if (equals_any(text, {"pot", "potentiometer", "trimpot", "trimmer", "potmeter"})) return PartFamily::Potentiometer;
    if (equals_any(text, {"xtal", "crystal", "quartz"})) return PartFamily::Crystal;
    if (starts_any(text, {"pc817", "ltv817", "el817", "pc123", "tlp521", "tlp621", "sfh617"}) ||
        equals(text, "optocoupler"))
        return PartFamily::Optocoupler4;
    if (starts_any(text, {"4n25", "4n26", "4n27", "4n28", "4n35", "4n36", "4n37", "4n38", "mct2"}))
        return PartFamily::Optocoupler6;

    // Split "LM7805CT" into maker letters "LM" and the rest "7805CT".
    std::size_t k = 0;
    while (k < text.size() && is_letter(text[k])) ++k;
    const std::string_view maker = text.substr(0, k), num = text.substr(k);
    if (num.empty() || maker.size() > 4) return PartFamily::None;

    if (number_is(num, "555") || (number_is(num, "7555") && equals_any(maker, {"icm", "lmc", ""})))
        return PartFamily::Timer555;
    if (const auto r = fixed_regulator(num); r && maker.size() <= 3) return *r;

    const bool linear = equals_any(maker, {"lm", "lt", "ams", "ld", "tl", "lf", "reg", ""});
    if (!linear) return PartFamily::None;  // e.g. BC337 is a transistor, not an LM337
    const auto is = [&](std::initializer_list<std::string_view> numbers) {
        return std::ranges::any_of(numbers, [&](std::string_view n) { return number_is(num, n); });
    };
    if (is({"317", "338", "350", "1083", "1084", "1085", "1086", "1117"})) return PartFamily::RegulatorAdjustable;
    if (is({"337"})) return PartFamily::RegulatorNegative;
    if (is({"2940", "2937"})) return PartFamily::RegulatorPositive;
    if (is({"111", "211", "311", "1011"})) return PartFamily::ComparatorSingle;
    if (is({"193", "293", "393", "2903"})) return PartFamily::ComparatorDual;
    if (is({"139", "239", "339", "2901"})) return PartFamily::ComparatorQuad;
    return PartFamily::None;
}

}  // namespace pcb::spice
