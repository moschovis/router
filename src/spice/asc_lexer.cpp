// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file asc_lexer.cpp
// @brief Encoding detection/transcoding (UTF-8, UTF-16LE/BE, Windows-1252)
//        and line tokenisation for LTspice .asc/.asy files.
#include "spice/asc_lexer.hpp"

#include "spice/circuit_graph.hpp"

#include <array>

namespace pcb::spice {

namespace {

[[nodiscard]] constexpr bool is_space(char c) noexcept {
    return c == ' ' || c == '\t' || c == '\r' || c == '\n' || c == '\f' || c == '\v';
}

[[nodiscard]] std::string_view trim(std::string_view s) noexcept {
    while (!s.empty() && is_space(s.front())) s.remove_prefix(1);
    while (!s.empty() && is_space(s.back())) s.remove_suffix(1);
    return s;
}

[[nodiscard]] std::uint8_t byte_at(std::string_view s, std::size_t i) noexcept {
    return static_cast<std::uint8_t>(s[i]);
}

/// @brief Appends one code point as UTF-8 (1–4 bytes). Surrogates and
///        out-of-range values become U+FFFD.
void append_utf8(std::string& out, char32_t cp) {
    if (cp > 0x10FFFF || (cp >= 0xD800 && cp <= 0xDFFF)) cp = 0xFFFD;
    if (cp < 0x80) {
        out.push_back(static_cast<char>(cp));
    } else if (cp < 0x800) {
        out.push_back(static_cast<char>(0xC0 | (cp >> 6)));
        out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
    } else if (cp < 0x10000) {
        out.push_back(static_cast<char>(0xE0 | (cp >> 12)));
        out.push_back(static_cast<char>(0x80 | ((cp >> 6) & 0x3F)));
        out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
    } else {
        out.push_back(static_cast<char>(0xF0 | (cp >> 18)));
        out.push_back(static_cast<char>(0x80 | ((cp >> 12) & 0x3F)));
        out.push_back(static_cast<char>(0x80 | ((cp >> 6) & 0x3F)));
        out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
    }
}

/// @brief UTF-16 -> UTF-8.
///
/// UTF-16 stores each character as one or two 16-bit "code units". In
/// little-endian order (LTspice's choice, as on Windows) the low byte comes
/// first: 'V' (U+0056) is the bytes 56 00, 'µ' (U+00B5) is B5 00 and
/// 'Ω' (U+03A9) is A9 03. Characters above U+FFFF use a surrogate pair:
/// a high unit D800–DBFF followed by a low unit DC00–DFFF, combined as
///     0x10000 + ((hi − 0xD800) << 10) + (lo − 0xDC00).
/// An unpaired surrogate is invalid and becomes U+FFFD. O(N).
[[nodiscard]] std::string decode_utf16(std::string_view bytes, bool little_endian) {
    std::string out;
    out.reserve(bytes.size() / 2 + 16);
    const std::size_t units = bytes.size() / 2;  // a trailing odd byte is dropped
    auto unit = [&](std::size_t i) -> char32_t {
        const std::uint8_t b0 = byte_at(bytes, 2 * i);
        const std::uint8_t b1 = byte_at(bytes, 2 * i + 1);
        return little_endian ? static_cast<char32_t>(b0 | (b1 << 8))
                             : static_cast<char32_t>((b0 << 8) | b1);
    };
    for (std::size_t i = 0; i < units; ++i) {
        const char32_t u = unit(i);
        if (u >= 0xD800 && u <= 0xDBFF && i + 1 < units) {
            const char32_t lo = unit(i + 1);
            if (lo >= 0xDC00 && lo <= 0xDFFF) {
                append_utf8(out, 0x10000 + ((u - 0xD800) << 10) + (lo - 0xDC00));
                ++i;
                continue;
            }
        }
        append_utf8(out, u);  // lone surrogates -> U+FFFD inside append_utf8
    }
    return out;
}

/// Strict UTF-8 validation (no overlongs, no surrogates, max U+10FFFF).
[[nodiscard]] bool is_valid_utf8(std::string_view s) noexcept {
    std::size_t i = 0;
    while (i < s.size()) {
        const std::uint8_t c = byte_at(s, i);
        std::size_t len = 0;
        char32_t cp = 0;
        if (c < 0x80) { ++i; continue; }
        if ((c & 0xE0) == 0xC0) { len = 2; cp = c & 0x1Fu; }
        else if ((c & 0xF0) == 0xE0) { len = 3; cp = c & 0x0Fu; }
        else if ((c & 0xF8) == 0xF0) { len = 4; cp = c & 0x07u; }
        else return false;
        if (i + len > s.size()) return false;
        for (std::size_t k = 1; k < len; ++k) {
            const std::uint8_t cc = byte_at(s, i + k);
            if ((cc & 0xC0) != 0x80) return false;
            cp = (cp << 6) | (cc & 0x3Fu);
        }
        if ((len == 2 && cp < 0x80) || (len == 3 && cp < 0x800) || (len == 4 && cp < 0x10000) ||
            cp > 0x10FFFF || (cp >= 0xD800 && cp <= 0xDFFF))
            return false;
        i += len;
    }
    return true;
}

/// Windows-1252 bytes 0x80..0x9F (0 = undefined, mapped to U+FFFD). Bytes
/// 0xA0..0xFF coincide with Latin-1 / Unicode, e.g. 0xB5 = 'µ'.
constexpr std::array<char16_t, 32> kCp1252High = {
    0x20AC, 0,      0x201A, 0x0192, 0x201E, 0x2026, 0x2020, 0x2021,
    0x02C6, 0x2030, 0x0160, 0x2039, 0x0152, 0,      0x017D, 0,
    0,      0x2018, 0x2019, 0x201C, 0x201D, 0x2022, 0x2013, 0x2014,
    0x02DC, 0x2122, 0x0161, 0x203A, 0x0153, 0,      0x017E, 0x0178,
};

/// @brief Windows-1252 (legacy ANSI LTspice files) -> UTF-8. O(N).
[[nodiscard]] std::string decode_cp1252(std::string_view bytes) {
    std::string out;
    out.reserve(bytes.size() + 16);
    for (std::size_t i = 0; i < bytes.size(); ++i) {
        const std::uint8_t b = byte_at(bytes, i);
        if (b >= 0x80 && b <= 0x9F) {
            const char16_t m = kCp1252High[static_cast<std::size_t>(b - 0x80)];
            append_utf8(out, m == 0 ? char32_t{0xFFFD} : char32_t{m});
        } else {
            append_utf8(out, b);
        }
    }
    return out;
}

}  // namespace

std::string_view to_string(AscRecordKind k) noexcept {
    switch (k) {
        case AscRecordKind::Version: return "Version";
        case AscRecordKind::Sheet:   return "SHEET";
        case AscRecordKind::Wire:    return "WIRE";
        case AscRecordKind::Flag:    return "FLAG";
        case AscRecordKind::IoPin:   return "IOPIN";
        case AscRecordKind::Symbol:  return "SYMBOL";
        case AscRecordKind::SymAttr: return "SYMATTR";
        case AscRecordKind::Window:  return "WINDOW";
        case AscRecordKind::Text:    return "TEXT";
        case AscRecordKind::Graphic: return "Graphic";
        case AscRecordKind::Other:   return "Other";
    }
    return "?";
}

std::string_view to_string(TextEncoding e) noexcept {
    switch (e) {
        case TextEncoding::Utf8:        return "UTF-8";
        case TextEncoding::Utf8Bom:     return "UTF-8 (BOM)";
        case TextEncoding::Utf16LE:     return "UTF-16LE";
        case TextEncoding::Utf16BE:     return "UTF-16BE";
        case TextEncoding::Windows1252: return "Windows-1252";
    }
    return "?";
}

AscRecordKind classify_keyword(std::string_view kw) noexcept {
    struct Entry { std::string_view name; AscRecordKind kind; };
    static constexpr std::array<Entry, 13> kTable = {{
        {"Version", AscRecordKind::Version},  {"SHEET", AscRecordKind::Sheet},
        {"WIRE", AscRecordKind::Wire},        {"FLAG", AscRecordKind::Flag},
        {"IOPIN", AscRecordKind::IoPin},      {"SYMBOL", AscRecordKind::Symbol},
        {"SYMATTR", AscRecordKind::SymAttr},  {"WINDOW", AscRecordKind::Window},
        {"TEXT", AscRecordKind::Text},        {"LINE", AscRecordKind::Graphic},
        {"RECTANGLE", AscRecordKind::Graphic}, {"CIRCLE", AscRecordKind::Graphic},
        {"ARC", AscRecordKind::Graphic},
    }};
    for (const Entry& e : kTable)
        if (iequals(e.name, kw)) return e.kind;
    return AscRecordKind::Other;
}

DecodedText decode_asc_bytes(std::string_view bytes) {
    const std::size_t n = bytes.size();
    if (n >= 3 && byte_at(bytes, 0) == 0xEF && byte_at(bytes, 1) == 0xBB && byte_at(bytes, 2) == 0xBF) {
        std::string_view body = bytes.substr(3);
        if (is_valid_utf8(body)) return {std::string{body}, TextEncoding::Utf8Bom};
        return {decode_cp1252(body), TextEncoding::Windows1252};
    }
    if (n >= 2 && byte_at(bytes, 0) == 0xFF && byte_at(bytes, 1) == 0xFE)
        return {decode_utf16(bytes.substr(2), true), TextEncoding::Utf16LE};
    if (n >= 2 && byte_at(bytes, 0) == 0xFE && byte_at(bytes, 1) == 0xFF)
        return {decode_utf16(bytes.substr(2), false), TextEncoding::Utf16BE};

    // BOM-less UTF-16 (what LTspice usually writes): .asc/.asy files start with
    // ASCII text ("Version 4"), so every other byte of the first units is zero:
    // "Ve" is 56 00 65 00 in UTF-16LE and 00 56 00 65 in UTF-16BE. Plain
    // ASCII/UTF-8 text never contains NUL bytes, so this test cannot misfire.
    if (n >= 4) {
        const bool le = byte_at(bytes, 0) != 0 && byte_at(bytes, 1) == 0 &&
                        byte_at(bytes, 2) != 0 && byte_at(bytes, 3) == 0;
        const bool be = byte_at(bytes, 0) == 0 && byte_at(bytes, 1) != 0 &&
                        byte_at(bytes, 2) == 0 && byte_at(bytes, 3) != 0;
        if (le) return {decode_utf16(bytes, true), TextEncoding::Utf16LE};
        if (be) return {decode_utf16(bytes, false), TextEncoding::Utf16BE};
    }

    if (is_valid_utf8(bytes)) return {std::string{bytes}, TextEncoding::Utf8};
    return {decode_cp1252(bytes), TextEncoding::Windows1252};
}

std::string_view skip_tokens(std::string_view s, std::size_t n) noexcept {
    s = trim(s);
    for (std::size_t k = 0; k < n && !s.empty(); ++k) {
        std::size_t i = 0;
        while (i < s.size() && !is_space(s[i])) ++i;
        s = trim(s.substr(i));
    }
    return s;
}

std::vector<AscRecord> lex_asc(std::string_view text) {
    std::vector<AscRecord> records;
    std::size_t line_no = 0;
    std::size_t pos = 0;
    while (pos < text.size()) {
        ++line_no;
        std::size_t end = pos;
        while (end < text.size() && text[end] != '\n' && text[end] != '\r') ++end;
        std::string_view line = trim(text.substr(pos, end - pos));
        // Consume the line terminator: "\r\n", "\n" or a lone "\r".
        pos = end;
        if (pos < text.size() && text[pos] == '\r') ++pos;
        if (pos < text.size() && text[pos] == '\n') ++pos;

        if (line.empty()) continue;

        AscRecord rec;
        rec.line = line_no;
        std::size_t kw_end = 0;
        while (kw_end < line.size() && !is_space(line[kw_end])) ++kw_end;
        rec.keyword = line.substr(0, kw_end);
        rec.kind = classify_keyword(rec.keyword);
        rec.rest = trim(line.substr(kw_end));

        std::string_view r = rec.rest;
        while (!r.empty()) {
            std::size_t i = 0;
            while (i < r.size() && !is_space(r[i])) ++i;
            rec.args.push_back(r.substr(0, i));
            r = trim(r.substr(i));
        }
        records.push_back(std::move(rec));
    }
    return records;
}

}  // namespace pcb::spice
