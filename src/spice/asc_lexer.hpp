// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file asc_lexer.hpp
// @brief Zero-dependency lexer for LTspice schematic (.asc) and symbol (.asy) files.
//
// Two stages:
//  1. decode_asc_bytes(): raw file bytes -> UTF-8 text. LTspice saves plain
//     ASCII normally but switches to UTF-16LE (often without a BOM) as soon as
//     a value contains characters such as 'µ' or 'Ω'. Older versions write
//     those characters as single Windows-1252 bytes. All of these are detected
//     and transcoded transparently.
//  2. lex_asc(): UTF-8 text -> one AscRecord per non-empty line. A record is a
//     keyword plus its whitespace-separated arguments; `rest` keeps the raw
//     remainder of the line for free-text records (SYMATTR values, TEXT).
//
// Records hold std::string_view into the decoded text: keep it alive while
// the records are in use.
//
// Units: none (coordinates stay text; asc_parser converts them).
// Callers / dependencies: spice/asc_parser (.asc and .asy). Standard library only.
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace pcb::spice {

/// @brief Record type, from the first word of a line.
enum class AscRecordKind : std::uint8_t {
    Version,
    Sheet,
    Wire,
    Flag,
    IoPin,
    Symbol,
    SymAttr,
    Window,
    Text,
    Graphic,  ///< LINE, RECTANGLE, CIRCLE, ARC: purely graphical, ignored by the parser
    Other,    ///< anything else (e.g. .asy PIN/PINATTR, BUSTAP, DATAFLAG); keyword is kept
};

/// @return The keyword spelling of a record kind.
[[nodiscard]] std::string_view to_string(AscRecordKind k) noexcept;

/// @brief Case-insensitive keyword classification. O(1) (13-entry table).
[[nodiscard]] AscRecordKind classify_keyword(std::string_view keyword) noexcept;

/// @brief Encoding detected by decode_asc_bytes().
enum class TextEncoding : std::uint8_t { Utf8, Utf8Bom, Utf16LE, Utf16BE, Windows1252 };

/// @return Human-readable encoding name.
[[nodiscard]] std::string_view to_string(TextEncoding e) noexcept;

/// @brief UTF-8 text plus the encoding it was converted from.
struct DecodedText {
    std::string  utf8;
    TextEncoding source_encoding = TextEncoding::Utf8;
};

/// @brief Detects the encoding of raw .asc/.asy bytes and returns UTF-8 text.
///        Invalid UTF-16 sequences become U+FFFD; never throws on content.
/// @param bytes Raw file contents. @return Decoded text. O(N).
[[nodiscard]] DecodedText decode_asc_bytes(std::string_view bytes);

/// @brief One non-empty line of the file.
struct AscRecord {
    AscRecordKind                 kind = AscRecordKind::Other;
    std::string_view              keyword;  ///< as written in the file
    std::string_view              rest;     ///< remainder of the line, trimmed
    std::vector<std::string_view> args;     ///< `rest` split on whitespace
    std::size_t                   line = 0; ///< 1-based source line
};

/// @brief Splits UTF-8 text into records (CRLF/LF/CR line endings, blank lines skipped).
/// @param utf8_text Decoded text (must outlive the records). @return Records. O(N).
[[nodiscard]] std::vector<AscRecord> lex_asc(std::string_view utf8_text);

/// @brief The text after the first `n` whitespace-separated tokens of `s`, trimmed.
///        Used for TEXT records ("x y just size <free text>") and SYMATTR values.
[[nodiscard]] std::string_view skip_tokens(std::string_view s, std::size_t n) noexcept;

}  // namespace pcb::spice
