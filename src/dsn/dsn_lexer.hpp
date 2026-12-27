// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file dsn_lexer.hpp
// @brief Zero-allocation tokenizer for Specctra DSN/SES (S-expressions).
//
// Problem solved
//   KiCad hands the board to an external autorouter as a Specctra DSN file:
//   a large S-expression whose quoting rules can change mid-file through
//   `(string_quote X)`. This lexer turns it into tokens without copying.
//
// Conventions
//   Pure text processing: no units here (dsn_parser.hpp converts lengths to
//   integer nm). Positions are byte offsets, reported 1-based (line/column).
//
// Callers / dependencies
//   Used by dsn/dsn_parser.cpp (and the SES checks in tests). Standard library only.
//
// Notes:
//   Tokens are std::string_view into the source text: the text must outlive
//   the tokens. The lexer performs no allocation.
//
// Rules:
//  * '(' and ')' are tokens by themselves.
//  * Quoted string: starts and ends with the current quote char (initially '"').
//    Specctra has no escapes. The token text excludes the quotes.
//  * `(string_quote X)`: X is read verbatim and becomes the new quote char.
//    This happens inside the lexer, so it also works while skipping lists.
//  * Atom: anything else up to whitespace, '(', ')' or the quote char.
//  * Comment: '#' when it is the first non-blank character of a line, up to
//    the end of the line. A '#' inside an atom (e.g. net "RST#") is not one.
#pragma once

#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <string_view>

namespace pcb::dsn {

/// @brief Kind of a DSN token.
enum class TokenKind : std::uint8_t { LParen, RParen, Atom, String, End };

/// @brief One token: a view into the source text plus its byte offset.
struct Token {
    TokenKind        kind = TokenKind::End;
    std::string_view text;        ///< token text (without the quotes for String)
    std::size_t      offset = 0;  ///< byte offset in the source text, for error messages

    /// @return true for Atom or String: both are "words" to the parser.
    [[nodiscard]] bool is_word() const noexcept {
        return kind == TokenKind::Atom || kind == TokenKind::String;
    }
    [[nodiscard]] bool is(std::string_view atom) const noexcept {
        return kind == TokenKind::Atom && text == atom;
    }
};

/// @brief Human-readable token kind for error messages.
[[nodiscard]] std::string_view to_string(TokenKind k) noexcept;

/// @brief Position for error messages (1-based).
struct SourcePos {
    std::size_t line   = 1;
    std::size_t column = 1;
};
/// @brief Converts a byte offset to a 1-based line/column.
/// @param text Source text. @param offset Byte offset (clamped to size).
/// @return Position. O(offset): only called when reporting an error.
[[nodiscard]] SourcePos position_of(std::string_view text, std::size_t offset) noexcept;

/// @brief Syntax/structure error carrying its position in the file.
class DsnError : public std::runtime_error {
public:
    DsnError(const std::string& what, SourcePos pos)
        : std::runtime_error(what + " (line " + std::to_string(pos.line) + ", column " +
                             std::to_string(pos.column) + ")"),
          pos_{pos} {}
    [[nodiscard]] SourcePos pos() const noexcept { return pos_; }

private:
    SourcePos pos_;
};

/// @brief Pull-based tokenizer with one token of look-ahead.
///        Each token is produced in O(length); the whole file in O(N).
class Lexer {
public:
    /// @param text DSN/SES source; must outlive the Lexer and its tokens.
    explicit Lexer(std::string_view text) noexcept : text_{text} {}

    /// @brief Returns and consumes the next token (End at end of input).
    /// @throws DsnError on an unterminated quoted string.
    [[nodiscard]] Token next();
    /// @brief Returns the next token without consuming it.
    [[nodiscard]] Token peek();

    /// @brief Consumes every token up to and including the ')' that closes the
    ///        current list (its '(' must already have been read). Counts depth,
    ///        so nested lists are skipped correctly. Iterative, not recursive:
    ///        no stack overflow on deeply nested files. O(tokens skipped).
    /// @throws DsnError if the input ends before the list closes.
    void skip_rest_of_list();

    [[nodiscard]] std::string_view text() const noexcept { return text_; }
    [[nodiscard]] char quote_char() const noexcept { return quote_; }
    [[nodiscard]] SourcePos pos(std::size_t offset) const noexcept { return position_of(text_, offset); }

    /// @brief Throws a DsnError located at the given token.
    /// @param at Offending token. @param msg Message.
    [[noreturn]] void fail(const Token& at, const std::string& msg) const;

private:
    [[nodiscard]] Token scan();
    void skip_space_and_comments() noexcept;

    std::string_view text_;
    std::size_t      i_ = 0;
    char             quote_ = '"';
    bool             have_peek_ = false;
    Token            peeked_{};
    // Κατάσταση για το `(string_quote X)`.
    TokenKind        prev_kind_ = TokenKind::End;
    bool             expect_quote_char_ = false;
};

}  // namespace pcb::dsn
