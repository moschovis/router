// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file dsn_lexer.cpp
// @brief Implementation of the zero-allocation Specctra DSN/SES tokenizer
//        (see dsn_lexer.hpp for the token rules). Single forward pass, O(N).
#include "dsn/dsn_lexer.hpp"

namespace pcb::dsn {

std::string_view to_string(TokenKind k) noexcept {
    switch (k) {
        case TokenKind::LParen: return "'('";
        case TokenKind::RParen: return "')'";
        case TokenKind::Atom:   return "atom";
        case TokenKind::String: return "string";
        case TokenKind::End:    return "end of file";
    }
    return "?";
}

SourcePos position_of(std::string_view text, std::size_t offset) noexcept {
    SourcePos p;
    const std::size_t end = offset < text.size() ? offset : text.size();
    for (std::size_t k = 0; k < end; ++k) {
        if (text[k] == '\n') { ++p.line; p.column = 1; }
        else ++p.column;
    }
    return p;
}

namespace {
constexpr bool is_space(char c) noexcept {
    return c == ' ' || c == '\t' || c == '\n' || c == '\r' || c == '\f' || c == '\v';
}
}  // namespace

void Lexer::fail(const Token& at, const std::string& msg) const {
    throw DsnError(msg, pos(at.offset));
}

/// @brief Skips whitespace and whole-line '#' comments. A '#' only starts a
///        comment when nothing but blanks precede it on its line, so net
///        names such as "RST#" survive.
void Lexer::skip_space_and_comments() noexcept {
    for (;;) {
        while (i_ < text_.size() && is_space(text_[i_])) ++i_;
        if (i_ >= text_.size() || text_[i_] != '#') return;
        // '#' είναι σχόλιο μόνο αν πριν από αυτό, στην ίδια γραμμή, υπάρχει μόνο κενό.
        std::size_t k = i_;
        while (k > 0 && (text_[k - 1] == ' ' || text_[k - 1] == '\t')) --k;
        if (k != 0 && text_[k - 1] != '\n' && text_[k - 1] != '\r') return;
        while (i_ < text_.size() && text_[i_] != '\n') ++i_;
    }
}

/// @brief Scans one raw token at i_ (no look-ahead bookkeeping).
Token Lexer::scan() {
    skip_space_and_comments();
    if (i_ >= text_.size()) return {TokenKind::End, {}, text_.size()};

    const std::size_t start = i_;

    if (expect_quote_char_) {  // `(string_quote X)`: ένας χαρακτήρας, αυτούσιος
        expect_quote_char_ = false;
        quote_ = text_[i_++];
        return {TokenKind::Atom, text_.substr(start, 1), start};
    }

    const char c = text_[i_];
    if (c == '(') { ++i_; return {TokenKind::LParen, text_.substr(start, 1), start}; }
    if (c == ')') { ++i_; return {TokenKind::RParen, text_.substr(start, 1), start}; }

    if (c == quote_) {
        const std::size_t close = text_.find(quote_, start + 1);
        if (close == std::string_view::npos)
            throw DsnError("unterminated quoted string", pos(start));
        i_ = close + 1;
        return {TokenKind::String, text_.substr(start + 1, close - start - 1), start};
    }

    while (i_ < text_.size()) {
        const char d = text_[i_];
        if (is_space(d) || d == '(' || d == ')' || d == quote_) break;
        ++i_;
    }
    return {TokenKind::Atom, text_.substr(start, i_ - start), start};
}

Token Lexer::next() {
    // `(string_quote X)` is detected here, one token early: once we see the
    // atom "string_quote" right after '(', the NEXT scan must read X verbatim,
    // even if X is a character that would otherwise end an atom (e.g. '"').
    Token t;
    if (have_peek_) {
        have_peek_ = false;
        t = peeked_;
    } else {
        t = scan();
        if (prev_kind_ == TokenKind::LParen && t.is("string_quote")) expect_quote_char_ = true;
        prev_kind_ = t.kind;
    }
    return t;
}

Token Lexer::peek() {
    if (!have_peek_) {
        peeked_ = scan();
        if (prev_kind_ == TokenKind::LParen && peeked_.is("string_quote")) expect_quote_char_ = true;
        prev_kind_ = peeked_.kind;
        have_peek_ = true;
    }
    return peeked_;
}

void Lexer::skip_rest_of_list() {
    std::size_t depth = 1;
    while (depth > 0) {
        const Token t = next();
        switch (t.kind) {
            case TokenKind::LParen: ++depth; break;
            case TokenKind::RParen: --depth; break;
            case TokenKind::End:    fail(t, "unbalanced parentheses: missing ')'");
            default: break;
        }
    }
}

}  // namespace pcb::dsn
