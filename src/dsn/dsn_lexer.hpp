// SPDX-License-Identifier: TBD (MIT ή Apache-2.0, βλ. spec §3.1)
//
// Zero-allocation tokenizer για Specctra DSN/SES (S-expressions).
//
// Τα tokens είναι std::string_view μέσα στο αρχικό κείμενο: το κείμενο πρέπει να
// ζει όσο χρησιμοποιούνται τα tokens. Ο lexer δεν κάνει καμία δέσμευση μνήμης.
//
// Κανόνες:
//  * '(' και ')' είναι tokens από μόνα τους.
//  * Quoted string: ξεκινά και τελειώνει με τον τρέχοντα quote char (αρχικά '"').
//    Δεν υπάρχουν escapes στο Specctra. Το token δεν περιέχει τα εισαγωγικά.
//  * `(string_quote X)`: ο χαρακτήρας X διαβάζεται αυτούσιος και γίνεται ο νέος
//    quote char. Αυτό γίνεται μέσα στον lexer, άρα δουλεύει και στο skip.
//  * Atom: οτιδήποτε άλλο μέχρι whitespace, '(' , ')' ή quote char.
//  * Σχόλιο: '#' όταν είναι ο πρώτος μη-κενός χαρακτήρας της γραμμής, μέχρι το
//    τέλος της γραμμής. Ένα '#' μέσα σε atom (π.χ. net "RST#") δεν είναι σχόλιο.
#pragma once

#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <string_view>

namespace pcb::dsn {

enum class TokenKind : std::uint8_t { LParen, RParen, Atom, String, End };

struct Token {
    TokenKind        kind = TokenKind::End;
    std::string_view text;        ///< περιεχόμενο (χωρίς εισαγωγικά για String)
    std::size_t      offset = 0;  ///< θέση στο αρχικό κείμενο, για μηνύματα λάθους

    /// Atom ή String: και τα δύο είναι "λέξεις" για τον parser.
    [[nodiscard]] bool is_word() const noexcept {
        return kind == TokenKind::Atom || kind == TokenKind::String;
    }
    [[nodiscard]] bool is(std::string_view atom) const noexcept {
        return kind == TokenKind::Atom && text == atom;
    }
};

[[nodiscard]] std::string_view to_string(TokenKind k) noexcept;

/// Θέση για μηνύματα λάθους (1-based).
struct SourcePos {
    std::size_t line   = 1;
    std::size_t column = 1;
};
[[nodiscard]] SourcePos position_of(std::string_view text, std::size_t offset) noexcept;

/// Λάθος σύνταξης/δομής με θέση στο αρχείο.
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

class Lexer {
public:
    explicit Lexer(std::string_view text) noexcept : text_{text} {}

    /// Επόμενο token (καταναλώνεται).
    [[nodiscard]] Token next();
    /// Επόμενο token χωρίς κατανάλωση.
    [[nodiscard]] Token peek();

    /// Καταναλώνει όλα τα tokens μέχρι και το ')' που κλείνει την τρέχουσα λίστα,
    /// δηλαδή υποθέτει ότι το '(' της έχει ήδη διαβαστεί. Μετρά βάθος, άρα
    /// προσπερνά σωστά φωλιασμένες λίστες. Χωρίς αναδρομή (δεν υπάρχει κίνδυνος
    /// stack overflow σε βαθιά αρχεία).
    void skip_rest_of_list();

    [[nodiscard]] std::string_view text() const noexcept { return text_; }
    [[nodiscard]] char quote_char() const noexcept { return quote_; }
    [[nodiscard]] SourcePos pos(std::size_t offset) const noexcept { return position_of(text_, offset); }

    /// Ρίχνει DsnError στη θέση του token.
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
