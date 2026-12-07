// Μικρός S-expression reader για τα tests, πάνω στον Lexer του project
// (ίδιοι κανόνες με το DSN: string_quote, σχόλια κ.λπ.).
#pragma once

#include "dsn/dsn_lexer.hpp"

#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace test_sexpr {

struct Node {
    bool              list = false;
    std::string       atom;  ///< για λέξεις
    std::vector<Node> kids;  ///< για λίστες

    [[nodiscard]] std::string head() const { return list && !kids.empty() ? kids[0].atom : ""; }
    [[nodiscard]] const Node* child(std::string_view h) const {
        for (const Node& k : kids) if (k.head() == h) return &k;
        return nullptr;
    }
    [[nodiscard]] std::vector<const Node*> children(std::string_view h) const {
        std::vector<const Node*> v;
        for (const Node& k : kids) if (k.head() == h) v.push_back(&k);
        return v;
    }
};

inline Node read_list(pcb::dsn::Lexer& lx) {  // το '(' έχει ήδη καταναλωθεί
    Node n{true, {}, {}};
    for (;;) {
        const pcb::dsn::Token t = lx.next();
        if (t.kind == pcb::dsn::TokenKind::RParen) return n;
        if (t.kind == pcb::dsn::TokenKind::End) throw std::runtime_error("unbalanced: missing ')'");
        if (t.kind == pcb::dsn::TokenKind::LParen) n.kids.push_back(read_list(lx));
        else n.kids.push_back(Node{false, std::string{t.text}, {}});
    }
}

/// Ένα top-level list και τίποτα άλλο μετά. Ρίχνει αν η σύνταξη δεν είναι σωστή.
inline Node parse(std::string_view text) {
    pcb::dsn::Lexer lx{text};
    if (lx.next().kind != pcb::dsn::TokenKind::LParen) throw std::runtime_error("expected '('");
    Node root = read_list(lx);
    if (lx.next().kind != pcb::dsn::TokenKind::End) throw std::runtime_error("trailing data");
    return root;
}

inline bool to_int(const std::string& s, long long& v) {
    try {
        std::size_t used = 0;
        v = std::stoll(s, &used);
        return used == s.size();
    } catch (...) { return false; }
}

}  // namespace test_sexpr
