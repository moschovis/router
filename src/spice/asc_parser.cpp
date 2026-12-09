// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file asc_parser.cpp
// @brief LTspice .asc -> CircuitGraph: symbol geometry, Union-Find net
//        reconstruction, multi-unit IC consolidation and net naming.
//
// Coordinates are LTspice schematic units (y down); see asc_parser.hpp for
// the pipeline. Overall cost: O(R) to collect R records, O(W·P) worst case
// for T-junction detection (W wires, P points; the x-sorted map prunes this
// to the wire's x-range in practice), and near-O(1) amortised per union/find.
#include "spice/asc_parser.hpp"

#include "spice/asc_lexer.hpp"

#include <algorithm>
#include <charconv>
#include <fstream>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <system_error>
#include <utility>

namespace pcb::spice {

namespace {

// ---------------------------------------------------------------------------
// String helpers
// ---------------------------------------------------------------------------

[[nodiscard]] std::string to_lower(std::string_view s) {
    std::string out{s};
    for (char& c : out) c = ascii_lower(c);
    return out;
}

[[nodiscard]] char ascii_upper(char c) noexcept {
    return (c >= 'a' && c <= 'z') ? static_cast<char>(c - 'a' + 'A') : c;
}

[[nodiscard]] bool is_alpha(char c) noexcept {
    return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z');
}
[[nodiscard]] bool is_digit(char c) noexcept { return c >= '0' && c <= '9'; }

[[nodiscard]] bool istarts_with(std::string_view s, std::string_view prefix) noexcept {
    return s.size() >= prefix.size() && iequals(s.substr(0, prefix.size()), prefix);
}

[[nodiscard]] bool icontains(std::string_view s, std::string_view needle) {
    return to_lower(s).find(to_lower(needle)) != std::string::npos;
}

[[nodiscard]] std::string_view trim(std::string_view s) noexcept {
    auto sp = [](char c) { return c == ' ' || c == '\t' || c == '\r' || c == '\n'; };
    while (!s.empty() && sp(s.front())) s.remove_prefix(1);
    while (!s.empty() && sp(s.back())) s.remove_suffix(1);
    return s;
}

/// "Opamps\\opamp2" -> "opamp2"
[[nodiscard]] std::string_view symbol_basename(std::string_view path) noexcept {
    const std::size_t slash = path.find_last_of("\\/");
    return slash == std::string_view::npos ? path : path.substr(slash + 1);
}

/// @return true for a symbol of LTspice's op-amp library folder
///         ("Opamps\\LT1001", "opamps/OP07"); the folder name is the only
///         evidence available when the .asy itself is missing.
[[nodiscard]] bool is_opamp_library_symbol(std::string_view path) noexcept {
    const std::size_t slash = path.find_last_of("\\/");
    if (slash == std::string_view::npos) return false;
    std::string_view dir = path.substr(0, slash);
    if (const std::size_t up = dir.find_last_of("\\/"); up != std::string_view::npos) dir.remove_prefix(up + 1);
    return iequals(dir, "Opamps");
}

[[nodiscard]] std::optional<std::int32_t> parse_int(std::string_view s) noexcept {
    if (!s.empty() && s.front() == '+') s.remove_prefix(1);
    std::int32_t v = 0;
    const auto [ptr, ec] = std::from_chars(s.data(), s.data() + s.size(), v);
    if (ec != std::errc{} || ptr != s.data() + s.size()) return std::nullopt;
    return v;
}

[[nodiscard]] std::string point_str(SchPoint p) {
    return "(" + std::to_string(p.x) + ", " + std::to_string(p.y) + ")";
}

[[nodiscard]] std::optional<std::string> read_file_bytes(const std::filesystem::path& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) return std::nullopt;
    std::ostringstream ss;
    ss << in.rdbuf();
    return std::move(ss).str();
}

// ---------------------------------------------------------------------------
// Categories
// ---------------------------------------------------------------------------

/// @brief SPICE element letter -> category (R, C, L, D, Q/M/J, U/X, V/I).
[[nodiscard]] ComponentCategory category_from_prefix(char prefix) noexcept {
    switch (ascii_upper(prefix)) {
        case 'R': return ComponentCategory::Resistor;
        case 'C': return ComponentCategory::Capacitor;
        case 'L': return ComponentCategory::Inductor;
        case 'D': return ComponentCategory::Diode;
        case 'Q':
        case 'M':
        case 'J': return ComponentCategory::Transistor;
        case 'U':
        case 'X': return ComponentCategory::IC;
        case 'V':
        case 'I': return ComponentCategory::PowerSource;
        default:  return ComponentCategory::Unknown;
    }
}

/// @brief Heuristic for custom connector symbols ("conn", "header", "jack", "terminal").
[[nodiscard]] bool looks_like_connector(std::string_view symbol) {
    const std::string_view base = symbol_basename(symbol);
    return icontains(base, "conn") || icontains(base, "header") || icontains(base, "jack") ||
           icontains(base, "terminal");
}

// ---------------------------------------------------------------------------
// Built-in symbol table (pin offsets from the standard LTspice library, R0)
// ---------------------------------------------------------------------------

[[nodiscard]] SymbolDef make_def(std::string name, ComponentCategory cat, std::string prefix,
                                 std::vector<SymbolPinDef> pins) {
    SymbolDef d;
    d.name = std::move(name);
    d.category = cat;
    d.prefix = std::move(prefix);
    d.pins = std::move(pins);
    d.builtin = true;
    return d;
}

/// @brief The built-in table, created once (thread-safe static init).
///        Offsets are in the symbol's own frame at R0, y down, as in the .asy files.
[[nodiscard]] const std::vector<SymbolDef>& builtin_symbols() {
    using C = ComponentCategory;
    static const std::vector<SymbolDef> table = [] {
        std::vector<SymbolDef> t;
        // Two-terminal passives.
        t.push_back(make_def("res", C::Resistor, "R", {{"A", {16, 16}}, {"B", {16, 96}}}));
        t.push_back(make_def("cap", C::Capacitor, "C", {{"A", {16, 0}}, {"B", {16, 64}}}));
        t.push_back(make_def("polcap", C::PolarizedCapacitor, "C", {{"+", {16, 0}}, {"-", {16, 64}}}));
        t.push_back(make_def("ind", C::Inductor, "L", {{"A", {16, 16}}, {"B", {16, 96}}}));
        // Diodes: anode on top, cathode below.
        for (const char* n : {"diode", "led", "zener"})
            t.push_back(make_def(n, C::Diode, "D", {{"A", {16, 0}}, {"K", {16, 64}}}));
        // Transistors (SPICE order C,B,E / D,G,S).
        for (const char* n : {"npn", "pnp"})
            t.push_back(make_def(n, C::Transistor, "Q",
                                 {{"C", {64, 0}}, {"B", {0, 48}}, {"E", {64, 96}}}));
        for (const char* n : {"nmos", "pmos"})
            t.push_back(make_def(n, C::Transistor, "M",
                                 {{"D", {48, 0}}, {"G", {0, 80}}, {"S", {48, 96}}}));
        // Independent sources.
        t.push_back(make_def("voltage", C::PowerSource, "V", {{"+", {0, 16}}, {"-", {0, 96}}}));
        t.push_back(make_def("current", C::PowerSource, "I", {{"+", {0, 0}}, {"-", {0, 80}}}));
        // Op-amps (library folder "Opamps\\").
        t.push_back(make_def("opamp", C::IC, "X",
                             {{"In+", {-32, 80}}, {"In-", {-32, 48}}, {"OUT", {32, 64}}}));
        for (const char* n : {"opamp2", "universalopamp2"})
            t.push_back(make_def(n, C::IC, "X",
                                 {{"In+", {-32, 80}}, {"In-", {-32, 48}}, {"V+", {0, 32}},
                                  {"V-", {0, 96}}, {"OUT", {32, 64}}}));
        return t;
    }();
    return table;
}

// ---------------------------------------------------------------------------
// Disjoint-Set (Union-Find) with path halving + union by rank
//
// Every point of interest (wire end, pin, flag, IOPIN) is one element. Two
// elements are united whenever the schematic says they touch; at the end
// each set is one electrical net, identified by its root. With both
// optimisations every find/unite is O(α(n)) amortised — effectively O(1).
// ---------------------------------------------------------------------------

/// @brief Union-Find over dense uint32 ids. Memory O(n).
class DisjointSet {
public:
    std::uint32_t add() {
        const auto id = static_cast<std::uint32_t>(parent_.size());
        parent_.push_back(id);
        rank_.push_back(0);
        return id;
    }
    std::uint32_t find(std::uint32_t x) {
        while (parent_[x] != x) {
            parent_[x] = parent_[parent_[x]];
            x = parent_[x];
        }
        return x;
    }
    void unite(std::uint32_t a, std::uint32_t b) {
        a = find(a);
        b = find(b);
        if (a == b) return;
        if (rank_[a] < rank_[b]) std::swap(a, b);
        parent_[b] = a;
        if (rank_[a] == rank_[b]) ++rank_[a];
    }

private:
    std::vector<std::uint32_t> parent_;
    std::vector<std::uint8_t>  rank_;
};

/// @brief True if p lies on the closed segment [a, b] (any direction, exact
///        integers): the cross product is 0 (collinear) and p is inside the
///        segment's bounding box. int64 avoids overflow of the products.
[[nodiscard]] bool on_segment(SchPoint a, SchPoint b, SchPoint p) noexcept {
    const std::int64_t abx = std::int64_t{b.x} - a.x, aby = std::int64_t{b.y} - a.y;
    const std::int64_t apx = std::int64_t{p.x} - a.x, apy = std::int64_t{p.y} - a.y;
    if (abx * apy - aby * apx != 0) return false;
    return p.x >= std::min(a.x, b.x) && p.x <= std::max(a.x, b.x) &&
           p.y >= std::min(a.y, b.y) && p.y <= std::max(a.y, b.y);
}

// ---------------------------------------------------------------------------
// Raw records collected from the file
// ---------------------------------------------------------------------------

struct RawWire  { SchPoint a, b; };
struct RawFlag  { SchPoint pos; std::string name; std::size_t line = 0; };
struct RawIoPin { SchPoint pos; PortDirection dir = PortDirection::BiDirectional; std::size_t line = 0; };

struct RawSymbol {
    std::string symbol;
    SchPoint    pos;
    Orientation orient = Orientation::R0;
    std::string inst_name;
    std::string value;
    std::string prefix;
    std::size_t line = 0;
};

/// Component under construction: pins carry their Union-Find node.
struct WorkComponent {
    SpiceComponent             comp;
    std::vector<std::uint32_t> nodes;  ///< parallel to comp.pins
    std::size_t                line = 0;
};

/// @brief One parse of one schematic; fills the CircuitGraph passed in.
class Parser {
public:
    /// @param opt Options (symbol search paths). @param g Output graph.
    Parser(const AscParseOptions& opt, CircuitGraph& g) : opt_{opt}, g_{g} {}

    /// @brief Runs all stages in order (each depends on the previous one).
    void run(std::string_view raw) {
        const DecodedText text = decode_asc_bytes(raw);
        const std::vector<AscRecord> recs = lex_asc(text.utf8);
        collect(recs);
        build_components();
        connect();
        consolidate_units();
        build_nets();
        check_unit_power_pins();
    }

private:
    void warn(std::size_t line, std::string msg) { g_.warnings.push_back({line, std::move(msg)}); }

    // -- 1. collect ---------------------------------------------------------

    std::optional<SchPoint> point_args(const AscRecord& r, std::size_t first) {
        if (r.args.size() < first + 2) return std::nullopt;
        const auto x = parse_int(r.args[first]);
        const auto y = parse_int(r.args[first + 1]);
        if (!x || !y) return std::nullopt;
        return SchPoint{*x, *y};
    }

    /// @brief Stage 1: records -> raw wires/flags/IOPINs/symbols/directives.
    ///        SYMATTR lines attach to the most recent SYMBOL.
    void collect(const std::vector<AscRecord>& recs) {
        RawSymbol* current = nullptr;
        for (const AscRecord& r : recs) {
            switch (r.kind) {
                case AscRecordKind::Wire: {
                    const auto a = point_args(r, 0), b = point_args(r, 2);
                    if (!a || !b) { warn(r.line, "malformed WIRE record ignored"); break; }
                    wires_.push_back({*a, *b});
                    break;
                }
                case AscRecordKind::Flag: {
                    const auto p = point_args(r, 0);
                    if (!p || r.args.size() < 3) { warn(r.line, "malformed FLAG record ignored"); break; }
                    flags_.push_back({*p, std::string{r.args[2]}, r.line});
                    break;
                }
                case AscRecordKind::IoPin: {
                    const auto p = point_args(r, 0);
                    if (!p) { warn(r.line, "malformed IOPIN record ignored"); break; }
                    PortDirection dir = PortDirection::BiDirectional;
                    if (r.args.size() >= 3) {
                        if (iequals(r.args[2], "In")) dir = PortDirection::Input;
                        else if (iequals(r.args[2], "Out")) dir = PortDirection::Output;
                    }
                    iopins_.push_back({*p, dir, r.line});
                    break;
                }
                case AscRecordKind::Symbol: {
                    current = nullptr;
                    const std::size_t n = r.args.size();
                    if (n < 4) { warn(r.line, "malformed SYMBOL record ignored"); break; }
                    const auto x = parse_int(r.args[n - 3]);
                    const auto y = parse_int(r.args[n - 2]);
                    if (!x || !y) { warn(r.line, "malformed SYMBOL coordinates; symbol ignored"); break; }
                    RawSymbol s;
                    // The name is everything before the coordinates (it may contain spaces).
                    s.symbol = std::string{trim(r.rest.substr(
                        0, static_cast<std::size_t>(r.args[n - 3].data() - r.rest.data())))};
                    s.pos = {*x, *y};
                    if (auto o = parse_orientation(r.args[n - 1])) {
                        s.orient = *o;
                    } else {
                        warn(r.line, "unknown orientation '" + std::string{r.args[n - 1]} +
                                         "' for symbol " + s.symbol + "; assuming R0");
                    }
                    s.line = r.line;
                    symbols_.push_back(std::move(s));
                    current = &symbols_.back();
                    break;
                }
                case AscRecordKind::SymAttr: {
                    if (current == nullptr) { warn(r.line, "SYMATTR outside a SYMBOL ignored"); break; }
                    if (r.args.empty()) break;
                    const std::string_view key = r.args[0];
                    const std::string_view val = skip_tokens(r.rest, 1);
                    if (iequals(key, "InstName")) current->inst_name = std::string{val};
                    else if (iequals(key, "Value")) current->value = std::string{val};
                    else if (iequals(key, "Value2") && !val.empty())
                        current->value += (current->value.empty() ? "" : " ") + std::string{val};
                    else if (iequals(key, "Prefix")) current->prefix = std::string{val};
                    break;
                }
                case AscRecordKind::Text: {
                    // TEXT x y justification size <text>; '!' = directive, ';' = comment.
                    const std::string_view t = skip_tokens(r.rest, 4);
                    if (!t.empty() && t.front() == '!') add_directives(t.substr(1));
                    break;
                }
                case AscRecordKind::Version:
                case AscRecordKind::Sheet:
                case AscRecordKind::Window:
                case AscRecordKind::Graphic:
                case AscRecordKind::Other:
                    break;
            }
        }
    }

    /// @brief Splits a '!' TEXT into directives; records .subckt names.
    void add_directives(std::string_view text) {
        // LTspice stores multi-line directives with a literal "\n".
        while (true) {
            const std::size_t nl = text.find("\\n");
            const std::string_view piece = trim(text.substr(0, nl));
            if (!piece.empty()) {
                g_.spice_directives.emplace_back(piece);
                if (istarts_with(piece, ".subckt")) {
                    const std::string_view after = skip_tokens(piece, 1);
                    const std::string_view name = after.substr(0, after.find_first_of(" \t"));
                    if (!name.empty()) g_.subcircuit_names.emplace_back(name);
                }
            }
            if (nl == std::string_view::npos) break;
            text.remove_prefix(nl + 2);
        }
    }

    // -- 2. symbols -> components ---------------------------------------------

    /// @brief Symbol geometry: a .asy from the search paths first, else the
    ///        built-in table. Cached per symbol name. @return nullptr if unknown.
    const SymbolDef* resolve_symbol(const std::string& symbol) {
        const std::string key = to_lower(symbol);
        if (auto it = symbol_cache_.find(key); it != symbol_cache_.end())
            return it->second ? &*it->second : nullptr;

        std::optional<SymbolDef> def;
        std::string rel = symbol;
        std::ranges::replace(rel, '\\', '/');
        const std::string base{symbol_basename(symbol)};
        for (const auto& dir : opt_.symbol_search_paths) {
            for (const auto& cand : {dir / (rel + ".asy"), dir / (base + ".asy")}) {
                std::error_code ec;
                if (!std::filesystem::is_regular_file(cand, ec)) continue;
                if (auto bytes = read_file_bytes(cand)) def = parse_asy(*bytes, base);
                if (def) break;
            }
            if (def) break;
        }
        if (!def) {
            if (const SymbolDef* b = find_builtin_symbol(symbol)) def = *b;
        }
        if (!def && is_opamp_library_symbol(symbol)) {
            // A named op-amp of LTspice's "Opamps" library (LT1001, LT1028,
            // ...) whose .asy is not on the search path. The stock single
            // op-amp symbols share opamp2's pin frame, so assume it rather
            // than drop all five connections; the part stays NeedsReview
            // (not a standard symbol) and build_components() warns.
            const SymbolDef* o2 = find_builtin_symbol("opamp2");
            def = *o2;
            def->name = to_lower(base);
            def->builtin = false;
            assumed_opamp_geometry_.insert(key);
        }
        auto [it, inserted] = symbol_cache_.emplace(key, std::move(def));
        (void)inserted;
        return it->second ? &*it->second : nullptr;
    }

    /// @brief Union-Find element for a schematic point; coincident points
    ///        share one element, so pin-on-pin and flag-on-pin contacts connect
    ///        automatically. O(log P).
    std::uint32_t node_at(SchPoint p) {
        if (auto it = nodes_.find(p); it != nodes_.end()) return it->second;
        const std::uint32_t id = dsu_.add();
        nodes_.emplace(p, id);
        return id;
    }

    /// @brief Stage 2: symbols -> components with transformed absolute pin
    ///        positions, category and footprint confidence.
    void build_components() {
        std::size_t anon = 0;
        for (const RawSymbol& s : symbols_) {
            WorkComponent w;
            w.line = s.line;
            SpiceComponent& c = w.comp;
            c.symbol = s.symbol;
            c.value = s.value;
            c.position = s.pos;
            c.orientation = s.orient;
            c.ref = s.inst_name;
            if (c.ref.empty()) {
                c.ref = "?" + std::to_string(++anon);
                warn(s.line, "symbol " + s.symbol + " has no InstName; using '" + c.ref + "'");
            }

            const SymbolDef* def = resolve_symbol(s.symbol);
            const SymbolDef* standard = find_builtin_symbol(s.symbol);
            if (standard != nullptr) {
                c.category = standard->category;
                c.confidence = default_confidence(c.category);
            } else {
                // Unrecognized symbol: guess a category but always ask the student.
                char prefix = 0;
                if (!s.prefix.empty()) prefix = s.prefix.front();
                else if (def != nullptr && !def->prefix.empty()) prefix = def->prefix.front();
                else if (s.inst_name.size() > 0) prefix = s.inst_name.front();
                c.category = looks_like_connector(s.symbol) ? ComponentCategory::Connector
                                                            : category_from_prefix(prefix);
                c.confidence = FootprintConfidence::NeedsReview;
            }
            c.is_external_io = is_external_category(c.category);

            if (def == nullptr) {
                const std::string base{symbol_basename(s.symbol)};
                const bool is_subckt = std::ranges::any_of(
                    g_.subcircuit_names, [&](const std::string& n) { return iequals(n, base); });
                warn(s.line, "unknown symbol '" + s.symbol + "' for " + c.ref +
                                 (is_subckt ? " (defined by a .subckt directive)" : "") +
                                 ": no pin geometry, its connections cannot be extracted"
                                 " (provide the .asy via the symbol search path)");
            } else {
                if (assumed_opamp_geometry_.contains(to_lower(s.symbol)))
                    warn(s.line, "symbol '" + s.symbol + "' for " + c.ref +
                                     " not found: assuming the opamp2 pin frame (In+, In-, V+, V-, OUT);"
                                     " provide the .asy via the symbol search path to confirm");
                std::uint32_t index = 0;
                for (const SymbolPinDef& pd : def->pins) {
                    SpicePin p;
                    p.index = ++index;
                    p.name = pd.name;
                    p.local_offset = pd.offset;
                    const SchPoint t = transform_offset(pd.offset, s.orient);
                    p.position = {s.pos.x + t.x, s.pos.y + t.y};
                    w.nodes.push_back(node_at(p.position));
                    c.pins.push_back(std::move(p));
                }
            }
            work_.push_back(std::move(w));
        }
    }

    // -- 3. connectivity ----------------------------------------------------

    /// @brief Stage 3: Union-Find net reconstruction.
    ///   (a) a wire connects its two endpoints;
    ///   (b) T-junctions: any point lying strictly inside a wire (another
    ///       wire's end, a pin, a flag) joins that wire — LTspice draws a dot
    ///       there, but the .asc does not always split the wire;
    ///   (c) flags with the same name are one net even when drawn apart.
    void connect() {
        // (a) Endpoints. Points that coincide already share an element.
        for (const RawWire& w : wires_) dsu_.unite(node_at(w.a), node_at(w.b));
        for (const RawFlag& f : flags_) (void)node_at(f.pos);
        for (const RawIoPin& p : iopins_) (void)node_at(p.pos);

        // (b) T-junctions: any registered point lying on a wire joins that wire.
        //     All points must be registered first (pins in stage 2, flags and
        //     IOPINs just above) so none is missed.
        for (const RawWire& w : wires_) {
            // nodes_ is ordered by (x, y): only scan the wire's x range.
            const std::uint32_t wn = node_at(w.a);
            const std::int32_t min_x = std::min(w.a.x, w.b.x);
            for (auto it = nodes_.lower_bound(SchPoint{min_x, std::numeric_limits<std::int32_t>::min()});
                 it != nodes_.end() && it->first.x <= std::max(w.a.x, w.b.x); ++it) {
                if (on_segment(w.a, w.b, it->first)) dsu_.unite(wn, it->second);
            }
        }

        // (c) Same-name flags are the same net anywhere on the sheet. Names are
        //     case-insensitive in SPICE, and "0"/"GND" both mean ground.
        std::map<std::string, std::uint32_t> by_name;
        for (const RawFlag& f : flags_) {
            const std::string key = is_ground_name(f.name) ? std::string{kGroundNetName} : to_lower(f.name);
            const std::uint32_t n = node_at(f.pos);
            auto [it, inserted] = by_name.emplace(key, n);
            if (!inserted) dsu_.unite(it->second, n);
        }
    }

    // -- 4. multi-unit consolidation ------------------------------------------

    /// @brief "U1A" -> "U1" if the ref looks like a unit of a multi-unit IC:
    ///        ends in <digit><letter>, and is an IC or starts with U/X.
    static std::optional<std::string> unit_base(const SpiceComponent& c) {
        const std::string& r = c.ref;
        if (r.size() < 3 || !is_alpha(r.back()) || !is_digit(r[r.size() - 2])) return std::nullopt;
        const char first = ascii_upper(r.front());
        if (c.category != ComponentCategory::IC && first != 'U' && first != 'X') return std::nullopt;
        return r.substr(0, r.size() - 1);
    }

    /// @brief Stage 4: multi-unit IC consolidation.
    ///
    /// LTspice draws each op-amp of a dual package as its own symbol (U1A,
    /// U1B), but they share one physical package. Units with the same base
    /// designator (≥ 2 of them) are merged into one component: pins are
    /// concatenated in unit order (A, B, ...), tagged with their unit letter
    /// and renumbered 1..N. Each pin keeps its own Union-Find element, so the
    /// supply pins of all units (each wired to VCC/VEE) still land on the
    /// right nets; check_unit_power_pins() later warns if they disagree.
    /// Runs BEFORE net building, so nets reference the merged designator.
    void consolidate_units() {
        std::map<std::string, std::vector<std::size_t>> groups;  // lower(base) -> indices
        for (std::size_t i = 0; i < work_.size(); ++i)
            if (auto b = unit_base(work_[i].comp)) groups[to_lower(*b)].push_back(i);

        std::vector<bool> drop(work_.size(), false);
        for (auto& [key, idx] : groups) {
            if (idx.size() < 2) continue;
            const bool clash = std::ranges::any_of(work_, [&](const WorkComponent& w) {
                return iequals(w.comp.ref, key);
            });
            if (clash) {
                warn(work_[idx.front()].line, "cannot consolidate units of '" + key +
                                                  "': a component with that designator already exists");
                continue;
            }
            std::ranges::sort(idx, [&](std::size_t a, std::size_t b) {
                return ascii_upper(work_[a].comp.ref.back()) < ascii_upper(work_[b].comp.ref.back());
            });

            WorkComponent merged;
            const WorkComponent& first = work_[idx.front()];
            merged.line = first.line;
            merged.comp = first.comp;  // symbol, category, confidence, placement
            merged.comp.ref = first.comp.ref.substr(0, first.comp.ref.size() - 1);
            merged.comp.pins.clear();
            merged.comp.value.clear();

            std::uint32_t index = 0;
            for (const std::size_t i : idx) {
                const WorkComponent& u = work_[i];
                const std::string unit(1, ascii_upper(u.comp.ref.back()));
                merged.comp.unit_refs.push_back(u.comp.ref);
                if (!iequals(u.comp.symbol, first.comp.symbol))
                    warn(u.line, u.comp.ref + " uses symbol '" + u.comp.symbol + "' but " +
                                     first.comp.ref + " uses '" + first.comp.symbol + "'");
                if (merged.comp.value.empty()) {
                    merged.comp.value = u.comp.value;
                } else if (!u.comp.value.empty() && u.comp.value != merged.comp.value) {
                    warn(u.line, u.comp.ref + " value '" + u.comp.value + "' differs from '" +
                                     merged.comp.value + "' of the same package");
                }
                if (u.comp.confidence == FootprintConfidence::NeedsReview)
                    merged.comp.confidence = FootprintConfidence::NeedsReview;
                for (std::size_t k = 0; k < u.comp.pins.size(); ++k) {
                    SpicePin p = u.comp.pins[k];
                    p.index = ++index;
                    p.unit = unit;
                    merged.comp.pins.push_back(std::move(p));
                    merged.nodes.push_back(u.nodes[k]);
                }
                drop[i] = true;
            }
            drop[idx.front()] = false;
            work_[idx.front()] = std::move(merged);
        }

        std::vector<WorkComponent> kept;
        kept.reserve(work_.size());
        for (std::size_t i = 0; i < work_.size(); ++i)
            if (!drop[i]) kept.push_back(std::move(work_[i]));
        work_ = std::move(kept);

        // Duplicate designators (after consolidation).
        std::set<std::string> seen;
        for (const WorkComponent& w : work_)
            if (!seen.insert(to_lower(w.comp.ref)).second)
                warn(w.line, "duplicate reference designator '" + w.comp.ref + "'");
    }

    // -- 5. nets ----------------------------------------------------------------

    /// @brief Stage 5: one LogicalNet per Union-Find root that has pins.
    ///        Names: the FLAG label (ground wins on conflict), else N001...,
    ///        or NC_01... for a single unlabeled pin. Then IOPIN marking.
    void build_nets() {
        // Labels per connected set.
        std::map<std::uint32_t, std::string> label_of;
        std::set<std::string> label_names;
        for (const RawFlag& f : flags_) {
            const std::string name = is_ground_name(f.name) ? std::string{kGroundNetName} : f.name;
            label_names.insert(to_lower(name));
            const std::uint32_t root = dsu_.find(node_at(f.pos));
            auto [it, inserted] = label_of.emplace(root, name);
            if (inserted || iequals(it->second, name)) continue;
            // Two different labels on one wire set: ground wins, else keep the first.
            warn(f.line, "net labels '" + it->second + "' and '" + name + "' are shorted together");
            if (is_ground_name(name)) it->second = name;
        }

        std::map<std::uint32_t, std::size_t> pin_count;
        for (WorkComponent& w : work_)
            for (const std::uint32_t n : w.nodes) ++pin_count[dsu_.find(n)];

        std::map<std::uint32_t, NetId> net_of_root;
        std::size_t auto_n = 0, auto_nc = 0;
        auto padded = [](std::size_t v, std::size_t width) {
            std::string s = std::to_string(v);
            if (s.size() < width) s.insert(0, width - s.size(), '0');
            return s;
        };
        auto fresh_name = [&](bool nc) {
            while (true) {
                std::string name = nc ? "NC_" + padded(++auto_nc, 2) : "N" + padded(++auto_n, 3);
                if (!label_names.contains(to_lower(name))) return name;
            }
        };

        for (WorkComponent& w : work_) {
            for (std::size_t k = 0; k < w.comp.pins.size(); ++k) {
                SpicePin& pin = w.comp.pins[k];
                const std::uint32_t root = dsu_.find(w.nodes[k]);
                auto it = net_of_root.find(root);
                if (it == net_of_root.end()) {
                    LogicalNet net;
                    net.id = NetId::from_index(g_.nets.size());
                    if (auto l = label_of.find(root); l != label_of.end()) {
                        net.name = l->second;
                        net.is_labeled = true;
                    } else if (pin_count[root] == 1) {
                        net.name = fresh_name(true);
                        warn(w.line, "pin " + pin.name + " of " + w.comp.ref + " at " +
                                         point_str(pin.position) + " is not connected");
                    } else {
                        net.name = fresh_name(false);
                    }
                    net.is_ground = is_ground_name(net.name);
                    it = net_of_root.emplace(root, net.id).first;
                    g_.nets.push_back(std::move(net));
                }
                LogicalNet& net = g_.nets[it->second.index()];
                pin.net = net.id;
                pin.net_name = net.name;
                net.pins.push_back({w.comp.ref, pin.index});
            }
        }
        for (LogicalNet& n : g_.nets) std::ranges::sort(n.pins);

        // External I/O ports.
        for (const RawIoPin& io : iopins_) {
            const std::uint32_t root = dsu_.find(node_at(io.pos));
            std::string name;
            if (auto it = net_of_root.find(root); it != net_of_root.end()) {
                LogicalNet& net = g_.nets[it->second.index()];
                net.is_external_io = true;
                name = net.name;
            } else if (auto l = label_of.find(root); l != label_of.end()) {
                name = l->second;
                warn(io.line, "IOPIN '" + name + "' is not connected to any component pin");
            } else {
                warn(io.line, "IOPIN at " + point_str(io.pos) + " has no net label; ignored");
                continue;
            }
            g_.external_ports.push_back({std::move(name), io.dir, io.pos});
        }

        // Labels that reach no component.
        std::set<std::uint32_t> reported;
        for (const RawFlag& f : flags_) {
            const std::uint32_t root = dsu_.find(node_at(f.pos));
            if (!net_of_root.contains(root) && reported.insert(root).second)
                warn(f.line, "net label '" + f.name + "' is not connected to any component pin");
        }

        g_.components.reserve(work_.size());
        for (WorkComponent& w : work_) g_.components.push_back(std::move(w.comp));
    }

    /// @brief Stage 6: supply pins (names starting with 'V') repeated on every
    ///        unit of a package must agree; otherwise warn.
    void check_unit_power_pins() {
        for (const SpiceComponent& c : g_.components) {
            if (c.unit_refs.empty()) continue;
            std::map<std::string, const SpicePin*> first_by_name;
            for (const SpicePin& p : c.pins) {
                if (p.name.empty() || ascii_upper(p.name.front()) != 'V') continue;
                auto [it, inserted] = first_by_name.emplace(p.name, &p);
                if (!inserted && it->second->net != p.net)
                    warn(0, "supply pin " + p.name + " of " + c.ref + " is on net '" +
                                it->second->net_name + "' in unit " + it->second->unit + " but on '" +
                                p.net_name + "' in unit " + p.unit);
            }
        }
    }

    const AscParseOptions& opt_;
    CircuitGraph&          g_;

    std::vector<RawWire>   wires_;
    std::vector<RawFlag>   flags_;
    std::vector<RawIoPin>  iopins_;
    std::vector<RawSymbol> symbols_;  // `current` is reset before every push_back

    std::map<std::string, std::optional<SymbolDef>> symbol_cache_;
    std::set<std::string>                           assumed_opamp_geometry_;  ///< lower(symbol) given opamp2 pins
    std::vector<WorkComponent>                      work_;
    std::map<SchPoint, std::uint32_t>               nodes_;
    DisjointSet                                     dsu_;
};

}  // namespace

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

std::optional<Orientation> parse_orientation(std::string_view t) noexcept {
    static constexpr std::pair<std::string_view, Orientation> kTable[] = {
        {"R0", Orientation::R0},   {"R90", Orientation::R90}, {"R180", Orientation::R180},
        {"R270", Orientation::R270}, {"M0", Orientation::M0},   {"M90", Orientation::M90},
        {"M180", Orientation::M180}, {"M270", Orientation::M270},
    };
    for (const auto& [name, o] : kTable)
        if (iequals(name, t)) return o;
    return std::nullopt;
}

const SymbolDef* find_builtin_symbol(std::string_view symbol_name) noexcept {
    const std::string_view base = symbol_basename(symbol_name);
    for (const SymbolDef& d : builtin_symbols())
        if (iequals(d.name, base)) return &d;
    return nullptr;
}

std::optional<SymbolDef> parse_asy(std::string_view raw_bytes, std::string_view name) {
    const DecodedText text = decode_asc_bytes(raw_bytes);
    const std::vector<AscRecord> recs = lex_asc(text.utf8);

    struct PinWork { SymbolPinDef def; long order; std::size_t seq; };
    std::vector<PinWork> pins;
    SymbolDef d;
    d.name = to_lower(symbol_basename(name));
    for (const AscRecord& r : recs) {
        if (iequals(r.keyword, "PIN") && r.args.size() >= 2) {
            const auto x = parse_int(r.args[0]), y = parse_int(r.args[1]);
            if (!x || !y) continue;
            pins.push_back({{"", {*x, *y}}, -1, pins.size()});
        } else if (iequals(r.keyword, "PINATTR") && r.args.size() >= 2 && !pins.empty()) {
            const std::string_view val = skip_tokens(r.rest, 1);
            if (iequals(r.args[0], "PinName")) pins.back().def.name = std::string{val};
            else if (iequals(r.args[0], "SpiceOrder")) {
                if (auto o = parse_int(val)) pins.back().order = *o;
            }
        } else if (r.kind == AscRecordKind::SymAttr && r.args.size() >= 2 && iequals(r.args[0], "Prefix")) {
            d.prefix = std::string{skip_tokens(r.rest, 1)};
        }
    }
    if (pins.empty()) return std::nullopt;

    std::ranges::stable_sort(pins, [](const PinWork& a, const PinWork& b) {
        const bool ha = a.order >= 0, hb = b.order >= 0;
        if (ha != hb) return ha;  // pins with a SpiceOrder first
        return ha ? a.order < b.order : a.seq < b.seq;
    });
    for (PinWork& p : pins) {
        if (p.def.name.empty()) p.def.name = std::to_string(p.seq + 1);
        d.pins.push_back(std::move(p.def));
    }
    if (const SymbolDef* b = find_builtin_symbol(name)) d.category = b->category;
    else if (!d.prefix.empty()) d.category = category_from_prefix(d.prefix.front());
    return d;
}

CircuitGraph parse_asc(std::string_view raw_bytes, const AscParseOptions& options) {
    CircuitGraph g;
    Parser{options, g}.run(raw_bytes);
    return g;
}

CircuitGraph parse_asc_file(const std::filesystem::path& path, AscParseOptions options) {
    const auto bytes = read_file_bytes(path);
    if (!bytes) throw AscError("cannot read LTspice schematic: " + path.string());
    if (path.has_parent_path()) options.symbol_search_paths.push_back(path.parent_path());
    return parse_asc(*bytes, options);
}

}  // namespace pcb::spice
