// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file dsn_parser.cpp
// @brief Specctra DSN -> pcb::Board (see dsn_parser.hpp for the supported subset).
//
// Two passes over the text:
//   1. prescan_units(): find (resolution ..)/(unit ..) first, because a DSN
//      file may give coordinates before declaring their unit.
//   2. A recursive-descent walk that records every block into intermediate
//      definitions (independent of block order in the file), then build()
//      instantiates images at their placements and creates the Board.
// Lengths are parsed with integer arithmetic straight into nm; only
// non-orthogonal rotations go through double (rounded to the nearest nm).
// Overall O(N) in the file size; pin lookups use hash maps (O(1) average).
#include "dsn/dsn_parser.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iterator>
#include <numbers>
#include <unordered_map>

namespace pcb::dsn {

// ---------------------------------------------------------------------------
// Numbers and units
// ---------------------------------------------------------------------------

std::optional<Coord> nm_per_unit(std::string_view u) noexcept {
    if (u == "inch") return 25'400'000;
    if (u == "mil")  return 25'400;
    if (u == "cm")   return 10'000'000;
    if (u == "mm")   return 1'000'000;
    if (u == "um")   return 1'000;
    return std::nullopt;
}

// Fixed-point parse: integer part and up to 9 fractional digits are kept as
// integers, then scaled: v = ip*scale + round(frac*scale / 10^digits).
std::optional<Coord> parse_length(std::string_view s, Coord scale) noexcept {
    std::size_t i = 0;
    bool neg = false;
    if (i < s.size() && (s[i] == '-' || s[i] == '+')) neg = s[i++] == '-';

    constexpr Wide kMaxInt = std::numeric_limits<Wide>::max() / 100'000'000;  // ασφαλές × scale
    Wide ip = 0;
    std::size_t digits = 0;
    for (; i < s.size() && s[i] >= '0' && s[i] <= '9'; ++i, ++digits) {
        ip = ip * 10 + (s[i] - '0');
        if (ip > kMaxInt) return std::nullopt;
    }
    Wide frac = 0, pow10 = 1;
    if (i < s.size() && s[i] == '.') {
        for (++i; i < s.size() && s[i] >= '0' && s[i] <= '9'; ++i, ++digits) {
            if (pow10 < 1'000'000'000) {  // 9 δεκαδικά αρκούν για ακρίβεια < 1 nm
                frac = frac * 10 + (s[i] - '0');
                pow10 *= 10;
            }
        }
    }
    if (digits == 0 || i != s.size()) return std::nullopt;

    // frac < 1e9, scale ≤ 2.54e7 → γινόμενο < 2.6e16, χωρά σε int64.
    const Wide v = ip * scale + (frac * scale + pow10 / 2) / pow10;
    return neg ? -v : v;
}

namespace {

// ---------------------------------------------------------------------------
// Geometric transforms
// ---------------------------------------------------------------------------

/// @brief Rotates about the origin, counter-clockwise in degrees (Specctra
///        convention). Exact for multiples of 90°, otherwise rounded to the nm.
/// @param p Point (nm). @param deg Angle in degrees (any sign).
/// @return Rotated point. O(1).
Point rotate(Point p, double deg) {
    double d = std::fmod(deg, 360.0);
    if (d < 0) d += 360.0;
    if (d == 0.0)   return p;
    if (d == 90.0)  return {-p.y, p.x};
    if (d == 180.0) return {-p.x, -p.y};
    if (d == 270.0) return {p.y, -p.x};
    const double r = d * std::numbers::pi / 180.0;
    const double c = std::cos(r), s = std::sin(r);
    const auto x = static_cast<double>(p.x), y = static_cast<double>(p.y);
    return {std::llround(x * c - y * s), std::llround(x * s + y * c)};
}

/// @brief Placement of an image on the board: (mirror x if back) -> rotate -> translate.
/// @note The mirror/rotate order for the back side still needs confirming on a
///       real KiCad board with parts on B.Cu.
struct Placement {
    Point  origin{};
    double rotation = 0.0;
    bool   back = false;

    [[nodiscard]] Point apply(Point local) const {
        if (back) local.x = -local.x;
        return rotate(local, rotation) + origin;
    }
};

/// @brief Transform of a pin inside its image: rotate (pin) -> translate (pin).
struct PinXform {
    Point  pos{};
    double rotation = 0.0;
    [[nodiscard]] Point apply(Point p) const { return rotate(p, rotation) + pos; }
};

// ---------------------------------------------------------------------------
// Intermediate data (independent of the order of blocks in the file).
// string_views point into the DSN text, which outlives the Parser.
// ---------------------------------------------------------------------------

/// @brief Geometry kinds a DSN padstack shape can have.
enum class ShapeKind : std::uint8_t { Circle, Rect, Polygon, Path };

/// @brief One shape of a padstack, in padstack-local coordinates.
struct ShapeDef {
    std::string_view   layer;     ///< layer name, or "signal" / "*.Cu" for all layers
    ShapeKind          kind{};
    Coord              diameter = 0;  ///< Circle
    Coord              width = 0;     ///< Path (line width)
    std::vector<Point> points;        ///< Circle: centre, Rect: 2 corners, Polygon/Path: vertices
};

/// @brief (padstack NAME ...): the copper of one pad on each layer.
struct PadstackDef {
    std::vector<ShapeDef> shapes;
};

/// @brief (keepout ..), (wire_keepout ..) or (via_keepout ..).
struct KeepoutDef {
    ShapeDef shape;
    bool     tracks = true, vias = true;
};

/// @brief (pin PADSTACK [(rotate A)] ID X Y) inside an image.
struct ImagePin {
    std::string_view padstack;
    std::string_view id;
    PinXform         xform;
};

/// @brief (image NAME ...): a footprint, as a list of pins.
struct ImageDef {
    std::vector<ImagePin>   pins;
    std::vector<KeepoutDef> keepouts;  ///< in image coordinates; KiCad's unplated holes
};

/// @brief (place REF X Y SIDE ROT): one placed component instance.
struct PlaceDef {
    std::string_view image;
    std::string_view ref;
    Placement        place;
};

/// @brief (net NAME (pins REF-PIN ...)).
struct NetDef {
    std::string_view              name;
    std::vector<std::string_view> pins;
};

/// @brief (class NAME NET... (circuit ..) (rule ..)): a KiCad net class.
struct ClassDef {
    std::vector<std::string_view> nets;
    std::optional<Coord>          width, clearance;
    std::string_view              via;  ///< padstack name, empty if absent
};

/// @brief (layer NAME ...); order defines LayerId.
struct LayerDef {
    std::string_view name;
};

struct BoundaryDef {
    bool               is_pcb = false;  ///< "pcb" (board outline) or "signal" (routing area)
    std::vector<Point> points;
};

// ---------------------------------------------------------------------------
// Parser
// ---------------------------------------------------------------------------

/// @brief Recursive-descent DSN parser. One instance parses one text.
class Parser {
public:
    /// @param text DSN source; must outlive the Parser.
    explicit Parser(std::string_view text) : lex_{text} {}

    /// @brief Runs both passes and builds the result.
    /// @throws DsnError on malformed input.
    ParseResult run() {
        scale_ = prescan_units();
        lex_ = Lexer{lex_.text()};

        expect(TokenKind::LParen);
        const Token root = expect_word();
        if (root.text != "pcb" && root.text != "PCB")
            lex_.fail(root, "expected (pcb ...) at top level, got '" + std::string{root.text} + "'");
        if (lex_.peek().is_word()) design_name_ = lex_.next().text;
        children([&](const Token& head) {
            if (head.is("structure"))      structure();
            else if (head.is("placement")) placement();
            else if (head.is("library"))   library();
            else if (head.is("network"))   network();
            else                           lex_.skip_rest_of_list();  // parser, resolution, wiring, ...
        });
        if (const Token t = lex_.next(); t.kind != TokenKind::End)
            lex_.fail(t, "unexpected data after the closing ')' of (pcb ...)");

        return build();
    }

private:
    // -- Basics: each helper consumes one token or fails with a position --------
    Token expect(TokenKind k) {
        const Token t = lex_.next();
        if (t.kind != k)
            lex_.fail(t, "expected " + std::string{to_string(k)} + ", got " +
                             std::string{to_string(t.kind)});
        return t;
    }
    Token expect_word() {
        const Token t = lex_.next();
        if (!t.is_word())
            lex_.fail(t, "expected a name or number, got " + std::string{to_string(t.kind)});
        return t;
    }
    Coord length() {
        const Token t = expect_word();
        const auto v = parse_length(t.text, scale_);
        if (!v) lex_.fail(t, "invalid number '" + std::string{t.text} + "'");
        return *v;
    }
    double angle() {
        const Token t = expect_word();
        const auto v = parse_length(t.text, 1'000'000);  // micro-degrees
        if (!v) lex_.fail(t, "invalid angle '" + std::string{t.text} + "'");
        return static_cast<double>(*v) / 1e6;
    }
    bool peek_is_number() {
        const Token t = lex_.peek();
        return t.kind == TokenKind::Atom && parse_length(t.text, 1).has_value();
    }

    /// @brief Walks the elements of the current list up to its ')'.
    /// @param on_list Called with the head word of every sub-list; it must
    ///        also consume that sub-list's ')'.
    /// @param on_word Called for bare words (default overload: ignored).
    template <typename OnList, typename OnWord>
    void children(OnList&& on_list, OnWord&& on_word) {
        for (;;) {
            const Token t = lex_.next();
            switch (t.kind) {
                case TokenKind::RParen: return;
                case TokenKind::End:    lex_.fail(t, "unbalanced parentheses: missing ')'");
                case TokenKind::LParen: on_list(expect_word()); break;
                default:                on_word(t); break;
            }
        }
    }
    template <typename OnList>
    void children(OnList&& on_list) {
        children(std::forward<OnList>(on_list), [](const Token&) {});
    }

    /// @brief Reads coordinate pairs up to the next '(' or ')'. Every word must
    ///        be a number, otherwise a positioned error is raised.
    /// @return The points, in nm.
    std::vector<Point> point_list() {
        std::vector<Point> pts;
        while (lex_.peek().is_word()) {
            const Coord x = length();
            if (!lex_.peek().is_word()) lex_.fail(lex_.peek(), "odd number of coordinates");
            const Coord y = length();
            pts.push_back({x, y});
        }
        return pts;
    }

    void warn(std::string msg) { warnings_.push_back(std::move(msg)); }

    // -- Units (first pass, because they may come after coordinates) -----------
    /// @brief Pass 1: finds the coordinate unit.
    /// @return nm per DSN coordinate unit: (unit ..) wins over (resolution ..);
    ///         Specctra's default is inch.
    Coord prescan_units() {
        std::optional<Coord> resolution, unit;
        expect(TokenKind::LParen);
        expect_word();  // pcb
        children([&](const Token& head) {
            if (head.is("resolution") || head.is("unit")) {
                const Token u = expect_word();
                const auto s = nm_per_unit(u.text);
                if (!s) lex_.fail(u, "unknown unit '" + std::string{u.text} + "'");
                (head.is("unit") ? unit : resolution) = *s;
            }
            lex_.skip_rest_of_list();
        });
        // Το (unit ..) ορίζει τη μονάδα των συντεταγμένων. Αλλιώς ισχύει η μονάδα
        // του (resolution ..). Default του Specctra: inch.
        return unit ? *unit : resolution ? *resolution : *nm_per_unit("inch");
    }

    // -- structure --------------------------------------------------------------
    /// @brief (structure ...): layers, boundaries, rules, via padstack, grid.
    void structure() {
        children([&](const Token& head) {
            if (head.is("layer")) {
                layers_.push_back({expect_word().text});
                lex_.skip_rest_of_list();  // (type ..) (property ..)
            } else if (head.is("boundary")) {
                children([&](const Token& shape) {
                    const Token layer = expect_word();
                    BoundaryDef b;
                    b.is_pcb = layer.text == "pcb";
                    if (shape.is("path")) {
                        length();  // aperture width
                        b.points = point_list();
                    } else if (shape.is("rect")) {
                        const Token at = lex_.peek();
                        b.points = point_list();
                        if (b.points.size() != 2) lex_.fail(at, "rect needs 4 coordinates");
                    } else {
                        warn("boundary shape '" + std::string{shape.text} + "' ignored");
                    }
                    lex_.skip_rest_of_list();
                    if (!b.points.empty()) boundaries_.push_back(std::move(b));
                });
            } else if (head.is("rule")) {
                rule(track_width_, clearance_);
            } else if (head.is("via")) {
                if (lex_.peek().is_word()) via_padstack_ = expect_word().text;
                lex_.skip_rest_of_list();
            } else if (head.is("grid")) {
                const Token kind = expect_word();
                if (kind.is("wire") && peek_is_number()) grid_step_ = length();
                lex_.skip_rest_of_list();
            } else if (head.is("keepout") || head.is("via_keepout") || head.is("wire_keepout")) {
                keepout(head, keepouts_);
            } else {
                lex_.skip_rest_of_list();  // plane, control, autoroute, ...
            }
        });
    }

    /// @brief (rule ...): track width and the general clearance. Typed
    ///        clearances such as (clearance 50 (type smd_smd)) are special
    ///        cases and are ignored; the last untyped value wins.
    /// @param[out] width, clearance Set if present.
    void rule(std::optional<Coord>& width, std::optional<Coord>& clearance) {
        children([&](const Token& head) {
            if (head.is("width")) {
                width = length();
                lex_.skip_rest_of_list();
            } else if (head.is("clearance")) {
                const Coord c = length();
                bool typed = false;  // (clearance 50 (type smd_smd)) = ειδική περίπτωση
                children([&](const Token&) { typed = true; lex_.skip_rest_of_list(); });
                if (!typed) clearance = c;
            } else {
                lex_.skip_rest_of_list();
            }
        });
    }

    // -- library ------------------------------------------------------------------
    /// @brief (library ...): images and padstacks.
    void library() {
        children([&](const Token& head) {
            if (head.is("image"))         image();
            else if (head.is("padstack")) padstack();
            else                          lex_.skip_rest_of_list();
        });
    }

    /// @brief (image NAME ...): pins with their padstack and transform.
    void image() {
        const std::string_view name = expect_word().text;
        ImageDef img;
        children([&](const Token& head) {
            if (head.is("keepout") || head.is("via_keepout") || head.is("wire_keepout")) {
                keepout(head, img.keepouts);
                return;
            }
            if (!head.is("pin")) { lex_.skip_rest_of_list(); return; }  // outline, ...
            // (pin PADSTACK [(rotate DEG)] PIN_ID X Y)
            ImagePin pin;
            pin.padstack = expect_word().text;
            for (;;) {
                const Token t = lex_.next();
                if (t.kind == TokenKind::LParen) {
                    const Token h = expect_word();
                    if (h.is("rotate")) pin.xform.rotation = angle();
                    lex_.skip_rest_of_list();
                    continue;
                }
                if (!t.is_word()) lex_.fail(t, "expected pin id");
                pin.id = t.text;
                break;
            }
            const Coord x = length();
            const Coord y = length();
            pin.xform.pos = {x, y};
            lex_.skip_rest_of_list();
            img.pins.push_back(pin);
        });
        if (!images_.emplace(name, std::move(img)).second)
            warn("duplicate image '" + std::string{name} + "', first one kept");
    }

    /// @brief One (circle | rect | polygon | path LAYER ...) list, including
    ///        its ')'. @param owner Named in the warning about a bad shape.
    /// @return The shape, or nullopt (after a warning) if it is unusable.
    std::optional<ShapeDef> shape(const Token& kind, const std::string& owner) {
        ShapeDef s;
        s.layer = expect_word().text;
        if (kind.is("circle")) {
            s.kind = ShapeKind::Circle;
            s.diameter = length();
            s.points = point_list();
            if (s.points.empty()) s.points.push_back({0, 0});
        } else if (kind.is("rect")) {
            s.kind = ShapeKind::Rect;
            s.points = point_list();
        } else if (kind.is("polygon")) {
            s.kind = ShapeKind::Polygon;
            length();  // aperture
            s.points = point_list();
        } else if (kind.is("path")) {
            s.kind = ShapeKind::Path;
            s.width = length();
            s.points = point_list();
        } else {
            warn(owner + ": shape '" + std::string{kind.text} + "' ignored");
            lex_.skip_rest_of_list();
            return std::nullopt;
        }
        lex_.skip_rest_of_list();
        const bool ok = s.kind == ShapeKind::Circle ? s.diameter > 0
                      : s.kind == ShapeKind::Rect   ? s.points.size() == 2
                                                    : !s.points.empty();
        if (ok) return s;
        warn(owner + ": malformed shape ignored");
        return std::nullopt;
    }

    /// @brief (keepout [NAME] SHAPE ...), wire_keepout (tracks only) and
    ///        via_keepout (vias only). A (window ..) is ignored: the area
    ///        then stays larger than needed, never smaller.
    void keepout(const Token& head, std::vector<KeepoutDef>& out) {
        children([&](const Token& kind) {
            if (kind.is("window") || kind.is("rule") || kind.is("sequence_number")) {
                lex_.skip_rest_of_list();
                return;
            }
            if (auto s = shape(kind, "keepout"))
                out.push_back({std::move(*s), !head.is("via_keepout"), !head.is("wire_keepout")});
        });
    }

    /// @brief (padstack NAME ...): circle/rect/polygon/path shapes per layer.
    void padstack() {
        const std::string_view name = expect_word().text;
        PadstackDef ps;
        children([&](const Token& head) {
            if (!head.is("shape")) { lex_.skip_rest_of_list(); return; }  // attach, rotate, ...
            children([&](const Token& kind) {
                if (auto s = shape(kind, "padstack '" + std::string{name} + "'")) ps.shapes.push_back(std::move(*s));
            });
        });
        if (!padstacks_.emplace(name, std::move(ps)).second)
            warn("duplicate padstack '" + std::string{name} + "', first one kept");
    }

    // -- placement ----------------------------------------------------------------
    /// @brief (placement (component IMAGE (place REF X Y SIDE ROT)...)).
    void placement() {
        children([&](const Token& head) {
            if (!head.is("component")) { lex_.skip_rest_of_list(); return; }
            const std::string_view image = expect_word().text;
            children([&](const Token& h) {
                if (!h.is("place")) { lex_.skip_rest_of_list(); return; }
                // (place REF X Y SIDE ROT ...)
                PlaceDef p;
                p.image = image;
                p.ref = expect_word().text;
                if (!peek_is_number()) {
                    warn("component '" + std::string{p.ref} + "' has no position, skipped");
                    lex_.skip_rest_of_list();
                    return;
                }
                const Coord x = length();
                const Coord y = length();
                p.place.origin = {x, y};
                if (lex_.peek().is_word()) {
                    const Token side = expect_word();
                    if (side.is("back")) p.place.back = true;
                    else if (!side.is("front"))
                        lex_.fail(side, "expected front/back, got '" + std::string{side.text} + "'");
                }
                if (peek_is_number()) p.place.rotation = angle();
                lex_.skip_rest_of_list();  // (PN ..), (lock_type ..), ...
                places_.push_back(p);
            });
        });
    }

    // -- network ------------------------------------------------------------------
    /// @brief (class NAME NET... (circuit (use_via PADSTACK)) (rule (width W)
    ///        (clearance C))). Typed clearances are ignored, as in rule().
    void net_class() {
        ClassDef c;
        (void)expect_word();  // class name
        children(
            [&](const Token& head) {
                if (head.is("circuit")) {
                    children([&](const Token& h) {
                        if (h.is("use_via") && lex_.peek().is_word()) c.via = expect_word().text;
                        lex_.skip_rest_of_list();
                    });
                } else if (head.is("rule")) {
                    rule(c.width, c.clearance);
                } else {
                    lex_.skip_rest_of_list();
                }
            },
            [&](const Token& net) { c.nets.push_back(net.text); });
        classes_.push_back(std::move(c));
    }

    /// @brief (network (net NAME (pins REF-PIN ...)) ... (class ...) ...).
    void network() {
        children([&](const Token& head) {
            if (head.is("class")) { net_class(); return; }
            if (!head.is("net")) { lex_.skip_rest_of_list(); return; }
            NetDef n;
            n.name = expect_word().text;
            children([&](const Token& h) {
                if (h.is("pins")) {
                    children([&](const Token&) { lex_.skip_rest_of_list(); },
                             [&](const Token& pin) { n.pins.push_back(pin.text); });
                } else {
                    lex_.skip_rest_of_list();
                }
            });
            nets_.push_back(std::move(n));
        });
    }

    // -- Board construction ---------------------------------------------------------
    /// @brief Layer mask for a padstack shape's layer name.
    /// @param name Layer name or "signal"/"*.Cu" (= all layers).
    /// @param flip true for back-side parts: layer i maps to layer n-1-i.
    /// @return The mask, or nullopt for an unknown layer.
    std::optional<LayerMask> layer_mask(std::string_view name, bool flip) const {
        const std::size_t n = layers_.size();
        if (name == "signal" || name == "*.Cu") return LayerMask::first_n(n);
        for (std::size_t i = 0; i < n; ++i)
            if (layers_[i].name == name)
                return LayerMask::single(LayerId::from_index(flip ? n - 1 - i : i));
        return std::nullopt;
    }

    /// @brief Instantiates every placed image into absolute pads, creates
    ///        layers/nets, the outline (from the "pcb" boundary) and rules.
    /// @return The finished ParseResult. O(pads + net pins).
    ParseResult build() {
        ParseResult res;
        Board& board = res.board;

        const SourcePos eof = lex_.pos(lex_.text().size());
        if (layers_.empty()) throw DsnError("no (layer ...) in (structure ...)", eof);
        for (std::size_t i = 0; i < layers_.size(); ++i) {
            // spec §3.4: εναλλάξ οριζόντια / κάθετη προτιμώμενη κατεύθυνση.
            const Direction d = i % 2 == 0 ? Direction::Horizontal : Direction::Vertical;
            board.add_layer(std::string{layers_[i].name}, d);
        }

        // Περίγραμμα: bbox των "pcb" boundaries, αλλιώς των "signal".
        std::optional<Box> outline;
        for (const bool want_pcb : {true, false}) {
            for (const auto& b : boundaries_) {
                if (b.is_pcb != want_pcb) continue;
                for (const Point& p : b.points) {
                    const Box pb{p, p};
                    outline = outline ? outline->united(pb) : pb;
                }
            }
            if (outline) break;
        }
        if (!outline) throw DsnError("no (boundary ...) in (structure ...)", eof);
        board.set_outline(*outline);
        // Ένα μόνο "pcb" path με ≥ 3 κορυφές = το πραγματικό σχήμα του board
        // (π.χ. L-shape), για το edge keepout. Αλλιώς μένει το bbox.
        const auto pcb_paths = std::count_if(boundaries_.begin(), boundaries_.end(),
                                             [](const BoundaryDef& b) { return b.is_pcb; });
        if (pcb_paths == 1) {
            const auto it = std::find_if(boundaries_.begin(), boundaries_.end(),
                                         [](const BoundaryDef& b) { return b.is_pcb; });
            std::vector<Point> pts = it->points;
            if (pts.size() >= 2 && pts.front() == pts.back()) pts.pop_back();
            if (pts.size() >= 3) board.set_outline_polygon(std::move(pts));
        }

        DesignRules& r = board.rules();
        if (track_width_) r.track_width = *track_width_;
        if (clearance_)   r.clearance = *clearance_;
        if (grid_step_ && *grid_step_ > 0) r.grid_step = *grid_step_;
        via_rules(r, via_padstack_);

        // Pads: για κάθε τοποθετημένο component, κάθε pin του image του.
        std::size_t approximated = 0;
        for (const PlaceDef& pl : places_) {
            const auto img = images_.find(pl.image);
            if (img == images_.end()) {
                warn("component '" + std::string{pl.ref} + "': unknown image '" +
                     std::string{pl.image} + "'");
                continue;
            }
            for (const KeepoutDef& k : img->second.keepouts) add_keepout(board, k, &pl.place);
            for (const ImagePin& pin : img->second.pins) {
                const auto ps = padstacks_.find(pin.padstack);
                if (ps == padstacks_.end()) {
                    warn("pin " + std::string{pl.ref} + "-" + std::string{pin.id} +
                         ": unknown padstack '" + std::string{pin.padstack} + "'");
                    continue;
                }
                auto pad = make_pad(pl, pin, ps->second, approximated);
                if (!pad) continue;
                try {
                    board.add_pad(std::move(*pad));
                } catch (const std::invalid_argument& e) {
                    warn(e.what());
                }
            }
        }
        if (approximated)
            warn(std::to_string(approximated) +
                 " pad shapes (polygon/path/rotated rect) approximated by their bounding box");

        // Nets
        for (const NetDef& nd : nets_) {
            const std::string_view name = nd.name;
            const NetId id = board.find_net(name).value_or(NetId::invalid());
            const NetId net = id ? id : board.add_net(std::string{name});
            for (const std::string_view key : nd.pins) {
                if (const auto pad = board.find_pin(key)) {
                    if (board.pad(*pad).net && board.pad(*pad).net != net)
                        warn("pin " + std::string{key} + " is in more than one net; last one kept");
                    board.assign(*pad, net);
                } else {
                    warn("net '" + std::string{name} + "': unknown pin '" + std::string{key} + "'");
                }
            }
        }

        // KiCad also writes (keepout ..) for areas that forbid nothing, such
        // as the placement areas of its multi-channel tool. An area around
        // pads that must be connected cannot be a real ban.
        std::size_t not_bans = 0;
        for (const KeepoutDef& k : keepouts_) {
            if (k.tracks && k.vias && holds_routable_pad(board, k)) ++not_bans;
            else add_keepout(board, k, nullptr);
        }
        if (not_bans > 0)
            warn(std::to_string(not_bans) + " keepout area(s) contain pads that must be connected, so they are taken "
                 "as placement areas and not as a ban on copper");
        res.default_rules = r;
        apply_classes(board);

        res.design_name  = std::string{design_name_};
        res.via_padstack = std::string{via_padstack_};
        res.warnings = std::move(warnings_);
        return res;
    }

    /// @return true if a pad of a routable net has its centre inside the area
    ///         on one of its layers (even-odd rule). O(pads · vertices).
    [[nodiscard]] bool holds_routable_pad(const Board& board, const KeepoutDef& k) const {
        const auto mask = layer_mask(k.shape.layer, false);
        std::vector<Point> poly = k.shape.points;
        if (k.shape.kind == ShapeKind::Rect && poly.size() == 2)
            poly = {poly[0], {poly[1].x, poly[0].y}, poly[1], {poly[0].x, poly[1].y}};
        if (!mask || poly.size() < 3) return false;
        return std::ranges::any_of(board.pads(), [&](const Pad& pad) {
            if (!pad.net || !board.net(pad.net).routable()) return false;
            bool same_layer = false, inside = false;
            for (std::size_t i = 0; i < layers_.size(); ++i)
                same_layer |= mask->test(LayerId::from_index(i)) && pad.on_layer(LayerId::from_index(i));
            const Point q = pad.position;
            for (std::size_t i = 0; i < poly.size(); ++i) {
                const Point a = poly[i], b = poly[(i + 1) % poly.size()];
                if ((a.y <= q.y) != (b.y <= q.y) &&
                    static_cast<double>(q.x) < static_cast<double>(a.x) + static_cast<double>(q.y - a.y) *
                                                   static_cast<double>(b.x - a.x) / static_cast<double>(b.y - a.y))
                    inside = !inside;
            }
            return same_layer && inside;
        });
    }

    /// @brief One keepout into board coordinates. @param place Placement of
    ///        its image, nullptr for an area of the board itself. A circle in
    ///        an image is how KiCad exports an unplated (mounting) hole.
    void add_keepout(Board& board, const KeepoutDef& k, const Placement* place) {
        const auto mask = layer_mask(k.shape.layer, place != nullptr && place->back);
        if (!mask) {
            warn("keepout: unknown layer '" + std::string{k.shape.layer} + "'");
            return;
        }
        Keepout out;
        out.layers = *mask;
        out.tracks = k.tracks;
        out.vias = k.vias;
        out.hole = place != nullptr && k.shape.kind == ShapeKind::Circle;
        out.polygon = k.shape.points;
        if (k.shape.kind == ShapeKind::Circle) out.radius = k.shape.diameter / 2;
        if (k.shape.kind == ShapeKind::Path) out.radius = k.shape.width / 2;
        if (k.shape.kind == ShapeKind::Rect) {
            const Point a = k.shape.points[0], c = k.shape.points[1];
            out.polygon = {a, {c.x, a.y}, c, {a.x, c.y}};
        }
        if (place != nullptr)
            for (Point& p : out.polygon) p = place->apply(p);
        board.add_keepout(std::move(out));
    }

    /// @brief Net classes -> per-net track widths, and the strictest class
    ///        values into the board rules (see the header). Classes without a
    ///        routable net do not count: an unused "HV" class must not widen
    ///        the spacing of the whole board. O(Σ class nets).
    void apply_classes(Board& board) {
        DesignRules& r = board.rules();
        const DesignRules base = r;
        bool any = false;
        for (const ClassDef& c : classes_) {
            bool used = false;
            for (const std::string_view name : c.nets) {
                const auto id = board.find_net(name);
                if (!id || !board.net(*id).routable()) continue;
                used = true;
                board.set_net_track_width(*id, c.width.value_or(base.track_width));
            }
            if (!used) continue;
            DesignRules via = base;
            if (!c.via.empty()) via_rules(via, c.via);
            // The first used class replaces the structure rule, later ones
            // only tighten it: KiCad repeats the default class here.
            r.track_width = any ? std::max(r.track_width, c.width.value_or(base.track_width))
                                : c.width.value_or(base.track_width);
            r.clearance = std::max(r.clearance, c.clearance.value_or(base.clearance));
            // All vias of a session share one padstack: the largest.
            if (!c.via.empty() && padstacks_.contains(c.via) && via.via_diameter > r.via_diameter) {
                r.via_diameter = via.via_diameter;
                r.via_drill = via.via_drill;
                via_padstack_ = c.via;
            }
            any = true;
        }
        // Nets outside every class follow the structure rule.
        if (any)
            for (const Net& n : board.nets())
                if (n.routable() && n.track_width() == 0) {
                    board.set_net_track_width(n.id(), base.track_width);
                    r.track_width = std::max(r.track_width, base.track_width);
                }
    }

    /// @brief Via diameter from its padstack. DSN has no drill size; KiCad only
    ///        encodes it in the name, e.g. "Via[0-1]_600:300_um" (heuristic).
    void via_rules(DesignRules& r, std::string_view padstack) const {
        if (padstack.empty()) return;
        if (const auto ps = padstacks_.find(padstack); ps != padstacks_.end()) {
            for (const ShapeDef& s : ps->second.shapes)
                if (s.kind == ShapeKind::Circle) { r.via_diameter = s.diameter; break; }
        }
        const std::string_view n = padstack;
        const auto colon = n.rfind(':');
        const auto us = n.rfind('_');
        if (colon == std::string_view::npos || us == std::string_view::npos || us < colon) return;
        const auto unit = nm_per_unit(n.substr(us + 1));
        const auto drill = parse_length(n.substr(colon + 1, us - colon - 1), unit.value_or(0));
        if (unit && drill && *drill > 0) r.via_drill = *drill;
    }

    /// @brief Builds the absolute Pad for one pin of one placed image.
    ///        Non-rectangular or rotated shapes get their convex hull as
    ///        Pad::outline if the bounding rectangle is a poor fit, and are
    ///        approximated by that rectangle (counted in `approximated`) if not.
    /// @return The pad, or nullopt if no shape lies on a known layer.
    std::optional<Pad> make_pad(const PlaceDef& pl, const ImagePin& pin, const PadstackDef& ps,
                                std::size_t& approximated) {
        const auto to_board = [&](Point p) { return pl.place.apply(pin.xform.apply(p)); };
        const double total_rot = pin.xform.rotation + pl.place.rotation;
        const bool right_angle = std::fmod(std::fabs(total_rot), 90.0) == 0.0;

        Pad pad;
        pad.pin = {std::string{pl.ref}, std::string{pin.id}};
        pad.position = to_board({0, 0});

        std::optional<Box> box;
        std::optional<Disk> disk;
        bool all_same_disk = true;
        std::vector<Point> corners;  // of all shapes, for the hull
        Coord radius = 0;
        bool inexact = false;
        for (const ShapeDef& s : ps.shapes) {
            const auto mask = layer_mask(s.layer, pl.place.back);
            if (!mask) {
                warn("pin " + pad.pin.component + "-" + pad.pin.name + ": unknown layer '" +
                     std::string{s.layer} + "'");
                continue;
            }
            for (std::size_t i = 0; i < layers_.size(); ++i)
                if (mask->test(LayerId::from_index(i))) pad.layers.set(LayerId::from_index(i));

            Box sb{};
            if (s.kind == ShapeKind::Circle) {
                const Disk d{to_board(s.points.front()), s.diameter / 2};
                if (disk && !(*disk == d)) all_same_disk = false;
                if (!disk) disk = d;
                sb = d.bbox();
                // A circle among other shapes: its box corners cover it.
                corners.insert(corners.end(), {sb.min, {sb.max.x, sb.min.y}, sb.max, {sb.min.x, sb.max.y}});
            } else {
                all_same_disk = false;
                std::vector<Point> pts = s.points;
                if (s.kind == ShapeKind::Rect) {  // 4 γωνίες, για να ισχύει και μετά από περιστροφή
                    pts = {s.points[0], {s.points[1].x, s.points[0].y}, s.points[1],
                           {s.points[0].x, s.points[1].y}};
                    if (!right_angle) inexact = true;
                } else {
                    inexact = true;
                }
                bool first = true;
                for (const Point& p : pts) {
                    const Point q = to_board(p);
                    sb = first ? Box{q, q} : sb.united(Box{q, q});
                    first = false;
                    corners.push_back(q);
                }
                if (s.kind == ShapeKind::Path) {
                    sb = sb.inflated(s.width / 2);
                    radius = std::max(radius, s.width / 2);
                }
            }
            box = box ? box->united(sb) : sb;
        }
        if (!box) {
            warn("pin " + pad.pin.component + "-" + pad.pin.name + ": padstack '" +
                 std::string{pin.padstack} + "' has no usable shape, skipped");
            return std::nullopt;
        }
        if (disk && all_same_disk) pad.shape = *disk;
        else pad.shape = *box;
        if (inexact) {
            std::vector<Point> hull = convex_hull(std::move(corners));
            if (hull.size() >= 3 && hull_area(hull, radius) < kPoorFit * static_cast<double>(box->width()) *
                                                                  static_cast<double>(box->height()))
                pad.outline = {std::move(hull), radius};
            else if (hull.size() == 2 && !right_angle && radius > 0)
                pad.outline = {stadium(hull[0], hull[1]), radius};
            else
                ++approximated;
        }
        return pad;
    }

    /// A bounding box is kept if the copper fills at least this share of it
    /// (rounded rectangles do): simpler, and it errs on the safe side.
    static constexpr double kPoorFit = 0.85;

    /// @return Area of a convex polygon grown by r (nm²). O(n).
    [[nodiscard]] static double hull_area(const std::vector<Point>& h, Coord r) {
        double twice = 0, length = 0;
        for (std::size_t i = 0; i < h.size(); ++i) {
            const Point a = h[i], b = h[(i + 1) % h.size()];
            twice += static_cast<double>(a.x) * static_cast<double>(b.y) - static_cast<double>(b.x) * static_cast<double>(a.y);
            length += std::hypot(static_cast<double>(b.x - a.x), static_cast<double>(b.y - a.y));
        }
        const double rr = static_cast<double>(r);
        return twice / 2 + length * rr + std::numbers::pi * rr * rr;
    }

    /// @return A 2 nm thin triangle around the axis of a rotated oval pad, so
    ///         that it is a polygon like every other outline.
    [[nodiscard]] static std::vector<Point> stadium(Point a, Point b) {
        return convex_hull({a, b, {b.x + 1, b.y - 1}, {a.x + 1, a.y - 1}, {b.x - 1, b.y + 1}, {a.x - 1, a.y + 1}});
    }

    Lexer                                              lex_;
    Coord                                              scale_ = 0;
    std::vector<LayerDef>                              layers_;
    std::vector<BoundaryDef>                           boundaries_;
    std::optional<Coord>                               track_width_, clearance_, grid_step_;
    std::string_view                                   via_padstack_;
    std::string_view                                   design_name_;
    std::unordered_map<std::string_view, PadstackDef>  padstacks_;
    std::unordered_map<std::string_view, ImageDef>     images_;
    std::vector<PlaceDef>                              places_;
    std::vector<NetDef>                                nets_;
    std::vector<ClassDef>                              classes_;
    std::vector<KeepoutDef>                            keepouts_;
    std::vector<std::string>                           warnings_;
};

}  // namespace

ParseResult parse_dsn(std::string_view text) { return Parser{text}.run(); }

ParseResult parse_dsn_file(const std::filesystem::path& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) throw std::runtime_error("cannot open " + path.string());
    const std::string text{std::istreambuf_iterator<char>{in}, std::istreambuf_iterator<char>{}};
    return parse_dsn(text);  // το Board κρατά δικά του strings, άρα το text μπορεί να λήξει
}

}  // namespace pcb::dsn
