// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file board.hpp
// @brief The physical board model: outline, copper layers, pads, nets and
//        design rules — everything the DSN parser reads and the router uses.
//
// Problem solved
//   A placed PCB reduced to what an autorouter needs: where every pad's copper
//   is, on which layers, which pads must be connected (nets), and how far
//   copper must stay from copper and from the board edge.
//
// Units & coordinate conventions
//   * Integer nanometers throughout (see types.hpp); 100'000 nm = 0.1 mm.
//   * Specctra DSN board space: y axis points UP; pad shapes are stored in
//     absolute board coordinates (placement and rotation already applied).
//
// Data ownership
//   The Board keeps layers, pads and nets in contiguous std::vectors; IDs are
//   indices into them. Access is by const reference or std::span, so nothing
//   is copied. Contract: the vectors are treated as immutable once parsing is
//   done. The add_* functions exist for the parser only; a new add_*
//   invalidates spans/references (just like std::vector).
//
// Callers / dependencies
//   Built by dsn/dsn_parser; read by grid/grid_builder, router/*, export/*.
//   Depends only on types.hpp and the standard library.
#pragma once

#include "types.hpp"

#include <algorithm>
#include <cassert>
#include <cstddef>
#include <iterator>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <variant>
#include <vector>

namespace pcb {

// ---------------------------------------------------------------------------
// Layers
// ---------------------------------------------------------------------------

/// @brief Preferred routing direction of a layer (spec §3.4: horizontal on
///        one layer, vertical on the other). The router penalises moves
///        against it, which keeps the two layers orthogonal and reduces vias.
enum class Direction : std::uint8_t { Any, Horizontal, Vertical };

/// @brief One copper layer.
struct Layer {
    LayerId     id{};
    std::string name{};  ///< as in the DSN, e.g. "F.Cu", "B.Cu"
    Direction   preferred = Direction::Any;
};

// ---------------------------------------------------------------------------
// Pins / Pads
// ---------------------------------------------------------------------------

/// @brief Logical identity of a pin: component reference + pin name, e.g.
///        "U1" / "3". DSN nets refer to pins as "U1-3".
struct Pin {
    std::string component{};
    std::string name{};

    friend bool operator==(const Pin&, const Pin&) = default;
};

/// @brief Pad copper shape in absolute board coordinates (footprint placement
///        and rotation are already applied by the parser). v1 supports
///        rectangles and circles; other DSN shapes are approximated by them.
using PadShape = std::variant<Box, Disk>;

/// @brief Bounding box of a pad shape.
/// @param s Rectangle or circle. @return Its axis-aligned bounding box. O(1).
[[nodiscard]] inline Box bbox(const PadShape& s) noexcept {
    return std::visit([](const auto& g) -> Box {
        if constexpr (std::is_same_v<std::decay_t<decltype(g)>, Box>) return g;
        else return g.bbox();
    }, s);
}

/// @brief Exact copper of a pad that a rectangle describes badly (rotated by
///        an odd angle, triangular, ...): a convex polygon grown by a radius.
///        An IC placed at 45° needs it, because the bounding boxes of its
///        neighbouring pads overlap although the pads do not.
struct PadOutline {
    std::vector<Point> hull;        ///< convex, counter-clockwise; empty = use Pad::shape
    Coord              radius = 0;  ///< rounding added around the polygon

    [[nodiscard]] bool empty() const noexcept { return hull.empty(); }
};

/// @brief Convex hull (Andrew's monotone chain), counter-clockwise, without
///        collinear points. Exact in int64: board coordinates stay below 2³⁰ nm
///        (≈ 1 m), so the cross products cannot overflow.
/// @return Fewer than 3 points if the input is degenerate. O(n log n).
[[nodiscard]] inline std::vector<Point> convex_hull(std::vector<Point> p) {
    std::sort(p.begin(), p.end(), [](Point a, Point b) { return a.x != b.x ? a.x < b.x : a.y < b.y; });
    p.erase(std::unique(p.begin(), p.end()), p.end());
    if (p.size() < 3) return p;
    const auto right_turn = [](Point o, Point a, Point b) {
        return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x) <= 0;
    };
    std::vector<Point> h;
    const auto chain = [&](auto first, auto last) {
        const std::size_t base = h.size();
        for (; first != last; ++first) {
            while (h.size() >= base + 2 && right_turn(h[h.size() - 2], h.back(), *first)) h.pop_back();
            h.push_back(*first);
        }
        h.pop_back();  // first point of the other chain
    };
    chain(p.begin(), p.end());
    chain(p.rbegin(), p.rend());
    return h;
}

/// @brief A physical pad (copper). Through-hole = present on more than one
///        layer. KiCad's DSN does not record the hole diameter, so drill == 0
///        means "SMD or unknown".
struct Pad {
    PadId     id{};              ///< assigned by Board::add_pad
    Pin       pin{};
    Point     position{};        ///< pad centre (nm)
    PadShape  shape{};           ///< always covers the whole pad
    PadOutline outline{};        ///< tighter copper, if `shape` is a poor fit
    LayerMask layers{};
    Coord     drill = 0;         ///< hole diameter, 0 = SMD or unknown
    bool      plated = true;     ///< false: non-plated hole (NPTH, e.g. M3 mounting hole), no copper
    NetId     net{};             ///< invalid() if the pad belongs to no net

    [[nodiscard]] bool is_through_hole() const noexcept { return layers.count() > 1; }
    [[nodiscard]] bool on_layer(LayerId l) const noexcept { return layers.test(l); }
    [[nodiscard]] Box  bbox() const noexcept { return pcb::bbox(shape); }
};

/// @brief An area without copper: a mounting hole or a rule area. Copper of
///        any net stays out; pads inside it stay reachable.
struct Keepout {
    std::vector<Point> polygon;        ///< any simple polygon; 1 point = a circle, 2 = a line
    Coord              radius = 0;     ///< added around the polygon
    LayerMask          layers{};
    bool               tracks = true;  ///< forbids tracks
    bool               vias   = true;  ///< forbids vias
    bool               hole   = false; ///< a drilled hole: copper also keeps the clearance to it
};

// ---------------------------------------------------------------------------
// Nets
// ---------------------------------------------------------------------------

/// @brief A net: a set of pads that must end up electrically connected.
///        Only Board can change the pad list, which keeps it consistent with
///        Pad::net.
class Net {
public:
    Net(NetId id, std::string name) : id_{id}, name_{std::move(name)} {}

    /// @name Accessors (all O(1), no copies)
    /// @{
    [[nodiscard]] NetId                  id() const noexcept { return id_; }
    [[nodiscard]] const std::string&     name() const noexcept { return name_; }
    [[nodiscard]] std::span<const PadId> pads() const noexcept { return pads_; }
    [[nodiscard]] std::size_t            pad_count() const noexcept { return pads_.size(); }
    /// A net with fewer than 2 pads needs no routing.
    [[nodiscard]] bool                   routable() const noexcept { return pads_.size() >= 2; }
    /// Track width of the net's class (nm); 0 = DesignRules::track_width.
    [[nodiscard]] Coord                  track_width() const noexcept { return track_width_; }
    /// @}

private:
    friend class Board;  // μόνο το Board αλλάζει τη λίστα pads, για να μένει συνεπής με Pad::net
    NetId              id_;
    std::string        name_;
    std::vector<PadId> pads_;
    Coord              track_width_ = 0;
};

// ---------------------------------------------------------------------------
// Design rules (spec §3.3): one set for the whole board. Net classes may give
// a net its own track width (Net::track_width()); the board rules must then
// hold the largest width and clearance of any class, because the grid reserves
// the same space around every track.
// ---------------------------------------------------------------------------

/// @brief Router-level design rules (nm). The LTspice-to-PCB pipeline fills
///        this from footprint::DesignRules::to_board_rules() (Lab/Fab presets).
struct DesignRules {
    Coord track_width    = mm(0.25);
    Coord clearance      = mm(0.20);  ///< track–track and track–pad
    Coord via_diameter   = mm(0.6);
    Coord via_drill      = mm(0.3);
    Coord edge_clearance = mm(0.5);   ///< copper (track/via) <-> board outline (edge cuts)
    Coord grid_step      = mm(0.1);

    friend bool operator==(const DesignRules&, const DesignRules&) = default;
};

// ---------------------------------------------------------------------------
// Board
// ---------------------------------------------------------------------------

/// @brief The board: outline + rules + layers/nets/pads with O(1) ID access
///        and O(1) average name lookup (transparent hashing, no temporary
///        std::string per lookup).
class Board {
public:
    Board() = default;
    /// @param outline Bounding rectangle of the board. @param rules Design rules.
    explicit Board(Box outline, DesignRules rules = {}) : outline_{outline}, rules_{rules} {}

    // -- Dimensions and rules ----------------------------------------------
    /// @return Bounding box of the outline (also defines the grid extent).
    [[nodiscard]] const Box&         outline() const noexcept { return outline_; }
    /// @return The outline as a polygon (vertices, first not repeated). Empty =
    ///         a rectangle equal to outline().
    [[nodiscard]] std::span<const Point> outline_polygon() const noexcept { return outline_poly_; }
    [[nodiscard]] Coord              width() const noexcept { return outline_.width(); }
    [[nodiscard]] Coord              height() const noexcept { return outline_.height(); }
    /// @brief Sets a rectangular outline (clears any polygon).
    void set_outline(const Box& b) noexcept { outline_ = b; outline_poly_.clear(); }
    /// @brief Sets a polygonal outline (≥ 3 vertices); outline() becomes its bbox.
    ///        The last vertex is dropped if it equals the first (closed DSN path).
    /// @throws std::invalid_argument with fewer than 3 distinct vertices.
    void set_outline_polygon(std::vector<Point> pts) {
        if (pts.size() >= 2 && pts.front() == pts.back()) pts.pop_back();
        if (pts.size() < 3) throw std::invalid_argument("pcb::Board: outline polygon needs >= 3 vertices");
        Box bb{pts[0], pts[0]};
        for (const Point& p : pts) bb = bb.united(Box{p, p});
        outline_ = bb;
        outline_poly_ = std::move(pts);
    }

    [[nodiscard]] const DesignRules& rules() const noexcept { return rules_; }
    [[nodiscard]] DesignRules&       rules() noexcept { return rules_; }

    // -- Ranges (no copies) -------------------------------------------------
    [[nodiscard]] std::span<const Layer> layers() const noexcept { return layers_; }
    [[nodiscard]] std::span<const Net>   nets() const noexcept { return nets_; }
    [[nodiscard]] std::span<const Pad>   pads() const noexcept { return pads_; }
    [[nodiscard]] std::span<const Keepout> keepouts() const noexcept { return keepouts_; }

    [[nodiscard]] std::size_t layer_count() const noexcept { return layers_.size(); }
    [[nodiscard]] std::size_t net_count() const noexcept { return nets_.size(); }
    [[nodiscard]] std::size_t pad_count() const noexcept { return pads_.size(); }

    // -- Access by ID (O(1), asserted in debug) -----------------------------
    [[nodiscard]] const Layer& layer(LayerId id) const noexcept { return at(layers_, id); }
    [[nodiscard]] const Net&   net(NetId id) const noexcept { return at(nets_, id); }
    [[nodiscard]] const Pad&   pad(PadId id) const noexcept { return at(pads_, id); }

    // -- Lookup by name (O(1) average, no temporary std::string) -------------
    [[nodiscard]] std::optional<LayerId> find_layer(std::string_view name) const {
        return lookup(layer_by_name_, name);
    }
    [[nodiscard]] std::optional<NetId> find_net(std::string_view name) const {
        return lookup(net_by_name_, name);
    }
    /// @brief Finds a pad by pin, e.g. find_pad("U1", "3"). O(1) average.
    [[nodiscard]] std::optional<PadId> find_pad(std::string_view component,
                                                std::string_view pin) const {
        return lookup(pad_by_pin_, pin_key(component, pin));
    }
    /// @brief Finds a pad by its DSN key, e.g. "U1-3". O(1) average.
    [[nodiscard]] std::optional<PadId> find_pin(std::string_view key) const {
        return lookup(pad_by_pin_, key);
    }

    /// @return The pads of a net as objects (lazy view, no copy).
    [[nodiscard]] auto pads_of(NetId id) const {
        return PadRange{this, net(id).pads()};
    }

    // -- Construction (used by the DSN parser) -------------------------------
    /// @brief Adds a copper layer. @param name Unique layer name ("F.Cu").
    /// @param preferred Preferred routing direction. @return Its ID.
    /// @throws std::length_error beyond 32 layers, std::invalid_argument on duplicates.
    LayerId add_layer(std::string name, Direction preferred = Direction::Any) {
        if (layers_.size() >= LayerMask::kMaxLayers)
            throw std::length_error("pcb::Board: too many layers");
        const auto id = LayerId::from_index(layers_.size());
        insert_unique(layer_by_name_, name, id, "layer");
        layers_.push_back(Layer{id, std::move(name), preferred});
        return id;
    }

    /// @brief Adds a net. @param name Unique net name. @return Its ID.
    /// @throws std::invalid_argument on duplicate names.
    NetId add_net(std::string name) {
        const auto id = NetId::from_index(nets_.size());
        insert_unique(net_by_name_, name, id, "net");
        nets_.emplace_back(id, std::move(name));
        return id;
    }

    /// @brief Adds a pad. If pad.net is valid the pad also joins that net.
    ///        pad.id is ignored and assigned by the Board.
    /// @param pad The pad. @return Its new ID.
    /// @throws std::invalid_argument if the pin key ("REF-PIN") already exists.
    PadId add_pad(Pad pad) {
        const auto id = PadId::from_index(pads_.size());
        pad.id = id;
        insert_unique(pad_by_pin_, pin_key(pad.pin.component, pad.pin.name), id, "pin");
        const NetId net_id = std::exchange(pad.net, NetId::invalid());
        pads_.push_back(std::move(pad));
        if (net_id) assign(id, net_id);
        return id;
    }

    /// @brief Adds a copper-free area. @param k Must have at least one point.
    void add_keepout(Keepout k) {
        assert(!k.polygon.empty());
        keepouts_.push_back(std::move(k));
    }

    /// @brief Moves a pad into a net (removing it from its previous net).
    /// @param pad_id Pad. @param net_id Destination net.
    /// @note O(k) in the size of the previous net (std::erase).
    void assign(PadId pad_id, NetId net_id) {
        Pad& p = at(pads_, pad_id);
        if (p.net == net_id) return;
        if (p.net) std::erase(at(nets_, p.net).pads_, pad_id);
        at(nets_, net_id).pads_.push_back(pad_id);
        p.net = net_id;
    }

    /// @brief Gives a net its own track width (nm), e.g. from its net class.
    /// @param w 0 restores the board rule.
    void set_net_track_width(NetId net_id, Coord w) noexcept { at(nets_, net_id).track_width_ = w; }

    /// @return Track width to draw a net with: its own, else the board's. O(1).
    [[nodiscard]] Coord track_width_of(NetId net_id) const noexcept {
        const Coord own = net(net_id).track_width();
        return own > 0 ? own : rules_.track_width;
    }

    /// @brief Pre-allocates storage for the expected net and pad counts.
    void reserve(std::size_t nets, std::size_t pads) {
        nets_.reserve(nets);
        net_by_name_.reserve(nets);
        pads_.reserve(pads);
        pad_by_pin_.reserve(pads);
    }

    // -- Range adaptor for pads_of() ------------------------------------------
    /// @brief Lazy forward range that maps a span of PadIds to `const Pad&`
    ///        without materialising a vector.
    class PadRange {
    public:
        class iterator {
        public:
            using iterator_category = std::forward_iterator_tag;
            using value_type        = Pad;
            using difference_type   = std::ptrdiff_t;
            using pointer           = const Pad*;
            using reference         = const Pad&;

            iterator() = default;
            iterator(const Board* b, const PadId* it) : board_{b}, it_{it} {}
            reference operator*() const { return board_->pad(*it_); }
            pointer   operator->() const { return &board_->pad(*it_); }
            iterator& operator++() { ++it_; return *this; }
            iterator  operator++(int) { auto t = *this; ++it_; return t; }
            friend bool operator==(const iterator& a, const iterator& b) { return a.it_ == b.it_; }

        private:
            const Board* board_ = nullptr;
            const PadId* it_    = nullptr;
        };

        PadRange(const Board* b, std::span<const PadId> ids) : board_{b}, ids_{ids} {}
        [[nodiscard]] iterator    begin() const { return {board_, ids_.data()}; }
        [[nodiscard]] iterator    end() const { return {board_, ids_.data() + ids_.size()}; }
        [[nodiscard]] std::size_t size() const noexcept { return ids_.size(); }
        [[nodiscard]] bool        empty() const noexcept { return ids_.empty(); }

    private:
        const Board*           board_;
        std::span<const PadId> ids_;
    };

private:
    // Transparent hash: find(string_view) χωρίς κατασκευή std::string.
    struct StringHash {
        using is_transparent = void;
        std::size_t operator()(std::string_view s) const noexcept {
            return std::hash<std::string_view>{}(s);
        }
    };
    template <typename Id>
    using NameMap = std::unordered_map<std::string, Id, StringHash, std::equal_to<>>;

    template <typename Vec, typename Id>
    static auto at(Vec& v, Id id) noexcept -> decltype(v[std::size_t{}]) {
        assert(id.valid() && id.index() < v.size());
        return v[id.index()];
    }

    template <typename Id>
    static std::optional<Id> lookup(const NameMap<Id>& m, std::string_view key) {
        if (auto it = m.find(key); it != m.end()) return it->second;
        return std::nullopt;
    }

    template <typename Id>
    static void insert_unique(NameMap<Id>& m, std::string_view key, Id id, const char* what) {
        if (!m.emplace(std::string{key}, id).second)
            throw std::invalid_argument(std::string{"pcb::Board: duplicate "} + what + " '" +
                                        std::string{key} + "'");
    }

    /// "U1" + "3" -> "U1-3" (same form as DSN nets).
    static std::string pin_key(std::string_view component, std::string_view pin) {
        std::string k;
        k.reserve(component.size() + 1 + pin.size());
        k.append(component).push_back('-');
        k.append(pin);
        return k;
    }

    Box                outline_{};
    std::vector<Point> outline_poly_{};
    DesignRules        rules_{};
    std::vector<Layer> layers_;
    std::vector<Net>   nets_;
    std::vector<Pad>   pads_;
    std::vector<Keepout> keepouts_;
    NameMap<LayerId>   layer_by_name_;
    NameMap<NetId>     net_by_name_;
    NameMap<PadId>     pad_by_pin_;
};

}  // namespace pcb
