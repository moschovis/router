// SPDX-License-Identifier: TBD (MIT ή Apache-2.0, βλ. spec §3.1)
//
// Board model: ό,τι διαβάζει ο DSN parser και χρησιμοποιεί ο router.
// Όλες οι συντεταγμένες σε nm (βλ. types.hpp).
//
// Ιδιοκτησία δεδομένων: το Board κρατά layers, pads και nets σε συνεχόμενα
// std::vector. Τα IDs είναι δείκτες σε αυτά. Η πρόσβαση γίνεται με const
// reference ή std::span, οπότε δεν γίνονται αντιγραφές. Συμφωνία: τα vectors
// θεωρούνται immutable μόλις τελειώσει το parse. Τα add_* υπάρχουν μόνο για
// τον parser· νέο add_* ακυρώνει spans/references (όπως στο std::vector).
#pragma once

#include "types.hpp"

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

/// Προτιμώμενη κατεύθυνση ανά layer (spec §3.4: οριζόντια στο ένα, κάθετη στο άλλο).
enum class Direction : std::uint8_t { Any, Horizontal, Vertical };

struct Layer {
    LayerId     id{};
    std::string name{};  ///< όπως στο DSN, π.χ. "F.Cu", "B.Cu"
    Direction   preferred = Direction::Any;
};

// ---------------------------------------------------------------------------
// Pins / Pads
// ---------------------------------------------------------------------------

/// Λογική ταυτότητα ενός pin: component reference + όνομα pin, π.χ. "U1" / "3".
/// Στο DSN τα nets αναφέρονται σε pins ως "U1-3".
struct Pin {
    std::string component{};
    std::string name{};

    friend bool operator==(const Pin&, const Pin&) = default;
};

/// Σχήμα pad σε απόλυτες συντεταγμένες board (η τοποθέτηση/περιστροφή του
/// footprint εφαρμόζεται ήδη στον parser). v1: τετράγωνα/ορθογώνια και κύκλοι.
using PadShape = std::variant<Box, Disk>;

[[nodiscard]] inline Box bbox(const PadShape& s) noexcept {
    return std::visit([](const auto& g) -> Box {
        if constexpr (std::is_same_v<std::decay_t<decltype(g)>, Box>) return g;
        else return g.bbox();
    }, s);
}

/// Φυσικό pad (χαλκός). Through-hole = υπάρχει σε περισσότερα από ένα layers.
/// Το DSN του KiCad δεν γράφει τη διάμετρο οπής, άρα drill = 0 σημαίνει "άγνωστο".
struct Pad {
    PadId     id{};              ///< ορίζεται από το Board::add_pad
    Pin       pin{};
    Point     position{};        ///< κέντρο pad
    PadShape  shape{};
    LayerMask layers{};
    Coord     drill = 0;         ///< διάμετρος οπής, 0 = SMD ή άγνωστο
    NetId     net{};             ///< invalid() αν το pad δεν ανήκει σε net

    [[nodiscard]] bool is_through_hole() const noexcept { return layers.count() > 1; }
    [[nodiscard]] bool on_layer(LayerId l) const noexcept { return layers.test(l); }
    [[nodiscard]] Box  bbox() const noexcept { return pcb::bbox(shape); }
};

// ---------------------------------------------------------------------------
// Nets
// ---------------------------------------------------------------------------

class Net {
public:
    Net(NetId id, std::string name) : id_{id}, name_{std::move(name)} {}

    [[nodiscard]] NetId                  id() const noexcept { return id_; }
    [[nodiscard]] const std::string&     name() const noexcept { return name_; }
    [[nodiscard]] std::span<const PadId> pads() const noexcept { return pads_; }
    [[nodiscard]] std::size_t            pad_count() const noexcept { return pads_.size(); }
    /// Net με λιγότερα από 2 pads δεν χρειάζεται δρομολόγηση.
    [[nodiscard]] bool                   routable() const noexcept { return pads_.size() >= 2; }

private:
    friend class Board;  // μόνο το Board αλλάζει τη λίστα pads, για να μένει συνεπής με Pad::net
    NetId              id_;
    std::string        name_;
    std::vector<PadId> pads_;
};

// ---------------------------------------------------------------------------
// Κανόνες σχεδίασης (spec §3.3). v1: ένα σετ για όλο το board.
// ---------------------------------------------------------------------------

struct DesignRules {
    Coord track_width    = mm(0.25);
    Coord clearance      = mm(0.20);  ///< track–track και track–pad
    Coord via_diameter   = mm(0.6);
    Coord via_drill      = mm(0.3);
    Coord edge_clearance = mm(0.5);   ///< χαλκός (track/via) ↔ περίγραμμα board (edge cuts)
    Coord grid_step      = mm(0.1);

    friend bool operator==(const DesignRules&, const DesignRules&) = default;
};

// ---------------------------------------------------------------------------
// Board
// ---------------------------------------------------------------------------

class Board {
public:
    Board() = default;
    explicit Board(Box outline, DesignRules rules = {}) : outline_{outline}, rules_{rules} {}

    // -- Διαστάσεις και κανόνες ---------------------------------------------
    /// Bounding box του περιγράμματος (ορίζει και την έκταση του grid).
    [[nodiscard]] const Box&         outline() const noexcept { return outline_; }
    /// Το περίγραμμα ως πολύγωνο (κορυφές χωρίς επανάληψη της πρώτης). Κενό =
    /// ορθογώνιο ίσο με το outline().
    [[nodiscard]] std::span<const Point> outline_polygon() const noexcept { return outline_poly_; }
    [[nodiscard]] Coord              width() const noexcept { return outline_.width(); }
    [[nodiscard]] Coord              height() const noexcept { return outline_.height(); }
    /// Ορθογώνιο περίγραμμα (καθαρίζει τυχόν πολύγωνο).
    void set_outline(const Box& b) noexcept { outline_ = b; outline_poly_.clear(); }
    /// Πολυγωνικό περίγραμμα (≥ 3 κορυφές)· το outline() γίνεται το bbox του.
    /// Η τελευταία κορυφή αφαιρείται αν ισούται με την πρώτη (κλειστό path του DSN).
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

    // -- Ranges (χωρίς αντιγραφές) -------------------------------------------
    [[nodiscard]] std::span<const Layer> layers() const noexcept { return layers_; }
    [[nodiscard]] std::span<const Net>   nets() const noexcept { return nets_; }
    [[nodiscard]] std::span<const Pad>   pads() const noexcept { return pads_; }

    [[nodiscard]] std::size_t layer_count() const noexcept { return layers_.size(); }
    [[nodiscard]] std::size_t net_count() const noexcept { return nets_.size(); }
    [[nodiscard]] std::size_t pad_count() const noexcept { return pads_.size(); }

    // -- Πρόσβαση με ID (O(1), assert σε debug) ------------------------------
    [[nodiscard]] const Layer& layer(LayerId id) const noexcept { return at(layers_, id); }
    [[nodiscard]] const Net&   net(NetId id) const noexcept { return at(nets_, id); }
    [[nodiscard]] const Pad&   pad(PadId id) const noexcept { return at(pads_, id); }

    // -- Αναζήτηση με όνομα (O(1) μέσος όρος, χωρίς προσωρινά std::string) ----
    [[nodiscard]] std::optional<LayerId> find_layer(std::string_view name) const {
        return lookup(layer_by_name_, name);
    }
    [[nodiscard]] std::optional<NetId> find_net(std::string_view name) const {
        return lookup(net_by_name_, name);
    }
    /// Βρίσκει pad από pin, π.χ. find_pad("U1", "3").
    [[nodiscard]] std::optional<PadId> find_pad(std::string_view component,
                                                std::string_view pin) const {
        return lookup(pad_by_pin_, pin_key(component, pin));
    }
    /// Βρίσκει pad από το κλειδί όπως γράφεται στο DSN, π.χ. "U1-3".
    [[nodiscard]] std::optional<PadId> find_pin(std::string_view key) const {
        return lookup(pad_by_pin_, key);
    }

    /// Τα pads ενός net ως objects (lazy view, χωρίς αντιγραφή).
    [[nodiscard]] auto pads_of(NetId id) const {
        return PadRange{this, net(id).pads()};
    }

    // -- Κατασκευή (χρησιμοποιείται από τον DSN parser) ------------------------
    LayerId add_layer(std::string name, Direction preferred = Direction::Any) {
        if (layers_.size() >= LayerMask::kMaxLayers)
            throw std::length_error("pcb::Board: too many layers");
        const auto id = LayerId::from_index(layers_.size());
        insert_unique(layer_by_name_, name, id, "layer");
        layers_.push_back(Layer{id, std::move(name), preferred});
        return id;
    }

    NetId add_net(std::string name) {
        const auto id = NetId::from_index(nets_.size());
        insert_unique(net_by_name_, name, id, "net");
        nets_.emplace_back(id, std::move(name));
        return id;
    }

    /// Προσθέτει pad. Αν pad.net είναι έγκυρο, το pad μπαίνει και στο net.
    /// Το pad.id αγνοείται και ορίζεται από το Board.
    PadId add_pad(Pad pad) {
        const auto id = PadId::from_index(pads_.size());
        pad.id = id;
        insert_unique(pad_by_pin_, pin_key(pad.pin.component, pad.pin.name), id, "pin");
        const NetId net_id = std::exchange(pad.net, NetId::invalid());
        pads_.push_back(std::move(pad));
        if (net_id) assign(id, net_id);
        return id;
    }

    /// Βάζει ένα pad σε net (το βγάζει από το προηγούμενο, αν υπήρχε).
    void assign(PadId pad_id, NetId net_id) {
        Pad& p = at(pads_, pad_id);
        if (p.net == net_id) return;
        if (p.net) std::erase(at(nets_, p.net).pads_, pad_id);
        at(nets_, net_id).pads_.push_back(pad_id);
        p.net = net_id;
    }

    void reserve(std::size_t nets, std::size_t pads) {
        nets_.reserve(nets);
        net_by_name_.reserve(nets);
        pads_.reserve(pads);
        pad_by_pin_.reserve(pads);
    }

    // -- Range adaptor για pads_of() ------------------------------------------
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

    /// "U1" + "3" -> "U1-3" (ίδια μορφή με τα nets του DSN).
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
    NameMap<LayerId>   layer_by_name_;
    NameMap<NetId>     net_by_name_;
    NameMap<PadId>     pad_by_pin_;
};

}  // namespace pcb
