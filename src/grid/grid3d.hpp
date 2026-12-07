// SPDX-License-Identifier: TBD (MIT ή Apache-2.0, βλ. spec §3.1)
//
// 3D routing grid: W × H κόμβοι ανά layer, L layers (v1: L = 2).
//
// ─── Μοντέλο ─────────────────────────────────────────────────────────────────
// Κάθε "κελί" είναι ένας κόμβος του grid: ένα σημείο από το οποίο μπορεί να
// περάσει ο άξονας (centerline) ενός track. Ο κόμβος (x, y) στο layer z βρίσκεται
// στο σημείο  origin + (x·step, y·step)  σε nm (βλ. GridTransform).
//
// ─── Indexing ────────────────────────────────────────────────────────────────
// Ένα ενιαίο flat vector, layer-major:
//
//     index = z · (W·H) + y · W + x
//
//     layer 0: [ y=0: x=0..W-1 ][ y=1: x=0..W-1 ] ... [ y=H-1 ]
//     layer 1: [ y=0: x=0..W-1 ] ...
//
// Άρα οι γείτονες ενός κόμβου απέχουν σταθερές αποστάσεις στη μνήμη:
//     ±x → ±1,   ±y → ±W,   ±z (via) → ±W·H
// Οι κινήσεις στο ίδιο layer μένουν σε γειτονικές cache lines. Το W·H·L πρέπει
// να χωρά σε uint32_t (ελέγχεται στον constructor): 100×100 mm με βήμα 0.1 mm
// δίνει 1001×1001×2 ≈ 2M κόμβους ≈ 24 MB για τα GridCell.
#pragma once

#include "model/types.hpp"

#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <vector>

namespace pcb::grid {

// ---------------------------------------------------------------------------
// Τύποι
// ---------------------------------------------------------------------------

struct CellTag {};
/// Δείκτης κόμβου στο flat vector. Ξεχωριστός τύπος για να μη μπερδεύεται με
/// συντεταγμένες x/y ή με NetId/PadId.
using CellIndex = StrongId<CellTag>;

/// Θέση κόμβου σε ακέραιες συντεταγμένες grid.
struct GridPos {
    std::int32_t x = 0;
    std::int32_t y = 0;
    LayerId      layer{0};

    friend constexpr bool operator==(const GridPos&, const GridPos&) noexcept = default;
};

/// Bitflags ενός κόμβου.
enum class CellFlag : std::uint8_t {
    None         = 0,
    Obstacle     = 1u << 0,  ///< κανένα track δεν περνά (edge margin, σύγκρουση nets, pad χωρίς net)
    Pin          = 1u << 1,  ///< ο κόμβος είναι πάνω στο χαλκό ενός pad
    ViaForbidden = 1u << 2,  ///< δεν επιτρέπεται via με κέντρο εδώ
};
[[nodiscard]] constexpr CellFlag operator|(CellFlag a, CellFlag b) noexcept {
    return static_cast<CellFlag>(static_cast<std::uint8_t>(a) | static_cast<std::uint8_t>(b));
}

/// Μόνιμα δεδομένα κόμβου (ζουν σε όλο το PathFinder).
///
/// Layout (12 bytes, align 4): τα πεδία είναι ταξινομημένα κατά μέγεθος ώστε
/// να μη μπαίνει padding ανάμεσα. 16-bit fixed point για το present_cost θα
/// έδινε 4+2+2+1 = 9 → 12 bytes λόγω του align 4 του NetId, άρα το float δεν
/// κοστίζει τίποτα παραπάνω και είναι απλούστερο.
struct GridCell {
    float         present_cost = 0.0f;   ///< PathFinder: ποινή συμφόρησης τρέχοντος iteration
    NetId         owner{};               ///< στατική κράτηση από pad/clearance· invalid() = ελεύθερο
    std::uint16_t history_cost = 0;      ///< PathFinder: συσσωρευμένη ιστορική ποινή
    std::uint8_t  flags = 0;             ///< CellFlag bits

    [[nodiscard]] constexpr bool has(CellFlag f) const noexcept {
        return (flags & static_cast<std::uint8_t>(f)) != 0;
    }
    constexpr void set(CellFlag f) noexcept { flags = static_cast<std::uint8_t>(flags | static_cast<std::uint8_t>(f)); }
    constexpr void clear(CellFlag f) noexcept { flags = static_cast<std::uint8_t>(flags & ~static_cast<std::uint8_t>(f)); }

    /// Μπορεί ένα track του net να περάσει από εδώ;
    [[nodiscard]] constexpr bool passable_for(NetId net) const noexcept {
        return !has(CellFlag::Obstacle) && (!owner.valid() || owner == net);
    }
};
static_assert(sizeof(GridCell) == 12, "GridCell πρέπει να μείνει 12 bytes");

// ---------------------------------------------------------------------------
// Grid3D
// ---------------------------------------------------------------------------

class Grid3D {
public:
    Grid3D() = default;
    /// Ρίχνει std::length_error αν W·H·L δεν χωρά σε uint32_t (ή είναι 0).
    Grid3D(std::uint32_t width, std::uint32_t height, std::uint32_t layers);

    [[nodiscard]] std::uint32_t width() const noexcept { return w_; }
    [[nodiscard]] std::uint32_t height() const noexcept { return h_; }
    [[nodiscard]] std::uint32_t layers() const noexcept { return l_; }
    [[nodiscard]] std::size_t   size() const noexcept { return cells_.size(); }

    /// Απόσταση στη μνήμη για ένα βήμα σε κάθε άξονα (βλ. σχόλιο στην αρχή).
    [[nodiscard]] std::uint32_t stride_x() const noexcept { return 1; }
    [[nodiscard]] std::uint32_t stride_y() const noexcept { return w_; }
    [[nodiscard]] std::uint32_t stride_z() const noexcept { return w_ * h_; }

    /// Δέχεται ευρείς ακεραίους ώστε να ελέγχονται και αρνητικά/υπερμεγέθη
    /// αποτελέσματα αριθμητικής χωρίς underflow.
    [[nodiscard]] bool in_bounds(std::int64_t x, std::int64_t y, std::int64_t z) const noexcept {
        return x >= 0 && y >= 0 && z >= 0 && x < w_ && y < h_ && z < l_;
    }
    [[nodiscard]] bool in_bounds(const GridPos& p) const noexcept {
        return in_bounds(p.x, p.y, static_cast<std::int64_t>(p.layer.index()));
    }

    /// index = z·(W·H) + y·W + x. Προϋπόθεση: in_bounds(p).
    [[nodiscard]] CellIndex index(const GridPos& p) const noexcept;
    /// Αντίστροφο του index(): z = i / (W·H), y = (i mod W·H) / W, x = i mod W.
    [[nodiscard]] GridPos   pos(CellIndex i) const noexcept;

    [[nodiscard]] GridCell&       at(CellIndex i) noexcept { return cells_[i.index()]; }
    [[nodiscard]] const GridCell& at(CellIndex i) const noexcept { return cells_[i.index()]; }
    [[nodiscard]] GridCell&       at(const GridPos& p) noexcept { return at(index(p)); }
    [[nodiscard]] const GridCell& at(const GridPos& p) const noexcept { return at(index(p)); }

    [[nodiscard]] std::span<GridCell>       cells() noexcept { return cells_; }
    [[nodiscard]] std::span<const GridCell> cells() const noexcept { return cells_; }
    /// Οι W·H κόμβοι ενός layer, συνεχόμενοι στη μνήμη.
    [[nodiscard]] std::span<const GridCell> layer_cells(LayerId z) const noexcept {
        return std::span<const GridCell>{cells_}.subspan(z.index() * stride_z(), stride_z());
    }

    /// Μηδενίζει present/history costs (νέο routing run). Τα owner/flags μένουν.
    void reset_costs() noexcept;

private:
    std::uint32_t         w_ = 0, h_ = 0, l_ = 0;
    std::vector<GridCell> cells_;
};

// ---------------------------------------------------------------------------
// SearchState: transient δεδομένα A* με O(1) reset
// ---------------------------------------------------------------------------
//
// Κάθε A* χρειάζεται g-cost, parent και "visited" ανά κόμβο. Αντί να τα
// καθαρίζουμε (memset 2M κόμβων) σε κάθε αναζήτηση, κάθε εγγραφή κρατά το token
// της αναζήτησης που την έγραψε. Μια εγγραφή ισχύει μόνο αν
//     entry.token == current_token
// οπότε το begin_search() απλώς αυξάνει το token: O(1).
//
// Όταν το token κάνει wrap (μετά από 2³²-1 αναζητήσεις) γίνεται ένα πλήρες
// καθάρισμα, ώστε παλιές εγγραφές να μη φαίνονται κατά λάθος έγκυρες.
//
// Είναι ξεχωριστό από το Grid3D: (α) το GridCell μένει 12 bytes και (β) κάθε
// thread του portfolio μπορεί να έχει το δικό του SearchState.
class SearchState {
public:
    struct Entry {
        std::uint32_t token = 0;   ///< 0 = ποτέ
        float         g = 0.0f;    ///< κόστος από την αρχή
        CellIndex     parent{};    ///< προηγούμενος κόμβος στη διαδρομή
    };
    static_assert(sizeof(Entry) == 12);

    SearchState() = default;
    explicit SearchState(std::size_t cells) : entries_(cells) {}

    void resize(std::size_t cells) { entries_.assign(cells, Entry{}); token_ = 1; }
    [[nodiscard]] std::size_t size() const noexcept { return entries_.size(); }

    /// Ξεκινά νέα αναζήτηση: όλοι οι κόμβοι γίνονται "μη επισκεφθέντες" σε O(1).
    void begin_search() noexcept;
    [[nodiscard]] std::uint32_t current_token() const noexcept { return token_; }

    [[nodiscard]] bool visited(CellIndex i) const noexcept {
        return entries_[i.index()].token == token_;
    }
    /// g-cost στην τρέχουσα αναζήτηση, ή +∞ αν δεν έχει επισκεφθεί. Inline:
    /// καλείται σε κάθε relax/pop του A*, και είναι ένα load + μία σύγκριση epoch.
    [[nodiscard]] float g(CellIndex i) const noexcept {
        const Entry& e = entries_[i.index()];
        return e.token == token_ ? e.g : std::numeric_limits<float>::infinity();
    }
    [[nodiscard]] CellIndex parent(CellIndex i) const noexcept {
        return visited(i) ? entries_[i.index()].parent : CellIndex::invalid();
    }
    void visit(CellIndex i, float g, CellIndex parent) noexcept {
        entries_[i.index()] = Entry{token_, g, parent};
    }

    /// Μόνο για tests: θέτει το token, π.χ. λίγο πριν το wrap.
    void debug_set_token(std::uint32_t t) noexcept { token_ = t; }

private:
    std::vector<Entry> entries_;
    std::uint32_t      token_ = 1;  ///< ≠ 0, ώστε οι νέες εγγραφές (token 0) να είναι μη επισκεφθείσες
};

// ---------------------------------------------------------------------------
// GridTransform: nm ↔ grid, μόνο ακέραια αριθμητική
// ---------------------------------------------------------------------------
//
// Κόμβος i ↔ συντεταγμένη origin + i·step. Μετατροπή nm → grid:
//   floor(p) = ⌊(p - origin) / step⌋   τελευταίος κόμβος ≤ p
//   ceil(p)  = ⌈(p - origin) / step⌉   πρώτος κόμβος ≥ p
//   round(p) = ⌊(2(p - origin) + step) / 2step⌋   πλησιέστερος (μισό → πάνω)
// Χρησιμοποιούνται floor_div/ceil_div (types.hpp) γιατί η `/` της C++ κόβει
// προς το 0, που για αρνητικές διαφορές (σημεία έξω από το board) δίνει λάθος.
class GridTransform {
public:
    GridTransform() = default;
    GridTransform(Point origin, Coord step) : origin_{origin}, step_{step} {}

    [[nodiscard]] Point origin() const noexcept { return origin_; }
    [[nodiscard]] Coord step() const noexcept { return step_; }

    [[nodiscard]] Wide floor_x(Coord x) const noexcept { return floor_div(x - origin_.x, step_); }
    [[nodiscard]] Wide floor_y(Coord y) const noexcept { return floor_div(y - origin_.y, step_); }
    [[nodiscard]] Wide ceil_x(Coord x) const noexcept { return ceil_div(x - origin_.x, step_); }
    [[nodiscard]] Wide ceil_y(Coord y) const noexcept { return ceil_div(y - origin_.y, step_); }
    [[nodiscard]] Wide round_x(Coord x) const noexcept { return floor_div(2 * (x - origin_.x) + step_, 2 * step_); }
    [[nodiscard]] Wide round_y(Coord y) const noexcept { return floor_div(2 * (y - origin_.y) + step_, 2 * step_); }

    [[nodiscard]] Coord to_nm_x(Wide gx) const noexcept { return origin_.x + gx * step_; }
    [[nodiscard]] Coord to_nm_y(Wide gy) const noexcept { return origin_.y + gy * step_; }
    [[nodiscard]] Point to_nm(const GridPos& p) const noexcept { return {to_nm_x(p.x), to_nm_y(p.y)}; }

private:
    Point origin_{};
    Coord step_ = mm(0.1);
};

}  // namespace pcb::grid
