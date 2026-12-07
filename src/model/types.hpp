// SPDX-License-Identifier: TBD (MIT ή Apache-2.0, βλ. spec §3.1)
//
// Βασικοί τύποι του board model: strong IDs και γεωμετρικά primitives.
//
// Μονάδες: όλες οι συντεταγμένες είναι ακέραια νανόμετρα (nm), όπως στο KiCad.
// Ο DSN parser μετατρέπει από τη resolution του αρχείου (π.χ. "um 10") σε nm.
// Coord = int64_t (απόφαση 2026-12-07). Τα dist²/εμβαδά υπολογίζονται επίσης σε
// int64_t: χωρούν χωρίς υπερχείλιση για διαστάσεις έως ~2 m (dist² ≤ 9.2e18),
// πολύ πάνω από κάθε πραγματική πλακέτα.
#pragma once

#include <compare>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <bit>
#include <functional>
#include <limits>

namespace pcb {

using Coord = std::int64_t;  ///< συντεταγμένη/μήκος σε nm
using Wide  = std::int64_t;  ///< για ενδιάμεσους υπολογισμούς (εμβαδά, dist²)

/// Μετατροπές για ευανάγνωστες σταθερές: mm(0.25) == 250'000 nm.
/// Μόνο για σταθερές στον κώδικα· ο parser δεν περνά από double.
[[nodiscard]] constexpr Coord nm(std::int64_t v) noexcept { return v; }
[[nodiscard]] constexpr Coord um(double v) noexcept {
    return static_cast<Coord>(v * 1'000.0 + (v >= 0 ? 0.5 : -0.5));
}
[[nodiscard]] constexpr Coord mm(double v) noexcept {
    return static_cast<Coord>(v * 1'000'000.0 + (v >= 0 ? 0.5 : -0.5));
}

/// Ακέραια διαίρεση με στρογγύλευση προς -∞ / +∞ (d > 0). Η απλή `/` της C++
/// στρογγυλεύει προς το 0, που είναι λάθος για αρνητικές συντεταγμένες.
/// Χρήση στο grid mapping: floor_div για το κάτω όριο, ceil_div για το πάνω.
[[nodiscard]] constexpr Wide floor_div(Wide n, Wide d) noexcept {
    const Wide q = n / d;
    return (n % d != 0 && n < 0) ? q - 1 : q;
}
[[nodiscard]] constexpr Wide ceil_div(Wide n, Wide d) noexcept {
    const Wide q = n / d;
    return (n % d != 0 && n > 0) ? q + 1 : q;
}

// ---------------------------------------------------------------------------
// Strong typed IDs
// ---------------------------------------------------------------------------

/// Ένα ID είναι δείκτης (index) στο αντίστοιχο vector του Board. Το Tag
/// εμποδίζει να περάσει π.χ. NetId εκεί που ζητείται PadId.
/// Default-constructed ID == invalid().
template <typename Tag, std::unsigned_integral Rep = std::uint32_t>
class StrongId {
public:
    using rep_type = Rep;

    constexpr StrongId() noexcept = default;
    constexpr explicit StrongId(Rep v) noexcept : value_{v} {}

    /// Βολικό για ids από size() / index loops.
    [[nodiscard]] static constexpr StrongId from_index(std::size_t i) noexcept {
        return StrongId{static_cast<Rep>(i)};
    }
    [[nodiscard]] static constexpr StrongId invalid() noexcept { return StrongId{}; }

    [[nodiscard]] constexpr Rep value() const noexcept { return value_; }
    [[nodiscard]] constexpr std::size_t index() const noexcept { return value_; }
    [[nodiscard]] constexpr bool valid() const noexcept { return value_ != kInvalid; }
    constexpr explicit operator bool() const noexcept { return valid(); }

    friend constexpr auto operator<=>(StrongId, StrongId) noexcept = default;

private:
    static constexpr Rep kInvalid = std::numeric_limits<Rep>::max();
    Rep value_ = kInvalid;
};

struct NetTag {};
struct LayerTag {};
struct PadTag {};

using NetId   = StrongId<NetTag>;
using PadId   = StrongId<PadTag>;
using LayerId = StrongId<LayerTag, std::uint8_t>;  ///< v1: 2 layers, max 32 (βλ. LayerMask)

// ---------------------------------------------------------------------------
// LayerMask: σύνολο layers (SMD pad = 1 layer, through-hole = όλα)
// ---------------------------------------------------------------------------

class LayerMask {
public:
    static constexpr std::size_t kMaxLayers = 32;

    constexpr LayerMask() noexcept = default;
    [[nodiscard]] static constexpr LayerMask single(LayerId l) noexcept {
        LayerMask m; m.set(l); return m;
    }
    [[nodiscard]] static constexpr LayerMask first_n(std::size_t n) noexcept {
        LayerMask m;
        m.bits_ = n >= kMaxLayers ? ~std::uint32_t{0} : ((std::uint32_t{1} << n) - 1u);
        return m;
    }

    constexpr void set(LayerId l) noexcept { bits_ |= bit(l); }
    constexpr void reset(LayerId l) noexcept { bits_ &= ~bit(l); }
    [[nodiscard]] constexpr bool test(LayerId l) const noexcept { return (bits_ & bit(l)) != 0; }
    [[nodiscard]] constexpr bool empty() const noexcept { return bits_ == 0; }
    [[nodiscard]] constexpr int count() const noexcept { return std::popcount(bits_); }
    [[nodiscard]] constexpr std::uint32_t bits() const noexcept { return bits_; }

    friend constexpr bool operator==(LayerMask, LayerMask) noexcept = default;

private:
    static constexpr std::uint32_t bit(LayerId l) noexcept {
        return l.index() < kMaxLayers ? (std::uint32_t{1} << l.index()) : 0u;
    }
    std::uint32_t bits_ = 0;
};

// ---------------------------------------------------------------------------
// Γεωμετρία
// ---------------------------------------------------------------------------

template <typename T>
concept Scalar = std::integral<T> || std::floating_point<T>;

template <Scalar T>
struct Point2D {
    T x{};
    T y{};

    friend constexpr auto operator<=>(const Point2D&, const Point2D&) noexcept = default;

    constexpr Point2D& operator+=(Point2D o) noexcept { x += o.x; y += o.y; return *this; }
    constexpr Point2D& operator-=(Point2D o) noexcept { x -= o.x; y -= o.y; return *this; }
    [[nodiscard]] friend constexpr Point2D operator+(Point2D a, Point2D b) noexcept { return a += b; }
    [[nodiscard]] friend constexpr Point2D operator-(Point2D a, Point2D b) noexcept { return a -= b; }
};

/// Τετράγωνο ευκλείδειας απόστασης, σε int64 για να μην υπερχειλίσει.
template <std::integral T>
[[nodiscard]] constexpr Wide dist2(Point2D<T> a, Point2D<T> b) noexcept {
    const Wide dx = Wide{a.x} - b.x;
    const Wide dy = Wide{a.y} - b.y;
    return dx * dx + dy * dy;
}

/// Απόσταση Manhattan (χρήσιμη ως A* heuristic σε grid).
template <std::integral T>
[[nodiscard]] constexpr Wide manhattan(Point2D<T> a, Point2D<T> b) noexcept {
    const Wide dx = Wide{a.x} - b.x;
    const Wide dy = Wide{a.y} - b.y;
    return (dx < 0 ? -dx : dx) + (dy < 0 ? -dy : dy);
}

/// Axis-aligned ορθογώνιο [min, max] (κλειστό). Κανονικοποιημένο: min <= max.
template <Scalar T>
struct Rect {
    Point2D<T> min{};
    Point2D<T> max{};

    [[nodiscard]] static constexpr Rect from_corners(Point2D<T> a, Point2D<T> b) noexcept {
        return {{a.x < b.x ? a.x : b.x, a.y < b.y ? a.y : b.y},
                {a.x < b.x ? b.x : a.x, a.y < b.y ? b.y : a.y}};
    }
    /// Ορθογώνιο με κέντρο c και διαστάσεις w×h.
    [[nodiscard]] static constexpr Rect centered(Point2D<T> c, T w, T h) noexcept {
        return {{static_cast<T>(c.x - w / 2), static_cast<T>(c.y - h / 2)},
                {static_cast<T>(c.x - w / 2 + w), static_cast<T>(c.y - h / 2 + h)}};
    }

    [[nodiscard]] constexpr T width() const noexcept { return max.x - min.x; }
    [[nodiscard]] constexpr T height() const noexcept { return max.y - min.y; }
    [[nodiscard]] constexpr Point2D<T> center() const noexcept {
        return {static_cast<T>(min.x + width() / 2), static_cast<T>(min.y + height() / 2)};
    }
    [[nodiscard]] constexpr bool contains(Point2D<T> p) const noexcept {
        return p.x >= min.x && p.x <= max.x && p.y >= min.y && p.y <= max.y;
    }
    [[nodiscard]] constexpr bool intersects(const Rect& o) const noexcept {
        return min.x <= o.max.x && o.min.x <= max.x && min.y <= o.max.y && o.min.y <= max.y;
    }
    /// Μεγαλώνει κατά d προς κάθε πλευρά (π.χ. για clearance). Αρνητικό d μικραίνει.
    [[nodiscard]] constexpr Rect inflated(T d) const noexcept {
        return {{static_cast<T>(min.x - d), static_cast<T>(min.y - d)},
                {static_cast<T>(max.x + d), static_cast<T>(max.y + d)}};
    }
    /// Ελάχιστο ορθογώνιο που περιέχει και τα δύο.
    [[nodiscard]] constexpr Rect united(const Rect& o) const noexcept {
        return {{min.x < o.min.x ? min.x : o.min.x, min.y < o.min.y ? min.y : o.min.y},
                {max.x > o.max.x ? max.x : o.max.x, max.y > o.max.y ? max.y : o.max.y}};
    }

    friend constexpr bool operator==(const Rect&, const Rect&) noexcept = default;
};

template <Scalar T>
struct Circle {
    Point2D<T> center{};
    T radius{};

    [[nodiscard]] constexpr Rect<T> bbox() const noexcept {
        return {{static_cast<T>(center.x - radius), static_cast<T>(center.y - radius)},
                {static_cast<T>(center.x + radius), static_cast<T>(center.y + radius)}};
    }
    [[nodiscard]] constexpr bool contains(Point2D<T> p) const noexcept
        requires std::integral<T>
    {
        return dist2(center, p) <= Wide{radius} * radius;
    }

    friend constexpr bool operator==(const Circle&, const Circle&) noexcept = default;
};

// Συντομεύσεις για τον τύπο συντεταγμένων του router.
using Point = Point2D<Coord>;
using Box   = Rect<Coord>;
using Disk  = Circle<Coord>;

}  // namespace pcb

// std::hash για strong IDs, ώστε να μπαίνουν σε unordered_map/set.
template <typename Tag, typename Rep>
struct std::hash<pcb::StrongId<Tag, Rep>> {
    std::size_t operator()(pcb::StrongId<Tag, Rep> id) const noexcept {
        return std::hash<Rep>{}(id.value());
    }
};
