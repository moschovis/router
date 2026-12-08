// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file types.hpp
// @brief Core value types of the board model: units, strong IDs, layer masks
//        and integer geometry primitives.
//
// Problem solved
//   Every stage of the toolchain (DSN parser, grid, router, SES export, and
//   the LTspice-to-PCB pipeline) has to agree on one exact, drift-free
//   representation of lengths and identities. Floating point is avoided on
//   purpose: a router that rounds 0.1 mm differently in two places produces
//   off-by-one grid cells and spurious DRC violations.
//
// Units & coordinate conventions
//   * All coordinates and lengths are integer nanometers (`Coord`, int64_t),
//     as in KiCad: 1 mm = 1'000'000 nm, 0.1 mm = 100'000 nm,
//     0.1" (2.54 mm) = 2'540'000 nm. Decided 2026-12-07.
//   * The DSN parser converts from the file's resolution (e.g. "um 10").
//   * Squared distances and areas are also int64_t: they fit without overflow
//     for spans up to ~2 m (dist² ≤ 9.2e18), far above any real board.
//   * Board space follows Specctra DSN: the y axis points UP.
//
// Callers / dependencies
//   Header-only, standard library only. Included by model/board.hpp and by
//   every other module (dsn, grid, router, export, footprint, spice).
#pragma once

#include <compare>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <bit>
#include <functional>
#include <limits>

namespace pcb {

using Coord = std::int64_t;  ///< Coordinate / length in nanometers.
using Wide  = std::int64_t;  ///< Intermediate results (areas, squared distances).

/// @brief Identity conversion that documents a literal is already in nm.
/// @param v Length in nanometers.
/// @return v unchanged.
[[nodiscard]] constexpr Coord nm(std::int64_t v) noexcept { return v; }

/// @brief Micrometers -> nanometers, rounded half away from zero.
/// @note For readable compile-time constants only; parsers never go through double.
/// @param v Length in µm.
/// @return Length in nm.
[[nodiscard]] constexpr Coord um(double v) noexcept {
    return static_cast<Coord>(v * 1'000.0 + (v >= 0 ? 0.5 : -0.5));
}

/// @brief Millimeters -> nanometers, rounded half away from zero:
///        mm(0.25) == 250'000. The +0.5 absorbs binary representation error
///        (0.8 * 1e6 may be 799'999.99...), so every constant is exact.
/// @param v Length in mm.
/// @return Length in nm.
[[nodiscard]] constexpr Coord mm(double v) noexcept {
    return static_cast<Coord>(v * 1'000'000.0 + (v >= 0 ? 0.5 : -0.5));
}

/// @brief Integer division rounding towards −∞ (d > 0).
///
/// Plain C++ `/` truncates towards zero, which is wrong for negative
/// coordinates: -1 nm on a 100'000 nm grid lies in cell -1, not 0. Used by the
/// grid mapping for the LOW edge of an interval.
/// @param n Numerator (may be negative).
/// @param d Divisor, must be > 0.
/// @return ⌊n / d⌋. O(1).
[[nodiscard]] constexpr Wide floor_div(Wide n, Wide d) noexcept {
    const Wide q = n / d;
    return (n % d != 0 && n < 0) ? q - 1 : q;
}

/// @brief Integer division rounding towards +∞ (d > 0); used for the HIGH
///        edge of an interval so a covered range never under-covers.
/// @param n Numerator (may be negative).
/// @param d Divisor, must be > 0.
/// @return ⌈n / d⌉. O(1).
[[nodiscard]] constexpr Wide ceil_div(Wide n, Wide d) noexcept {
    const Wide q = n / d;
    return (n % d != 0 && n > 0) ? q + 1 : q;
}

// ---------------------------------------------------------------------------
// Strong typed IDs
// ---------------------------------------------------------------------------

/// @brief Type-safe index into one of the Board's vectors.
///
/// The Tag parameter makes e.g. a NetId unusable where a PadId is expected,
/// and the explicit constructor forbids silent int -> ID conversion.
/// A default-constructed ID equals invalid() (all bits set).
/// @tparam Tag Empty tag struct naming the ID's domain.
/// @tparam Rep Unsigned storage type (uint8_t for layers keeps masks small).
template <typename Tag, std::unsigned_integral Rep = std::uint32_t>
class StrongId {
public:
    using rep_type = Rep;

    constexpr StrongId() noexcept = default;
    /// @brief Wraps a raw value. @param v Index into the owning vector.
    constexpr explicit StrongId(Rep v) noexcept : value_{v} {}

    /// @brief Convenience for IDs produced from size() / index loops.
    /// @param i Index (must fit in Rep). @return The ID for index i.
    [[nodiscard]] static constexpr StrongId from_index(std::size_t i) noexcept {
        return StrongId{static_cast<Rep>(i)};
    }
    /// @return The sentinel "no ID" value.
    [[nodiscard]] static constexpr StrongId invalid() noexcept { return StrongId{}; }

    /// @return The raw stored value.
    [[nodiscard]] constexpr Rep value() const noexcept { return value_; }
    /// @return The value widened to an index for vector access.
    [[nodiscard]] constexpr std::size_t index() const noexcept { return value_; }
    /// @return true unless this is invalid().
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

using NetId   = StrongId<NetTag>;                   ///< Index into Board::nets().
using PadId   = StrongId<PadTag>;                   ///< Index into Board::pads().
using LayerId = StrongId<LayerTag, std::uint8_t>;  ///< v1: 2 layers, at most 32 (see LayerMask).

// ---------------------------------------------------------------------------
// LayerMask: set of copper layers (SMD pad = 1 layer, through-hole = all)
// ---------------------------------------------------------------------------

/// @brief Bit set of up to 32 copper layers; bit i == LayerId i.
///
/// A 32-bit word makes "is this pad on that layer" a single AND, which the
/// grid builder and A* evaluate millions of times. All operations are O(1).
class LayerMask {
public:
    static constexpr std::size_t kMaxLayers = 32;

    constexpr LayerMask() noexcept = default;
    /// @param l Layer. @return A mask containing only l.
    [[nodiscard]] static constexpr LayerMask single(LayerId l) noexcept {
        LayerMask m; m.set(l); return m;
    }
    /// @param n Layer count. @return Mask of layers 0..n-1 (through-hole pads).
    [[nodiscard]] static constexpr LayerMask first_n(std::size_t n) noexcept {
        LayerMask m;
        m.bits_ = n >= kMaxLayers ? ~std::uint32_t{0} : ((std::uint32_t{1} << n) - 1u);
        return m;
    }

    /// @brief Adds layer l. Layers ≥ 32 are ignored.
    constexpr void set(LayerId l) noexcept { bits_ |= bit(l); }
    /// @brief Removes layer l.
    constexpr void reset(LayerId l) noexcept { bits_ &= ~bit(l); }
    /// @return true if layer l is in the set.
    [[nodiscard]] constexpr bool test(LayerId l) const noexcept { return (bits_ & bit(l)) != 0; }
    /// @return true if no layer is set.
    [[nodiscard]] constexpr bool empty() const noexcept { return bits_ == 0; }
    /// @return Number of layers in the set (popcount).
    [[nodiscard]] constexpr int count() const noexcept { return std::popcount(bits_); }
    /// @return The raw bit pattern.
    [[nodiscard]] constexpr std::uint32_t bits() const noexcept { return bits_; }

    friend constexpr bool operator==(LayerMask, LayerMask) noexcept = default;

private:
    static constexpr std::uint32_t bit(LayerId l) noexcept {
        return l.index() < kMaxLayers ? (std::uint32_t{1} << l.index()) : 0u;
    }
    std::uint32_t bits_ = 0;
};

// ---------------------------------------------------------------------------
// Geometry
// ---------------------------------------------------------------------------

/// @brief Any arithmetic type usable as a coordinate.
template <typename T>
concept Scalar = std::integral<T> || std::floating_point<T>;

/// @brief 2-D point / vector. Ordered lexicographically (x, then y), which
///        lets it key std::map (used e.g. for schematic node lookup).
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

/// @brief Squared Euclidean distance, computed in int64 to avoid overflow.
///        Comparing squared values avoids sqrt and keeps clearance checks exact.
/// @return (a.x−b.x)² + (a.y−b.y)². O(1).
template <std::integral T>
[[nodiscard]] constexpr Wide dist2(Point2D<T> a, Point2D<T> b) noexcept {
    const Wide dx = Wide{a.x} - b.x;
    const Wide dy = Wide{a.y} - b.y;
    return dx * dx + dy * dy;
}

/// @brief Manhattan (L1) distance; an admissible A* heuristic on a 4-connected grid.
/// @return |a.x−b.x| + |a.y−b.y|. O(1).
template <std::integral T>
[[nodiscard]] constexpr Wide manhattan(Point2D<T> a, Point2D<T> b) noexcept {
    const Wide dx = Wide{a.x} - b.x;
    const Wide dy = Wide{a.y} - b.y;
    return (dx < 0 ? -dx : dx) + (dy < 0 ? -dy : dy);
}

/// @brief Closed axis-aligned rectangle [min, max]. Invariant: min <= max on
///        both axes (use from_corners() when the order is unknown).
template <Scalar T>
struct Rect {
    Point2D<T> min{};
    Point2D<T> max{};

    /// @brief Normalizing constructor. @param a,b Any two opposite corners.
    /// @return The rectangle spanned by a and b.
    [[nodiscard]] static constexpr Rect from_corners(Point2D<T> a, Point2D<T> b) noexcept {
        return {{a.x < b.x ? a.x : b.x, a.y < b.y ? a.y : b.y},
                {a.x < b.x ? b.x : a.x, a.y < b.y ? b.y : a.y}};
    }
    /// @brief Rectangle centred on c with size w×h. For odd sizes the extra
    ///        unit goes to the max side, so width() == w exactly.
    [[nodiscard]] static constexpr Rect centered(Point2D<T> c, T w, T h) noexcept {
        return {{static_cast<T>(c.x - w / 2), static_cast<T>(c.y - h / 2)},
                {static_cast<T>(c.x - w / 2 + w), static_cast<T>(c.y - h / 2 + h)}};
    }

    [[nodiscard]] constexpr T width() const noexcept { return max.x - min.x; }
    [[nodiscard]] constexpr T height() const noexcept { return max.y - min.y; }
    [[nodiscard]] constexpr Point2D<T> center() const noexcept {
        return {static_cast<T>(min.x + width() / 2), static_cast<T>(min.y + height() / 2)};
    }
    /// @return true if p lies inside or on the border.
    [[nodiscard]] constexpr bool contains(Point2D<T> p) const noexcept {
        return p.x >= min.x && p.x <= max.x && p.y >= min.y && p.y <= max.y;
    }
    /// @return true if the closed rectangles share at least one point.
    [[nodiscard]] constexpr bool intersects(const Rect& o) const noexcept {
        return min.x <= o.max.x && o.min.x <= max.x && min.y <= o.max.y && o.min.y <= max.y;
    }
    /// @brief Grows by d on every side (e.g. to add clearance); negative d shrinks.
    /// @param d Margin. @return The inflated rectangle.
    [[nodiscard]] constexpr Rect inflated(T d) const noexcept {
        return {{static_cast<T>(min.x - d), static_cast<T>(min.y - d)},
                {static_cast<T>(max.x + d), static_cast<T>(max.y + d)}};
    }
    /// @return The smallest rectangle containing both *this and o.
    [[nodiscard]] constexpr Rect united(const Rect& o) const noexcept {
        return {{min.x < o.min.x ? min.x : o.min.x, min.y < o.min.y ? min.y : o.min.y},
                {max.x > o.max.x ? max.x : o.max.x, max.y > o.max.y ? max.y : o.max.y}};
    }

    friend constexpr bool operator==(const Rect&, const Rect&) noexcept = default;
};

/// @brief Circle (round pads, vias, drill holes).
template <Scalar T>
struct Circle {
    Point2D<T> center{};
    T radius{};

    /// @return Axis-aligned bounding box of the circle.
    [[nodiscard]] constexpr Rect<T> bbox() const noexcept {
        return {{static_cast<T>(center.x - radius), static_cast<T>(center.y - radius)},
                {static_cast<T>(center.x + radius), static_cast<T>(center.y + radius)}};
    }
    /// @brief Exact integer point-in-circle test (border included).
    [[nodiscard]] constexpr bool contains(Point2D<T> p) const noexcept
        requires std::integral<T>
    {
        return dist2(center, p) <= Wide{radius} * radius;
    }

    friend constexpr bool operator==(const Circle&, const Circle&) noexcept = default;
};

// Shorthands for the router's coordinate type (nm).
using Point = Point2D<Coord>;
using Box   = Rect<Coord>;
using Disk  = Circle<Coord>;

}  // namespace pcb

/// @brief std::hash for strong IDs, so they can key unordered_map / unordered_set.
template <typename Tag, typename Rep>
struct std::hash<pcb::StrongId<Tag, Rep>> {
    std::size_t operator()(pcb::StrongId<Tag, Rep> id) const noexcept {
        return std::hash<Rep>{}(id.value());
    }
};
