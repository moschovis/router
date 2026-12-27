// @file model_compile_check.cpp
// @brief Compile-time + smoke test for the board model headers (types.hpp,
//        board.hpp). Registered with CTest as `model_compile_check`.
//
// Most checks are static_asserts: they pin down the strong-ID rules (no
// implicit conversions), integer geometry (nm units, floor/ceil division for
// negative coordinates, int64 squared distances) and the range concepts that
// the router relies on. main() then builds a tiny two-layer board to exercise
// add_*/assign/find_* at run time. Returns 0 on success.
//
// Standalone build:
//   g++ -std=c++20 -Wall -Wextra -Wpedantic -Werror -I src src/model/model_compile_check.cpp
#include "model/board.hpp"
#include "model/types.hpp"

#include <cstdio>
#include <iterator>
#include <ranges>
#include <unordered_set>

using namespace pcb;

// Strong IDs: no implicit conversion between them or from integers.
static_assert(!std::is_convertible_v<NetId, PadId>);
static_assert(!std::is_convertible_v<std::uint32_t, NetId>);
static_assert(!NetId{}.valid());
static_assert(NetId{3} < NetId{4});
static_assert(sizeof(LayerId) == 1 && sizeof(NetId) == 4);

// constexpr geometry
static_assert(mm(0.25) == 250'000);
static_assert(Box::centered({0, 0}, mm(1), mm(2)).width() == mm(1));
static_assert(Box::from_corners({5, 5}, {0, 0}).contains({1, 4}));
static_assert(Disk{{0, 0}, 10}.contains({6, 8}) && !Disk{{0, 0}, 10}.contains({8, 8}));
static_assert(dist2(Point{0, 0}, Point{2'000'000'000, 0}) == 4'000'000'000'000'000'000LL);
static_assert(sizeof(Coord) == 8);
static_assert(floor_div(-1, 100'000) == -1 && floor_div(-100'000, 100'000) == -1);
static_assert(ceil_div(1, 100'000) == 1 && ceil_div(-1, 100'000) == 0);
static_assert(LayerMask::first_n(2).count() == 2);

// Ranges
static_assert(std::ranges::contiguous_range<decltype(std::declval<const Board&>().pads())>);
static_assert(std::forward_iterator<Board::PadRange::iterator>);
static_assert(std::ranges::forward_range<Board::PadRange>);

int main() {
    Board b{Box::from_corners({0, 0}, {mm(50), mm(40)})};
    const LayerId top = b.add_layer("F.Cu", Direction::Horizontal);
    const LayerId bot = b.add_layer("B.Cu", Direction::Vertical);
    const LayerMask all = LayerMask::first_n(b.layer_count());

    const NetId gnd = b.add_net("GND");
    const NetId vcc = b.add_net("VCC");

    const Point p1{mm(10), mm(10)};
    b.add_pad({.pin = {"U1", "1"}, .position = p1,
               .shape = Box::centered(p1, mm(1.5), mm(0.6)),
               .layers = LayerMask::single(top), .net = gnd});
    const Point p2{mm(30), mm(20)};
    const PadId j1 = b.add_pad({.pin = {"J1", "2"}, .position = p2,
                                .shape = Disk{p2, mm(0.85)}, .layers = all,
                                .drill = mm(1.0)});
    b.assign(j1, vcc);
    b.assign(j1, gnd);  // μετακίνηση σε άλλο net

    int ok = 1;
    ok &= b.net(gnd).pad_count() == 2 && b.net(vcc).pad_count() == 0;
    ok &= b.find_pad("J1", "2") == j1 && !b.find_pad("J1", "3");
    ok &= b.find_net("VCC") == vcc && b.find_layer("B.Cu") == bot;
    ok &= b.pad(j1).is_through_hole() && b.pad(j1).on_layer(bot);
    ok &= b.width() == mm(50) && b.rules().clearance == mm(0.2);

    Wide total = 0;
    for (const Pad& p : b.pads_of(gnd)) total += p.bbox().width();
    ok &= total == mm(1.5) + mm(1.7);

    for (const Net& n : b.nets())
        std::printf("net %-4s id=%u pads=%zu routable=%d\n", n.name().c_str(),
                    n.id().value(), n.pad_count(), n.routable());

    bool threw = false;
    try { b.add_net("GND"); } catch (const std::invalid_argument&) { threw = true; }
    ok &= threw;

    std::unordered_set<NetId> s{gnd, vcc};
    ok &= s.size() == 2;

    std::puts(ok ? "OK" : "FAIL");
    return ok ? 0 : 1;
}
