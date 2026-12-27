# router — a from-scratch PCB autorouter in modern C++

**Give it a KiCad board with no traces. Get back every net routed with copper, vias and clearance.**

```
$ autorouter boards/sample.dsn -o sample.ses

grid        451 x 351 x 2
timing      parse 0.2 ms | grid 3.9 ms | route 234.4 ms | optimize 61.7 ms | export 0.2 ms | total 300.4 ms
routed      13 / 13 nets in 2 iteration(s), 0 conflict cell(s)
wires       29 path(s), 86 segment(s), 350.566 mm total length
vias        11
optimizer   52 shortcut(s), 0 corner(s) mitered, vias 11 -> 11, cost 3953.7 -> 3952.4
```

That's a real run on the included sample board: a 2×5 pin header, an SOIC-8, a DIP-8 and two
0805 passives (one on the back side), 13 nets, two copper layers. It finishes in under a second.
An independent checker then measures every track, via and pad against the design rules and finds
**zero violations**.

No external routing library and no Python. Under 4,000 lines of C++20 (plus about 1,200 lines of
tests) with no dependencies beyond the standard library.

---

## Why this exists

Autorouting is one of the classic hard problems in EDA, and most open implementations are either
huge Java codebases or abandoned. This project aims to be the opposite: **small, readable and
tested**, a router you can understand in an afternoon and change in an evening.

Every design decision is documented next to the code that makes it. The comments explain *why*
(why a halo radius is `⌈√(D² + step²/2)⌉`, why the heap is hand-rolled, why coordinates are
integer nanometres), not just *what*.

## How it fits into KiCad

```
 KiCad PCB ──Export Specctra DSN──▶  board.dsn
                                        │
                                   autorouter
                                        │
 KiCad PCB ◀──Import Specctra Session── board.ses
```

1. In KiCad's PCB editor: **File → Export → Specctra DSN**
2. `autorouter board.dsn -o board.ses`
3. **File → Import → Specctra Session**

> The `.ses` format follows what KiCad's importer reads (`network_out`, via padstacks in
> `library_out`, `resolution um 10`). The test suite checks the output's syntax and geometry, but
> importing into KiCad itself hasn't been tested yet. If you try it, please open an issue with the
> result, whether it worked or not.

## What's inside

```
DSN ──▶ Board model ──▶ 3D grid + clearance ──▶ PathFinder (A*) ──▶ Optimizer ──▶ SES
        src/dsn         src/grid                 src/router                       src/export
```

### Exact geometry, all in integers
Every coordinate is an integer number of **nanometres**. DSN numbers are converted with integer
arithmetic, and rounding always goes in the safe direction: clearance zones grow, never shrink.
No floating-point drift and no "off by 0.0001 mm" DRC errors.

### A 3D routing grid
Each copper layer becomes a grid (0.1 mm by default), stacked into one flat, cache-friendly array.
Pads are rasterised together with their clearance zones, so the router can never put a track
centreline too close to a pad of another net. Through-hole pads span every layer, and SMD pads on
the back side really are on the back side.

### A* that doesn't allocate
- Straight moves, 45° diagonals that **never cut corners**, and vias between layers (cost 20). A layer-aware A* heuristic and a per-layer direction bias (F.Cu horizontal, B.Cu vertical) keep searches tight.
- A hand-rolled flat binary heap keeps its capacity between searches. Once it has grown, the search
  loop makes **no heap allocations**, and a test checks this.
- Per-search state resets in **O(1)** with a token trick, instead of clearing millions of cells.
- Multi-pin nets grow as a tree: each search starts from *every* cell already routed and reaches
  the nearest unconnected pin.

### PathFinder negotiated congestion
In the first pass every net takes its cheapest path; it may still cross other nets, but already
pays a stiff *present* cost to do so, so most conflicts never happen. Shared space then gets
steadily more expensive, through a present cost that grows each round and a *history* cost that
compounds (×1.4 per round) on spots that stay contested. Within 4 cells of a pin the layer
direction bias is lifted, so nets can escape their pads cleanly. Only the nets in conflict are ripped up and rerouted. Nets that
would cross end up working out among themselves who takes a via.
(McMurchie & Ebeling, *PathFinder*, 1995.)

### Real clearance, not just "different cells"
Two tracks in neighbouring grid cells are 0.1 mm apart, far too close. Each routed track point and
via reserves a **zone** where other nets may not go, sized from the actual rules:

| between            | min. centre distance (default rules) |
|--------------------|--------------------------------------|
| track ↔ track      | width + clearance = 0.45 mm          |
| track ↔ via        | width/2 + clearance + via/2 = 0.625 mm |
| via ↔ via          | via + clearance = 0.8 mm             |

The zone radius includes a small, provable allowance so that the straight and diagonal pieces
*between* grid points also keep the full distance, not just the points themselves.

### A post-route optimizer
- **Shortcuts:** replaces a stretch of path with a straight or 45° line when that is cheaper, or
  costs the same with fewer bends. Staircases (`→↑→↑`) become clean diagonals, and pointless via
  pairs go away.
- **45° mitering:** turns 90° corners into two 45° bends where clearance allows.
- **Safe by construction:** every change is checked against obstacles and every other net's
  clearance zone, and branch junctions are pinned. Each change strictly lowers the combined
  (cost, bends) score, so it can't cycle.

### SES export
Collinear grid steps merge into straight segments, layer changes become named vias, and net names
are quoted when needed. The output is what KiCad's importer expects.

## Build

Requirements: a C++20 compiler (GCC 12+, Clang 15+) and CMake ≥ 3.20.

```sh
git clone https://github.com/moschovis/router.git
cd router
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure
```

| CMake option              | default | effect |
|---------------------------|---------|--------|
| `PCB_BUILD_TESTS`         | ON      | build the test suites and register them with `ctest` |
| `BUILD_BENCHMARKS`        | ON      | add `benchmark_test` (routes `boards/sample.dsn` with the real CLI) |
| `PCB_SANITIZE`            | OFF     | AddressSanitizer + UBSan (GCC/Clang on Linux/macOS) |
| `PCB_WARNINGS_AS_ERRORS`  | OFF     | `-Werror` / `/WX` |

`ctest -L unit`, `-L integration` and `-L benchmark` run one group at a time.

> Verified so far: CMake 4.5 + Ninja + GCC 14 (MSYS2, Windows) configures and builds with zero
> warnings, and all 6 suites pass. Clang is supported by the build files but hasn't been run yet.

## Usage

```
autorouter <input.dsn> -o <output.ses> [--grid-res MM] [--max-iters N]
                 [--edge-clearance MM] [--wrong-way-penalty X] [--via-cost C]
                 [--no-optimize]

  --grid-res MM          grid step in mm (default: from the DSN, else 0.1)
  --max-iters N          PathFinder iterations (default: 50)
  --edge-clearance MM    copper to board outline in mm (default: 0.5)
  --wrong-way-penalty X  layer direction bias: moves against a layer's preferred direction
                         (F.Cu horizontal, B.Cu vertical) cost X times more; 1 = off (default: 1.25)
  --via-cost C           cost of a layer change, in grid steps of track (default: 20)
  --no-optimize          skip post-route smoothing / via removal
```

Exit codes: `0` everything routed cleanly, `2` SES written but some nets are unrouted or still
in conflict, `1` error (bad arguments, I/O or an invalid DSN, reported with line and column).

## Tested

| suite                  | what it covers |
|------------------------|----------------|
| `dsn_parser_test`      | lexer, units, KiCad-style DSN, error positions |
| `grid_test`            | indexing, O(1) search reset, pad rasterisation, edge keepout on rectangular and L-shaped outlines |
| `router_test`          | 2-pin and 3-pin routes, forced via crossing, nets sharing a 0.8 mm corridor, traces hugging the board edge and a concave corner, optimizer cases, **zero heap allocations** in the A* loop (counted with a replaced `operator new`) |
| `e2e_test`             | full DSN → SES pipeline, output re-parsed and checked |
| `benchmark_test`       | runs the real binary on `boards/sample.dsn`, then an **independent DRC** on the SES geometry (track/via/pad spacing and distance to the board outline) against the true pad shapes, plus connectivity of every net |
| `model_compile_check`  | board model compiles and behaves |

## Project layout

```
src/
  model/    board, pads, nets, design rules, geometry types
  dsn/      Specctra DSN lexer + parser
  grid/     3D grid, pad rasterisation, clearance zones
  router/   A*, PathFinder, clearance occupancy, optimizer
  export/   SES writer + path simplification
  app/      the end-to-end pipeline (shared by CLI and tests)
  main.cpp  CLI
tests/      one executable per suite
boards/     sample boards
```

## Known limitations (good first contributions)

- **Board outline:** a single outline polygon is supported (holes/cutouts inside the board are not
  yet keepouts).
- **Pad shapes:** polygon and rotated pads are approximated by their convex hull or, where it fits
  well, by their bounding box; both are conservative.
- **Layers and rules:** two-layer boards are the tested case. Net classes set the
  track width per net, but the whole board is spaced for the strictest class. If that does not
  fit, the default width and clearance are used and a warning is printed.
- **Copper text, graphics and bare solder mask openings:** KiCad does not export them to the DSN,
  so the router can cross them.
- **Real boards:** eight 2-layer demo boards of KiCad 10 were stripped and rerouted. All came back
  with every net connected and no shorts or clearance errors in KiCad's DRC (up to 110 nets;
  seconds for most, 3 to 9 minutes for the two hardest). Seven have no new DRC errors at all; the
  fine-pitch USB hub (StickHub) has four solder mask bridges.

## Roadmap

- [x] Confirm KiCad round-trip on real projects
- [x] Per-net-class track widths
- [ ] Per-net-class clearances (now: the strictest one for the whole board)
- [x] Board-edge keepout (polygon outlines, 0.5 mm default) with DRC check
- [ ] Polygon pads and board cutouts
- [ ] Parallel net routing (the search state is already per-thread ready)
- [ ] Larger benchmark boards and published timings

## Contributing

Issues and PRs are very welcome, especially **real `.dsn` files** that route badly. Keep the house
style: integer nanometres, comments that explain *why*, and a test for every fix.

## License

Not decided yet (MIT or Apache-2.0). Until a `LICENSE` file is added, ask before reusing the code.
