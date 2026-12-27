# Contributing

This project turns an LTspice schematic into a routed PCB (through-hole parts,
plus SOIC-8 / SOIC-14 surface-mount op-amps since Phase 6B), fully offline. It is built in phases on the `feature/ltspice-to-pcb` branch:

| Phase | Scope                                   | Location           | Status |
|-------|-----------------------------------------|--------------------|--------|
| 1     | LTspice `.asc` lexer, parser, netlist   | `src/spice/`       | done   |
| 2A    | Lab/Fab design rules, THT footprint DB  | `src/footprint/`   | done   |
| 2B    | Component mapper and review lock        | `src/footprint/`   | done   |
| 3A    | Placer types, board sizer, legal grid placement | `src/placer/` | done |
| 3B    | Simulated annealing optimiser, AutoPlacer facade | `src/placer/` | done |
| 4A    | PlacedBoard-to-router bridge, end-to-end routing | `src/router/board_bridge.*` | done |
| 4B.1  | Jumper infrastructure, M3 drill fix, virtual jumper pathfinding | `src/router/wire_jumper.*` | done |
| 4B.2  | Jumper pad insertion, B.Cu flattening, jumper DRC | `src/router/wire_jumper.*` | done |
| 4C.1  | Ground pour, thermal reliefs, island pruning | `src/plane/ground_pour.*` | done |
| 4C.2  | Fabrication export: RS-274X Gerber, Excellon drill | `src/export/{gerber,drill}_writer.*`, `fabrication_exporter.*` | done |
| 5A    | Native KiCad `.kicad_pcb` writer (KiCad 7/8) | `src/export/kicad_pcb_writer.*` | done |
| 5B    | Dear ImGui GUI: state model, review table, pipeline runner | `src/gui/` | done |
| 5C    | Board canvas, 1-layer deadlock dialog, 2-layer Gerber/drill, static build | `src/gui/`, `src/export/fabrication_exporter.*` | done |
| 6A    | Native file browser, drag-and-drop `.asc`, layer clarity + DRC markers, post-route connectivity/DRC checker, op-amp pin audit | `src/gui/file_dialog.*`, `src/gui/`, `src/router/drc_checker.*`, `src/spice/`, `src/footprint/` | done |
| 6B    | Recursive `.asy` discovery + op-amp name fallback, zero-pin IC guard, SOIC-8/SOIC-14 SMD op-amps (footprints, pinouts, 0.127 mm router grid, single-layer lands in router/DRC/Gerber/drill/KiCad/canvas) | `src/spice/asc_parser.*`, `src/footprint/`, `src/router/board_bridge.*`, `src/router/drc_checker.*`, `src/export/`, `src/gui/` | done |
| 6C    | Student schematics: crash-free review table + "Confirm All Suggested", load errors, more LTspice symbols and part families (555, regulators, optocouplers, comparators, transistors by lead name, generic N-pin ICs), partial multi-unit ICs, decoupling capacitors placed at their IC supply pins, connectors balanced over four edges | `src/gui/`, `src/spice/asc_parser.*`, `src/spice/part_names.*`, `src/footprint/`, `src/placer/decoupling.*`, `src/placer/`, `tests/student_circuits_test.cpp`, `tests/asc_builder.hpp` | done |
| 6D    | Verified circuits: 17 reference circuits checked pad by pad against datasheet tables in the written `.kicad_pcb`, LM386 / AD8221-type / more dual and quad op-amp pinouts; autorouter on real KiCad boards: net classes, keepouts and mounting holes, pads at odd angles | `tests/verified_circuits_test.cpp`, `src/footprint/component_mapper.*`, `src/dsn/`, `src/grid/`, `src/app/pipeline.*`, `src/export/ses_exporter.cpp` | done |
| 6E    | Readable silkscreen: outlines and labels kept off pads, other legend and the board edge, one layout for KiCad and Gerber, IC part numbers instead of package names | `src/export/silkscreen.*`, `src/export/`, `src/footprint/component_mapper.*` | done |

## Quality standard (required for every commit, and for Phases 3 to 6)

A phase or change is **not** ready to commit until all of the following hold.

### 1. Complete Doxygen headers

- **File header** on every `.hpp` and `.cpp`, after the SPDX line, covering:
  - `@file` and `@brief`;
  - the physical or algorithmic problem the file solves;
  - units and coordinate conventions: integer nm (`pcb::Coord`) and y up for
    board space, LTspice units and y down for schematic space, grid cells for
    the router;
  - callers and dependencies: who uses the file and what it includes.
- **`/// @brief`** on every public struct, class, enum and function.
- **`@param`, `@return` and `@throws`** where they are not obvious.
- **Complexity notes** (`O(...)`) on any routine that does more than constant
  work, and memory cost where it matters.
- Data members get a trailing `///<` comment whenever the unit or meaning is
  not obvious from the name.

### 2. Inline explanatory comments

Explain *why*, not *what*. Every non-obvious technique needs a comment at the
point where it is used, for example:

- numeric conventions: rounding direction, `floor_div` / `ceil_div`,
  overflow-safe products;
- geometric transforms and sign conventions (rotation direction, mirror
  order);
- algorithmic tricks: Union-Find, epoch reset, negotiated congestion, cost
  terms;
- manufacturing assumptions: clearance arithmetic, pad growth, pin-1 and
  polarity rules.

Phase-specific topics that must be documented this way:

- **Phase 3 (Auto-Placer):**
  - the placement cost function and its weights;
  - how a placement is legalised onto the 2.54 mm grid;
  - how routing channels are reserved for LabDIY versus FabHouse;
  - how rotation is chosen (0° or 90° only);
  - the rules for anchoring parts to the board perimeter.
- **Phase 4 (Jumpers / Pour):**
  - when a jumper is inserted instead of a via;
  - the pour clearance and thermal-relief geometry, with units;
  - how islands are detected and removed.
- **Phase 5A (KiCad export):**
  - the KiCad S-expression grammar emitted and why (format version, layer
    names and numbers, KiCad 7 / 8 compatibility);
  - the nm (y up) to mm (y down) conversion and how footprint rotation is
    applied to local pad positions.
- **Phase 5B / 5C (Dear ImGui GUI):**
  - the frame and loop model;
  - which state is owned where;
  - how the review lock (`MappedDesign::has_unconfirmed_components`) gates
    export;
  - the threading rules between the UI and the router.
  - the board canvas projection (nm, y up to pixels, y down), ImDrawList
    clipping and what is cached between frames;
  - the 1-layer deadlock dialog: when it opens and what each answer runs.
- **Phase 6A (Browse / drop / DRC):**
  - the native file dialog per platform and the UTF-16 to UTF-8 conversion;
  - why dropped paths are recorded in the GLFW callback and loaded between
    frames;
  - the DRC's physical model (capsules, layer masks, which features bridge
    layers), the clearance arithmetic and its rounding tolerance;
  - the Union-Find connectivity rule and how an unconnected pin is decided;
  - op-amp pins bound by role (In+ 3, In- 2, V- 4, OUT 6, V+ 7 on DIP-8),
    never by SPICE order.
- **Phase 6B (`.asy` discovery / SMD):**
  - the symbol discovery order (explicit paths, the schematic's folder
    tree, built-ins, installed LTspice libraries, op-amp name fallback), the
    recursion bounds, and why built-ins come before the installed library;
  - the zero-pin IC guard in the mapper and the floating-IC check in the DRC;
  - how op-amp package capacity is decided (part number or unit count) and
    the shared DIP / SOIC pinouts (single, dual, quad);
  - the SMD land model: `MountType::SMD`, `width_nm` × `height_nm`, drill 0,
    width/height swap at 90° / 270°, no pad growth from `min_pad_diameter`;
  - the mount layer (F.Cu on 2 layers, B.Cu on 1) in the bridge, DRC,
    Gerber, KiCad writer and canvas, and why a land never bridges layers;
  - the 0.127 mm router grid and the access-node clearance arithmetic for
    1.27 mm pitch lands; the LabDIY + SMD warning.
- **Phase 6C (Student schematics / decoupling):**
  - review-table actions are collected while the table is drawn and applied
    after `ImGui::EndTable()`; every `GuiState` action copies what it needs
    from `mapped_design` before `remap()` replaces it;
  - what a failed or different schematic load resets (`reset_results()`);
  - where each built-in symbol's pin coordinates come from (the `.asy` files
    of LTspice 24). In `pnp.asy` / `pmos.asy` the collector / drain is at the
    top; students mirror the symbol, so the table must not be "corrected";
  - pinouts by role name per part family and package, and the fallback order
    for unknown ICs: numeric pin names, `SpiceOrder`, pin position;
  - when an open supply pin of a second unit is ignored;
  - the supply net and supply pin rules, the pairing order, and the proximity
    cost `w·d + 4w·max(0, d − 12.7 mm)` with its extra annealing moves;
  - `balance_edges()`, shared by `BoardSizer` and `InitialPlacer`.
- **Phase 6D (Verified circuits / KiCad boards):**
  - expected pad tables are written by hand from the datasheet, which is cited
    with its pin names; never copy them from the mapper's output;
  - the written `.kicad_pcb` is checked without the project's own DRC code;
  - how net classes become per-net widths plus one strictest clearance, the
    order of the fallback attempts, and the warning when a class does not fit;
  - which keepouts are bans, and why a placement area is not;
  - when a pad uses its convex hull instead of its bounding box, and which node
    a crowded SMD pad is entered at;
  - what KiCad's DSN does not contain (copper text, copper graphics).
- **Phase 6E (Silkscreen):**
  - the order in which items claim room (pads, wires, outlines, dots,
    references, values) and why references come first;
  - what happens to a label without room (F.Fab in KiCad, not in the Gerber);
  - why vias are not obstacles (tented).
- **Clean KiCad DRC (ground pour, junctions):**
  - why a GND pad with fewer than two spokes is joined solidly, and how the
    `.kicad_pcb` keeps that after a zone refill;
  - why segments are cut at branches of their net.

### 3. Zero warnings, all tests passing

The project builds with `-Wall -Wextra -Wpedantic` (or the equivalent flags).
Before committing:

```bash
export PATH="/c/msys64/ucrt64/bin:$PATH"   # Windows / Git Bash: MSYS2 UCRT64 toolchain first
cmake -S . -B build -G Ninja               # first time: also fetches GLFW + Dear ImGui (pinned)
cmake --build build                        # must print no warnings
ctest --test-dir build --output-on-failure # every test must pass
```

New behaviour requires new tests under `tests/`, registered in
`CMakeLists.txt`.

The desktop GUI (`junior_pcb_gui`) is built by default and downloads GLFW 3.4
and Dear ImGui 1.91.5 at configure time (pinned by SHA-256). On headless or
offline machines configure with `-DPCB_BUILD_GUI=OFF`: the GUI logic
(`gui_core`) and `gui_logic_test` are still built and tested.

`PCB_STATIC_LINK` (default ON for MinGW Release builds) links `autorouter`
and `junior_pcb_gui` with `-static -static-libgcc -static-libstdc++`, so the
executables need no MSYS2 runtime DLLs. Check with
`objdump -p build/junior_pcb_gui.exe | grep "DLL Name"`: only Windows system
DLLs may remain (`comdlg32.dll`, used by the Phase 6A file dialog, is one).

### 4. Documentation-only changes

A change that only touches comments must not alter code. To verify this,
compare comment-stripped sources before and after the change:

```bash
g++ -fpreprocessed -dD -E -P file.cpp
```

The outputs must be identical once whitespace is normalised.

## Git workflow

- Work on `feature/ltspice-to-pcb`. Never commit to or push `main` directly.
- Use Conventional Commit messages, such as `feat(footprint): ...` or
  `perf(router): ...`.
- Do not commit build outputs (`build/`) or generated board files.
