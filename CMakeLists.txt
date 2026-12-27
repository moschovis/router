cmake_minimum_required(VERSION 3.20...3.31)
project(pcb_autorouter
  VERSION 0.1.0
  DESCRIPTION "Grid-based PCB autorouter: Specctra DSN in, SES out"
  LANGUAGES CXX)

# ---------------------------------------------------------------------------
# Options
# ---------------------------------------------------------------------------
option(PCB_BUILD_TESTS          "Build the unit / integration tests"            ON)
option(BUILD_BENCHMARKS         "Build benchmark_test (runs autorouter on boards/sample.dsn)" ON)
option(PCB_SANITIZE             "Build with AddressSanitizer + UBSan (GCC/Clang, not MinGW)" OFF)
option(PCB_WARNINGS_AS_ERRORS   "Treat compiler warnings as errors"              OFF)
# Desktop GUI (Phase 5B). Fetches GLFW 3.4 and Dear ImGui 1.91.5 at configure
# time (pinned by SHA-256). Headless CI: -DPCB_BUILD_GUI=OFF — the GUI logic
# (gui_core) and its test are built either way.
option(PCB_BUILD_GUI            "Build the Dear ImGui desktop GUI (junior_pcb_gui)" ON)

set(CMAKE_CXX_EXTENSIONS OFF)
include(GNUInstallDirs)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
# Δεν χρησιμοποιούμε C++20 modules: χωρίς dependency scanning (CMake ≥ 3.28 το
# ενεργοποιεί για C++20 και προσθέτει ένα βήμα ανά αρχείο).
set(CMAKE_CXX_SCAN_FOR_MODULES OFF)

# Single-config generators (Ninja, Makefiles): Release αν δεν δόθηκε τύπος.
get_property(_multi_config GLOBAL PROPERTY GENERATOR_IS_MULTI_CONFIG)
if(NOT _multi_config AND NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
  set_property(CACHE CMAKE_BUILD_TYPE PROPERTY STRINGS Debug Release RelWithDebInfo MinSizeRel)
endif()

# Standalone executables (Phase 5C): link libgcc, libstdc++ and winpthread
# statically so autorouter.exe / junior_pcb_gui.exe start on a fresh Windows
# machine without the MSYS2 runtime DLLs. Only system DLLs remain (KERNEL32,
# USER32, GDI32, OPENGL32, the UCRT). Default: ON for MinGW Release builds.
if(MINGW AND CMAKE_BUILD_TYPE STREQUAL "Release")
  set(_pcb_static_default ON)
else()
  set(_pcb_static_default OFF)
endif()
option(PCB_STATIC_LINK "Link autorouter and junior_pcb_gui fully static (-static)" ${_pcb_static_default})

# pcb_link_static(<target>): applies PCB_STATIC_LINK to a shipped executable.
function(pcb_link_static target)
  if(PCB_STATIC_LINK)
    target_link_options(${target} PRIVATE "$<${_gcc_like}:-static;-static-libgcc;-static-libstdc++>")
  endif()
endfunction()

# ---------------------------------------------------------------------------
# Compiler flags (interface targets, ανά compiler με generator expressions)
# ---------------------------------------------------------------------------
set(_gcc_like "$<OR:$<CXX_COMPILER_ID:GNU>,$<CXX_COMPILER_ID:Clang>,$<CXX_COMPILER_ID:AppleClang>>")
set(_msvc     "$<CXX_COMPILER_ID:MSVC>")

# Αυστηρά warnings για τον κώδικα της βιβλιοθήκης.
add_library(pcb_warnings INTERFACE)
target_compile_options(pcb_warnings INTERFACE
  $<${_gcc_like}:-Wall -Wextra -Wpedantic -Wconversion>
  $<${_msvc}:/W4 /permissive->
  $<$<BOOL:${PCB_WARNINGS_AS_ERRORS}>:$<${_gcc_like}:-Werror>$<${_msvc}:/WX>>)

# Ελαφρύτερα για τα tests (χωρίς -Wconversion).
add_library(pcb_test_warnings INTERFACE)
target_compile_options(pcb_test_warnings INTERFACE
  $<${_gcc_like}:-Wall -Wextra -Wpedantic>
  $<${_msvc}:/W3 /permissive->)

add_library(pcb_sanitizers INTERFACE)
if(PCB_SANITIZE)
  if(MINGW OR MSVC)
    message(FATAL_ERROR "PCB_SANITIZE needs GCC or Clang on Linux/macOS (ASan is not available with MinGW)")
  endif()
  target_compile_options(pcb_sanitizers INTERFACE -fsanitize=address,undefined -fno-omit-frame-pointer)
  target_link_options(pcb_sanitizers INTERFACE -fsanitize=address,undefined)
endif()

# ---------------------------------------------------------------------------
# Libraries
# ---------------------------------------------------------------------------

# DSN parser + board model + 3D grid.
add_library(pcb_core
  src/dsn/dsn_lexer.cpp
  src/dsn/dsn_parser.cpp
  src/grid/grid3d.cpp
  src/grid/grid_builder.cpp
)
target_include_directories(pcb_core PUBLIC ${PROJECT_SOURCE_DIR}/src)
target_compile_features(pcb_core PUBLIC cxx_std_20)
target_link_libraries(pcb_core PRIVATE pcb_warnings PUBLIC pcb_sanitizers)

# Router: A*, PathFinder (negotiated congestion), clearance, optimizer.
add_library(router_core
  src/router/route.cpp
  src/router/occupancy.cpp
  src/router/astar.cpp
  src/router/pathfinder.cpp
  src/router/optimizer.cpp
  # PlacedBoard -> Board bridge + routing pipeline (Phase 4A).
  src/router/board_bridge.cpp
  # Wire jumpers for single-sided boards (Phase 4B.1).
  src/router/wire_jumper.cpp
  # Independent post-route connectivity + geometric DRC (Phase 6A).
  src/router/drc_checker.cpp
  # Copper ground pour + thermal reliefs (Phase 4C.1).
  src/plane/ground_pour.cpp
  # Fabrication export: RS-274X Gerber + Excellon drill (Phase 4C.2).
  src/export/gerber_writer.cpp
  src/export/drill_writer.cpp
  src/export/silkscreen.cpp
  src/export/fabrication_exporter.cpp
  # Native KiCad .kicad_pcb writer (Phase 5A).
  src/export/kicad_pcb_writer.cpp
  # LTspice .asc -> logical netlist (Phase 1 of the LTspice-to-PCB pipeline).
  src/spice/asc_lexer.cpp
  src/spice/asc_parser.cpp
  src/spice/part_names.cpp
  # THT footprint library + Lab/Fab manufacturing rules (Phase 2A).
  src/footprint/design_rules.cpp
  src/footprint/footprint_db.cpp
  src/footprint/component_mapper.cpp
  # Auto-placer: sizing, legal initial placement (3A), annealing + facade (3B).
  src/placer/placer_types.cpp
  src/placer/board_sizer.cpp
  src/placer/decoupling.cpp
  src/placer/initial_placer.cpp
  src/placer/sa_optimizer.cpp
  src/placer/auto_placer.cpp
)
target_link_libraries(router_core PUBLIC pcb_core PRIVATE pcb_warnings)

# SES export + end-to-end pipeline (κοινό για το CLI και τα tests).
add_library(pipeline_core
  src/export/ses_exporter.cpp
  src/app/pipeline.cpp
)
target_link_libraries(pipeline_core PUBLIC router_core PRIVATE pcb_warnings)

# GUI state model + pipeline controller (Phase 5B). No ImGui / OpenGL: links
# and tests on headless machines.
add_library(gui_core
  src/gui/gui_state.cpp
)
target_link_libraries(gui_core PUBLIC router_core PRIVATE pcb_warnings)

# ---------------------------------------------------------------------------
# Desktop GUI: GLFW + OpenGL 3 + Dear ImGui (optional)
# ---------------------------------------------------------------------------
if(PCB_BUILD_GUI)
  include(FetchContent)
  find_package(OpenGL REQUIRED)

  set(GLFW_BUILD_DOCS     OFF CACHE BOOL "" FORCE)
  set(GLFW_BUILD_TESTS    OFF CACHE BOOL "" FORCE)
  set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
  set(GLFW_INSTALL        OFF CACHE BOOL "" FORCE)
  FetchContent_Declare(glfw
    URL      https://github.com/glfw/glfw/releases/download/3.4/glfw-3.4.zip
    URL_HASH SHA256=b5ec004b2712fd08e8861dc271428f048775200a2df719ccf575143ba749a3e9
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
  # Dear ImGui ships no CMakeLists: MakeAvailable only downloads it.
  FetchContent_Declare(imgui
    URL      https://github.com/ocornut/imgui/archive/refs/tags/v1.91.5.tar.gz
    URL_HASH SHA256=2aa2d169c569368439e5d5667e0796d09ca5cc6432965ce082e516937d7db254
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
  FetchContent_MakeAvailable(glfw imgui)
  # Third-party code: built with its own defaults, warnings off, headers
  # included as SYSTEM so they never trip our -Wconversion.
  if(TARGET glfw)
    target_compile_options(glfw PRIVATE $<${_gcc_like}:-w> $<${_msvc}:/w>)
  endif()

  add_library(imgui_glfw_gl3 STATIC
    ${imgui_SOURCE_DIR}/imgui.cpp
    ${imgui_SOURCE_DIR}/imgui_draw.cpp
    ${imgui_SOURCE_DIR}/imgui_tables.cpp
    ${imgui_SOURCE_DIR}/imgui_widgets.cpp
    ${imgui_SOURCE_DIR}/imgui_demo.cpp
    ${imgui_SOURCE_DIR}/misc/cpp/imgui_stdlib.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_glfw.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_opengl3.cpp)
  target_include_directories(imgui_glfw_gl3 SYSTEM PUBLIC ${imgui_SOURCE_DIR} ${imgui_SOURCE_DIR}/backends)
  target_compile_features(imgui_glfw_gl3 PUBLIC cxx_std_20)
  target_compile_options(imgui_glfw_gl3 PRIVATE $<${_gcc_like}:-w> $<${_msvc}:/w>)
  target_link_libraries(imgui_glfw_gl3 PUBLIC glfw OpenGL::GL)

  add_executable(junior_pcb_gui
    src/gui/main_gui.cpp
    src/gui/app_window.cpp
    src/gui/board_canvas.cpp
    # Native [ Browse... ] dialog (Phase 6A): GetOpenFileNameW on Windows.
    src/gui/file_dialog.cpp)
  target_link_libraries(junior_pcb_gui PRIVATE gui_core imgui_glfw_gl3 pcb_warnings)
  # comdlg32 is a Windows system DLL (import library from the toolchain), so
  # it is compatible with PCB_STATIC_LINK: no MSYS2 runtime DLL is added.
  if(WIN32)
    target_link_libraries(junior_pcb_gui PRIVATE comdlg32)
  endif()
  pcb_link_static(junior_pcb_gui)
  install(TARGETS junior_pcb_gui RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
endif()

# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------
add_executable(autorouter src/main.cpp)
target_link_libraries(autorouter PRIVATE pipeline_core pcb_warnings)
pcb_link_static(autorouter)

install(TARGETS autorouter RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})

# ---------------------------------------------------------------------------
# Tests:  ctest --test-dir build --output-on-failure
# ---------------------------------------------------------------------------
if(PCB_BUILD_TESTS)
  enable_testing()

  # pcb_add_test(<name> <source> <library> [LABELS ...] [ARGS ...])
  function(pcb_add_test name source lib)
    cmake_parse_arguments(T "" "" "LABELS;ARGS" ${ARGN})
    add_executable(${name} ${source})
    target_link_libraries(${name} PRIVATE ${lib} pcb_test_warnings)
    target_include_directories(${name} PRIVATE ${PROJECT_SOURCE_DIR}/tests)
    add_test(NAME ${name} COMMAND ${name} ${T_ARGS})
    set_tests_properties(${name} PROPERTIES LABELS "${T_LABELS}" TIMEOUT 300)
  endfunction()

  pcb_add_test(model_compile_check src/model/model_compile_check.cpp pcb_core     LABELS unit)
  pcb_add_test(dsn_parser_test     tests/dsn_parser_test.cpp         pcb_core     LABELS unit)
  pcb_add_test(grid_test           tests/grid_test.cpp               pipeline_core LABELS unit)
  pcb_add_test(router_test         tests/router_test.cpp             router_core  LABELS unit)
  pcb_add_test(spice_parser_test   tests/spice_parser_test.cpp       router_core  LABELS unit)
  pcb_add_test(footprint_test      tests/footprint_test.cpp          router_core  LABELS unit)
  pcb_add_test(component_mapper_test tests/component_mapper_test.cpp router_core LABELS unit)
  pcb_add_test(placer_test         tests/placer_test.cpp             router_core  LABELS unit)
  pcb_add_test(router_bridge_test  tests/router_bridge_test.cpp      router_core  LABELS integration)
  pcb_add_test(wire_jumper_test    tests/wire_jumper_test.cpp        router_core  LABELS integration)
  pcb_add_test(ground_pour_test    tests/ground_pour_test.cpp        router_core  LABELS integration)
  pcb_add_test(fabrication_export_test tests/fabrication_export_test.cpp router_core LABELS integration)
  pcb_add_test(kicad_export_test   tests/kicad_export_test.cpp       router_core  LABELS integration)
  pcb_add_test(drc_checker_test    tests/drc_checker_test.cpp        router_core  LABELS integration)
  pcb_add_test(smd_opamp_test      tests/smd_opamp_test.cpp          router_core  LABELS integration)
  pcb_add_test(gui_logic_test      tests/gui_logic_test.cpp          gui_core     LABELS integration)
  pcb_add_test(student_circuits_test tests/student_circuits_test.cpp gui_core     LABELS integration)
  pcb_add_test(verified_circuits_test tests/verified_circuits_test.cpp gui_core   LABELS integration)
  pcb_add_test(e2e_test            tests/e2e_test.cpp                pipeline_core LABELS integration)

  # Real-world benchmark: τρέχει το πραγματικό CLI στο sample board και κάνει
  # ανεξάρτητο DRC στο SES. Οι διαδρομές περνούν ως ορίσματα, όχι hardcoded.
  if(BUILD_BENCHMARKS)
    pcb_add_test(benchmark_test tests/benchmark_test.cpp pipeline_core
      LABELS benchmark
      ARGS $<TARGET_FILE:autorouter> ${PROJECT_SOURCE_DIR}/boards/sample.dsn)
    add_dependencies(benchmark_test autorouter)
  endif()
endif()
