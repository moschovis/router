cmake_minimum_required(VERSION 3.20)
project(pcb_autorouter LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(PCB_SANITIZE "Build with ASan/UBSan (spec §5)" OFF)

set(PCB_WARNINGS -Wall -Wextra -Wpedantic -Wconversion)

add_library(pcb_core
  src/dsn/dsn_lexer.cpp
  src/dsn/dsn_parser.cpp
  src/grid/grid3d.cpp
  src/grid/grid_builder.cpp
)
target_include_directories(pcb_core PUBLIC src)
target_compile_options(pcb_core PRIVATE ${PCB_WARNINGS})
if(PCB_SANITIZE)
  target_compile_options(pcb_core PUBLIC -fsanitize=address,undefined -fno-omit-frame-pointer)
  target_link_options(pcb_core PUBLIC -fsanitize=address,undefined)
endif()

# Router core: A* + PathFinder (negotiated congestion) + clearance + optimizer.
add_library(router_core
  src/router/route.cpp
  src/router/occupancy.cpp
  src/router/astar.cpp
  src/router/pathfinder.cpp
  src/router/optimizer.cpp
)
target_link_libraries(router_core PUBLIC pcb_core)
target_compile_options(router_core PRIVATE ${PCB_WARNINGS})

# SES export + end-to-end pipeline (κοινό για το CLI και το e2e test).
add_library(pipeline_core
  src/export/ses_exporter.cpp
  src/app/pipeline.cpp
)
target_link_libraries(pipeline_core PUBLIC router_core)
target_compile_options(pipeline_core PRIVATE ${PCB_WARNINGS})

# CLI: autorouter <input.dsn> -o <output.ses> [--grid-res MM] [--max-iters N]
add_executable(autorouter src/main.cpp)
target_link_libraries(autorouter PRIVATE pipeline_core)
target_compile_options(autorouter PRIVATE ${PCB_WARNINGS})

enable_testing()

add_executable(model_compile_check src/model/model_compile_check.cpp)
target_link_libraries(model_compile_check PRIVATE pcb_core)
target_compile_options(model_compile_check PRIVATE -Wall -Wextra -Wpedantic)
add_test(NAME model_compile_check COMMAND model_compile_check)

foreach(t dsn_parser_test grid_test)
  add_executable(${t} tests/${t}.cpp)
  target_link_libraries(${t} PRIVATE pcb_core)
  target_compile_options(${t} PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME ${t} COMMAND ${t})
endforeach()

add_executable(router_test tests/router_test.cpp)
target_link_libraries(router_test PRIVATE router_core)
target_compile_options(router_test PRIVATE -Wall -Wextra -Wpedantic)
add_test(NAME router_test COMMAND router_test)

add_executable(e2e_test tests/e2e_test.cpp)
target_link_libraries(e2e_test PRIVATE pipeline_core)
target_compile_options(e2e_test PRIVATE -Wall -Wextra -Wpedantic)
add_test(NAME e2e_test COMMAND e2e_test)

# Real-world benchmark: τρέχει το CLI στο boards/sample.dsn και κάνει DRC στο SES.
add_executable(benchmark_test tests/benchmark_test.cpp)
target_link_libraries(benchmark_test PRIVATE pipeline_core)
target_compile_options(benchmark_test PRIVATE -Wall -Wextra -Wpedantic)
target_compile_definitions(benchmark_test PRIVATE
  AUTOROUTER_EXE="$<TARGET_FILE:autorouter>"
  SAMPLE_DSN="${CMAKE_CURRENT_SOURCE_DIR}/boards/sample.dsn"
)
add_dependencies(benchmark_test autorouter)
add_test(NAME benchmark_test COMMAND benchmark_test)
