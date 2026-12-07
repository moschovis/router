cmake_minimum_required(VERSION 3.20)
project(pcb_autorouter LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(PCB_SANITIZE "Build with ASan/UBSan (spec §5)" OFF)

add_library(pcb_core
  src/dsn/dsn_lexer.cpp
  src/dsn/dsn_parser.cpp
  src/grid/grid3d.cpp
  src/grid/grid_builder.cpp
)
target_include_directories(pcb_core PUBLIC src)
target_compile_options(pcb_core PRIVATE -Wall -Wextra -Wpedantic -Wconversion)
if(PCB_SANITIZE)
  target_compile_options(pcb_core PUBLIC -fsanitize=address,undefined -fno-omit-frame-pointer)
  target_link_options(pcb_core PUBLIC -fsanitize=address,undefined)
endif()

enable_testing()
foreach(t model_compile_check dsn_parser_test grid_test)
  add_executable(${t} tests/${t}.cpp)
  target_link_libraries(${t} PRIVATE pcb_core)
  target_compile_options(${t} PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME ${t} COMMAND ${t})
endforeach()
