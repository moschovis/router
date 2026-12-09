// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file main_gui.cpp
// @brief Entry point of junior_pcb_gui (Phase 5B): `junior_pcb_gui [file.asc]`
//        opens the desktop window, optionally with a schematic preloaded.
//        Phase 6A: schematics can also be chosen with [ Browse... ] or
//        dropped on the window; AppWindow registers the GLFW drop callback
//        itself, because it owns the GLFWwindow and the state it loads into.
//
// Callers / dependencies: the OS. Depends on gui/app_window. Returns 1 if the
// window cannot be created (no display / no OpenGL 3.0 driver).
#include "gui/app_window.hpp"

#include <cstdio>
#include <exception>

int main(int argc, char** argv) {
    try {
        pcb::gui::AppWindow::Options options;
        if (argc > 1) options.initial_asc = argv[1];
        pcb::gui::AppWindow window{options};
        return window.run();
    } catch (const std::exception& e) {
        std::fprintf(stderr, "junior_pcb_gui: %s\n", e.what());
        return 1;
    }
}
