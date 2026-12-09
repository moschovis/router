// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file app_window.hpp
// @brief Desktop window of the GUI (Phase 5B): GLFW window + OpenGL 3
//        context + Dear ImGui, rendering GuiState and forwarding actions.
//
// Frame and loop model (immediate-mode GUI)
//   Dear ImGui keeps no widget objects: every frame the whole UI is described
//   again from GuiState, and a widget's return value IS the event ("button
//   clicked this frame", "combo selection changed"). One iteration of run():
//     1. glfwPollEvents()            – OS input → ImGui IO (via the GLFW backend)
//     2. poll_pipeline()             – a finished worker run is applied to GuiState
//     3. ImGui_Impl*_NewFrame(), ImGui::NewFrame()
//     4. draw_*()                    – describe the panels; collect actions
//     5. ImGui::Render(), clear, ImGui_ImplOpenGL3_RenderDrawData()
//     6. glfwSwapBuffers()           – vsync (swap interval 1) paces the loop
//   Actions that change the review table (assign / confirm a footprint)
//   re-map the design, which replaces mapped_design.components. They are
//   therefore recorded while the table is drawn and applied AFTER
//   EndTable(), never while iterating the vector they invalidate.
//
// Ownership and threading
//   AppWindow owns the GuiState and is the only code that touches it (UI
//   thread). RUN starts execute_pipeline(snapshot) through std::async; while
//   it runs every input widget is disabled (BeginDisabled), so the snapshot
//   cannot go stale, and the future is polled once per frame. Closing the
//   window during a run waits for the worker in ~AppWindow (std::future
//   from std::async joins on destruction) — routing cannot be cancelled
//   midway, and no thread is ever left detached.
//
// 1-layer deadlock dialog (Phase 5C)
//   When an applied run reports GuiState::deadlock_pending, the next frame
//   opens the modal "1-Layer Routing Deadlock" (OpenPopup once; the modal
//   then blocks input to everything behind it). Its three buttons start a
//   worker run on GuiState::resolution_inputs(choice): wire jumpers, two
//   copper layers, or an incomplete export; Cancel dismisses it with
//   nothing exported. The Board View shows the deadlocked attempt with its
//   airwires while the dialog is up.
//
// Schematic input: Browse... and drag-and-drop (Phase 6A)
//   Three ways to name the schematic, all ending in GuiState::load_schematic():
//     * typing the path + Enter / "Load / Reload";
//     * [ Browse... ]: open_schematic_file_dialog() (native GetOpenFileNameW
//       on Windows, owned by this window's HWND so it is modal to it); a
//       chosen file replaces the path box and is loaded immediately;
//     * dropping a file on the window: GLFW's drop callback (registered with
//       glfwSetDropCallback, AppWindow reached through the window user
//       pointer) only RECORDS the UTF-8 paths. They are consumed at the top
//       of the next frame (handle_dropped_files()), never inside
//       glfwPollEvents(), so loading — which re-maps the design and replaces
//       vectors the panels iterate — happens between frames. The first
//       ".asc" of the drop is loaded (first_schematic_path()); a drop during
//       a pipeline run is refused with a log line, like the disabled inputs.
//   The ImGui GLFW backend installs its own input callbacks but neither the
//   drop callback nor the user pointer, so nothing is chained or displaced.
//
// Review lock
//   The RUN button is wrapped in BeginDisabled(!state.pipeline_gate().allowed),
//   and the gate is closed while MappedDesign::has_unconfirmed_components():
//   export is impossible until every NeedsReview part has been confirmed or
//   given a footprint in the review table.
//
// Resource management (zero leaks)
//   The constructor acquires, in order: GLFW library, window + GL context,
//   ImGui context, GLFW backend, OpenGL3 backend — recording each success.
//   shutdown() releases exactly what was acquired, in reverse order; it runs
//   from the destructor and from the constructor's failure path, so a
//   half-initialised window (e.g. no OpenGL 3 driver) leaks nothing.
//
// Coordinates
//   Screen space: ImGui pixels, origin top-left, y down; the layout is
//   proportional to the viewport. Board geometry is drawn by BoardCanvas,
//   whose nm (y up) → px (y down) projection is ViewTransform
//   (canvas_view.hpp).
//
// Callers / dependencies
//   src/gui/main_gui.cpp (junior_pcb_gui). Depends on gui/gui_state, Dear
//   ImGui 1.91 (+ imgui_stdlib), its GLFW and OpenGL3 backends, GLFW 3.4.
#pragma once

#include "gui/board_canvas.hpp"
#include "gui/gui_state.hpp"

#include <future>
#include <string>
#include <vector>

struct GLFWwindow;

namespace pcb::gui {

/// @brief The application window. Not copyable or movable (owns a GL context).
class AppWindow {
public:
    /// @brief Window options.
    struct Options {
        int         width = 1400;        ///< initial client width (screen px)
        int         height = 900;        ///< initial client height (screen px)
        std::string title = "Junior Circuits - LTspice to PCB";
        std::string initial_asc;         ///< loaded at start-up if non-empty
    };

    /// @brief Creates the window and initialises ImGui.
    /// @throws std::runtime_error if GLFW, the window / OpenGL 3.0 context or
    ///         an ImGui backend cannot be initialised (nothing is leaked).
    explicit AppWindow(Options options);
    /// @brief Waits for a running pipeline, then releases everything (see header).
    ~AppWindow();
    AppWindow(const AppWindow&) = delete;
    AppWindow& operator=(const AppWindow&) = delete;
    AppWindow(AppWindow&&) = delete;
    AppWindow& operator=(AppWindow&&) = delete;

    /// @brief Runs the frame loop until the window is closed.
    /// @return Process exit code (0). O(frames · UI size).
    int run();

    /// @return The state model (UI thread only).
    [[nodiscard]] GuiState& state() noexcept { return state_; }

private:
    void shutdown() noexcept;
    void draw_frame();
    void draw_schematic_section();
    void draw_board_section();
    void draw_review_table();
    void draw_pipeline_section();
    void draw_log_console();
    void draw_deadlock_dialog();
    void browse_for_schematic();   ///< [ Browse... ]: native dialog → load
    void handle_dropped_files();   ///< consumes dropped_paths_ (start of a frame)
    /// GLFW drop callback: records the paths for handle_dropped_files().
    static void on_drop(GLFWwindow* window, int count, const char** paths);
    void start_pipeline();                       ///< normal run (gate checked)
    void start_pipeline(PipelineInputs inputs);  ///< run on given inputs (deadlock answers)
    void poll_pipeline();

    // Acquired resources (released in reverse order by shutdown()).
    bool        glfw_initialized_ = false;
    GLFWwindow* window_ = nullptr;
    bool        imgui_context_ = false;
    bool        glfw_backend_ = false;
    bool        opengl_backend_ = false;

    GuiState                 state_;
    std::string              path_input_;          ///< text of the schematic path box (UTF-8)
    std::future<PipelineRun> job_;                 ///< valid() while a worker runs
    bool                     autoscroll_log_ = true;
    std::size_t              last_log_size_ = 0;   ///< scroll to bottom when the log grows
    BoardCanvas              canvas_;              ///< "Board View" tab
    std::uint64_t            shown_generation_ = 0;  ///< last result the tab bar reacted to
    std::vector<std::string> dropped_paths_;       ///< UTF-8 paths from on_drop(), pending
};

}  // namespace pcb::gui
