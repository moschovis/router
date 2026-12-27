// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file app_window.cpp
// @brief Dear ImGui panels of the desktop GUI and the GLFW / OpenGL frame
//        loop (see app_window.hpp for the loop model, threading and
//        resource ownership). Screen units: ImGui pixels, y down.
#include "gui/app_window.hpp"

#include "footprint/footprint_db.hpp"
#include "gui/file_dialog.hpp"

#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>
#include <misc/cpp/imgui_stdlib.h>

#include <GLFW/glfw3.h>  // after ImGui; includes the system <GL/gl.h> for glClear / glViewport
#ifdef _WIN32
// glfwGetWin32Window(): owner HWND of the file dialog. glfw3native.h pulls in
// <windows.h>: keep its min / max macros away from std::min / std::max.
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#define GLFW_EXPOSE_NATIVE_WIN32
#include <GLFW/glfw3native.h>
#endif

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

namespace pcb::gui {

namespace {

const ImVec4 kGreen{0.30f, 0.80f, 0.35f, 1.0f};
const ImVec4 kOrange{1.00f, 0.60f, 0.10f, 1.0f};
const ImVec4 kRed{1.00f, 0.35f, 0.30f, 1.0f};
const ImVec4 kDim{0.65f, 0.65f, 0.65f, 1.0f};

void glfw_error(int code, const char* text) { std::fprintf(stderr, "GLFW error %d: %s\n", code, text); }

/// Section heading: bold-looking separator text.
void heading(const char* text) {
    ImGui::Spacing();
    ImGui::SeparatorText(text);
}

/// One deferred review-table action (applied after EndTable, see header).
struct TableAction {
    enum class Kind { Assign, Confirm, ConfirmAll, Clear } kind = Kind::Assign;
    std::string ref;
    std::string footprint_id;
};

}  // namespace

// ---------------------------------------------------------------------------
// Lifetime
// ---------------------------------------------------------------------------

AppWindow::AppWindow(Options options) {
    try {
        glfwSetErrorCallback(glfw_error);
        if (glfwInit() == GLFW_FALSE) throw std::runtime_error("glfwInit failed");
        glfw_initialized_ = true;

        // OpenGL 3.0 + GLSL 130: the lowest profile the ImGui OpenGL3
        // backend supports, available on every desktop driver since ~2008.
        glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
        glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 0);
        window_ = glfwCreateWindow(options.width, options.height, options.title.c_str(), nullptr, nullptr);
        if (window_ == nullptr) throw std::runtime_error("cannot create a window with an OpenGL 3.0 context");
        glfwMakeContextCurrent(window_);
        glfwSwapInterval(1);  // vsync: paces the loop, no busy spinning
        // Drag-and-drop: on_drop() finds this object through the user pointer.
        glfwSetWindowUserPointer(window_, this);
        glfwSetDropCallback(window_, &AppWindow::on_drop);

        IMGUI_CHECKVERSION();
        ImGui::CreateContext();
        imgui_context_ = true;
        ImGuiIO& io = ImGui::GetIO();
        io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
        io.IniFilename = nullptr;  // no imgui.ini next to the executable: the layout is fixed
        ImGui::StyleColorsDark();

        if (!ImGui_ImplGlfw_InitForOpenGL(window_, true)) throw std::runtime_error("ImGui GLFW backend init failed");
        glfw_backend_ = true;
        if (!ImGui_ImplOpenGL3_Init("#version 130")) throw std::runtime_error("ImGui OpenGL3 backend init failed");
        opengl_backend_ = true;
    } catch (...) {
        shutdown();  // release whatever was acquired, then report
        throw;
    }

    path_input_ = options.initial_asc;
    if (!path_input_.empty()) state_.load_schematic(path_input_);
    else
        state_.log(has_native_file_dialog()
                       ? "Ready. Browse for an LTspice .asc schematic, drop one on the window, or type its path."
                       : "Ready. Drop an LTspice .asc schematic on the window, or type its path and press Load.");
}

AppWindow::~AppWindow() {
    if (job_.valid()) job_.wait();  // never abandon the worker (it owns no GuiState, but must finish)
    shutdown();
}

void AppWindow::shutdown() noexcept {
    if (window_ != nullptr) {
        glfwSetDropCallback(window_, nullptr);  // no callback may reach a dying AppWindow
        glfwSetWindowUserPointer(window_, nullptr);
    }
    if (opengl_backend_) ImGui_ImplOpenGL3_Shutdown();
    if (glfw_backend_) ImGui_ImplGlfw_Shutdown();
    if (imgui_context_) ImGui::DestroyContext();
    if (window_ != nullptr) glfwDestroyWindow(window_);
    if (glfw_initialized_) glfwTerminate();
    opengl_backend_ = glfw_backend_ = imgui_context_ = glfw_initialized_ = false;
    window_ = nullptr;
}

int AppWindow::run() {
    while (glfwWindowShouldClose(window_) == GLFW_FALSE) {
        glfwPollEvents();
        if (glfwGetWindowAttrib(window_, GLFW_ICONIFIED) != 0) {
            // Minimised: nothing to draw; keep polling the worker cheaply.
            poll_pipeline();
            glfwWaitEventsTimeout(0.1);
            continue;
        }
        poll_pipeline();
        handle_dropped_files();  // between frames: may reload and re-map

        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();
        draw_frame();
        ImGui::Render();

        int w = 0, h = 0;
        glfwGetFramebufferSize(window_, &w, &h);
        glViewport(0, 0, w, h);
        glClearColor(0.10f, 0.11f, 0.12f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT);
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        glfwSwapBuffers(window_);
    }
    return 0;
}

// ---------------------------------------------------------------------------
// Pipeline worker
// ---------------------------------------------------------------------------

void AppWindow::start_pipeline() {
    if (job_.valid() || !state_.pipeline_gate().allowed) return;
    start_pipeline(state_.snapshot());
}

void AppWindow::start_pipeline(PipelineInputs inputs) {
    if (job_.valid()) return;
    state_.log("Pipeline queued on a worker thread...");
    // The lambda owns its copy of the inputs: the worker never sees GuiState.
    job_ = std::async(std::launch::async, [in = std::move(inputs)] { return execute_pipeline(in); });
}

void AppWindow::poll_pipeline() {
    if (!job_.valid() || job_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) return;
    try {
        state_.apply(job_.get());  // get() invalidates job_: the UI unlocks next frame
    } catch (const std::exception& e) {  // execute_pipeline never throws, but std::async may (bad_alloc)
        state_.last_error_message = e.what();
        state_.log(std::string{"ERROR: "} + e.what());
    }
}

// ---------------------------------------------------------------------------
// Schematic input: Browse... and drag-and-drop
// ---------------------------------------------------------------------------

void AppWindow::on_drop(GLFWwindow* window, int count, const char** paths) {
    // Called from inside glfwPollEvents(): only record (see header).
    auto* self = static_cast<AppWindow*>(glfwGetWindowUserPointer(window));
    if (self == nullptr || paths == nullptr) return;
    for (int i = 0; i < count; ++i)
        if (paths[i] != nullptr) self->dropped_paths_.emplace_back(paths[i]);  // GLFW hands UTF-8
}

void AppWindow::handle_dropped_files() {
    if (dropped_paths_.empty()) return;
    std::vector<std::string> paths;
    paths.swap(dropped_paths_);
    if (job_.valid()) {
        state_.log("WARNING: drop ignored: the pipeline is running");
        return;
    }
    const std::optional<std::string> asc = first_schematic_path(paths);
    if (!asc) {
        state_.log("WARNING: drop ignored: no .asc schematic among " + std::to_string(paths.size()) + " file(s) (" +
                   paths.front() + (paths.size() > 1 ? ", ..." : "") + ")");
        return;
    }
    path_input_ = *asc;
    state_.log("Dropped " + *asc);
    state_.load_schematic(path_input_);
}

void AppWindow::browse_for_schematic() {
    void* owner = nullptr;
#ifdef _WIN32
    owner = glfwGetWin32Window(window_);
#endif
    if (const std::optional<std::string> path = open_schematic_file_dialog(owner)) {
        path_input_ = *path;
        state_.load_schematic(path_input_);
    }
    // The modal dialog swallowed the button / key releases: clear ImGui's
    // input state so nothing stays "held" when the frame loop resumes.
    ImGui::GetIO().ClearInputKeys();
    ImGui::GetIO().ClearEventsQueue();
}

// ---------------------------------------------------------------------------
// Panels
// ---------------------------------------------------------------------------

void AppWindow::draw_frame() {
    const ImGuiViewport* vp = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(vp->WorkPos);
    ImGui::SetNextWindowSize(vp->WorkSize);
    ImGui::Begin("Junior Circuits", nullptr,
                 ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings |
                     ImGuiWindowFlags_NoBringToFrontOnFocus);

    // Left column: input, settings, run. Right column: review table over the log.
    const float left_w = std::floor(std::max(380.0f, vp->WorkSize.x * 0.32f));
    ImGui::BeginChild("left", ImVec2(left_w, 0), ImGuiChildFlags_Borders);
    const bool running = job_.valid();
    ImGui::BeginDisabled(running);  // inputs are frozen while the worker uses their snapshot
    draw_schematic_section();
    draw_board_section();
    ImGui::EndDisabled();
    draw_pipeline_section();
    ImGui::EndChild();

    ImGui::SameLine();
    ImGui::BeginChild("right", ImVec2(0, 0));
    const float table_h = std::floor(ImGui::GetContentRegionAvail().y * 0.58f);
    ImGui::BeginChild("review", ImVec2(0, table_h), ImGuiChildFlags_Borders);
    // A new result switches to the board once; afterwards the user's tab
    // choice is kept (SetSelected only on that one frame).
    const bool new_board = state_.result_generation != shown_generation_ && state_.placed_board.width_nm > 0;
    shown_generation_ = state_.result_generation;
    if (ImGui::BeginTabBar("views")) {
        if (ImGui::BeginTabItem("Component Review")) {
            ImGui::BeginDisabled(running);
            draw_review_table();
            ImGui::EndDisabled();
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Board View", nullptr, new_board ? ImGuiTabItemFlags_SetSelected : 0)) {
            canvas_.draw(state_);
            ImGui::EndTabItem();
        }
        ImGui::EndTabBar();
    }
    ImGui::EndChild();
    ImGui::BeginChild("console", ImVec2(0, 0), ImGuiChildFlags_Borders);
    draw_log_console();
    ImGui::EndChild();
    ImGui::EndChild();

    draw_deadlock_dialog();
    ImGui::End();
}

void AppWindow::draw_deadlock_dialog() {
    static constexpr const char* kTitle = "1-Layer Routing Deadlock";
    // Opened once per deadlock result: OpenPopup on the frame the flag is
    // first seen, then BeginPopupModal keeps it up until an answer closes it.
    if (state_.deadlock_pending && !job_.valid() && !ImGui::IsPopupOpen(kTitle)) ImGui::OpenPopup(kTitle);
    ImGui::SetNextWindowSize(ImVec2(620.0f, 0.0f), ImGuiCond_Appearing);
    if (!ImGui::BeginPopupModal(kTitle, nullptr, ImGuiWindowFlags_NoSavedSettings)) return;

    ImGui::PushTextWrapPos(0.0f);
    ImGui::TextUnformatted(
        "A single copper layer is planar: tracks cannot cross. When the pins of two nets interleave around "
        "each other, one of them has no path on B.Cu alone, however the tracks are arranged.");
    ImGui::Spacing();
    ImGui::TextColored(kOrange, "%zu net(s) could not be routed: ", state_.unrouted_nets.size());
    ImGui::SameLine(0.0f, 0.0f);
    std::string nets;
    for (std::size_t i = 0; i < state_.unrouted_nets.size(); ++i) nets += (i ? ", " : "") + state_.unrouted_nets[i];
    ImGui::TextUnformatted(nets.c_str());
    ImGui::Spacing();
    ImGui::TextColored(kDim, "The green airwires in the Board View show the missing connections.");
    ImGui::PopTextWrapPos();
    ImGui::Separator();

    const ImVec2 wide{-FLT_MIN, 34.0f};
    std::optional<DeadlockResolution> choice;
    if (ImGui::Button("[ Add Wire Jumpers (Recommended for Lab) ]", wide)) choice = DeadlockResolution::AddWireJumpers;
    ImGui::TextColored(kDim, "  Bridges crossings with straight top-side wire links on the 2.54 mm grid; stays single-sided.");
    if (ImGui::Button("[ Convert to 2 Copper Layers ]", wide)) choice = DeadlockResolution::ConvertToTwoLayers;
    ImGui::TextColored(kDim, "  Re-routes on F.Cu + B.Cu with vias (needs a double-sided board or a fab house).");
    if (ImGui::Button("[ Export Incomplete ]", wide)) choice = DeadlockResolution::ExportIncomplete;
    ImGui::TextColored(kDim, "  Keeps the routed tracks; the rest stay airwires in the .kicad_pcb. No Gerbers.");
    ImGui::Spacing();
    if (ImGui::SmallButton("Cancel")) {
        state_.dismiss_deadlock();
        ImGui::CloseCurrentPopup();
    }
    if (choice) {
        start_pipeline(state_.resolution_inputs(*choice));  // clears deadlock_pending
        ImGui::CloseCurrentPopup();
    }
    ImGui::EndPopup();
}

void AppWindow::draw_schematic_section() {
    heading("Schematic Input");
    // Path box, then [ Browse... ] and [ Load / Reload ] on the same row; the
    // box takes what the two buttons leave.
    const ImGuiStyle& st = ImGui::GetStyle();
    const bool native = has_native_file_dialog();
    const float buttons_w = ImGui::CalcTextSize("Load / Reload").x + st.FramePadding.x * 2.0f +
                            (native ? ImGui::CalcTextSize("Browse...").x + st.FramePadding.x * 2.0f + st.ItemSpacing.x
                                    : 0.0f);
    ImGui::SetNextItemWidth(-(buttons_w + st.ItemSpacing.x));
    const bool enter = ImGui::InputTextWithHint("##asc", "C:/path/to/circuit.asc  (or drop a file here)", &path_input_,
                                                ImGuiInputTextFlags_EnterReturnsTrue);
    bool browse = false;
    if (native) {
        ImGui::SameLine();
        browse = ImGui::Button("Browse...");
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("Choose an LTspice .asc schematic");
    }
    ImGui::SameLine();
    if ((ImGui::Button("Load / Reload") || enter) && !path_input_.empty()) state_.load_schematic(path_input_);
    if (browse) browse_for_schematic();  // after the row: the dialog blocks until closed

    if (state_.schematic_loaded) {
        const spice::CircuitGraph& g = state_.circuit;
        ImGui::Text("Components: %zu   Nets: %zu   External ports: %zu", g.components.size(), g.nets.size(),
                    g.external_ports.size());
        if (!g.warnings.empty()) ImGui::TextColored(kOrange, "Parser warnings: %zu (see log)", g.warnings.size());
    } else {
        ImGui::TextColored(kDim, "No schematic loaded.");
    }
}

void AppWindow::draw_board_section() {
    GuiState& s = state_;
    bool changed = false;

    heading("Board & Layers");
    changed |= ImGui::RadioButton("1-Layer (Bottom Cu only)", &s.layer_count, 1);
    changed |= ImGui::RadioButton("2-Layer (Top/Bottom Cu)", &s.layer_count, 2);
    if (s.layer_count == 1) ImGui::TextColored(kDim, "  Crossings become top-side wire jumpers.");

    ImGui::Spacing();
    int preset = s.rule_preset == footprint::RulePreset::LabDIY ? 0 : 1;
    changed |= ImGui::RadioButton("Lab DIY (0.80mm track, 0.40mm clearance)", &preset, 0);
    changed |= ImGui::RadioButton("Fab House (0.25mm track, 0.20mm clearance)", &preset, 1);
    s.rule_preset = preset == 0 ? footprint::RulePreset::LabDIY : footprint::RulePreset::FabHouse;

    ImGui::Spacing();
    changed |= ImGui::Checkbox("Add 4x M3 Corner Mounting Holes (3.2mm drill)", &s.enable_mounting_holes);

    ImGui::Spacing();
    int sizing = s.auto_board_size ? 0 : 1;
    changed |= ImGui::RadioButton("Auto-Calculate", &sizing, 0);
    ImGui::SameLine();
    changed |= ImGui::RadioButton("Custom", &sizing, 1);
    s.auto_board_size = sizing == 0;
    if (s.auto_board_size) {
        if (s.suggested_width_mm > 0.0f)
            ImGui::Text("Suggested: %.2f x %.2f mm", static_cast<double>(s.suggested_width_mm),
                        static_cast<double>(s.suggested_height_mm));
        else
            ImGui::TextColored(kDim, "Suggested: (load a schematic with all footprints resolved)");
    } else {
        // Edited in mm; snapped to the 2.54 mm grid (and ≥ 30.48 mm) when the
        // edit ends, so the displayed value is exactly what the placer uses.
        ImGui::SetNextItemWidth(160.0f);
        ImGui::InputFloat("Width (mm)", &s.custom_width_mm, 2.54f, 25.4f, "%.2f");
        bool snap = ImGui::IsItemDeactivatedAfterEdit();
        ImGui::SetNextItemWidth(160.0f);
        ImGui::InputFloat("Height (mm)", &s.custom_height_mm, 2.54f, 25.4f, "%.2f");
        snap |= ImGui::IsItemDeactivatedAfterEdit();
        if (snap) s.snap_custom_size();
        ImGui::TextColored(kDim, "Snapped up to 2.54 mm steps, minimum 30.48 mm.");
    }
    if (changed) s.refresh_suggested_size();
}

void AppWindow::draw_review_table() {
    GuiState& s = state_;
    heading("Component Review");
    if (!s.schematic_loaded) {
        ImGui::TextColored(kDim, "Load a schematic to review its footprints.");
        return;
    }
    if (const std::size_t n = s.unconfirmed_count(); n > 0) {
        ImGui::TextColored(kOrange, "!! %zu component(s) need review: assign or confirm a footprint before "
                                    "generating the PCB.", n);
    } else {
        ImGui::TextColored(kGreen, "All components confirmed.");
    }

    std::optional<TableAction> action;
    const std::size_t confirmable = s.confirmable_count();
    ImGui::BeginDisabled(confirmable == 0);
    if (ImGui::Button("Confirm All Suggested")) action = TableAction{TableAction::Kind::ConfirmAll, {}, {}};
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
        ImGui::SetTooltip("Accept the suggested footprint of %zu component(s). Parts without a suggestion "
                          "stay in review.", confirmable);

    const ImGuiTableFlags flags = ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_Resizable |
                                  ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingStretchProp;
    if (ImGui::BeginTable("ComponentReview", 5, flags)) {
        ImGui::TableSetupScrollFreeze(0, 1);
        ImGui::TableSetupColumn("Ref", ImGuiTableColumnFlags_WidthStretch, 0.6f);
        ImGui::TableSetupColumn("Symbol", ImGuiTableColumnFlags_WidthStretch, 1.0f);
        ImGui::TableSetupColumn("Value", ImGuiTableColumnFlags_WidthStretch, 0.8f);
        ImGui::TableSetupColumn("Assigned Footprint", ImGuiTableColumnFlags_WidthStretch, 2.0f);
        ImGui::TableSetupColumn("Status", ImGuiTableColumnFlags_WidthStretch, 1.4f);
        ImGui::TableHeadersRow();

        // Read-only while the table is open: nothing in this loop may call a
        // GuiState action, because each one replaces mapped_design.
        for (const footprint::MappedComponent& c : s.mapped_design.components) {
            // Designators are unique (the parser renames duplicates), so a row
            // keeps its identity, and an open combo box, when rows move.
            ImGui::PushID(c.ref.c_str());
            ImGui::TableNextRow();
            ImGui::TableNextColumn();
            ImGui::TextUnformatted(c.ref.c_str());
            ImGui::TableNextColumn();
            if (c.is_generated_io_header) ImGui::TextColored(kDim, "(I/O header)");
            else ImGui::TextUnformatted(c.symbol.c_str());
            ImGui::TableNextColumn();
            ImGui::TextUnformatted(c.value.c_str());

            ImGui::TableNextColumn();
            const char* preview = c.footprint_id.empty() ? "(none)" : c.footprint_id.c_str();
            if (c.is_generated_io_header) {
                ImGui::TextUnformatted(preview);  // synthesized from the netlist: not overridable
            } else {
                ImGui::SetNextItemWidth(-FLT_MIN);
                if (ImGui::BeginCombo("##fp", preview, ImGuiComboFlags_HeightLarge)) {
                    for (const std::string& id : s.available_footprints) {
                        const bool selected = id == c.footprint_id;
                        if (ImGui::Selectable(id.c_str(), selected))
                            action = TableAction{TableAction::Kind::Assign, c.ref, id};
                        if (selected) ImGui::SetItemDefaultFocus();
                        if (ImGui::IsItemHovered())
                            if (const footprint::FootprintDef* f = footprint::find_footprint(id))
                                ImGui::SetTooltip("%s  (%zu pads)", f->kicad_name.c_str(), f->pads.size());
                    }
                    ImGui::EndCombo();
                }
            }

            ImGui::TableNextColumn();
            if (c.confidence == spice::FootprintConfidence::AutoMatched) {
                ImGui::TextColored(kGreen, c.is_confirmed_by_override ? "OK (confirmed)" : "OK");
            } else {
                ImGui::TextColored(kOrange, "Needs Review");
                if (!c.is_generated_io_header) {
                    const bool can = s.can_confirm(c);
                    ImGui::SameLine();
                    ImGui::BeginDisabled(!can);
                    if (ImGui::SmallButton("Confirm")) action = TableAction{TableAction::Kind::Confirm, c.ref, {}};
                    ImGui::EndDisabled();
                    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
                        if (can) ImGui::SetTooltip("Accept the suggested %s", c.footprint_id.c_str());
                        else if (!GuiState::has_valid_suggestion(c))
                            ImGui::SetTooltip("No footprint suggested: choose one from the list first");
                        else ImGui::SetTooltip("%s does not fit this part (see the log): choose another footprint",
                                               c.footprint_id.c_str());
                    }
                }
            }
            if (s.overrides.contains(c.ref)) {
                ImGui::SameLine();
                if (ImGui::SmallButton("Reset")) action = TableAction{TableAction::Kind::Clear, c.ref, {}};
            }
            ImGui::PopID();
        }
        ImGui::EndTable();
    }

    // Applied after EndTable(): each action re-maps, which replaces the vector
    // the loop above iterates. `action` owns its strings for the same reason.
    if (action) {
        switch (action->kind) {
            case TableAction::Kind::Assign: s.assign_footprint(action->ref, action->footprint_id); break;
            case TableAction::Kind::Confirm: s.confirm_component(action->ref); break;
            case TableAction::Kind::ConfirmAll: s.confirm_all_suggested(); break;
            case TableAction::Kind::Clear: s.clear_override(action->ref); break;
        }
    }
}

void AppWindow::draw_pipeline_section() {
    GuiState& s = state_;
    heading("Pipeline");
    const PipelineGate gate = s.pipeline_gate();
    const bool running = job_.valid();

    ImGui::BeginDisabled(!gate.allowed || running);
    if (ImGui::Button("[ RUN FULL PIPELINE ]", ImVec2(-FLT_MIN, 42.0f))) start_pipeline();
    ImGui::EndDisabled();

    if (running) {
        static constexpr const char* kSpin = "|/-\\";
        const auto frame = static_cast<std::size_t>(ImGui::GetTime() * 8.0) % 4;
        ImGui::Text("%c Running: map, place, route, pour, export...", kSpin[frame]);
    } else if (!gate.allowed) {
        ImGui::PushTextWrapPos(0.0f);
        ImGui::TextColored(gate.reason == PipelineBlock::NoSchematic ? kDim : kOrange, "%s", gate.message.c_str());
        ImGui::PopTextWrapPos();
    }
    if (!s.last_error_message.empty()) {
        ImGui::PushTextWrapPos(0.0f);
        ImGui::TextColored(kRed, "%s", s.last_error_message.c_str());
        ImGui::PopTextWrapPos();
    }

    if (!s.pipeline_executed) return;
    heading("Results");
    const placer::PlacedBoard& pb = s.placed_board;
    ImGui::Text("Board: %.2f x %.2f mm, %zu parts", static_cast<double>(pb.width_nm) / 1e6,
                static_cast<double>(pb.height_nm) / 1e6, pb.components.size());
    std::int64_t wire = 0;
    std::size_t vias = 0;
    for (const router::RoutePath& p : s.board_paths) {
        wire += p.length_nm;
        vias += p.vias.size();
    }
    ImGui::Text("%d-layer: wire %.1f mm, vias: %zu, jumpers: %zu", s.board_layer_count,
                static_cast<double>(wire) / 1e6, vias, s.board_jumpers.size());
    if (s.pour_result.has_ground_net)
        ImGui::Text("Ground pour: %.1f mm^2, %d thermal reliefs",
                    static_cast<double>(s.pour_result.total_pour_area_nm2) / 1e12, s.pour_result.thermal_pad_count);
    ImGui::TextColored(s.routing_complete ? kGreen : kOrange, "%s",
                       s.routing_complete      ? "Routing complete"
                       : s.incomplete_export   ? "Exported incomplete: airwires remain (no Gerbers)"
                                               : "Routing incomplete (see log)");
    ImGui::PushTextWrapPos(0.0f);
    if (s.outputs.kicad_written) ImGui::TextColored(kDim, "%s", s.outputs.kicad_pcb.string().c_str());
    if (s.outputs.fabrication_written) ImGui::TextColored(kDim, "%s", s.outputs.fabrication_dir.string().c_str());
    ImGui::PopTextWrapPos();
}

void AppWindow::draw_log_console() {
    heading("Status Log");
    if (ImGui::SmallButton("Clear")) {
        state_.log_messages.clear();
        last_log_size_ = 0;
    }
    ImGui::SameLine();
    const bool copy = ImGui::SmallButton("Copy");
    ImGui::SameLine();
    ImGui::Checkbox("Auto-scroll", &autoscroll_log_);

    ImGui::BeginChild("log_lines", ImVec2(0, 0), ImGuiChildFlags_None, ImGuiWindowFlags_HorizontalScrollbar);
    if (copy) ImGui::LogToClipboard();
    for (const std::string& line : state_.log_messages) {
        const bool err = line.find("ERROR") != std::string::npos;
        const bool warn = line.find("WARNING") != std::string::npos || line.find("blocked") != std::string::npos;
        if (err || warn) ImGui::PushStyleColor(ImGuiCol_Text, err ? kRed : kOrange);
        ImGui::TextUnformatted(line.c_str());
        if (err || warn) ImGui::PopStyleColor();
    }
    if (copy) ImGui::LogFinish();
    // Follow new lines only if the user has not scrolled up to read history.
    if (state_.log_messages.size() != last_log_size_) {
        if (autoscroll_log_ && ImGui::GetScrollY() >= ImGui::GetScrollMaxY() - 4.0f) ImGui::SetScrollHereY(1.0f);
        last_log_size_ = state_.log_messages.size();
    }
    ImGui::EndChild();
}

}  // namespace pcb::gui
