// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file board_canvas.hpp
// @brief Interactive 2-D board view of the GUI (Phase 5C): outline, ground
//        pour, copper of both layers, vias, pads, silkscreen, wire jumpers,
//        M3 holes and ratsnest airwires, with pan / zoom / fit.
//
// Rendering model
//   Immediate mode, like the rest of the GUI: every frame draw() re-emits
//   the board as ImDrawList primitives (lines, circles, rectangles, text)
//   from GuiState, projected with ViewTransform (canvas_view.hpp: nm, y up →
//   px, y down). Geometry that is expensive to derive and changes only when
//   a pipeline run is applied — the pour's rectangle decomposition (O(N) in
//   raster nodes) and the airwire MSTs — is cached, keyed by
//   GuiState::result_generation; a new generation also re-fits the view.
//
// ImDrawList clipping
//   The canvas is a child window (BeginChild, no scrollbars, wheel not
//   forwarded to the parent) covered by one InvisibleButton that captures
//   left / right / middle mouse input. Drawing goes to that child's
//   ImDrawList inside PushClipRect(canvas_min, canvas_max, true): primitives
//   partly outside are clipped by the GPU scissor, so a zoomed-in board
//   never paints over the toolbar or neighbouring panels. Primitives whose
//   bounding box lies entirely outside are skipped on the CPU first
//   (visible()), which keeps the vertex count proportional to what is on
//   screen when zoomed in on a large pour.
//
// Layer stack (drawn bottom to top, as seen from the component side)
//   pour (B.Cu, translucent) → B.Cu tracks (blue) → F.Cu tracks (red, 2-layer)
//   → pads / vias (copper + dark drill) → M3 holes → silkscreen bodies and
//   (SMD lands, Phase 6B: filled rectangles of the rotated land size in
//   their mount layer's colour — F.Cu red on 2 layers, B.Cu blue on 1 —
//   with no drill dot, shown only while that copper layer is enabled)
//   text → wire jumpers (yellow) → airwires (green) → DRC / conflict markers
//   → cursor read-out.
//   Each track polyline is ONE thick AddPolyline (joined, so a translucent
//   track does not darken at its own vertices) plus round caps at its two
//   ends: ImDrawList lines have butt ends, the router's copper is a capsule.
//
// Layer clarity (Phase 6A)
//   F.Cu and B.Cu have their own colour-keyed toggles and are drawn
//   semi-transparent with different alphas (B.Cu 200/255, F.Cu 150/255):
//   where a F.Cu track crosses a B.Cu track — legal on two layers — the two
//   colours MIX (purple), while two tracks overlapping on the SAME layer
//   just stack one colour. Real overlaps are additionally marked:
//     * DRC findings (GuiState::drc_report, the independent post-route DRC):
//       magenta ring + cross at each Short / Clearance / Obstacle / edge
//       violation, orange ring at each unconnected pin;
//     * unconverged routing (RoutingResult::conflict_cells > 0): yellow
//       diamonds at router_conflict_points(), the grid nodes two nets share.
//   Markers have a fixed screen size (visible at any zoom) and a tooltip
//   with the diagnostic line when hovered.
//
// Interaction
//   Right or middle drag pans; the wheel zooms by 1.2× per notch about the
//   cursor; "Fit to Window" (and every new result) fits the outline. Layer
//   check boxes toggle the visibility of each group.
//
// Complexity
//   O(P + S + V + J + R + A + M) primitives per frame for pads, segments,
//   vias, jumpers, pour rectangles, airwires and markers (fewer when zoomed in).
//
// Callers / dependencies
//   gui/app_window ("Board View" tab). Depends on gui/gui_state,
//   gui/canvas_view, export/fabrication_exporter (pour rectangles,
//   inscribed pin-1 square), Dear ImGui.
#pragma once

#include "gui/canvas_view.hpp"
#include "gui/gui_state.hpp"

#include <array>
#include <cstdint>
#include <limits>
#include <vector>

namespace pcb::gui {

/// @brief The board view widget. Owns only view state and a geometry cache.
class BoardCanvas {
public:
    /// @brief Visibility of each drawing group.
    struct Layers {
        bool front_copper = true;  ///< F.Cu tracks (2-layer boards)
        bool back_copper = true;   ///< B.Cu tracks
        bool pour = true;
        bool pads = true;          ///< pads, vias, holes
        bool silkscreen = true;    ///< bodies, text, jumpers
        bool ratsnest = true;      ///< airwires of unrouted nets
        bool drc_markers = true;   ///< DRC violations, unconnected pins, router conflicts
    };

    /// @brief Draws the toolbar and the canvas into the remaining space of
    ///        the current ImGui window, and handles pan / zoom input.
    ///        Must be called between ImGui::NewFrame() and ImGui::Render().
    void draw(const GuiState& state);

    /// @brief Fits the board on the next draw().
    void request_fit() noexcept { fit_pending_ = true; }

    /// @return The current projection (for tests / status display).
    [[nodiscard]] const ViewTransform& view() const noexcept { return view_; }

private:
    void refresh_cache(const GuiState& state);

    ViewTransform                     view_;
    Layers                            layers_;
    bool                              fit_pending_ = true;
    std::uint64_t                     cached_generation_ = std::numeric_limits<std::uint64_t>::max();
    std::vector<Box>                  pour_rects_;  ///< FabricationExporter::pour_rectangles of the last result
    std::vector<std::array<Point, 2>> airwires_;    ///< ratsnest() of the last result
    std::vector<Point>                conflict_points_;  ///< router_conflict_points() of the last result
};

}  // namespace pcb::gui
