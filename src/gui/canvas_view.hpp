// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file canvas_view.hpp
// @brief The board canvas's 2-D projection (Phase 5C): board nm (y up) ↔
//        canvas pixels (y down), with pan, cursor-centred zoom and
//        fit-to-window. Pure arithmetic, no Dear ImGui, so it is unit-tested
//        headless (tests/gui_logic_test).
//
// Projection
//   Board space: integer nm, origin at the board's lower-left corner, y UP.
//   Canvas space: float pixels relative to the canvas child window's
//   top-left corner, y DOWN. A uniform scale s (px per nm) and a translation
//   (ox, oy) = canvas position of the board origin give
//       sx = ox + s·x          sy = oy − s·y
//       x  = (sx − ox) / s     y  = (oy − sy) / s
//   The y sign flip is the whole of the axis conversion: with one scale for
//   both axes the drawing is never distorted, and rotations keep their
//   visual sense (CCW in board space is CCW on screen).
//   Screen coordinates = canvas coordinates + the canvas's screen origin;
//   that offset is added by the renderer, so a moved or resized window does
//   not change the view.
//
// Zoom about the cursor
//   The board point b under the cursor c must stay under it: after
//   s' = s·f,  o' = c − s'·b (x) and o'_y = c_y + s'·b_y (y). The scale is
//   clamped to [kMinScale, kMaxScale] (≈ 1 px per 100 mm … 2000 px per mm).
//
// Precision
//   double throughout: a 1 m board at 2000 px/mm is 2·10^6 px, far inside
//   double's 53-bit mantissa; float is used only for the final ImVec2.
//
// Callers / dependencies
//   gui/board_canvas (rendering), tests/gui_logic_test. Depends on
//   model/types (Point) only.
#pragma once

#include "model/types.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace pcb::gui {

/// @brief A canvas-space position (px, y down, relative to the canvas origin).
struct CanvasPt {
    double x = 0.0;
    double y = 0.0;
};

/// @brief Board ↔ canvas projection (see file header). All members O(1).
struct ViewTransform {
    static constexpr double kMinScale = 1e-8;  ///< px per nm: 1 px per 100 mm
    static constexpr double kMaxScale = 2e-3;  ///< px per nm: 2000 px per mm

    double scale = 1e-5;  ///< px per nm (10 px per mm)
    double ox = 0.0;      ///< canvas x of board x = 0 (px)
    double oy = 0.0;      ///< canvas y of board y = 0 (px)

    /// @return The canvas position of a board point.
    [[nodiscard]] constexpr CanvasPt to_canvas(Point p) const noexcept {
        return {ox + scale * static_cast<double>(p.x), oy - scale * static_cast<double>(p.y)};
    }
    /// @return A board length (nm) in pixels.
    [[nodiscard]] constexpr double to_px(Coord nm) const noexcept { return scale * static_cast<double>(nm); }
    /// @return The board point (nm, rounded to nearest) under a canvas position.
    [[nodiscard]] Point to_board(CanvasPt c) const noexcept {
        return {static_cast<Coord>(std::llround((c.x - ox) / scale)), static_cast<Coord>(std::llround((oy - c.y) / scale))};
    }

    /// @brief Moves the view by (dx, dy) canvas pixels (drag delta).
    constexpr void pan(double dx, double dy) noexcept {
        ox += dx;
        oy += dy;
    }

    /// @brief Multiplies the scale by `factor`, keeping the board point under
    ///        `cursor` fixed (see file header). Clamped to [kMinScale, kMaxScale].
    void zoom_at(CanvasPt cursor, double factor) noexcept {
        if (!(factor > 0.0)) return;
        const double bx = (cursor.x - ox) / scale, by = (oy - cursor.y) / scale;  // board point, unrounded
        scale = std::clamp(scale * factor, kMinScale, kMaxScale);
        ox = cursor.x - scale * bx;
        oy = cursor.y + scale * by;
    }

    /// @brief Fits the board rectangle [0, w] × [0, h] (nm) centred into a
    ///        canvas of `cw` × `ch` px with `margin_px` on every side.
    ///        Degenerate inputs leave the view unchanged.
    void fit(Coord w, Coord h, double cw, double ch, double margin_px = 20.0) noexcept {
        const double aw = cw - 2.0 * margin_px, ah = ch - 2.0 * margin_px;
        if (w <= 0 || h <= 0 || aw <= 0.0 || ah <= 0.0) return;
        scale = std::clamp(std::min(aw / static_cast<double>(w), ah / static_cast<double>(h)), kMinScale, kMaxScale);
        ox = (cw - scale * static_cast<double>(w)) / 2.0;
        oy = (ch + scale * static_cast<double>(h)) / 2.0;  // board y = 0 is the BOTTOM edge
    }
};

}  // namespace pcb::gui
