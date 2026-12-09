// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file board_canvas.cpp
// @brief ImDrawList rendering and pan / zoom handling of the board view (see
//        board_canvas.hpp for the layer stack and the clipping model; the
//        nm → px projection is ViewTransform in canvas_view.hpp).
//        Units: board nm (y up) in, screen px (y down) out.
#include "gui/board_canvas.hpp"

#include "export/fabrication_exporter.hpp"
#include "footprint/footprint_db.hpp"

#include <imgui.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

namespace pcb::gui {

namespace {

// Colours (RGBA). Copper layers follow KiCad's convention: F.Cu red, B.Cu blue.
constexpr ImU32 kBackground = IM_COL32(18, 24, 20, 255);
constexpr ImU32 kBoardFill  = IM_COL32(24, 48, 30, 255);   // FR-4 substrate
constexpr ImU32 kOutline    = IM_COL32(205, 205, 205, 255);
constexpr ImU32 kPourFill   = IM_COL32(60, 110, 220, 70);  // translucent B.Cu pour
constexpr ImU32 kSpoke      = IM_COL32(70, 125, 235, 150);
// Semi-transparent copper (see header, "Layer clarity"): F.Cu over B.Cu mixes
// to purple at a legal crossing; the alphas differ so either layer stays
// readable when the other is drawn on top of it.
constexpr ImU32 kBackCu     = IM_COL32(70, 120, 235, 200);
constexpr ImU32 kFrontCu    = IM_COL32(235, 55, 50, 150);
constexpr ImU32 kPadCu      = IM_COL32(200, 165, 60, 255);  // tinned THT pad
// SMD lands: their mount layer's hue, nearly opaque so a land reads as solid
// copper above the translucent tracks of the same layer.
constexpr ImU32 kFrontSmd   = IM_COL32(235, 55, 50, 235);
constexpr ImU32 kBackSmd    = IM_COL32(70, 120, 235, 235);
constexpr ImU32 kVia        = IM_COL32(190, 190, 120, 255);
constexpr ImU32 kDrill      = IM_COL32(15, 15, 15, 255);
constexpr ImU32 kSilk       = IM_COL32(235, 235, 210, 230);
constexpr ImU32 kJumper     = IM_COL32(255, 230, 40, 255);
constexpr ImU32 kAirwire    = IM_COL32(90, 255, 90, 220);
constexpr ImU32 kHole       = IM_COL32(150, 150, 150, 255);
constexpr ImU32 kDrcMark    = IM_COL32(255, 0, 255, 255);   // magenta: absent from every other layer
constexpr ImU32 kOpenPin    = IM_COL32(255, 150, 0, 255);   // orange: unconnected pin
constexpr ImU32 kConflict   = IM_COL32(255, 255, 0, 255);   // yellow: router conflict node
constexpr ImU32 kMarkShadow = IM_COL32(0, 0, 0, 230);       // dark halo: contrast on any background
const ImVec4    kFrontCuText{0.92f, 0.30f, 0.28f, 1.0f};
const ImVec4    kBackCuText{0.35f, 0.55f, 1.00f, 1.0f};
/// Screen-space helper bound to one frame: projection + canvas origin + clip.
struct Painter {
    ImDrawList*          dl;
    const ViewTransform& v;
    ImVec2               origin;  ///< screen position of the canvas's top-left corner
    ImVec2               clip_min, clip_max;

    [[nodiscard]] ImVec2 pt(Point p) const {
        const CanvasPt c = v.to_canvas(p);
        return {origin.x + static_cast<float>(c.x), origin.y + static_cast<float>(c.y)};
    }
    [[nodiscard]] float px(Coord nm) const { return static_cast<float>(v.to_px(nm)); }

    /// CPU cull: false if the screen box [a, b] (any order) misses the canvas.
    [[nodiscard]] bool visible(ImVec2 a, ImVec2 b, float pad = 0.0f) const {
        const float x0 = std::min(a.x, b.x) - pad, x1 = std::max(a.x, b.x) + pad;
        const float y0 = std::min(a.y, b.y) - pad, y1 = std::max(a.y, b.y) + pad;
        return x1 >= clip_min.x && x0 <= clip_max.x && y1 >= clip_min.y && y0 <= clip_max.y;
    }

    /// Copper track segment: a line of the track width with round caps.
    void track(Point a, Point b, Coord width, ImU32 col) const {
        const ImVec2 pa = pt(a), pb = pt(b);
        const float w = std::max(1.0f, px(width));
        if (!visible(pa, pb, w)) return;
        dl->AddLine(pa, pb, col, w);
        if (w >= 3.0f) {  // caps only matter once the width is visible
            dl->AddCircleFilled(pa, w * 0.5f, col);
            dl->AddCircleFilled(pb, w * 0.5f, col);
        }
    }

    /// One track polyline: a single joined thick polyline + round end caps
    /// (one draw per polyline, so translucency does not double at vertices).
    void polyline(const std::vector<Point>& pts, Coord width, ImU32 col, std::vector<ImVec2>& scratch) const {
        if (pts.size() < 2) return;
        const float w = std::max(1.0f, px(width));
        scratch.clear();
        ImVec2 lo{FLT_MAX, FLT_MAX}, hi{-FLT_MAX, -FLT_MAX};
        for (const Point& p : pts) {
            const ImVec2 q = pt(p);
            if (!scratch.empty() && q.x == scratch.back().x && q.y == scratch.back().y) continue;
            scratch.push_back(q);
            lo = {std::min(lo.x, q.x), std::min(lo.y, q.y)};
            hi = {std::max(hi.x, q.x), std::max(hi.y, q.y)};
        }
        if (!visible(lo, hi, w)) return;
        if (scratch.size() == 1) {
            dl->AddCircleFilled(scratch.front(), w * 0.5f, col);
            return;
        }
        dl->AddPolyline(scratch.data(), static_cast<int>(scratch.size()), col, ImDrawFlags_None, w);
        if (w >= 3.0f) {  // caps only matter once the width is visible
            dl->AddCircleFilled(scratch.front(), w * 0.5f, col);
            dl->AddCircleFilled(scratch.back(), w * 0.5f, col);
        }
    }

    void box(const Box& b, ImU32 col, float thickness) const {
        const ImVec2 p0 = pt(b.min), p1 = pt(b.max);
        if (!visible(p0, p1, thickness)) return;
        // pt() flips y: b.max is the TOP-right on screen; AddRect wants min/max.
        dl->AddRect({std::min(p0.x, p1.x), std::min(p0.y, p1.y)}, {std::max(p0.x, p1.x), std::max(p0.y, p1.y)}, col,
                    0.0f, 0, thickness);
    }
    void box_filled(const Box& b, ImU32 col) const {
        const ImVec2 p0 = pt(b.min), p1 = pt(b.max);
        if (!visible(p0, p1)) return;
        dl->AddRectFilled({std::min(p0.x, p1.x), std::min(p0.y, p1.y)}, {std::max(p0.x, p1.x), std::max(p0.y, p1.y)},
                          col);
    }

    /// THT land with its drill: disk, or the inscribed pin-1 square.
    void pad(Point c, Coord land, Coord drill, bool square, ImU32 col) const {
        const ImVec2 p = pt(c);
        const float r = std::max(1.5f, px(land) * 0.5f);
        if (!visible(p, p, r)) return;
        if (square) {
            const float h = std::max(1.5f, px(exporter::FabricationExporter::inscribed_square_side(land)) * 0.5f);
            dl->AddRectFilled({p.x - h, p.y - h}, {p.x + h, p.y + h}, col);
        } else {
            dl->AddCircleFilled(p, r, col);
        }
        const float dr = px(drill) * 0.5f;
        if (dr >= 1.0f) dl->AddCircleFilled(p, dr, kDrill);
    }

    /// SMD land: filled rectangle w × h (nm, already rotated) centred on c, no drill.
    void smd_land(Point c, Coord w, Coord h, ImU32 col) const {
        const Box b = Box::centered(c, w, h);
        const ImVec2 p0 = pt(b.min), p1 = pt(b.max);
        if (!visible(p0, p1)) return;
        // At low zoom keep at least 1.5 px per side, so the land stays visible.
        const ImVec2 m{(p0.x + p1.x) * 0.5f, (p0.y + p1.y) * 0.5f};
        const float hx = std::max(0.75f, std::abs(p1.x - p0.x) * 0.5f), hy = std::max(0.75f, std::abs(p1.y - p0.y) * 0.5f);
        dl->AddRectFilled({m.x - hx, m.y - hy}, {m.x + hx, m.y + hy}, col);
    }

    /// Text centred at `c` with a height of `height_nm`, skipped if too small to read.
    void label(Point c, Coord height_nm, const std::string& text, ImU32 col) const {
        const float size = std::min(32.0f, px(height_nm));
        if (size < 7.0f || text.empty()) return;
        ImFont* font = ImGui::GetFont();
        const ImVec2 ext = font->CalcTextSizeA(size, FLT_MAX, 0.0f, text.c_str());
        const ImVec2 p = pt(c);
        const ImVec2 tl{p.x - ext.x * 0.5f, p.y - ext.y * 0.5f};
        if (!visible(tl, {tl.x + ext.x, tl.y + ext.y})) return;
        dl->AddText(font, size, tl, col, text.c_str());
    }
};

/// Component body outline in the board frame (rotate about pad 1, translate).
[[nodiscard]] Box body_box(const placer::PlacedComponent& c) {
    const Box r = placer::rotate_box(c.footprint().body, placer::to_footprint_rotation(c.rotation));
    return {r.min + c.origin, r.max + c.origin};
}

}  // namespace

void BoardCanvas::refresh_cache(const GuiState& s) {
    if (cached_generation_ == s.result_generation) return;
    cached_generation_ = s.result_generation;
    pour_rects_ = exporter::FabricationExporter::pour_rectangles(s.pour_result.raster);
    airwires_ = ratsnest(s.placed_board, s.unrouted_nets);
    conflict_points_ = router_conflict_points(s.routing_result);
    fit_pending_ = true;  // a new board: show all of it
}

void BoardCanvas::draw(const GuiState& s) {
    refresh_cache(s);
    const placer::PlacedBoard& pb = s.placed_board;

    // -- Toolbar --------------------------------------------------------------
    // Copper layers first, colour-keyed like the tracks they toggle. F.Cu is
    // greyed out on a 1-layer board (there is no top copper to show).
    const bool two_layers = s.board_layer_count == 2;
    if (ImGui::Button("Fit to Window")) fit_pending_ = true;
    ImGui::SameLine();
    ImGui::BeginDisabled(!two_layers);
    ImGui::PushStyleColor(ImGuiCol_Text, kFrontCuText);
    ImGui::PushStyleColor(ImGuiCol_CheckMark, kFrontCuText);
    ImGui::Checkbox("F.Cu (Top)", &layers_.front_copper);
    ImGui::PopStyleColor(2);
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
        ImGui::SetTooltip(two_layers ? "Top copper (red, translucent): crossings with B.Cu show purple"
                                     : "1-layer board: no top copper");
    ImGui::SameLine();
    ImGui::PushStyleColor(ImGuiCol_Text, kBackCuText);
    ImGui::PushStyleColor(ImGuiCol_CheckMark, kBackCuText);
    ImGui::Checkbox("B.Cu (Bottom)", &layers_.back_copper);
    ImGui::PopStyleColor(2);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("Bottom copper (blue)");
    ImGui::SameLine();
    ImGui::Checkbox("Pour", &layers_.pour);
    ImGui::SameLine();
    ImGui::Checkbox("Pads", &layers_.pads);
    ImGui::SameLine();
    ImGui::Checkbox("Silk", &layers_.silkscreen);
    ImGui::SameLine();
    ImGui::Checkbox("Airwires", &layers_.ratsnest);
    ImGui::SameLine();
    ImGui::Checkbox("DRC", &layers_.drc_markers);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Markers: magenta = DRC violation, orange = unconnected pin, yellow = router conflict");
    // Status of the last result, on its own line under the toggles.
    bool status = false;
    const auto sep = [&] {
        if (status) ImGui::SameLine(0.0f, 16.0f);
        status = true;
    };
    if (!airwires_.empty()) {
        sep();
        ImGui::TextColored(ImVec4(0.35f, 1.0f, 0.35f, 1.0f), "%zu unrouted net(s)", s.unrouted_nets.size());
    }
    if (s.drc_ran) {
        sep();
        const router::DrcReport& d = s.drc_report;
        if (d.passed())
            ImGui::TextColored(ImVec4(0.30f, 0.80f, 0.35f, 1.0f), "DRC OK (%zu/%zu nets connected)",
                               d.connected_net_count, d.net_count);
        else
            ImGui::TextColored(ImVec4(1.0f, 0.35f, 1.0f, 1.0f), "DRC: %zu violation(s), %zu unconnected pin(s)",
                               d.violations.size(), d.unconnected_pins.size());
    }
    if (s.routing_result.conflict_cells > 0) {
        sep();
        ImGui::TextColored(ImVec4(1.0f, 1.0f, 0.2f, 1.0f), "%zu router conflict cell(s)",
                           s.routing_result.conflict_cells);
    }

    // -- Canvas child: no scrolling, wheel kept for zoom -----------------------------
    ImGui::BeginChild("board_canvas", ImVec2(0, 0), ImGuiChildFlags_Borders,
                      ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse | ImGuiWindowFlags_NoMove);
    const ImVec2 p0 = ImGui::GetCursorScreenPos();
    ImVec2 size = ImGui::GetContentRegionAvail();
    size.x = std::max(size.x, 50.0f);
    size.y = std::max(size.y, 50.0f);
    const ImVec2 p1{p0.x + size.x, p0.y + size.y};
    ImGui::InvisibleButton("##board", size,
                           ImGuiButtonFlags_MouseButtonLeft | ImGuiButtonFlags_MouseButtonRight |
                               ImGuiButtonFlags_MouseButtonMiddle);
    const bool hovered = ImGui::IsItemHovered();
    const bool active = ImGui::IsItemActive();
    const ImGuiIO& io = ImGui::GetIO();

    if (fit_pending_ && pb.width_nm > 0) {
        view_.fit(pb.width_nm, pb.height_nm, size.x, size.y);
        fit_pending_ = false;
    }
    // Pan: right or middle drag (left stays free for future selection).
    if (active && (ImGui::IsMouseDragging(ImGuiMouseButton_Right, 0.0f) ||
                   ImGui::IsMouseDragging(ImGuiMouseButton_Middle, 0.0f)))
        view_.pan(io.MouseDelta.x, io.MouseDelta.y);
    // Zoom: 1.2× per wheel notch about the cursor.
    if (hovered && io.MouseWheel != 0.0f)
        view_.zoom_at({io.MousePos.x - p0.x, io.MousePos.y - p0.y}, std::pow(1.2, static_cast<double>(io.MouseWheel)));

    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->PushClipRect(p0, p1, true);  // GPU clip: nothing leaves the canvas
    dl->AddRectFilled(p0, p1, kBackground);
    const Painter g{dl, view_, p0, p0, p1};

    if (pb.width_nm <= 0) {
        dl->AddText({p0.x + 16.0f, p0.y + 16.0f}, IM_COL32(170, 170, 170, 255),
                    "No board yet: load a schematic, review it and run the pipeline.");
        dl->PopClipRect();
        ImGui::EndChild();
        return;
    }

    // Substrate and outline (Edge.Cuts).
    const Box outline{{0, 0}, {pb.width_nm, pb.height_nm}};
    g.box_filled(outline, kBoardFill);

    // Ground pour (B.Cu) and its thermal spokes.
    if (layers_.pour) {
        for (const Box& b : pour_rects_) g.box_filled(b, kPourFill);
        for (const plane::ThermalReliefPad& t : s.pour_result.thermal_pads)
            for (const plane::ThermalSpoke& sp : t.spokes) g.track(sp.start_nm, sp.end_nm, sp.width_nm, kSpoke);
    }

    // Copper tracks: B.Cu first, F.Cu on top (layer convention as the exporters).
    const Coord tw = s.board_rules.track_width > 0 ? s.board_rules.track_width : 250'000;
    const bool two = two_layers;
    std::vector<ImVec2> scratch;  // reused per polyline: no per-frame allocation churn
    for (const int pass : {1, 0}) {
        const bool front = pass == 0;
        if (front ? (!two || !layers_.front_copper) : !layers_.back_copper) continue;
        for (const router::RoutePath& p : s.board_paths)
            for (const router::TrackPolyline& t : p.tracks) {
                const bool is_front = two && t.layer.index() == 0;
                if (is_front != front) continue;
                g.polyline(t.points, tw, front ? kFrontCu : kBackCu, scratch);
            }
    }

    if (layers_.pads) {
        // Component pads.
        for (const placer::PlacedComponent& c : pb.components) {
            if (!c.component.is_resolved()) continue;
            const auto& defs = c.footprint().pads;
            const std::vector<Point> pos = c.absolute_pad_positions();
            const bool swap = footprint::swaps_axes(placer::to_footprint_rotation(c.rotation));
            for (std::size_t i = 0; i < defs.size(); ++i) {
                const footprint::PadDef& d = defs[i];
                if (d.is_smd()) {
                    // Mount layer: F.Cu on a 2-layer board, B.Cu (the only copper) on 1.
                    const bool front = two;
                    if (front ? !layers_.front_copper : !layers_.back_copper) continue;
                    g.smd_land(pos[i], swap ? d.height_nm : d.width_nm, swap ? d.width_nm : d.height_nm,
                               front ? kFrontSmd : kBackSmd);
                    continue;
                }
                if (!d.plated) {
                    g.pad(pos[i], d.drill, d.drill, false, kHole);
                    continue;
                }
                g.pad(pos[i], footprint::effective_pad_diameter(d, s.board_rules), d.drill, d.is_pin1_square, kPadCu);
            }
        }
        // Vias: copper ring + drill.
        for (const router::RoutePath& p : s.board_paths)
            for (const Point v : p.vias) g.pad(v, s.board_rules.via_diameter, s.board_rules.via_drill, false, kVia);
        // Jumper holes.
        for (const router::WireJumper& j : s.board_jumpers) {
            const Coord land = j.pad_diameter_nm > 0 ? j.pad_diameter_nm : s.board_rules.min_pad_diameter;
            g.pad(j.pad1, land, j.drill_diameter_nm, false, kPadCu);
            g.pad(j.pad2, land, j.drill_diameter_nm, false, kPadCu);
        }
        // M3 mounting holes: washer keepout circle + 3.2 mm drill.
        for (std::size_t k = 0; k < pb.mounting_hole_count && k < pb.keepouts.size(); ++k) {
            const ImVec2 c = g.pt(pb.keepouts[k].center);
            const float r = g.px(pb.keepouts[k].radius);
            if (!g.visible(c, c, r)) continue;
            dl->AddCircle(c, r, kHole, 0, 1.5f);
            dl->AddCircleFilled(c, std::max(1.5f, g.px(placer::kMountingHoleDrillNm) * 0.5f), kDrill);
        }
    }

    if (layers_.silkscreen) {
        const float silk = std::max(1.0f, g.px(150'000));
        for (const placer::PlacedComponent& c : pb.components) {
            if (!c.component.is_resolved()) continue;
            const Box b = body_box(c);
            g.box(b, kSilk, silk);
            const Coord cx = (b.min.x + b.max.x) / 2;
            g.label({cx, b.max.y + 900'000}, 1'000'000, c.component.ref, kSilk);       // reference above
            g.label({cx, b.min.y - 900'000}, 800'000, c.component.value, IM_COL32(200, 200, 170, 200));  // value below
        }
        // Wire jumpers: the bridge on the component side, labelled JMP<n>.
        for (const router::WireJumper& j : s.board_jumpers) {
            const ImVec2 a = g.pt(j.pad1), b = g.pt(j.pad2);
            const float w = std::max(2.0f, g.px(600'000));
            if (g.visible(a, b, w)) dl->AddLine(a, b, kJumper, w);
            const Point mid{(j.pad1.x + j.pad2.x) / 2, (j.pad1.y + j.pad2.y) / 2};
            g.label(j.is_horizontal ? Point{mid.x, mid.y + 1'100'000} : Point{mid.x + 2'200'000, mid.y}, 1'000'000, j.ref,
                    kJumper);
        }
    }

    g.box(outline, kOutline, 1.5f);  // Edge.Cuts, on top of the pour edge

    if (layers_.ratsnest)
        for (const auto& w : airwires_) {
            const ImVec2 a = g.pt(w[0]), b = g.pt(w[1]);
            if (g.visible(a, b)) dl->AddLine(a, b, kAirwire, 1.2f);
        }

    // DRC and router-conflict markers: fixed screen size, dark halo for
    // contrast on copper, pour and substrate alike. The hovered one (if any)
    // shows its diagnostic line as a tooltip.
    if (layers_.drc_markers) {
        const ImVec2 mouse = io.MousePos;
        const std::string* tip = nullptr;
        float tip_d2 = 14.0f * 14.0f;
        const auto hover_check = [&](ImVec2 c, const std::string* text) {
            const float dx = mouse.x - c.x, dy = mouse.y - c.y;
            if (hovered && dx * dx + dy * dy < tip_d2) {
                tip_d2 = dx * dx + dy * dy;
                tip = text;
            }
        };
        static const std::string kConflictTip =
            "Router conflict: two nets share this routing-grid node (unresolved congestion)";
        for (const Point p : conflict_points_) {
            const ImVec2 c = g.pt(p);
            if (!g.visible(c, c, 8.0f)) continue;
            const ImVec2 d[4] = {{c.x, c.y - 7.0f}, {c.x + 7.0f, c.y}, {c.x, c.y + 7.0f}, {c.x - 7.0f, c.y}};
            dl->AddPolyline(d, 4, kMarkShadow, ImDrawFlags_Closed, 4.0f);
            dl->AddPolyline(d, 4, kConflict, ImDrawFlags_Closed, 2.0f);
            hover_check(c, &kConflictTip);
        }
        if (s.drc_ran) {
            for (const router::UnconnectedPin& u : s.drc_report.unconnected_pins) {
                const ImVec2 c = g.pt(u.position);
                if (!g.visible(c, c, 12.0f)) continue;
                dl->AddCircle(c, 11.0f, kMarkShadow, 0, 4.5f);
                dl->AddCircle(c, 11.0f, kOpenPin, 0, 2.5f);
                hover_check(c, &u.message);
            }
            for (const router::DrcViolation& v : s.drc_report.violations) {
                const ImVec2 c = g.pt(v.location);
                if (!g.visible(c, c, 12.0f)) continue;
                dl->AddCircle(c, 10.0f, kMarkShadow, 0, 4.5f);
                dl->AddCircle(c, 10.0f, kDrcMark, 0, 2.5f);
                dl->AddLine({c.x - 6.0f, c.y - 6.0f}, {c.x + 6.0f, c.y + 6.0f}, kDrcMark, 2.0f);
                dl->AddLine({c.x - 6.0f, c.y + 6.0f}, {c.x + 6.0f, c.y - 6.0f}, kDrcMark, 2.0f);
                hover_check(c, &v.message);
            }
        }
        if (tip != nullptr) ImGui::SetTooltip("%s", tip->c_str());
    }

    // Cursor read-out in board mm (y up, origin lower-left, as in the exporters).
    if (hovered) {
        const Point b = view_.to_board({io.MousePos.x - p0.x, io.MousePos.y - p0.y});
        char buf[96];
        std::snprintf(buf, sizeof buf, "x %.2f  y %.2f mm   |   %.1f px/mm", static_cast<double>(b.x) / 1e6,
                      static_cast<double>(b.y) / 1e6, view_.scale * 1e6);
        dl->AddText({p0.x + 8.0f, p1.y - ImGui::GetTextLineHeight() - 6.0f}, IM_COL32(200, 200, 200, 255), buf);
    }
    dl->PopClipRect();
    ImGui::EndChild();
}

}  // namespace pcb::gui
