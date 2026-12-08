// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file gui_state.cpp
// @brief GUI state transitions and the end-to-end pipeline (see
//        gui_state.hpp for the state machine and the threading rules).
//        Units: settings in mm (float), engine in integer nm, y up.
#include "gui/gui_state.hpp"

#include "export/fabrication_exporter.hpp"
#include "export/kicad_pcb_writer.hpp"
#include "footprint/footprint_db.hpp"
#include "placer/auto_placer.hpp"
#include "placer/board_sizer.hpp"
#include "spice/asc_parser.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <exception>
#include <system_error>
#include <utility>

namespace pcb::gui {

namespace {

/// UTF-8 text (what Dear ImGui edits) → filesystem path, without going
/// through the narrow ANSI code page on Windows.
[[nodiscard]] std::filesystem::path utf8_path(const std::string& s) {
    return std::filesystem::path{std::u8string{s.begin(), s.end()}};
}

[[nodiscard]] std::string fmt_mm(std::int64_t nm, int decimals = 2) {
    char buf[64];
    std::snprintf(buf, sizeof buf, "%.*f", decimals, static_cast<double>(nm) / 1e6);
    return buf;
}

[[nodiscard]] std::string fmt_area_mm2(std::int64_t nm2) {
    char buf[64];
    std::snprintf(buf, sizeof buf, "%.1f", static_cast<double>(nm2) / 1e12);  // 1 mm^2 = 1e12 nm^2
    return buf;
}

[[nodiscard]] float nm_to_mm_f(std::int64_t nm) noexcept { return static_cast<float>(static_cast<double>(nm) / 1e6); }

[[nodiscard]] std::string join(const std::vector<std::string>& v, std::size_t max_items = 8) {
    std::string s;
    for (std::size_t i = 0; i < v.size() && i < max_items; ++i) s += (i ? ", " : "") + v[i];
    if (v.size() > max_items) s += ", ... (+" + std::to_string(v.size() - max_items) + ")";
    return s;
}

[[nodiscard]] bool is_builtin_selectable(std::string_view id) {
    const footprint::FootprintDef* f = footprint::find_footprint(id);
    return f != nullptr && !f->is_keepout_only;
}

}  // namespace

// ---------------------------------------------------------------------------
// Free helpers
// ---------------------------------------------------------------------------

std::int64_t mm_to_nm(double mm) noexcept {
    if (!(mm > 0.0)) return 0;  // also rejects NaN
    // Round to the nearest nm: 40.64f is 40.6399994 mm in binary, so
    // truncation would land 1 nm below the 2.54 mm grid and snap a whole
    // pitch up.
    return static_cast<std::int64_t>(std::llround(mm * 1e6));
}

std::string timestamp() {
    const std::time_t t = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
    std::tm tm{};
#ifdef _WIN32
    localtime_s(&tm, &t);
#else
    localtime_r(&t, &tm);
#endif
    char buf[16];
    std::snprintf(buf, sizeof buf, "[%02d:%02d:%02d] ", tm.tm_hour, tm.tm_min, tm.tm_sec);
    return buf;
}

footprint::DesignRules rules_for(const PipelineSettings& s) noexcept {
    return footprint::DesignRules::for_preset(s.rule_preset);
}

placer::PlacerConfig placer_config_for(const PipelineSettings& s) {
    placer::PlacerConfig c = placer::PlacerConfig::for_rules(rules_for(s));
    c.enable_mounting_holes = s.enable_mounting_holes;
    if (!s.auto_board_size) {
        // Same snapping as BoardSizer::set_custom_dimensions, done here so
        // the config carries the exact size the UI displays.
        const placer::BoardSize b =
            placer::BoardSizer::clamp_and_snap(mm_to_nm(s.custom_width_mm), mm_to_nm(s.custom_height_mm));
        c.custom_width_nm = b.width_nm;
        c.custom_height_nm = b.height_nm;
    }
    return c;
}

Board two_layer_pour_board(const placer::PlacedBoard& placed, const footprint::DesignRules& rules,
                           const std::vector<router::RoutePath>& paths, std::vector<router::RoutePath>& bottom_tracks) {
    Board b = router::BoardBridge::to_board(placed, rules, 1);
    const LayerMask copper = LayerMask::first_n(1);
    bottom_tracks.clear();
    std::size_t n = 0;
    for (const router::RoutePath& p : paths) {
        const NetId net = b.find_net(p.net_name).value_or(NetId::invalid());
        // A via is a plated hole with copper on B.Cu: to the pour it is a
        // pad of its net (cutout if foreign, thermal relief if GND).
        for (const Point v : p.vias) {
            Pad pad;
            pad.pin = Pin{"$VIA" + std::to_string(++n), "1"};  // '$' cannot occur in a designator
            pad.position = v;
            pad.shape = Disk{v, (rules.via_diameter + 1) / 2};  // radius rounded up: never under-clears
            pad.layers = copper;
            pad.drill = rules.via_drill;
            pad.net = net;
            b.add_pad(std::move(pad));
        }
        router::RoutePath q;
        q.net = net;
        q.net_name = p.net_name;
        for (const router::TrackPolyline& t : p.tracks)
            if (t.layer.index() == 1) q.tracks.push_back({LayerId::from_index(0), t.points});  // B.Cu → layer 0
        if (!q.tracks.empty()) bottom_tracks.push_back(std::move(q));
    }
    return b;
}

PipelineRun execute_pipeline(const PipelineInputs& in) {
    PipelineRun r;
    const auto log = [&](const std::string& s) { r.log.push_back(timestamp() + s); };
    const auto t0 = std::chrono::steady_clock::now();
    const auto ms = [&] {
        return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    };
    const PipelineSettings& s = in.settings;
    try {
        if (s.layer_count != 1 && s.layer_count != 2) throw std::invalid_argument("layer count must be 1 or 2");
        const footprint::DesignRules rules = rules_for(s);
        log("Pipeline started: " + std::to_string(s.layer_count) + "-layer, " +
            std::string{footprint::to_string(s.rule_preset)} + ", " + in.asc_path);

        // 1. Mapping with the confirmed overrides (the gate is re-checked:
        //    a snapshot may come from anywhere).
        r.mapped_design = footprint::ComponentMapper{}.map(in.circuit, in.overrides);
        if (r.mapped_design.has_unconfirmed_components())
            throw std::runtime_error("unconfirmed components: " + join(r.mapped_design.unconfirmed_refs()));
        log("Mapped " + std::to_string(r.mapped_design.components.size()) + " components (" +
            std::to_string(in.overrides.size()) + " overrides)");

        // 2. Placement.
        r.placed_board = placer::AutoPlacer::place(r.mapped_design, rules, placer_config_for(s));
        log("Placed on " + fmt_mm(r.placed_board.width_nm) + " x " + fmt_mm(r.placed_board.height_nm) +
            " mm, HPWL " + fmt_mm(r.placed_board.calculate_hpwl_nm(), 1) + " mm, " +
            std::to_string(r.placed_board.mounting_hole_count) + " M3 holes (" + std::to_string(static_cast<long>(ms())) +
            " ms)");

        // 3./4. Routing, 5. ground pour.
        const std::vector<router::RoutePath>* paths = nullptr;
        const std::vector<router::WireJumper>* jumpers = nullptr;
        if (s.layer_count == 2) {
            r.routing_result = router::BoardBridge::route(r.placed_board, rules, 2);
            const router::RoutingResult& rr = r.routing_result;
            r.routing_complete = rr.success;
            paths = &rr.routed_paths;
            log("Routed 2 layers: " + std::to_string(rr.routed_paths.size()) + "/" + std::to_string(rr.routable_nets) +
                " nets, wire length " + fmt_mm(rr.total_wirelength_nm, 1) + " mm, " + std::to_string(rr.via_count) +
                " vias, " + std::to_string(rr.iterations) + " iterations (" + std::to_string(static_cast<long>(ms())) +
                " ms)");
            if (!rr.success) log("WARNING: unrouted / conflicted nets: " + join(rr.unrouted_net_names));
            std::vector<router::RoutePath> bottom;
            const Board pour_board = two_layer_pour_board(r.placed_board, rules, rr.routed_paths, bottom);
            r.pour_result = plane::GroundPourEngine::generate(pour_board, bottom, rules);
        } else {
            r.jumper_result = router::WireJumperSynthesizer::route_with_jumpers(r.placed_board, rules);
            const router::JumperRoutingResult& jr = r.jumper_result;
            r.routing_complete = jr.success;
            paths = &jr.bottom_layer_paths;
            jumpers = &jr.jumpers;
            log("Routed 1 layer (B.Cu): wire length " + fmt_mm(jr.total_wirelength_nm, 1) + " mm, 0 vias, " +
                std::to_string(jr.jumpers.size()) + " wire jumpers (" + fmt_mm(jr.total_jumper_length_nm, 1) +
                " mm of wire) (" + std::to_string(static_cast<long>(ms())) + " ms)");
            if (!jr.success) log("WARNING: unrouted nets: " + join(jr.unrouted_net_names));
            r.pour_result = plane::GroundPourEngine::generate(jr.physical_board, jr.bottom_layer_paths, rules);
        }
        const plane::GroundPourResult& pr = r.pour_result;
        if (pr.has_ground_net)
            log("Ground pour on B.Cu (net \"" + pr.ground_net_name + "\"): " +
                fmt_area_mm2(pr.total_pour_area_nm2) + " mm^2, " +
                std::to_string(pr.thermal_pad_count) + " thermal reliefs, " +
                std::to_string(pr.isolated_islands_removed + pr.small_regions_removed) + " islands removed");
        else
            log("No ground net: ground pour skipped");

        // 6. Export next to the schematic.
        const std::filesystem::path asc = utf8_path(in.asc_path);
        PipelineOutputs& o = r.outputs;
        o.output_dir = asc.parent_path() / "output";
        std::error_code ec;
        std::filesystem::create_directories(o.output_dir, ec);
        if (ec) throw std::runtime_error("cannot create " + o.output_dir.string() + ": " + ec.message());
        o.kicad_pcb = o.output_dir / (asc.stem().string() + ".kicad_pcb");
        static const std::vector<router::WireJumper> kNoJumpers;
        o.kicad_written = exporter::KiCadPcbWriter::write(o.kicad_pcb.string(), r.placed_board, *paths, rules, pr,
                                                          jumpers ? *jumpers : kNoJumpers, s.layer_count);
        log(o.kicad_written ? "Wrote " + o.kicad_pcb.string() : "ERROR: could not write " + o.kicad_pcb.string());
        if (s.layer_count == 1) {
            o.fabrication_dir = o.output_dir / "fabrication";
            o.fabrication_written = exporter::FabricationExporter::export_package(
                o.fabrication_dir.string(), r.placed_board, *paths, pr, rules, *jumpers);
            log(o.fabrication_written ? "Wrote Gerber + drill package to " + o.fabrication_dir.string()
                                      : "ERROR: could not write the fabrication package to " + o.fabrication_dir.string());
        } else {
            // FabricationExporter plots one copper layer (B.Cu) and no vias;
            // a 2-layer package from it would be wrong, so none is written.
            log("Gerber package skipped for 2-layer boards (single-sided exporter); plot the .kicad_pcb in KiCad");
        }
        r.success = o.kicad_written && (s.layer_count == 2 || o.fabrication_written);
        if (!r.success) r.error = "export failed (see log)";
        log(std::string{r.success ? "Pipeline finished" : "Pipeline finished with errors"} + " in " +
            std::to_string(static_cast<long>(ms())) + " ms");
    } catch (const std::exception& e) {
        r.success = false;
        r.error = e.what();
        log(std::string{"ERROR: "} + e.what());
    }
    return r;
}

// ---------------------------------------------------------------------------
// GuiState
// ---------------------------------------------------------------------------

GuiState::GuiState() {
    for (const footprint::FootprintDef& f : footprint::builtin_footprints())
        if (!f.is_keepout_only) available_footprints.push_back(f.id);
}

void GuiState::log(std::string_view message) {
    log_messages.push_back(timestamp() + std::string{message});
    if (log_messages.size() > kMaxLogLines)
        log_messages.erase(log_messages.begin(),
                           log_messages.begin() + static_cast<std::ptrdiff_t>(log_messages.size() - kMaxLogLines));
}

bool GuiState::load_schematic(const std::string& path) {
    try {
        spice::CircuitGraph g = spice::parse_asc_file(utf8_path(path));
        if (path != asc_path) overrides.clear();  // a different design: old decisions do not apply
        asc_path = path;
        circuit = std::move(g);
        schematic_loaded = true;
        last_error_message.clear();
        remap();
        log("Loaded " + path + ": " + std::to_string(circuit.components.size()) + " components, " +
            std::to_string(circuit.nets.size()) + " nets, " + std::to_string(circuit.external_ports.size()) +
            " external ports, " + std::to_string(circuit.warnings.size()) + " parser warnings");
        if (const std::size_t n = unconfirmed_count(); n > 0)
            log(std::to_string(n) + " component(s) need review: " + join(mapped_design.unconfirmed_refs()));
        return true;
    } catch (const std::exception& e) {
        schematic_loaded = false;
        circuit = {};
        mapped_design = {};
        pipeline_executed = false;
        suggested_width_mm = suggested_height_mm = 0.0f;
        last_error_message = std::string{"Cannot load "} + path + ": " + e.what();
        log("ERROR: " + last_error_message);
        return false;
    }
}

void GuiState::remap() {
    mapped_design = footprint::ComponentMapper{}.map(circuit, overrides);
    pipeline_executed = false;  // the results no longer describe this design
    refresh_suggested_size();
}

void GuiState::refresh_suggested_size() {
    suggested_width_mm = suggested_height_mm = 0.0f;
    if (!schematic_loaded) return;
    for (const footprint::MappedComponent& c : mapped_design.components)
        if (!c.is_resolved()) return;  // sizing needs every footprint
    try {
        PipelineSettings s = settings();
        s.auto_board_size = true;
        const placer::BoardSize b = placer::BoardSizer{placer_config_for(s)}.suggest(mapped_design, rules_for(s));
        suggested_width_mm = nm_to_mm_f(b.width_nm);
        suggested_height_mm = nm_to_mm_f(b.height_nm);
    } catch (const std::exception&) {
        // Leave 0: the UI shows "unknown".
    }
}

void GuiState::snap_custom_size() {
    const placer::BoardSize b = placer::BoardSizer::clamp_and_snap(mm_to_nm(custom_width_mm), mm_to_nm(custom_height_mm));
    custom_width_mm = nm_to_mm_f(b.width_nm);
    custom_height_mm = nm_to_mm_f(b.height_nm);
}

bool GuiState::assign_footprint(std::string_view ref, std::string_view footprint_id) {
    if (!schematic_loaded || !is_builtin_selectable(footprint_id)) return false;
    const spice::SpiceComponent* c = circuit.find_component(ref);
    if (c == nullptr) return false;  // synthesized I/O headers are not overridable
    // Key by the schematic's own spelling so one part never has two entries.
    footprint::ComponentOverride& o = overrides[c->ref];
    o.footprint_id = std::string{footprint::find_footprint(footprint_id)->id};
    remap();
    log("Footprint of " + c->ref + " set to " + *o.footprint_id);
    return true;
}

bool GuiState::confirm_component(std::string_view ref) {
    if (!schematic_loaded) return false;
    const spice::SpiceComponent* c = circuit.find_component(ref);
    const footprint::MappedComponent* m = mapped_design.find(ref);
    if (c == nullptr || m == nullptr || !m->is_resolved()) return false;
    overrides.try_emplace(c->ref);  // presence alone confirms the suggestion
    remap();
    log("Confirmed " + c->ref + " as " + m->footprint_id);
    return true;
}

bool GuiState::clear_override(std::string_view ref) {
    const spice::SpiceComponent* c = circuit.find_component(ref);
    if (c == nullptr || overrides.erase(c->ref) == 0) return false;
    remap();
    log("Override of " + c->ref + " cleared");
    return true;
}

std::size_t GuiState::unconfirmed_count() const { return mapped_design.unconfirmed_refs().size(); }

PipelineGate GuiState::pipeline_gate() const {
    const auto block = [](PipelineBlock why, std::string msg) { return PipelineGate{false, why, std::move(msg)}; };
    if (!schematic_loaded) return block(PipelineBlock::NoSchematic, "Load a schematic first.");
    if (layer_count != 1 && layer_count != 2) return block(PipelineBlock::InvalidSettings, "Layer count must be 1 or 2.");
    if (!auto_board_size && (!(custom_width_mm > 0.0f) || !(custom_height_mm > 0.0f)))
        return block(PipelineBlock::InvalidSettings, "Custom board size must be positive.");
    if (mapped_design.has_unconfirmed_components()) {
        const auto refs = mapped_design.unconfirmed_refs();
        return block(PipelineBlock::UnconfirmedComponents,
                     std::to_string(refs.size()) + " component(s) need review: " + join(refs));
    }
    for (const footprint::MappedComponent& c : mapped_design.components)
        if (!c.is_resolved())
            return block(PipelineBlock::UnresolvedFootprints, c.ref + " has no footprint.");
    return {true, PipelineBlock::None, {}};
}

PipelineSettings GuiState::settings() const {
    return {layer_count, rule_preset, enable_mounting_holes, auto_board_size, custom_width_mm, custom_height_mm};
}

PipelineInputs GuiState::snapshot() const { return {asc_path, circuit, overrides, settings()}; }

void GuiState::apply(PipelineRun run) {
    for (std::string& l : run.log) {
        log_messages.push_back(std::move(l));  // already timestamped by the worker
    }
    if (log_messages.size() > kMaxLogLines)
        log_messages.erase(log_messages.begin(),
                           log_messages.begin() + static_cast<std::ptrdiff_t>(log_messages.size() - kMaxLogLines));
    last_error_message = run.error;
    pipeline_executed = run.success;
    routing_complete = run.routing_complete;
    // A run that failed before mapping carries an empty design: keep the
    // table the user is looking at.
    if (!run.mapped_design.components.empty()) mapped_design = std::move(run.mapped_design);
    placed_board = std::move(run.placed_board);
    routing_result = std::move(run.routing_result);
    jumper_result = std::move(run.jumper_result);
    pour_result = std::move(run.pour_result);
    outputs = std::move(run.outputs);
}

bool GuiState::run_pipeline() {
    const PipelineGate g = pipeline_gate();
    if (!g.allowed) {
        last_error_message = g.message;
        log("Pipeline blocked: " + g.message);
        return false;
    }
    apply(execute_pipeline(snapshot()));
    return pipeline_executed;
}

}  // namespace pcb::gui
