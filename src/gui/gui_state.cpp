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
#include <array>
#include <limits>
#include <map>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <exception>
#include <set>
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
    if (id.empty()) return false;
    const footprint::FootprintDef* f = footprint::find_footprint(id);
    return f != nullptr && !f->is_keepout_only;
}

/// @brief A path as a user pastes it: surrounding blanks removed, and the
///        double quotes of Explorer's "Copy as path" too. O(n).
[[nodiscard]] std::string clean_path(std::string_view s) {
    const auto junk = [](char c) { return c == ' ' || c == '\t' || c == '\r' || c == '\n' || c == '"'; };
    while (!s.empty() && junk(s.front())) s.remove_prefix(1);
    while (!s.empty() && junk(s.back())) s.remove_suffix(1);
    return std::string{s};
}

/// @brief Parses a schematic, turning every unusable input into an exception
///        with a message for the log panel.
/// @throws std::runtime_error (no path, directory, missing file, no parts),
///         spice::AscError (unreadable file).
[[nodiscard]] spice::CircuitGraph parse_checked(const std::string& path) {
    if (path.empty()) throw std::runtime_error("no file name given");
    const std::filesystem::path p = utf8_path(path);
    std::error_code ec;  // the non-throwing overloads: a bad drive letter is not exceptional here
    if (std::filesystem::is_directory(p, ec))
        throw std::runtime_error("this is a folder, not an LTspice .asc schematic");
    if (!std::filesystem::exists(p, ec)) throw std::runtime_error("file not found");
    spice::CircuitGraph g = spice::parse_asc_file(p);
    // An empty file, a blank sheet and a file of another format all end here:
    // the lexer skips unknown records, so nothing but the part count tells.
    if (g.components.empty()) throw std::runtime_error("the file contains no LTspice components (empty schematic?)");
    return g;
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
    // Project the real 2-layer board onto its B.Cu side (layer 1 -> 0): THT
    // pads and keepouts span both layers and are kept, F.Cu SMD lands are
    // dropped. (to_board(placed, rules, 1) would put the SMD lands on B.Cu,
    // where the pour would wrongly cut around them and give GND lands
    // thermal reliefs that do not exist.)
    const Board full = router::BoardBridge::to_board(placed, rules, 2);
    Board b{full.outline(), full.rules()};
    b.add_layer("B.Cu", Direction::Any);
    for (const Net& n : full.nets()) b.add_net(n.name());  // same order: NetIds stay valid
    const LayerMask copper = LayerMask::first_n(1);
    const LayerId bottom = LayerId::from_index(1);
    for (const Pad& fp : full.pads()) {
        if (!fp.on_layer(bottom)) continue;
        Pad pad = fp;
        pad.layers = copper;
        b.add_pad(std::move(pad));
    }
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
        r.mapped_design = footprint::ComponentMapper{}.map(in.circuit, in.overrides, s.rule_preset);
        if (r.mapped_design.has_unconfirmed_components())
            throw std::runtime_error("unconfirmed components: " + join(r.mapped_design.unconfirmed_refs()));
        log("Mapped " + std::to_string(r.mapped_design.components.size()) + " components (" +
            std::to_string(in.overrides.size()) + " overrides)");
        // SMD + LabDIY (and any other preset-dependent mapper warning) is
        // surfaced here, where the preset of THIS run is known.
        for (const footprint::MapWarning& w : r.mapped_design.warnings)
            if (w.message.find("SMD footprint") != std::string::npos) log("WARNING: " + w.ref + ": " + w.message);

        // 2. Placement.
        r.placed_board = placer::AutoPlacer::place(r.mapped_design, rules, placer_config_for(s));
        log("Placed on " + fmt_mm(r.placed_board.width_nm) + " x " + fmt_mm(r.placed_board.height_nm) +
            " mm, HPWL " + fmt_mm(r.placed_board.calculate_hpwl_nm(), 1) + " mm, " +
            std::to_string(r.placed_board.mounting_hole_count) + " M3 holes (" + std::to_string(static_cast<long>(ms())) +
            " ms)");

        // 3./4. Routing. Each branch fills the exported copper (board_paths,
        // board_jumpers), the nets left unrouted, and the 1-layer board +
        // layer-0 tracks the B.Cu ground pour is computed on.
        r.board_layer_count = s.layer_count;
        r.board_rules = rules;
        std::vector<router::RoutePath> pour_tracks;
        Board pour_board;
        bool fabricate = true;  // false: incomplete board, no Gerber package
        if (s.layer_count == 2) {
            r.routing_result = router::BoardBridge::route(r.placed_board, rules, 2);
            const router::RoutingResult& rr = r.routing_result;
            log("Routed 2 layers: " + std::to_string(rr.routed_paths.size()) + "/" + std::to_string(rr.routable_nets) +
                " nets, wire length " + fmt_mm(rr.total_wirelength_nm, 1) + " mm, " + std::to_string(rr.via_count) +
                " vias, " + std::to_string(rr.iterations) + " iterations (" + std::to_string(static_cast<long>(ms())) +
                " ms)");
            r.board_paths = rr.routed_paths;
            r.unrouted_nets = rr.unrouted_net_names;
            pour_board = two_layer_pour_board(r.placed_board, rules, rr.routed_paths, pour_tracks);
        } else if (in.one_layer_strategy == OneLayerStrategy::WireJumpers) {
            r.jumper_result = router::WireJumperSynthesizer::route_with_jumpers(r.placed_board, rules);
            const router::JumperRoutingResult& jr = r.jumper_result;
            log("Routed 1 layer (B.Cu) with wire jumpers: wire length " + fmt_mm(jr.total_wirelength_nm, 1) +
                " mm, 0 vias, " + std::to_string(jr.jumpers.size()) + " wire jumpers (" +
                fmt_mm(jr.total_jumper_length_nm, 1) + " mm of wire) (" + std::to_string(static_cast<long>(ms())) +
                " ms)");
            r.board_paths = jr.bottom_layer_paths;
            r.board_jumpers = jr.jumpers;
            r.unrouted_nets = jr.unrouted_net_names;
            pour_board = jr.physical_board;
            pour_tracks = jr.bottom_layer_paths;
        } else {
            // Planar attempt on B.Cu alone, capped like the jumper planner's
            // step 1: a deadlocked 1-layer PathFinder only grinds on.
            router::RoutingConfig cfg;
            cfg.max_iterations = router::JumperConfig{}.planar_max_iterations;
            r.routing_result = router::BoardBridge::route(r.placed_board, rules, 1, cfg);
            const router::RoutingResult& rr = r.routing_result;
            log("Routed 1 layer (B.Cu): " + std::to_string(rr.routed_paths.size() - rr.conflicted_net_names.size()) +
                "/" + std::to_string(rr.routable_nets) + " nets clean, wire length " +
                fmt_mm(rr.total_wirelength_nm, 1) + " mm (" + std::to_string(static_cast<long>(ms())) + " ms)");
            // A conflicted net's copper overlaps a foreign net (a short):
            // only clean nets are kept as copper, the rest become airwires.
            const std::set<std::string> conflicted(rr.conflicted_net_names.begin(), rr.conflicted_net_names.end());
            for (const router::RoutePath& p : rr.routed_paths)
                if (!conflicted.contains(p.net_name)) r.board_paths.push_back(p);
            r.unrouted_nets = rr.unrouted_net_names;
            if (!rr.success && in.one_layer_strategy == OneLayerStrategy::DetectDeadlock) {
                // Stop here: the user picks the way out (modal dialog).
                r.deadlock = true;
                log("WARNING: 1-layer routing deadlock: " + std::to_string(r.unrouted_nets.size()) +
                    " net(s) cannot be routed without crossing other tracks: " + join(r.unrouted_nets));
                log("Choose: add wire jumpers, convert to 2 copper layers, or export incomplete");
                r.pour_result = {};
                return r;
            }
            fabricate = rr.success;
            pour_board = router::BoardBridge::to_board(r.placed_board, rules, 1);
            pour_tracks = r.board_paths;
        }
        r.routing_complete = r.unrouted_nets.empty();
        if (!r.routing_complete) log("WARNING: unrouted nets (airwires): " + join(r.unrouted_nets));

        // 4b. Independent DRC of the copper about to be exported (Phase 6A).
        //     Informational: an incomplete export legitimately has open pins.
        r.drc_report = router::DrcChecker::verify(r.placed_board, rules, r.board_paths, r.board_jumpers, s.layer_count);
        r.drc_ran = true;
        {
            const std::vector<std::string> lines = r.drc_report.summary_lines(20);
            const std::string prefix = r.drc_report.passed() ? "" : "WARNING: ";
            for (const std::string& l : lines) log(prefix + l);
        }

        // 5. Ground pour on B.Cu.
        r.pour_result = plane::GroundPourEngine::generate(pour_board, pour_tracks, rules);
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
        o.kicad_written = exporter::KiCadPcbWriter::write(o.kicad_pcb.string(), r.placed_board, r.board_paths, rules,
                                                          pr, r.board_jumpers, s.layer_count);
        log(o.kicad_written ? "Wrote " + o.kicad_pcb.string() : "ERROR: could not write " + o.kicad_pcb.string());
        o.fabrication_dir = o.output_dir / "fabrication";
        if (fabricate) {
            o.fabrication_written = exporter::FabricationExporter::export_package(
                o.fabrication_dir.string(), r.placed_board, r.board_paths, pr, rules, r.board_jumpers, s.layer_count);
            log(o.fabrication_written ? "Wrote " + std::to_string(s.layer_count) + "-layer Gerber + drill package to " +
                                            o.fabrication_dir.string()
                                      : "ERROR: could not write the fabrication package to " + o.fabrication_dir.string());
        } else {
            // Gerbers of a board with open connections would manufacture a
            // non-working PCB; the .kicad_pcb keeps the airwires so the
            // routing can be finished in KiCad.
            log("Incomplete board: Gerber package withheld; finish the airwires in KiCad (" +
                o.kicad_pcb.filename().string() + ")");
        }
        r.incomplete_export = !fabricate;
        r.success = o.kicad_written && (!fabricate || o.fabrication_written);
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

std::vector<Point> router_conflict_points(const router::RoutingResult& rr, Coord bucket_nm) {
    std::vector<Point> out;
    if (rr.conflict_cells == 0 || bucket_nm <= 0) return out;
    // NetRoute::cells is sorted and unique per net, so a node counted twice
    // is claimed by two different nets: a real overlap of their copper.
    std::map<std::uint32_t, int> users;
    for (const router::NetRoute& nr : rr.routes.routes)
        for (const grid::CellIndex c : nr.cells) ++users[c.value()];
    std::set<std::pair<Wide, Wide>> buckets;
    for (const auto& [cell, n] : users) {
        if (n < 2) continue;
        const Point p = rr.grid.xf.to_nm(rr.grid.grid.pos(grid::CellIndex{cell}));
        // floor_div: buckets stay aligned across the origin (negative nm cannot
        // occur on a board, but the rounding direction is then irrelevant).
        if (buckets.emplace(floor_div(p.x, bucket_nm), floor_div(p.y, bucket_nm)).second) out.push_back(p);
    }
    return out;
}

std::optional<std::string> first_schematic_path(std::span<const std::string> paths) {
    for (const std::string& p : paths) {
        if (p.size() < 4) continue;
        std::string ext = p.substr(p.size() - 4);
        for (char& c : ext) c = static_cast<char>(c >= 'A' && c <= 'Z' ? c - 'A' + 'a' : c);  // ASCII only: UTF-8 safe
        if (ext == ".asc") return p;
    }
    return std::nullopt;
}

std::vector<std::array<Point, 2>> ratsnest(const placer::PlacedBoard& placed,
                                           const std::vector<std::string>& unrouted_nets) {
    std::vector<std::array<Point, 2>> out;
    if (unrouted_nets.empty()) return out;
    const std::set<std::string> wanted(unrouted_nets.begin(), unrouted_nets.end());
    std::map<std::string, std::vector<Point>> pins;  // net name → absolute pad centres
    for (const placer::PlacedComponent& c : placed.components) {
        if (!c.component.is_resolved()) continue;
        const auto& pads = c.footprint().pads;
        const std::vector<Point> pos = c.absolute_pad_positions();
        for (std::size_t i = 0; i < pads.size(); ++i) {
            const spice::NetId n = c.component.net_of_pad(pads[i].pin);
            if (!n.valid()) continue;
            const std::string name = placed.net_name(n);
            if (wanted.contains(name)) pins[name].push_back(pos[i]);
        }
    }
    // Prim's minimum spanning tree per net (Euclidean, exact in 128-bit-safe
    // Wide arithmetic): the shortest set of airwires that connects all pins.
    for (auto& [name, pts] : pins) {
        const std::size_t k = pts.size();
        if (k < 2) continue;
        std::vector<bool> in_tree(k, false);
        std::vector<Wide> best(k, std::numeric_limits<Wide>::max());
        std::vector<std::size_t> from(k, 0);
        best[0] = 0;
        for (std::size_t step = 0; step < k; ++step) {
            std::size_t u = k;
            for (std::size_t i = 0; i < k; ++i)
                if (!in_tree[i] && (u == k || best[i] < best[u])) u = i;
            in_tree[u] = true;
            if (step > 0) out.push_back({pts[from[u]], pts[u]});
            for (std::size_t v = 0; v < k; ++v)
                if (!in_tree[v] && dist2(pts[u], pts[v]) < best[v]) {
                    best[v] = dist2(pts[u], pts[v]);
                    from[v] = u;
                }
        }
    }
    return out;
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

void GuiState::reset_results() {
    placed_board = {};
    routing_result = {};
    jumper_result = {};
    pour_result = {};
    outputs = {};
    pipeline_executed = routing_complete = false;
    board_paths.clear();
    board_jumpers.clear();
    board_layer_count = 0;
    unrouted_nets.clear();
    deadlock_pending = incomplete_export = false;
    drc_report = {};
    drc_ran = false;
    ++result_generation;  // the canvas drops its cached geometry
}

bool GuiState::load_schematic(const std::string& raw_path) {
    // A copy, because the caller may pass state.asc_path itself.
    const std::string path = clean_path(raw_path);
    try {
        spice::CircuitGraph g = parse_checked(path);
        if (path != asc_path) {  // a different design: old decisions and the old board do not apply
            overrides.clear();
            reset_results();
        }
        asc_path = path;
        circuit = std::move(g);
        schematic_loaded = true;
        last_error_message.clear();
        remap();
        log("Loaded " + path + ": " + std::to_string(circuit.components.size()) + " components, " +
            std::to_string(circuit.nets.size()) + " nets, " + std::to_string(circuit.external_ports.size()) +
            " external ports, " + std::to_string(circuit.warnings.size()) + " parser warnings");
        for (std::size_t i = 0; i < circuit.warnings.size(); ++i) {
            if (i == kMaxLoggedWarnings) {
                log("... and " + std::to_string(circuit.warnings.size() - i) + " more parser warnings");
                break;
            }
            const spice::ParseWarning& w = circuit.warnings[i];
            log("WARNING: " + (w.line > 0 ? "line " + std::to_string(w.line) + ": " : std::string{}) + w.message);
        }
        log_map_warnings({});
        if (const std::size_t n = unconfirmed_count(); n > 0)
            log(std::to_string(n) + " component(s) need review: " + join(mapped_design.unconfirmed_refs()));
        return true;
    } catch (const std::exception& e) {
        schematic_loaded = false;
        circuit = {};
        mapped_design = {};
        reset_results();  // also closes a pending deadlock dialog: its design is gone
        suggested_width_mm = suggested_height_mm = 0.0f;
        last_error_message = std::string{"Cannot load "} + path + ": " + e.what();
        log("ERROR: " + last_error_message);
        return false;
    }
}

void GuiState::log_map_warnings(std::string_view ref) {
    std::size_t n = 0;
    for (const footprint::MapWarning& w : mapped_design.warnings) {
        if (!ref.empty() && !spice::iequals(w.ref, ref)) continue;
        if (++n > kMaxLoggedWarnings) continue;
        log("WARNING: " + (w.ref.empty() ? std::string{} : w.ref + ": ") + w.message);
    }
    if (n > kMaxLoggedWarnings) log("... and " + std::to_string(n - kMaxLoggedWarnings) + " more mapping warnings");
}

void GuiState::remap() {
    mapped_design = footprint::ComponentMapper{}.map(circuit, overrides, rule_preset);
    pipeline_executed = false;  // the results no longer describe this design
    deadlock_pending = false;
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

// Lifetime rule of the three functions below: remap() REPLACES mapped_design,
// so every pointer, reference or string_view into it dies there (`ref` itself
// may be such a view). Anything needed afterwards is copied first; `c` points
// into `circuit`, which remap() only reads, and stays valid.

bool GuiState::assign_footprint(std::string_view ref, std::string_view footprint_id) {
    if (!schematic_loaded || !is_builtin_selectable(footprint_id)) return false;
    const spice::SpiceComponent* c = circuit.find_component(ref);
    if (c == nullptr) return false;  // synthesized I/O headers are not overridable
    // Key by the schematic's own spelling so one part never has two entries.
    footprint::ComponentOverride& o = overrides[c->ref];
    o.footprint_id = std::string{footprint::find_footprint(footprint_id)->id};
    remap();
    log("Footprint of " + c->ref + " set to " + *o.footprint_id);
    log_if_still_locked(c->ref);
    return true;
}

bool GuiState::confirm_component(std::string_view ref) {
    if (!schematic_loaded) return false;
    const spice::SpiceComponent* c = circuit.find_component(ref);
    const footprint::MappedComponent* m = mapped_design.find(ref);
    if (c == nullptr || m == nullptr) return false;
    if (!has_valid_suggestion(*m)) {
        log("Cannot confirm " + c->ref + ": no footprint is suggested; choose one from the list first");
        return false;
    }
    const std::string footprint_id = m->footprint_id;  // `m` dangles after remap()
    overrides.try_emplace(c->ref);  // presence alone confirms the suggestion
    remap();
    log("Confirmed " + c->ref + " as " + footprint_id);
    log_if_still_locked(c->ref);
    return true;
}

void GuiState::log_if_still_locked(std::string_view ref) {
    const footprint::MappedComponent* m = mapped_design.find(ref);
    if (m != nullptr && m->confidence == spice::FootprintConfidence::NeedsReview) log_map_warnings(ref);
}

std::size_t GuiState::confirm_all_suggested() {
    if (!schematic_loaded) return 0;
    // Collect first, then re-map once: O(n) maps would be O(n²) pins of work,
    // and the loop would iterate the vector remap() replaces.
    std::vector<std::string> refs;
    for (const footprint::MappedComponent& m : mapped_design.components)
        if (can_confirm(m)) refs.push_back(m.ref);
    if (refs.empty()) return 0;
    for (const std::string& ref : refs) overrides.try_emplace(ref);
    remap();
    const std::vector<std::string> left = mapped_design.unconfirmed_refs();
    const std::size_t confirmed = static_cast<std::size_t>(std::ranges::count_if(
        refs, [&](const std::string& r) { return std::ranges::find(left, r) == left.end(); }));
    log("Confirmed " + std::to_string(confirmed) + " suggested footprint(s): " + join(refs));
    if (!left.empty()) log(std::to_string(left.size()) + " component(s) still need review: " + join(left));
    return confirmed;
}

bool GuiState::has_valid_suggestion(const footprint::MappedComponent& m) noexcept {
    return !m.footprint_id.empty() && m.is_resolved() && !m.footprint->pads.empty();
}

bool GuiState::can_confirm(const footprint::MappedComponent& m) const {
    return m.confidence == spice::FootprintConfidence::NeedsReview && !m.is_generated_io_header &&
           has_valid_suggestion(m) && !overrides.contains(m.ref);
}

std::size_t GuiState::confirmable_count() const {
    return static_cast<std::size_t>(std::ranges::count_if(
        mapped_design.components, [&](const footprint::MappedComponent& m) { return can_confirm(m); }));
}

bool GuiState::clear_override(std::string_view ref) {
    const spice::SpiceComponent* c = circuit.find_component(ref);
    if (!schematic_loaded || c == nullptr || overrides.erase(c->ref) == 0) return false;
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

PipelineInputs GuiState::snapshot(OneLayerStrategy strategy) const {
    return {asc_path, circuit, overrides, settings(), strategy};
}

PipelineInputs GuiState::resolution_inputs(DeadlockResolution choice) {
    deadlock_pending = false;
    switch (choice) {
        case DeadlockResolution::AddWireJumpers:
            log("Deadlock resolution: add wire jumpers");
            return snapshot(OneLayerStrategy::WireJumpers);
        case DeadlockResolution::ConvertToTwoLayers:
            log("Deadlock resolution: convert to 2 copper layers");
            layer_count = 2;  // the settings panel shows the switch
            return snapshot();
        case DeadlockResolution::ExportIncomplete:
            log("Deadlock resolution: export incomplete (airwires left open)");
            return snapshot(OneLayerStrategy::ExportIncomplete);
    }
    return snapshot();
}

bool GuiState::resolve_deadlock(DeadlockResolution choice) {
    if (!deadlock_pending || !pipeline_gate().allowed) return false;
    apply(execute_pipeline(resolution_inputs(choice)));
    return pipeline_executed;
}

void GuiState::dismiss_deadlock() {
    if (!deadlock_pending) return;
    deadlock_pending = false;
    log("Deadlock dialog dismissed: nothing exported");
}

void GuiState::apply(PipelineRun run) {
    for (std::string& l : run.log) {
        log_messages.push_back(std::move(l));  // already timestamped by the worker
    }
    if (log_messages.size() > kMaxLogLines)
        log_messages.erase(log_messages.begin(),
                           log_messages.begin() + static_cast<std::ptrdiff_t>(log_messages.size() - kMaxLogLines));
    last_error_message = run.error;
    pipeline_executed = run.success;
    deadlock_pending = run.deadlock;
    incomplete_export = run.incomplete_export;
    board_paths = std::move(run.board_paths);
    board_jumpers = std::move(run.board_jumpers);
    board_layer_count = run.board_layer_count;
    board_rules = run.board_rules;
    unrouted_nets = std::move(run.unrouted_nets);
    routing_complete = run.routing_complete;
    // A run that failed before mapping carries an empty design: keep the
    // table the user is looking at.
    if (!run.mapped_design.components.empty()) mapped_design = std::move(run.mapped_design);
    placed_board = std::move(run.placed_board);
    routing_result = std::move(run.routing_result);
    jumper_result = std::move(run.jumper_result);
    pour_result = std::move(run.pour_result);
    outputs = std::move(run.outputs);
    drc_report = std::move(run.drc_report);
    drc_ran = run.drc_ran;
    ++result_generation;  // the canvas re-caches geometry and re-fits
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
