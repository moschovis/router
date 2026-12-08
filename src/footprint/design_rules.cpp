// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
#include "footprint/design_rules.hpp"

namespace pcb::footprint {

std::string_view to_string(RulePreset p) noexcept {
    return p == RulePreset::LabDIY ? "LabDIY" : "FabHouse";
}

DesignRules DesignRules::for_preset(RulePreset p) noexcept {
    DesignRules r;
    r.preset = p;
    switch (p) {
        case RulePreset::LabDIY:
            r.track_width         = mm(0.80);
            r.clearance           = mm(0.40);
            r.via_diameter        = mm(1.60);
            r.via_drill           = mm(0.80);
            r.min_pad_diameter    = mm(1.80);
            r.edge_clearance      = mm(1.00);
            r.pour_clearance      = mm(0.50);
            r.thermal_spoke_width = mm(0.50);
            r.thermal_gap         = mm(0.50);
            break;
        case RulePreset::FabHouse:
            r.track_width         = mm(0.25);
            r.clearance           = mm(0.20);
            r.via_diameter        = mm(0.80);
            r.via_drill           = mm(0.40);
            r.min_pad_diameter    = mm(1.60);
            r.edge_clearance      = mm(0.50);
            r.pour_clearance      = mm(0.30);
            r.thermal_spoke_width = mm(0.30);
            r.thermal_gap         = mm(0.30);
            break;
    }
    return r;
}

Coord DesignRules::min_trace_to_trace_center_nm() const noexcept {
    // w/2 + c + w/2 == w + c exactly, even for odd w.
    return track_width + clearance;
}

Coord DesignRules::min_trace_to_pad_center_nm(Coord pad_d) const noexcept {
    return clearance + ceil_div(pad_d + track_width, 2);
}

bool DesignRules::can_route_between_pads(Coord pitch, Coord pad_d) const noexcept {
    return pitch - pad_d >= 2 * clearance + track_width;
}

pcb::DesignRules DesignRules::to_board_rules(Coord grid_step) const noexcept {
    pcb::DesignRules b;
    b.track_width    = track_width;
    b.clearance      = clearance;
    b.via_diameter   = via_diameter;
    b.via_drill      = via_drill;
    b.edge_clearance = edge_clearance;
    b.grid_step      = grid_step;
    return b;
}

}  // namespace pcb::footprint
