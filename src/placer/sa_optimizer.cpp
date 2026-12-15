// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file sa_optimizer.cpp
// @brief Simulated annealing engine: precomputed per-rotation geometry,
//        incremental per-net HPWL, hard legality filter, Metropolis loop
//        (see sa_optimizer.hpp for the algorithm and its invariants).
#include "placer/sa_optimizer.hpp"

#include "placer/decoupling.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <optional>
#include <random>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace pcb::placer {

namespace {

using Pt  = Point2D<std::int64_t>;
using Box = Rect<std::int64_t>;

constexpr std::int64_t P = kPlacementPitch;

[[nodiscard]] std::int64_t snap_nearest(std::int64_t v) noexcept { return floor_div(v + P / 2, P) * P; }
[[nodiscard]] Box translated(const Box& b, Pt o) noexcept { return {b.min + o, b.max + o}; }
[[nodiscard]] int rot_index(Rotation90 r) noexcept { return r == Rotation90::Deg0 ? 0 : 1; }
[[nodiscard]] Rotation90 toggled(Rotation90 r) noexcept {
    return r == Rotation90::Deg0 ? Rotation90::Deg90 : Rotation90::Deg0;
}

/// @brief Position + rotation: the whole mutable state of one part.
struct Pose {
    Pt         origin{};
    Rotation90 rot = Rotation90::Deg0;
};

/// @brief Geometry precomputed for both rotations, so a move never rotates
///        a footprint again: index 0 = Deg0, 1 = Deg90.
struct Geometry {
    std::array<Box, 2>             extent{};  ///< local extent
    std::array<Pt, 2>              centre{};  ///< extent centre snapped to the grid (local)
    std::array<std::vector<Pt>, 2> pads;      ///< local pad centres, FootprintDef::pads order
    bool                           anchored = false;
    std::optional<BoardEdge>       edge;
};

/// @brief One pin of a net: (part index, pad index in FootprintDef::pads).
struct NetPin {
    std::uint32_t comp = 0;
    std::uint32_t pad  = 0;
};

/// @brief Portable random source on top of mt19937 (see header: determinism).
class Rng {
public:
    explicit Rng(std::uint32_t seed) : gen_{seed} {}
    /// @return Uniform-ish integer in [0, n), n ≥ 1: multiply-shift of the
    ///         32-bit output (bias < n / 2³², irrelevant for move selection).
    std::uint32_t below(std::uint32_t n) {
        return static_cast<std::uint32_t>((std::uint64_t{static_cast<std::uint32_t>(gen_())} * n) >> 32);
    }
    /// @return Real in [0, 1) with 32-bit resolution.
    double unit() { return static_cast<double>(static_cast<std::uint32_t>(gen_())) * (1.0 / 4294967296.0); }

private:
    std::mt19937 gen_;
};

/// @brief The annealing state machine for one run.
class Annealer {
public:
    Annealer(const PlacedBoard& b, const footprint::DesignRules& rules, const PlacerConfig& cfg)
        : board_{b}, cfg_{cfg}, gap_{min_component_gap_nm(rules)}, edge_{cfg.edge_clearance_nm}, rng_{cfg.random_seed} {
        const std::size_t n = b.components.size();
        geom_.resize(n);
        pose_.resize(n);
        box_.resize(n);
        comp_nets_.resize(n);
        std::unordered_map<spice::NetId, std::uint32_t> net_index;
        for (std::uint32_t i = 0; i < n; ++i) {
            const PlacedComponent& c = b.components[i];
            const footprint::FootprintDef& fp = c.footprint();
            Geometry& g = geom_[i];
            for (int r = 0; r < 2; ++r) {
                const footprint::Rotation90 fr = to_footprint_rotation(r == 0 ? Rotation90::Deg0 : Rotation90::Deg90);
                g.extent[r] = rotate_box(fp.extent(), fr);
                const Pt c0 = g.extent[r].center();
                g.centre[r] = {snap_nearest(c0.x), snap_nearest(c0.y)};
                for (const footprint::PadDef& p : fp.pads) g.pads[r].push_back(footprint::rotate(p.pos, fr));
            }
            g.anchored = c.edge.has_value();
            g.edge = c.edge;
            (g.anchored ? anchored_ : interior_).push_back(i);
            pose_[i] = {c.origin, c.rotation};
            box_[i] = abs_box(i, pose_[i]);

            // Net membership (pins with an invalid net are unconnected).
            for (std::uint32_t k = 0; k < fp.pads.size(); ++k) {
                const spice::NetId net = c.component.net_of_pad(fp.pads[k].pin);
                if (!net.valid()) continue;
                auto [it, inserted] = net_index.try_emplace(net, static_cast<std::uint32_t>(nets_.size()));
                if (inserted) nets_.emplace_back();
                nets_[it->second].push_back({i, k});
                auto& cn = comp_nets_[i];
                if (std::ranges::find(cn, it->second) == cn.end()) cn.push_back(it->second);
            }
        }
        if (cfg.decoupling_weight > 0) pairs_ = find_decoupling_pairs(b);
        // Cost terms: 0 .. nets−1 are nets, the rest decoupling pairs. One
        // index space lets the incremental update treat both alike.
        for (std::uint32_t k = 0; k < pairs_.size(); ++k) {
            const DecouplingPair& p = pairs_[k];
            const auto pad_index = [&](std::size_t comp, std::uint32_t pin) {
                const auto& pads = b.components[comp].footprint().pads;
                return static_cast<std::uint32_t>(std::ranges::find(pads, pin, &footprint::PadDef::pin) - pads.begin());
            };
            pair_pins_.push_back({NetPin{static_cast<std::uint32_t>(p.cap), pad_index(p.cap, p.cap_pad)},
                                  NetPin{static_cast<std::uint32_t>(p.ic), pad_index(p.ic, p.ic_pad)}});
            const auto term = static_cast<std::uint32_t>(nets_.size()) + k;
            comp_nets_[p.cap].push_back(term);
            comp_nets_[p.ic].push_back(term);
        }
        const std::size_t terms = nets_.size() + pairs_.size();
        term_cost_.resize(terms);
        net_stamp_.assign(terms, 0);
        moving_.assign(n, 0);
        cost_ = 0;
        for (std::uint32_t k = 0; k < terms; ++k) cost_ += (term_cost_[k] = cost_of_term(k));
    }

    /// @brief The full layout is legal under the optimiser's rules.
    [[nodiscard]] bool all_legal() const {
        for (std::uint32_t i = 0; i < box_.size(); ++i) {
            if (!inside_and_clear(box_[i])) return false;
            for (std::uint32_t j = i + 1; j < box_.size(); ++j)
                if (too_close(box_[i], box_[j])) return false;
        }
        return true;
    }

    /// @brief Runs the schedule; fills `st`; returns the best poses.
    std::vector<Pose> run(AnnealingStats& st) {
        st.initial_hpwl_nm = st.best_hpwl_nm = hpwl();
        st.initial_cost_nm = st.best_cost_nm = cost_;
        st.decoupling_pairs = pairs_.size();
        best_ = pose_;
        best_cost_ = cost_;
        if (interior_.empty() && anchored_.empty()) return best_;  // nothing to move

        const double t0 = cfg_.initial_temperature > 0 ? cfg_.initial_temperature : calibrate();
        const double tmin = cfg_.min_temperature > 0 ? cfg_.min_temperature : t0 / 1000.0;
        const std::uint64_t per_level =
            static_cast<std::uint64_t>(std::max(1, cfg_.steps_per_component)) * pose_.size();
        // Attempt cap: on a crowded board most proposals may be infeasible;
        // without a cap a level could spin forever.
        const std::uint64_t max_attempts = 8 * per_level;
        st.initial_temperature = t0;

        double t = t0;
        while (t >= tmin) {
            std::uint64_t feasible = 0, attempts = 0;
            while (feasible < per_level && attempts < max_attempts) {
                ++attempts;
                ++st.proposed;
                Move m;
                if (!propose(m) || !feasible_move(m)) {
                    ++st.infeasible;  // rejected before Metropolis; no schedule step
                    continue;
                }
                ++feasible;
                const std::int64_t delta = apply(m);
                // Metropolis criterion. delta is in nm, t in nm: their ratio is
                // dimensionless. Downhill or neutral moves are always taken.
                const bool accept = delta <= 0 || rng_.unit() < std::exp(-static_cast<double>(delta) / t);
                if (!accept) {
                    revert(m);
                    continue;
                }
                ++st.accepted;
                if (delta > 0) ++st.uphill_accepted;
                if (cost_ < best_cost_) {  // best-so-far snapshot, O(n) on improvement only
                    best_cost_ = cost_;
                    best_ = pose_;
                    st.best_hpwl_nm = hpwl();
                }
            }
            ++st.temperature_levels;
            t *= cfg_.cooling_rate;
        }
        st.final_temperature = t;
        st.best_cost_nm = best_cost_;
        return best_;
    }

private:
    /// Parts one move may touch: an IC and up to 11 capacitors.
    static constexpr std::size_t kMaxMoved = 12;

    /// @brief One proposed change: the moved parts with their new poses. Fixed
    ///        arrays, because a run evaluates ~10⁶ of these.
    struct Move {
        std::size_t                          count = 0;
        std::array<std::uint32_t, kMaxMoved> comp{};
        std::array<Pose, kMaxMoved>          to{};
        std::array<Pose, kMaxMoved>          from{};
        std::array<Box, kMaxMoved>           box_from{};
    };

    /// @return Σ HPWL of the nets (without the decoupling terms). O(nets).
    [[nodiscard]] std::int64_t hpwl() const {
        std::int64_t sum = 0;
        for (std::size_t k = 0; k < nets_.size(); ++k) sum += term_cost_[k];
        return sum;
    }

    [[nodiscard]] Box abs_box(std::uint32_t i, const Pose& p) const {
        return translated(geom_[i].extent[rot_index(p.rot)], p.origin);
    }
    [[nodiscard]] Pt centre_of(std::uint32_t i, const Pose& p) const {
        return p.origin + geom_[i].centre[rot_index(p.rot)];
    }

    /// @brief Inside the edge clearance and outside all keepouts. O(k).
    [[nodiscard]] bool inside_and_clear(const Box& a) const {
        if (a.min.x < edge_ || a.min.y < edge_ || a.max.x > board_.width_nm - edge_ ||
            a.max.y > board_.height_nm - edge_)
            return false;
        return std::ranges::none_of(board_.keepouts, [&](const auto& k) { return rect_enters_circle(a, k); });
    }
    /// @brief Free space between two extents is less than one routing channel.
    [[nodiscard]] bool too_close(const Box& a, const Box& b) const { return interiors_overlap(a.inflated(gap_), b); }

    /// @brief Draws a random move. @return false if the drawn kind is impossible.
    bool propose(Move& m) {
        if (!pairs_.empty() && rng_.below(5) == 0) return propose_decoupling(m);
        enum class Kind { Translate, Rotate, Swap, Slide };
        const std::uint32_t r = rng_.below(100);
        const std::size_t ni = interior_.size();
        Kind kind = r < 45 ? Kind::Translate : r < 60 ? Kind::Rotate : r < 80 ? Kind::Swap : Kind::Slide;
        // Fall back to a move that is possible on this board.
        if (kind == Kind::Swap && ni < 2) kind = Kind::Translate;
        if (kind == Kind::Slide && anchored_.empty()) kind = Kind::Translate;
        if (kind != Kind::Slide && ni == 0) {
            if (anchored_.empty()) return false;
            kind = Kind::Slide;
        }

        if (kind == Kind::Translate) {
            // (a) Translate: ±1..max steps along one axis.
            const std::uint32_t i = interior_[rng_.below(static_cast<std::uint32_t>(ni))];
            const auto steps = static_cast<std::int64_t>(
                1 + rng_.below(static_cast<std::uint32_t>(std::max(1, cfg_.max_translate_grid_steps))));
            const std::int64_t d = (rng_.below(2) == 0 ? -steps : steps) * P;
            Pose p = pose_[i];
            (rng_.below(2) == 0 ? p.origin.x : p.origin.y) += d;
            return single(m, i, p);
        }
        if (kind == Kind::Rotate) {
            // (b) Rotate about the snapped extent centre: origin' = origin + c_old − c_new
            // keeps the body roughly in place and the origin on the grid.
            const std::uint32_t i = interior_[rng_.below(static_cast<std::uint32_t>(ni))];
            Pose p = pose_[i];
            const Pt c = centre_of(i, p);
            p.rot = toggled(p.rot);
            p.origin = c - geom_[i].centre[rot_index(p.rot)];
            return single(m, i, p);
        }
        if (kind == Kind::Swap) {
            // (c) Swap: each part moves its snapped centre onto the other's.
            const std::uint32_t a = interior_[rng_.below(static_cast<std::uint32_t>(ni))];
            std::uint32_t b = interior_[rng_.below(static_cast<std::uint32_t>(ni - 1))];
            if (b == a) b = interior_[ni - 1];  // uniform over the others
            Pose pa = pose_[a], pb = pose_[b];
            const Pt ca = centre_of(a, pa), cb = centre_of(b, pb);
            pa.origin = cb - geom_[a].centre[rot_index(pa.rot)];
            pb.origin = ca - geom_[b].centre[rot_index(pb.rot)];
            m.count = 2;
            m.comp = {a, b};
            m.to = {pa, pb};
            return true;
        }
        // (d) Slide a connector ±1 step along its edge; the perpendicular
        // coordinate is untouched, so its snug distance to the outline holds.
        const std::uint32_t i = anchored_[rng_.below(static_cast<std::uint32_t>(anchored_.size()))];
        Pose p = pose_[i];
        const std::int64_t d = rng_.below(2) == 0 ? -P : P;
        const BoardEdge e = *geom_[i].edge;
        (e == BoardEdge::West || e == BoardEdge::East ? p.origin.y : p.origin.x) += d;
        return single(m, i, p);
    }

    /// @brief Moves (e) and (f): an IC with its capacitors, or one capacitor
    ///        around its supply pin. Only called when a pair exists.
    bool propose_decoupling(Move& m) {
        const auto k = rng_.below(static_cast<std::uint32_t>(pairs_.size()));
        const DecouplingPair& p = pairs_[k];
        if (rng_.below(2) == 0) {
            const auto steps = static_cast<std::int64_t>(
                1 + rng_.below(static_cast<std::uint32_t>(std::max(1, cfg_.max_translate_grid_steps))));
            const std::int64_t d = (rng_.below(2) == 0 ? -steps : steps) * P;
            const Pt shift = rng_.below(2) == 0 ? Pt{d, 0} : Pt{0, d};
            const auto add = [&](std::size_t i) {
                m.comp[m.count] = static_cast<std::uint32_t>(i);
                m.to[m.count] = {pose_[i].origin + shift, pose_[i].rot};
                ++m.count;
            };
            add(p.ic);
            for (const DecouplingPair& q : pairs_)
                if (q.ic == p.ic && m.count < kMaxMoved) add(q.cap);
            return true;
        }
        const auto [cap, pin] = pair_pins_[k];
        const std::int64_t reach = std::max<std::int64_t>(1, cfg_.decoupling_target_nm / P);
        const auto offset = [&] {
            return (static_cast<std::int64_t>(rng_.below(static_cast<std::uint32_t>(2 * reach + 1))) - reach) * P;
        };
        Pose to;
        to.rot = rng_.below(2) == 0 ? Rotation90::Deg0 : Rotation90::Deg90;
        const Pt target = pad_position(pin), local = geom_[cap.comp].pads[rot_index(to.rot)][cap.pad];
        const std::int64_t dx = offset(), dy = offset();  // two statements' order is fixed; arguments' is not
        to.origin = {snap_nearest(target.x - local.x) + dx, snap_nearest(target.y - local.y) + dy};
        return single(m, cap.comp, to);
    }

    static bool single(Move& m, std::uint32_t i, const Pose& p) {
        m.count = 1;
        m.comp[0] = i;
        m.to[0] = p;
        return true;
    }

    /// @brief Hard filter: the layout after the move would be legal. O(n + k).
    [[nodiscard]] bool feasible_move(const Move& m) {
        std::array<Box, kMaxMoved> nb{};
        for (std::size_t s = 0; s < m.count; ++s) {
            nb[s] = abs_box(m.comp[s], m.to[s]);
            if (!inside_and_clear(nb[s])) return false;
            for (std::size_t t = 0; t < s; ++t)
                if (too_close(nb[s], nb[t])) return false;
        }
        for (std::size_t s = 0; s < m.count; ++s) moving_[m.comp[s]] = 1;
        bool ok = true;
        for (std::uint32_t j = 0; ok && j < box_.size(); ++j) {
            if (moving_[j] != 0) continue;  // its old box is about to disappear
            for (std::size_t s = 0; ok && s < m.count; ++s) ok = !too_close(nb[s], box_[j]);
        }
        for (std::size_t s = 0; s < m.count; ++s) moving_[m.comp[s]] = 0;
        return ok;
    }

    /// @return Absolute position of a pad in the current layout. O(1).
    [[nodiscard]] Pt pad_position(const NetPin& p) const {
        const Pose& ps = pose_[p.comp];
        return ps.origin + geom_[p.comp].pads[rot_index(ps.rot)][p.pad];
    }

    /// @brief Cost of term k: HPWL of a net, or the proximity cost of a pair.
    [[nodiscard]] std::int64_t cost_of_term(std::uint32_t k) const {
        return k < nets_.size() ? net_cost(k) : pair_cost(k - static_cast<std::uint32_t>(nets_.size()));
    }

    /// @brief w·d + 4w·max(0, d − d0), see the header. Rounded to whole nm, so
    ///        that apply() / revert() stay exact integer bookkeeping. O(1).
    [[nodiscard]] std::int64_t pair_cost(std::uint32_t k) const {
        const Pt a = pad_position(pair_pins_[k][0]), b = pad_position(pair_pins_[k][1]);
        const std::int64_t d = std::abs(a.x - b.x) + std::abs(a.y - b.y);
        const std::int64_t beyond = std::max<std::int64_t>(0, d - cfg_.decoupling_target_nm);
        return std::llround(cfg_.decoupling_weight * static_cast<double>(d + 4 * beyond));
    }

    /// @brief HPWL of one net from the current poses. O(pins of the net).
    [[nodiscard]] std::int64_t net_cost(std::uint32_t k) const {
        const auto& pins = nets_[k];
        if (pins.size() < 2) return 0;
        constexpr std::int64_t kMax = std::numeric_limits<std::int64_t>::max();
        std::int64_t x0 = kMax, y0 = kMax, x1 = -kMax, y1 = -kMax;
        for (const NetPin& p : pins) {
            const Pt q = pad_position(p);
            x0 = std::min(x0, q.x); y0 = std::min(y0, q.y);
            x1 = std::max(x1, q.x); y1 = std::max(y1, q.y);
        }
        return (x1 - x0) + (y1 - y0);
    }

    /// @brief Applies the move and updates only the cost terms it touches.
    ///        Distinct terms are collected with a stamp (no clearing, O(1) dedupe).
    /// @return Δcost in nm.
    std::int64_t apply(Move& m) {
        ++stamp_;
        touched_.clear();
        for (std::size_t s = 0; s < m.count; ++s) {
            const std::uint32_t i = m.comp[s];
            m.from[s] = pose_[i];
            m.box_from[s] = box_[i];
            pose_[i] = m.to[s];
            box_[i] = abs_box(i, m.to[s]);
            for (const std::uint32_t k : comp_nets_[i])
                if (net_stamp_[k] != stamp_) {
                    net_stamp_[k] = stamp_;
                    touched_.push_back(k);
                }
        }
        std::int64_t delta = 0;
        old_cost_.clear();
        for (const std::uint32_t k : touched_) {
            old_cost_.push_back(term_cost_[k]);
            const std::int64_t c = cost_of_term(k);
            delta += c - term_cost_[k];
            term_cost_[k] = c;
        }
        cost_ += delta;
        last_delta_ = delta;
        return delta;
    }

    /// @brief Undoes the last apply() exactly (poses, boxes and net costs).
    void revert(const Move& m) {
        for (std::size_t s = 0; s < m.count; ++s) {
            pose_[m.comp[s]] = m.from[s];
            box_[m.comp[s]] = m.box_from[s];
        }
        for (std::size_t t = 0; t < touched_.size(); ++t) term_cost_[touched_[t]] = old_cost_[t];
        cost_ -= last_delta_;
    }

    /// @brief T0 = standard deviation of the cost along a random walk of legal
    ///        moves (all accepted), then the initial state is restored. A
    ///        temperature of one σ accepts typical uphill moves with ≈ 37–60 %
    ///        probability: "hot" enough to explore. Consumes RNG output, which
    ///        is part of the deterministic sequence.
    double calibrate() {
        const std::vector<Pose> saved_pose = pose_;
        const std::vector<Box> saved_box = box_;
        const std::vector<std::int64_t> saved_net = term_cost_;
        const std::int64_t saved_cost = cost_;

        const std::size_t samples = 20 * pose_.size();
        double sum = 0, sum2 = 0;
        std::size_t got = 0;
        for (std::size_t a = 0; a < 8 * samples && got < samples; ++a) {
            Move m;
            if (!propose(m) || !feasible_move(m)) continue;
            (void)apply(m);
            const auto c = static_cast<double>(cost_);
            sum += c;
            sum2 += c * c;
            ++got;
        }
        pose_ = saved_pose;
        box_ = saved_box;
        term_cost_ = saved_net;
        cost_ = saved_cost;

        if (got < 2) return static_cast<double>(P);
        const double mean = sum / static_cast<double>(got);
        const double var = std::max(0.0, sum2 / static_cast<double>(got) - mean * mean);
        const double sigma = std::sqrt(var);
        return sigma > 0 ? sigma : static_cast<double>(P);
    }

    const PlacedBoard&              board_;
    const PlacerConfig&             cfg_;
    std::int64_t                    gap_, edge_;
    Rng                             rng_;
    std::vector<Geometry>           geom_;
    std::vector<Pose>               pose_, best_;
    std::vector<Box>                box_;
    std::vector<std::uint32_t>      interior_, anchored_;
    std::vector<std::vector<NetPin>> nets_;
    std::vector<DecouplingPair>     pairs_;
    std::vector<std::array<NetPin, 2>> pair_pins_;           ///< {capacitor pad, IC pad}, parallel to pairs_
    std::vector<std::vector<std::uint32_t>> comp_nets_;      ///< cost terms touching each part
    std::vector<std::int64_t>       term_cost_, old_cost_;   ///< nets first, then pairs
    std::vector<char>               moving_;                 ///< scratch of feasible_move(), all 0 between calls
    std::vector<std::uint32_t>      net_stamp_, touched_;
    std::uint32_t                   stamp_ = 0;
    std::int64_t                    cost_ = 0, best_cost_ = 0, last_delta_ = 0;
};

}  // namespace

SimulatedAnnealingPlacer::SimulatedAnnealingPlacer(PlacedBoard initial, const footprint::MappedDesign& design,
                                                   footprint::DesignRules rules, PlacerConfig config)
    : initial_{std::move(initial)}, rules_{rules}, config_{std::move(config)} {
    if (!(config_.cooling_rate > 0.0 && config_.cooling_rate < 1.0))
        throw PlacerError("annealing cooling_rate must be in (0, 1)");
    if (config_.steps_per_component < 1) throw PlacerError("annealing steps_per_component must be >= 1");
    if (initial_.components.size() != design.components.size())
        throw PlacerError("annealing: board has " + std::to_string(initial_.components.size()) +
                          " parts but the design has " + std::to_string(design.components.size()));
    for (std::size_t i = 0; i < design.components.size(); ++i)
        if (initial_.components[i].component.ref != design.components[i].ref)
            throw PlacerError("annealing: board part " + initial_.components[i].component.ref +
                              " does not match design part " + design.components[i].ref);
    for (const PlacedComponent& c : initial_.components) (void)c.footprint();  // throws if unresolved
    if (!Annealer{initial_, rules_, config_}.all_legal())
        throw PlacerError("annealing needs a legal initial layout (edge clearance, channels, keepouts)");
}

PlacedBoard SimulatedAnnealingPlacer::optimize() {
    stats_ = {};
    Annealer a{initial_, rules_, config_};
    const std::vector<Pose> best = a.run(stats_);
    PlacedBoard out = initial_;
    for (std::size_t i = 0; i < best.size(); ++i) {
        out.components[i].origin = best[i].origin;
        out.components[i].rotation = best[i].rot;
    }
    return out;
}

}  // namespace pcb::placer
