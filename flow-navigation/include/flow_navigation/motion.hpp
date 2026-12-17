#pragma once

#include <flow_navigation/eikonal.hpp>

namespace flow_navigation {

// Effective domain or request changes must change the corresponding revision.
// A different object carrying the same identities denotes the same binding.
struct MotionBinding {
    DomainIdentity domain{};
    RequestIdentity request{};
};

enum class MotionStatus {
    moving, arrived, paused, invalid_input, stale_domain, stale_request,
    failed_result, outside, blocked, unreachable, stalled
};

enum class MotionMode {
    none, graph_edge, downwind, goal_center, cell_center_recovery, parent_recovery
};

struct MotionStep {
    MotionStatus status = MotionStatus::invalid_input;
    Vec2 position{};
    double consumed_seconds = 0.0;
    double distance_metres = 0.0;
    MotionMode mode = MotionMode::none;
};

struct GraphMotionProposal;
struct EikonalMotionProposal;

// Copyable execution state, with no result ownership or borrowed storage.
// Default construction clears the binding and any physical edge commitment.
class GraphMotionState {
public:
    [[nodiscard]] std::optional<MotionBinding> binding() const noexcept {
        return bound_ ? std::optional{binding_} : std::nullopt;
    }
    [[nodiscard]] CellIndex committed_successor() const noexcept { return target_; }

private:
    friend GraphMotionProposal propose_graph_motion(const SolveResult&, DomainIdentity,
        RequestIdentity, Vec2, const GraphMotionState&, double, double) noexcept;
    friend GraphMotionProposal propose_graph_motion(const DirectedGrid&, const SolveResult&,
        DomainIdentity, RequestIdentity, Vec2, const GraphMotionState&, double, double) noexcept;
    bool bound_ = false;
    MotionBinding binding_{};
    GridGeometry geometry_{};
    Vec2 expected_position_{};
    CellIndex source_ = no_cell;
    CellIndex target_ = no_cell;
};

// A recovery waypoint is committed until reached. Once naturally triggered,
// causal recovery remains latched until arrival or a new domain/request binding.
class EikonalMotionState {
public:
    [[nodiscard]] std::optional<MotionBinding> binding() const noexcept {
        return bound_ ? std::optional{binding_} : std::nullopt;
    }
    [[nodiscard]] bool is_recovering() const noexcept { return recovering_; }
    [[nodiscard]] std::optional<Vec2> recovery_waypoint() const noexcept { return waypoint_; }

private:
    friend EikonalMotionProposal propose_eikonal_motion(const EikonalResult&, DomainIdentity,
        RequestIdentity, Vec2, const EikonalMotionState&, double, double, double) noexcept;
    bool bound_ = false;
    MotionBinding binding_{};
    Vec2 expected_position_{};
    bool recovering_ = false;
    std::optional<Vec2> waypoint_{};
    MotionMode recovery_mode_ = MotionMode::none;
    double best_value_ = std::numeric_limits<double>::infinity();
    double distance_without_value_progress_cells_ = 0.0;
};

struct GraphMotionProposal {
    MotionStep step{};
    GraphMotionState next_state{};
};

struct EikonalMotionProposal {
    MotionStep step{};
    EikonalMotionState next_state{};
};

// Proposals never mutate input state. Accept position AND next_state together,
// after any external terrain/interaction checks. Reject by retaining both old
// values. Each call returns ONE executable straight segment, never the endpoint
// of an internally bent path. To consume a frame's time, call again with its
// remaining time only AFTER accepting each segment. One call per frame can
// underuse the requested time. consumed_seconds <= timestep_seconds, and every
// positive displacement is bounded by speed_metres_per_second * consumed time,
// elapsed time is rounded conservatively upward for the represented endpoint.
// Routing weights do not set physical speed.
//
// Inputs are finite position, finite timestep >= 0 and finite speed > 0. Zero
// time returns paused at a valid nonterminal position. A positive budget too
// small to change a represented coordinate returns stalled without advancing
// progress. A later larger budget can retry. Every positive segment returns
// moving, including the final segment. The next call reports stationary arrived.
// Every other status leaves position unchanged and consumes no time.
// Supplied position must match the last accepted state's position. Reset state
// explicitly after an external relocation. Both current identities are checked
// before using any cached edge or recovery waypoint.
//
// Graph: the first non-goal position must be an exact cell centre. The helper
// selects result-certified original forward successor edges. Both coordinates
// use one common interpolation fraction toward the committed centre, followed
// by coordinate rounding. The actual represented chord need not lie on the
// exact real-number centre line. The input producer/application must validate
// that returned chord against its physical clearance before committing it.
// This supplies no whole-cell clearance, exact-line certificate or off-edge
// recentering, and never repairs rounding by independently nudging axes.
// A same-domain request rebind keeps
// the current physical edge until its centre endpoint, before consulting any new
// policy or terminal sample (including a newly arrived/unreachable goal request).
// This result-only overload discards the certificate on a domain rebind. A
// mid-edge position then stalls.
// At these decision points arrival uses the graph result's goal-cell rule. An
// unbound position already inside a goal cell can also arrive without movement.
[[nodiscard]] GraphMotionProposal propose_graph_motion(
    const SolveResult& result, DomainIdentity current_domain, RequestIdentity current_request,
    Vec2 position, const GraphMotionState& state, double timestep_seconds,
    double speed_metres_per_second) noexcept;

// With a caller-prepared, validated current grid, a domain rebind can renew an
// in-flight original forward edge. The accepted pose must match exactly and the
// stored, current-grid and result geometries must match for an active leg. With
// no committed leg, a fresh binding can start at an exact new-geometry centre.
// Current metadata and
// array shapes are checked, and the original source -> target edge must still
// be present with finite positive cost and free endpoints/diagonal side cells.
// These local O(1) checks run for every proposed edge. They do not revalidate the
// entire input. A changed policy, goal, reachability or routing cost does not
// interrupt that certified physical leg. Rejection retains the old position and
// state. Finish the leg before consulting fresh policy. No renewal is inferred
// from a fresh successor, and the external rounded-chord clearance audit remains
// the caller's responsibility. Effective input changes must advance identity.
[[nodiscard]] GraphMotionProposal propose_graph_motion(
    const DirectedGrid& current_grid, const SolveResult& result,
    DomainIdentity current_domain, RequestIdentity current_request, Vec2 position,
    const GraphMotionState& state, double timestep_seconds,
    double speed_metres_per_second) noexcept;

// Eikonal: each proposal is at most 0.25 * spacing, may retain unused time, and
// is swept with result.segment_is_clear. Normal downwind guidance comes first,
// blocked candidates or bounded travel without scalar progress latch safe
// centre/causal-parent recovery. A new binding clears that recovery and progress.
// Arrival radius follows EikonalResult::sample (positive, <= 0.25 * spacing),
// including the explicit goal-centre rule rather than goal-cell arrival.
[[nodiscard]] EikonalMotionProposal propose_eikonal_motion(
    const EikonalResult& result, DomainIdentity current_domain, RequestIdentity current_request,
    Vec2 position, const EikonalMotionState& state, double timestep_seconds,
    double speed_metres_per_second, double arrival_radius) noexcept;

} // namespace flow_navigation
