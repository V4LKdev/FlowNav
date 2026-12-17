#include <flow_navigation/motion.hpp>

#include "motion_arithmetic.hpp"

#include <algorithm>
#include <cmath>

namespace flow_navigation {
namespace {

bool same(DomainIdentity a, DomainIdentity b) noexcept {
    return a.id == b.id && a.revision == b.revision;
}

bool same(RequestIdentity a, RequestIdentity b) noexcept {
    return a.id == b.id && a.revision == b.revision;
}

bool same(Vec2 a, Vec2 b) noexcept { return a.x == b.x && a.y == b.y; }

bool same(const GridGeometry& a, const GridGeometry& b) noexcept {
    return a.width == b.width && a.height == b.height && a.spacing == b.spacing
        && same(a.origin, b.origin);
}

bool graph_shapes_match(const DirectedGrid& grid, const SolveResult& result) noexcept {
    const auto& geometry = grid.geometry;
    if (geometry.width == 0 || geometry.height == 0
        || geometry.width > std::numeric_limits<std::size_t>::max() / geometry.height) {
        return false;
    }
    const auto count = geometry.width * geometry.height;
    return grid.blocked.size() == count && grid.edges.size() == count
        && result.values().size() == count && result.successors().size() == count
        && result.cell_states().size() == count;
}

// The caller validates the prepared input once. A consumer only rechecks the
// exact original forward transition, including diagonal side-cell clearance.
bool forward_edge_is_current(const DirectedGrid& grid, CellIndex source, CellIndex target) noexcept {
    if (source >= grid.blocked.size() || target >= grid.blocked.size()
        || grid.blocked[source] != 0 || grid.blocked[target] != 0) {
        return false;
    }
    for (std::size_t ordinal = 0; ordinal < direction_count; ++ordinal) {
        const auto direction = static_cast<Direction>(ordinal);
        if (neighbor(grid.geometry, source, direction) != target) {
            continue;
        }
        const auto& edge = grid.edges[source];
        const double cost = edge.cost[ordinal];
        if ((edge.present & direction_bit(direction)) == 0 || !(cost > 0.0)
            || !std::isfinite(cost)) {
            return false;
        }
        const auto width = grid.geometry.width;
        const auto source_x = source % width;
        const auto target_x = target % width;
        const auto source_y = source / width;
        const auto target_y = target / width;
        return source_x == target_x || source_y == target_y
            || (grid.blocked[source_y * width + target_x] == 0
                && grid.blocked[target_y * width + source_x] == 0);
    }
    return false;
}

bool finite(Vec2 point) noexcept {
    return std::isfinite(point.x) && std::isfinite(point.y);
}

bool valid_arguments(Vec2 position, double timestep, double speed) noexcept {
    return finite(position) && std::isfinite(timestep) && timestep >= 0.0
        && std::isfinite(speed) && speed > 0.0;
}

MotionStatus sample_status(SampleStatus status) noexcept {
    switch (status) {
    case SampleStatus::guidance: return MotionStatus::moving;
    case SampleStatus::arrived: return MotionStatus::arrived;
    case SampleStatus::blocked: return MotionStatus::blocked;
    case SampleStatus::unreachable: return MotionStatus::unreachable;
    case SampleStatus::outside: return MotionStatus::outside;
    case SampleStatus::unavailable: return MotionStatus::stalled;
    }
    return MotionStatus::stalled;
}

Vec2 unit_toward(Vec2 from, Vec2 target) noexcept {
    const double dx = target.x - from.x;
    const double dy = target.y - from.y;
    const double scale = std::max(std::abs(dx), std::abs(dy));
    if (!(scale > 0.0) || !std::isfinite(scale)) {
        return {};
    }
    const double length = std::hypot(dx / scale, dy / scale);
    return {dx / scale / length, dy / scale / length};
}

// Error-free subtraction supplies a conservative component bound even on
// platforms where long double has no extra precision. Exact axis distances
// keep exact equality: an affordable centre must remain reachable.
long double absolute_difference_upper(double a, double b) noexcept {
    const double difference = a - b;
    if (!std::isfinite(difference)) {
        return std::numeric_limits<long double>::infinity();
    }
    const double virtual_b = a - difference;
    const double virtual_a = difference + virtual_b;
    const double error = (a - virtual_a) + (virtual_b - b);
    long double upper = std::abs(static_cast<long double>(difference)
        + static_cast<long double>(error));
    if (error != 0.0) {
        upper = std::nextafter(upper, std::numeric_limits<long double>::infinity());
    }
    return upper;
}

long double distance_upper(Vec2 from, Vec2 to) noexcept {
    const auto dx = absolute_difference_upper(to.x, from.x);
    const auto dy = absolute_difference_upper(to.y, from.y);
    if (dx == 0.0L) {
        return dy;
    }
    if (dy == 0.0L) {
        return dx;
    }
    return std::nextafter(std::hypot(dx, dy), std::numeric_limits<long double>::infinity());
}

double round_up(long double value) noexcept {
    double rounded = static_cast<double>(value);
    if (static_cast<long double>(rounded) < value) {
        rounded = std::nextafter(rounded, std::numeric_limits<double>::infinity());
    }
    return rounded;
}

double elapsed_upper(long double distance, double speed, double reported_distance) noexcept {
    const auto wide_speed = static_cast<long double>(speed);
    const auto quotient = detail::positive_quotient_upper(distance, wide_speed);
    double seconds = round_up(quotient);
    // Also preserve the certificate for callers comparing the rounded public
    // distance and elapsed values with ordinary double multiplication.
    if (seconds <= std::numeric_limits<double>::max() / speed
        && speed * seconds < reported_distance) {
        seconds = std::nextafter(seconds, std::numeric_limits<double>::infinity());
    }
    return seconds;
}

// Construct one bounded represented displacement. A finite timestep is not
// multiplied by speed unless the product is known not to exceed the finite cap.
// If rounding makes a coordinate change too large, search the same segment's
// distance parameter. This has a fixed bound even when coordinate ULPs are many
// orders larger than distance ULPs. Unsupported tiny progress simply stalls.
MotionStep displacement(Vec2 from, Vec2 direction, std::optional<Vec2> waypoint,
    double cap, double timestep, double speed, MotionMode mode) noexcept {
    MotionStep step;
    step.position = from;
    step.status = MotionStatus::stalled;
    step.mode = mode;
    if (!(cap > 0.0) || !std::isfinite(cap)) {
        return step;
    }
    double waypoint_distance = 0.0;
    if (waypoint) {
        waypoint_distance = round_up(distance_upper(from, *waypoint));
        if (!(waypoint_distance > 0.0) || !std::isfinite(waypoint_distance)) {
            return step;
        }
        cap = std::min(cap, waypoint_distance);
        direction = unit_toward(from, *waypoint);
    }
    const double distance = timestep >= cap / speed ? cap : std::min(cap, timestep * speed);
    if (!(distance > 0.0) || !std::isfinite(distance) || !finite(direction)
        || (direction.x == 0.0 && direction.y == 0.0)) {
        return step;
    }
    const auto attempt = [&](double parameter) {
        Vec2 candidate{from.x + direction.x * parameter, from.y + direction.y * parameter};
        if (waypoint) {
            const double fraction = std::min(1.0, parameter / waypoint_distance);
            candidate = {std::lerp(from.x, waypoint->x, fraction),
                std::lerp(from.y, waypoint->y, fraction)};
        }
        const double executed = std::hypot(candidate.x - from.x, candidate.y - from.y);
        const auto upper = distance_upper(from, candidate);
        const double seconds = elapsed_upper(upper, speed, executed);
        if (finite(candidate) && executed > 0.0 && upper <= static_cast<long double>(cap)
            && seconds > 0.0 && std::isfinite(seconds) && seconds <= timestep) {
            step.position = candidate;
            step.distance_metres = executed;
            step.consumed_seconds = seconds;
            step.status = MotionStatus::moving;
            return 1;
        }
        return same(candidate, from) || seconds == 0.0 ? -1 : 0;
    };
    const int first_attempt = attempt(distance);
    if (first_attempt != 0) {
        return step;
    }
    // Any nonzero chord must change at least one coordinate by its directional
    // adjacent-value step. If even the rounded available distance is smaller,
    // no retry can fit. Waypoint axes are selected from their endpoints: an
    // otherwise meaningful component of the normalized direction can underflow.
    const double infinity = std::numeric_limits<double>::infinity();
    const Vec2 toward = waypoint ? *waypoint : Vec2{
        direction.x == 0.0 ? from.x : std::copysign(infinity, direction.x),
        direction.y == 0.0 ? from.y : std::copysign(infinity, direction.y)};
    const auto component_step = [infinity](double coordinate, double destination) {
        return coordinate == destination ? infinity
            : std::abs(std::nextafter(coordinate, destination) - coordinate);
    };
    const double minimum_change = std::min(
        component_step(from.x, toward.x), component_step(from.y, toward.y));
    if (distance < minimum_change) {
        return step;
    }
    double lower = 0.0;
    double upper = distance;
    for (std::size_t retry = 0; retry < 64; ++retry) {
        const double middle = lower + (upper - lower) * 0.5;
        if (!(middle > lower) || !(middle < upper)) {
            break;
        }
        if (attempt(middle) != 0) {
            lower = middle;
        } else {
            upper = middle;
        }
    }
    return step;
}

bool cardinal_neighbor(const GridGeometry& geometry, CellIndex cell, CellIndex parent) noexcept {
    for (const auto direction : {Direction::east, Direction::north, Direction::west, Direction::south}) {
        if (neighbor(geometry, cell, direction) == parent) {
            return true;
        }
    }
    return false;
}

} // namespace

GraphMotionProposal propose_graph_motion(const SolveResult& result,
    DomainIdentity current_domain, RequestIdentity current_request, Vec2 position,
    const GraphMotionState& previous, double timestep_seconds, double speed_metres_per_second) noexcept {
    GraphMotionProposal proposal;
    proposal.step.position = position;
    proposal.next_state = previous;
    if (!valid_arguments(position, timestep_seconds, speed_metres_per_second)) {
        return proposal;
    }
    if (result.status() != SolveStatus::complete) {
        proposal.step.status = MotionStatus::failed_result;
        return proposal;
    }
    if (!same(current_domain, result.domain_identity())) {
        proposal.step.status = MotionStatus::stale_domain;
        return proposal;
    }
    if (!same(current_request, result.request_identity())) {
        proposal.step.status = MotionStatus::stale_request;
        return proposal;
    }

    auto state = previous;
    if (!state.bound_ || !same(state.binding_.domain, result.domain_identity())) {
        // The old edge was certified only in its own domain. A fresh start must
        // stand on a new-domain centre before choosing another graph transition.
        state = GraphMotionState{};
        state.bound_ = true;
        state.binding_ = {result.domain_identity(), result.request_identity()};
        state.geometry_ = result.geometry();
        state.expected_position_ = position;
    } else {
        if (!same(position, state.expected_position_)) {
            return proposal;
        }
        // An objective change cannot revoke a physical edge's unchanged-domain
        // certificate. Finish that edge before consulting the new successor.
        state.binding_.request = result.request_identity();
    }
    const auto sample = result.sample(position, current_domain);
    if (state.target_ == no_cell) {
        proposal.step.status = sample_status(sample.status);
        if (sample.status != SampleStatus::guidance) {
            proposal.next_state = state;
            return proposal;
        }
        const auto center = cell_center(result.geometry(), sample.cell);
        if (!center || !same(position, *center)) {
            proposal.step.status = MotionStatus::stalled;
            proposal.next_state = state;
            return proposal;
        }
        if (timestep_seconds == 0.0) {
            proposal.step.status = MotionStatus::paused;
            proposal.next_state = state;
            return proposal;
        }
        state.source_ = sample.cell;
        state.target_ = sample.successor;
    }
    const auto target = cell_center(result.geometry(), state.target_);
    if (!target) {
        proposal.step.status = MotionStatus::stalled;
        return proposal;
    }
    if (timestep_seconds == 0.0) {
        proposal.step.status = MotionStatus::paused;
        proposal.next_state = state;
        return proposal;
    }
    const double distance = round_up(distance_upper(position, *target));
    proposal.step = displacement(position, {}, target, distance,
        timestep_seconds, speed_metres_per_second, MotionMode::graph_edge);
    if (proposal.step.status != MotionStatus::moving) {
        // Keep the old progress state so a larger future time budget can retry.
        return proposal;
    }
    state.expected_position_ = proposal.step.position;
    if (same(proposal.step.position, *target)) {
        state.source_ = no_cell;
        state.target_ = no_cell;
    }
    proposal.next_state = state;
    return proposal;
}

GraphMotionProposal propose_graph_motion(const DirectedGrid& current_grid,
    const SolveResult& result, DomainIdentity current_domain, RequestIdentity current_request,
    Vec2 position, const GraphMotionState& previous, double timestep_seconds,
    double speed_metres_per_second) noexcept {
    GraphMotionProposal rejection;
    rejection.step.position = position;
    rejection.next_state = previous;
    if (!valid_arguments(position, timestep_seconds, speed_metres_per_second)) {
        return rejection;
    }
    if (result.status() != SolveStatus::complete) {
        rejection.step.status = MotionStatus::failed_result;
        return rejection;
    }
    if (!same(current_domain, current_grid.identity)
        || !same(current_domain, result.domain_identity())) {
        rejection.step.status = MotionStatus::stale_domain;
        return rejection;
    }
    if (!same(current_request, result.request_identity())) {
        rejection.step.status = MotionStatus::stale_request;
        return rejection;
    }
    if (!same(current_grid.geometry, result.geometry())
        || !graph_shapes_match(current_grid, result)) {
        return rejection;
    }
    if (previous.bound_ && !same(position, previous.expected_position_)) {
        return rejection;
    }

    auto renewed = previous;
    if (previous.target_ != no_cell) {
        if (!same(previous.geometry_, current_grid.geometry)
            || !forward_edge_is_current(current_grid, previous.source_, previous.target_)) {
            rejection.step.status = MotionStatus::stalled;
            return rejection;
        }
        // Keep the old source/target even if the new sample is a goal, blocked
        // by a different policy, or unreachable. Only this exact edge is renewed.
        renewed.binding_ = {current_domain, current_request};
    } else {
        const auto sample = result.sample(position, current_domain);
        if (sample.status == SampleStatus::guidance
            && !forward_edge_is_current(current_grid, sample.cell, sample.successor)) {
            rejection.step.status = MotionStatus::stalled;
            return rejection;
        }
    }
    return propose_graph_motion(result, current_domain, current_request, position,
        renewed, timestep_seconds, speed_metres_per_second);
}

EikonalMotionProposal propose_eikonal_motion(const EikonalResult& result,
    DomainIdentity current_domain, RequestIdentity current_request, Vec2 position,
    const EikonalMotionState& previous, double timestep_seconds,
    double speed_metres_per_second, double arrival_radius) noexcept {
    EikonalMotionProposal proposal;
    proposal.step.position = position;
    proposal.next_state = previous;
    if (!valid_arguments(position, timestep_seconds, speed_metres_per_second)
        || !std::isfinite(arrival_radius) || !(arrival_radius > 0.0)) {
        return proposal;
    }
    if (result.status() != EikonalStatus::complete) {
        proposal.step.status = MotionStatus::failed_result;
        return proposal;
    }
    if (arrival_radius > 0.25 * result.geometry().spacing) {
        return proposal;
    }
    if (!same(current_domain, result.domain_identity())) {
        proposal.step.status = MotionStatus::stale_domain;
        return proposal;
    }
    if (!same(current_request, result.request_identity())) {
        proposal.step.status = MotionStatus::stale_request;
        return proposal;
    }

    auto state = previous;
    if (!state.bound_ || !same(state.binding_.domain, result.domain_identity())
        || !same(state.binding_.request, result.request_identity())) {
        state = EikonalMotionState{};
        state.bound_ = true;
        state.binding_ = {result.domain_identity(), result.request_identity()};
        state.expected_position_ = position;
    } else if (!same(position, state.expected_position_)) {
        return proposal;
    }
    const auto sample = result.sample(position, current_domain, arrival_radius);
    proposal.step.status = sample_status(sample.status);
    if (sample.status != SampleStatus::guidance) {
        if (sample.status == SampleStatus::arrived) {
            state.waypoint_.reset();
            state.recovering_ = false;
        }
        proposal.next_state = state;
        return proposal;
    }
    if (timestep_seconds == 0.0) {
        proposal.step.status = MotionStatus::paused;
        proposal.next_state = state;
        return proposal;
    }
    if (sample.value < state.best_value_) {
        state.best_value_ = sample.value;
        state.distance_without_value_progress_cells_ = 0.0;
    }

    const auto latch_recovery = [&] {
        state.recovering_ = true;
        state.waypoint_.reset();
    };
    if (!state.recovering_ && (sample.mode == EikonalGuidanceMode::cell_center_recovery
        || sample.mode == EikonalGuidanceMode::parent_recovery
        || state.distance_without_value_progress_cells_ >= 4.0)) {
        latch_recovery();
    }

    const auto recovery_target = [&]() -> bool {
        if (state.waypoint_ && same(position, *state.waypoint_)) {
            state.waypoint_.reset();
        }
        if (state.waypoint_) {
            return true;
        }
        const auto center = cell_center(result.geometry(), sample.cell);
        if (!center) {
            return false;
        }
        if (!same(position, *center)) {
            state.waypoint_ = *center;
            state.recovery_mode_ = MotionMode::cell_center_recovery;
            return true;
        }
        const auto parents = result.causal_parents();
        const auto values = result.values();
        if (sample.cell >= parents.size() || sample.cell >= values.size()) {
            return false;
        }
        const auto parent = parents[sample.cell];
        if (parent >= values.size() || !cardinal_neighbor(result.geometry(), sample.cell, parent)
            || !(values[parent] < values[sample.cell])) {
            return false;
        }
        state.waypoint_ = cell_center(result.geometry(), parent);
        state.recovery_mode_ = MotionMode::parent_recovery;
        return state.waypoint_.has_value();
    };

    // At most one normal candidate and one recovery candidate per call. No
    // virtual path is converted into an unaudited endpoint-to-endpoint chord.
    for (std::size_t attempt = 0; attempt < 2; ++attempt) {
        std::optional<Vec2> waypoint;
        MotionMode mode = MotionMode::downwind;
        if (sample.mode == EikonalGuidanceMode::goal_center) {
            waypoint = sample.waypoint;
            mode = MotionMode::goal_center;
        } else if (state.recovering_) {
            if (!recovery_target()) {
                proposal.step.status = MotionStatus::stalled;
                return proposal;
            }
            waypoint = state.waypoint_;
            mode = state.recovery_mode_;
        }
        auto step = displacement(position, sample.unit_direction, waypoint,
            0.25 * result.geometry().spacing, timestep_seconds,
            speed_metres_per_second, mode);
        if (step.status != MotionStatus::moving) {
            proposal.step = step;
            return proposal;
        }
        if (!result.segment_is_clear(position, step.position, current_domain)) {
            if (state.recovering_ || mode == MotionMode::goal_center) {
                proposal.step.status = MotionStatus::stalled;
                return proposal;
            }
            latch_recovery();
            continue;
        }
        state.expected_position_ = step.position;
        if (state.waypoint_ && same(step.position, *state.waypoint_)) {
            state.waypoint_.reset();
        }
        if (!state.recovering_) {
            state.distance_without_value_progress_cells_ += step.distance_metres / result.geometry().spacing;
        }
        proposal.step = step;
        proposal.next_state = state;
        return proposal;
    }
    proposal.step.status = MotionStatus::stalled;
    return proposal;
}

} // namespace flow_navigation
