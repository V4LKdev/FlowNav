#include <flow_navigation/eikonal.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

namespace flow_navigation {
namespace {

bool same_domain(DomainIdentity left, DomainIdentity right) noexcept {
    return left.id == right.id && left.revision == right.revision;
}

bool finite(Vec2 position) noexcept {
    return std::isfinite(position.x) && std::isfinite(position.y);
}

bool clear_cell(std::span<const CellState> states, std::size_t width,
    std::size_t x, std::size_t y) noexcept {
    const auto cell = y * width + x;
    return cell < states.size() && states[cell] == CellState::reachable;
}

// Canonical represented grid boundaries own contact decisions, just as in
// world_to_cell. A blocker is closed even when the selected free cell is on
// the upper/right side of their common boundary. Outside coverage is checked
// separately, so the included lower coverage boundary remains usable.
bool clear_point(const GridGeometry& geometry, std::span<const CellState> states,
    Vec2 point, CellIndex cell) noexcept {
    const auto x = cell % geometry.width;
    const auto y = cell / geometry.width;
    const bool left_contact = x > 0
        && point.x == geometry.origin.x + static_cast<double>(x) * geometry.spacing;
    const bool below_contact = y > 0
        && point.y == geometry.origin.y + static_cast<double>(y) * geometry.spacing;
    return clear_cell(states, geometry.width, x, y)
        && (!left_contact || clear_cell(states, geometry.width, x - 1, y))
        && (!below_contact || clear_cell(states, geometry.width, x, y - 1))
        && (!left_contact || !below_contact || clear_cell(states, geometry.width, x - 1, y - 1));
}

struct Interval {
    double lower;
    double upper;
};

// Bound each subtraction and division outwards. Uncertain crossing order
// causes extra obstacle checks, never permission to skip an intervening cell.
// These are arithmetic bounds, not a geometric tolerance or expanded free area.
Interval positive_difference(double high, double low) noexcept {
    const double value = high - low;
    return {std::max(0.0, std::nextafter(value, -std::numeric_limits<double>::infinity())),
        std::nextafter(value, std::numeric_limits<double>::infinity())};
}

Interval crossing_time(double boundary, double start, double finish, int direction) noexcept {
    const auto numerator = direction > 0
        ? positive_difference(boundary, start) : positive_difference(start, boundary);
    const auto denominator = direction > 0
        ? positive_difference(finish, start) : positive_difference(start, finish);
    if (!(denominator.lower > 0.0) || !std::isfinite(denominator.upper)
        || !std::isfinite(numerator.upper)) {
        return {0.0, std::numeric_limits<double>::infinity()};
    }
    return {
        std::max(0.0, std::nextafter(numerator.lower / denominator.upper,
            -std::numeric_limits<double>::infinity())),
        std::nextafter(numerator.upper / denominator.lower, std::numeric_limits<double>::infinity())
    };
}

std::size_t step_index(std::size_t index, int direction) noexcept {
    return direction > 0 ? index + 1 : index - 1;
}

Vec2 normalized(double dx, double dy) noexcept {
    const double scale = std::max(std::abs(dx), std::abs(dy));
    if (!(scale > 0.0) || !std::isfinite(scale)) {
        return {};
    }
    const double scaled_x = dx / scale;
    const double scaled_y = dy / scale;
    const double length = std::hypot(scaled_x, scaled_y);
    return {scaled_x / length, scaled_y / length};
}

Vec2 unit_toward(Vec2 from, Vec2 to) noexcept {
    return normalized(to.x - from.x, to.y - from.y);
}

bool within_radius(Vec2 from, Vec2 to, double radius) noexcept {
    const double dx = to.x - from.x;
    const double dy = to.y - from.y;
    const double scale = std::max(std::abs(dx), std::abs(dy));
    return scale == 0.0 || std::hypot(dx / scale, dy / scale) <= radius / scale;
}

} // namespace

bool EikonalResult::segment_is_clear(Vec2 from, Vec2 to, DomainIdentity current_domain) const noexcept {
    if (status_ != EikonalStatus::complete || !same_domain(current_domain, domain_identity_)
        || !finite(from) || !finite(to)) {
        return false;
    }
    const auto start = world_to_cell(geometry_, from);
    const auto finish = world_to_cell(geometry_, to);
    if (!start || !finish || !clear_point(geometry_, states_, from, *start)
        || !clear_point(geometry_, states_, to, *finish)) {
        return false;
    }

    auto x = *start % geometry_.width;
    auto y = *start / geometry_.width;
    const auto end_x = *finish % geometry_.width;
    const auto end_y = *finish / geometry_.width;
    const int direction_x = to.x > from.x ? 1 : (to.x < from.x ? -1 : 0);
    const int direction_y = to.y > from.y ? 1 : (to.y < from.y ? -1 : 0);
    const bool on_vertical_line = direction_x == 0 && x > 0
        && from.x == geometry_.origin.x + static_cast<double>(x) * geometry_.spacing;
    const bool on_horizontal_line = direction_y == 0 && y > 0
        && from.y == geometry_.origin.y + static_cast<double>(y) * geometry_.spacing;
    const auto clear_contacts = [&](std::size_t column, std::size_t row) {
        return clear_cell(states_, geometry_.width, column, row)
            && (!on_vertical_line || clear_cell(states_, geometry_.width, column - 1, row))
            && (!on_horizontal_line || clear_cell(states_, geometry_.width, column, row - 1))
            && (!on_vertical_line || !on_horizontal_line
                || clear_cell(states_, geometry_.width, column - 1, row - 1));
    };

    while (x != end_x || y != end_y) {
        const bool crosses_x = x != end_x;
        const bool crosses_y = y != end_y;
        const double infinity = std::numeric_limits<double>::infinity();
        Interval time_x{infinity, infinity};
        Interval time_y{infinity, infinity};
        if (crosses_x) {
            const auto boundary_index = direction_x > 0 ? x + 1 : x;
            const double boundary = geometry_.origin.x
                + static_cast<double>(boundary_index) * geometry_.spacing;
            time_x = crossing_time(boundary, from.x, to.x, direction_x);
        }
        if (crosses_y) {
            const auto boundary_index = direction_y > 0 ? y + 1 : y;
            const double boundary = geometry_.origin.y
                + static_cast<double>(boundary_index) * geometry_.spacing;
            time_y = crossing_time(boundary, from.y, to.y, direction_y);
        }
        // Unsupported arithmetic is rejected rather than guessing a route.
        if ((crosses_x && !std::isfinite(time_x.upper))
            || (crosses_y && !std::isfinite(time_y.upper))) {
            return false;
        }
        if (crosses_x && (!crosses_y || time_x.upper < time_y.lower)) {
            x = step_index(x, direction_x);
        } else if (crosses_y && (!crosses_x || time_y.upper < time_x.lower)) {
            y = step_index(y, direction_y);
        } else {
            // A corner or uncertain crossing order touches both side cells.
            const auto next_x = step_index(x, direction_x);
            const auto next_y = step_index(y, direction_y);
            if (!clear_contacts(next_x, y) || !clear_contacts(x, next_y)) {
                return false;
            }
            x = next_x;
            y = next_y;
        }
        if (!clear_contacts(x, y)) {
            return false;
        }
    }
    return true;
}

EikonalSample EikonalResult::sample(
    Vec2 position, DomainIdentity current_domain, double arrival_radius) const noexcept {
    EikonalSample result;
    if (status_ != EikonalStatus::complete || !same_domain(current_domain, domain_identity_)
        || !finite(position) || !(arrival_radius > 0.0) || !std::isfinite(arrival_radius)
        || arrival_radius > 0.25 * geometry_.spacing) {
        return result;
    }
    const auto cell = world_to_cell(geometry_, position);
    if (!cell) {
        result.status = SampleStatus::outside;
        return result;
    }
    result.cell = *cell;
    if (*cell >= states_.size() || *cell >= values_.size() || *cell >= causal_parents_.size()) {
        return result;
    }
    if (states_[*cell] == CellState::blocked) {
        result.status = SampleStatus::blocked;
        return result;
    }
    if (states_[*cell] == CellState::unreachable) {
        result.status = SampleStatus::unreachable;
        return result;
    }
    if (!clear_point(geometry_, states_, position, *cell)) {
        result.status = SampleStatus::blocked;
        return result;
    }
    result.value = values_[*cell];
    if (std::binary_search(goals_.begin(), goals_.end(), *cell)) {
        const auto center = cell_center(geometry_, *cell);
        if (!center) {
            return result;
        }
        result.mode = EikonalGuidanceMode::goal_center;
        if (within_radius(position, *center, arrival_radius)) {
            result.status = SampleStatus::arrived;
        } else {
            result.unit_direction = unit_toward(position, *center);
            result.waypoint = *center;
            result.status = SampleStatus::guidance;
        }
        return result;
    }

    const auto axis_difference = [&](Direction positive, Direction negative) {
        double best = result.value;
        double difference = 0.0;
        for (const auto direction : {positive, negative}) {
            const auto adjacent = neighbor(geometry_, *cell, direction);
            if (!adjacent || states_[*adjacent] != CellState::reachable
                || !std::isfinite(values_[*adjacent]) || !(values_[*adjacent] < best)) {
                continue;
            }
            best = values_[*adjacent];
            const double magnitude = result.value - best;
            difference = direction == positive ? magnitude : -magnitude;
        }
        return difference;
    };
    const double dx = axis_difference(Direction::east, Direction::west);
    const double dy = axis_difference(Direction::north, Direction::south);
    const auto direction = normalized(dx, dy);
    if (direction.x != 0.0 || direction.y != 0.0) {
        result.status = SampleStatus::guidance;
        result.unit_direction = direction;
        return result;
    }

    // A numerical plateau is not arrival. Offer a committed safe center/parent
    // recovery waypoint. Callers still validate every proposed swept segment.
    const auto center = cell_center(geometry_, *cell);
    if (!center) {
        return result;
    }
    if (position.x != center->x || position.y != center->y) {
        result.waypoint = *center;
        result.mode = EikonalGuidanceMode::cell_center_recovery;
    } else {
        const auto parent = causal_parents_[*cell];
        if (parent == no_cell) {
            return result;
        }
        result.waypoint = cell_center(geometry_, parent);
        result.mode = EikonalGuidanceMode::parent_recovery;
    }
    if (!result.waypoint) {
        return result;
    }
    result.unit_direction = unit_toward(position, *result.waypoint);
    if (result.unit_direction.x != 0.0 || result.unit_direction.y != 0.0) {
        result.status = SampleStatus::guidance;
    }
    return result;
}

} // namespace flow_navigation
