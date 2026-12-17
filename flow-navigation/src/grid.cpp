#include <flow_navigation/flow_navigation.hpp>

#include <algorithm>
#include <cmath>
#include <numeric>
#include <utility>

namespace flow_navigation {
namespace {

constexpr std::array<std::pair<int, int>, direction_count> offsets{{
    {1, 0}, {1, 1}, {0, 1}, {-1, 1}, {-1, 0}, {-1, -1}, {0, -1}, {1, -1}
}};

bool valid_dimensions(const GridGeometry& geometry) noexcept {
    return geometry.width != 0 && geometry.height != 0
        && geometry.width <= std::numeric_limits<std::size_t>::max() / geometry.height;
}

bool valid_axis(std::size_t count, double spacing, double origin) noexcept {
    const double extent = static_cast<double>(count) * spacing;
    const double upper = origin + extent;
    const double first = origin + 0.5 * spacing;
    const double last = origin + (static_cast<double>(count) - 0.5) * spacing;
    if (!std::isfinite(extent) || !std::isfinite(upper) || !(upper > origin)
        || !(first > origin) || !(first < upper) || !(last < upper) || last < first) {
        return false;
    }
    // Leave headroom for multiplication, addition and both compared boundaries.
    // This sufficient O(1) bound also keeps count below 2^49, so index + 0.5
    // is exact. It is deliberately stricter than checking endpoints alone.
    const double scale = std::max({std::abs(origin), std::abs(upper), extent});
    const double precision_margin = 8.0 * std::numeric_limits<double>::epsilon() * scale;
    if (!(spacing > precision_margin)) {
        return false;
    }
    if (count > 1) {
        const double second = origin + 1.5 * spacing;
        const double penultimate = origin + (static_cast<double>(count) - 1.5) * spacing;
        if (!(second > first) || !(last > penultimate)) {
            return false;
        }
    }
    return true;
}

ErrorCode geometry_issue(const GridGeometry& geometry) noexcept {
    if (!valid_dimensions(geometry)) {
        return ErrorCode::invalid_dimensions;
    }
    if (!(geometry.spacing > 0.0) || !std::isfinite(geometry.spacing)) {
        return ErrorCode::invalid_spacing;
    }
    if (!std::isfinite(geometry.origin.x) || !std::isfinite(geometry.origin.y)) {
        return ErrorCode::invalid_origin;
    }
    if (!valid_axis(geometry.width, geometry.spacing, geometry.origin.x)
        || !valid_axis(geometry.height, geometry.spacing, geometry.origin.y)) {
        return ErrorCode::invalid_extent;
    }
    return ErrorCode::none;
}

ValidationError error(ErrorCode code, CellIndex cell, const char* message) {
    return {code, cell, message};
}

bool diagonal_is_clear(const DirectedGrid& grid, CellIndex cell, Direction direction) noexcept {
    const auto [dx, dy] = offsets[static_cast<std::size_t>(direction)];
    if (dx == 0 || dy == 0) {
        return true;
    }
    const auto horizontal = neighbor(grid.geometry, cell, dx > 0 ? Direction::east : Direction::west);
    const auto vertical = neighbor(grid.geometry, cell, dy > 0 ? Direction::north : Direction::south);
    return horizontal && vertical && grid.blocked[*horizontal] == 0 && grid.blocked[*vertical] == 0;
}

} // namespace

std::optional<CellIndex> neighbor(
    const GridGeometry& geometry, CellIndex cell, Direction direction) noexcept {
    const auto ordinal = static_cast<std::size_t>(direction);
    if (!valid_dimensions(geometry) || ordinal >= direction_count
        || cell >= geometry.width * geometry.height) {
        return std::nullopt;
    }
    const auto [dx, dy] = offsets[ordinal];
    std::size_t x = cell % geometry.width;
    std::size_t y = cell / geometry.width;
    if ((dx < 0 && x == 0) || (dx > 0 && x == geometry.width - 1)
        || (dy < 0 && y == 0) || (dy > 0 && y == geometry.height - 1)) {
        return std::nullopt;
    }
    if (dx < 0) { --x; }
    if (dx > 0) { ++x; }
    if (dy < 0) { --y; }
    if (dy > 0) { ++y; }
    return y * geometry.width + x;
}

ValidationError validate_geometry(const GridGeometry& geometry) {
    switch (geometry_issue(geometry)) {
    case ErrorCode::invalid_dimensions:
        return error(ErrorCode::invalid_dimensions, no_cell, "Dimensions must be nonzero with a representable cell count.");
    case ErrorCode::invalid_spacing:
        return error(ErrorCode::invalid_spacing, no_cell, "Spacing must be finite and strictly positive metres.");
    case ErrorCode::invalid_origin:
        return error(ErrorCode::invalid_origin, no_cell, "Origin coordinates must be finite metres.");
    case ErrorCode::invalid_extent:
        return error(ErrorCode::invalid_extent, no_cell, "Grid boundaries and distinct cell centres must be representable.");
    default:
        return {};
    }
}

std::optional<CellIndex> world_to_cell(const GridGeometry& geometry, Vec2 position) noexcept {
    if (geometry_issue(geometry) != ErrorCode::none
        || !std::isfinite(position.x) || !std::isfinite(position.y)) {
        return std::nullopt;
    }
    const double upper_x = geometry.origin.x + static_cast<double>(geometry.width) * geometry.spacing;
    const double upper_y = geometry.origin.y + static_cast<double>(geometry.height) * geometry.spacing;
    if (position.x < geometry.origin.x || position.y < geometry.origin.y
        || position.x >= upper_x || position.y >= upper_y) {
        return std::nullopt;
    }
    // Division only estimates the cell. Compare represented canonical boundaries
    // so decimal spacing/origin cancellation cannot move a boundary to its left.
    const auto axis_index = [](double coordinate, double origin, double spacing,
                               std::size_t count) noexcept {
        const double quotient = std::floor((coordinate - origin) / spacing);
        auto index = static_cast<std::size_t>(std::min(quotient, static_cast<double>(count - 1)));
        while (index > 0 && coordinate < origin + static_cast<double>(index) * spacing) {
            --index;
        }
        while (index < count - 1
               && coordinate >= origin + static_cast<double>(index + 1) * spacing) {
            ++index;
        }
        return index;
    };
    const auto column = axis_index(position.x, geometry.origin.x, geometry.spacing, geometry.width);
    const auto row = axis_index(position.y, geometry.origin.y, geometry.spacing, geometry.height);
    return row * geometry.width + column;
}

std::optional<Vec2> cell_center(const GridGeometry& geometry, CellIndex cell) noexcept {
    if (geometry_issue(geometry) != ErrorCode::none || cell >= geometry.width * geometry.height) {
        return std::nullopt;
    }
    return Vec2{
        geometry.origin.x + (static_cast<double>(cell % geometry.width) + 0.5) * geometry.spacing,
        geometry.origin.y + (static_cast<double>(cell / geometry.width) + 0.5) * geometry.spacing
    };
}

ValidationError validate_grid(const DirectedGrid& grid) {
    if (auto issue = validate_geometry(grid.geometry)) {
        return issue;
    }
    const std::size_t count = grid.geometry.width * grid.geometry.height;
    if (grid.blocked.size() != count || grid.edges.size() != count) {
        return error(ErrorCode::array_size_mismatch, no_cell, "Occupancy and edge arrays must match the grid cell count.");
    }
    for (CellIndex cell = 0; cell < count; ++cell) {
        if (grid.blocked[cell] > 1) {
            return error(ErrorCode::invalid_occupancy, cell, "Blocked entries must be zero or one.");
        }
    }
    for (CellIndex cell = 0; cell < count; ++cell) {
        for (std::size_t ordinal = 0; ordinal < direction_count; ++ordinal) {
            const auto direction = static_cast<Direction>(ordinal);
            if ((grid.edges[cell].present & direction_bit(direction)) == 0) {
                continue;
            }
            const double cost = grid.edges[cell].cost[ordinal];
            if (!(cost > 0.0) || !std::isfinite(cost)) {
                return error(ErrorCode::invalid_edge_cost, cell, "Present edges require finite strictly positive travel times.");
            }
            const auto next = neighbor(grid.geometry, cell, direction);
            if (grid.blocked[cell] != 0 || !next || grid.blocked[*next] != 0
                || !diagonal_is_clear(grid, cell, direction)) {
                return error(ErrorCode::illegal_edge, cell, "Edge crosses a boundary, blocked cell, or blocked diagonal corner.");
            }
        }
    }
    return {};
}

ValidationError validate_request(const DirectedGrid& grid, const SolveRequest& request) {
    if (auto issue = validate_geometry(grid.geometry)) {
        return issue;
    }
    const std::size_t count = grid.geometry.width * grid.geometry.height;
    if (grid.blocked.size() != count) {
        return error(ErrorCode::array_size_mismatch, no_cell, "Occupancy must match the grid cell count.");
    }
    if (request.goals.empty()) {
        return error(ErrorCode::empty_goal_set, no_cell, "At least one traversable goal is required.");
    }
    for (CellIndex goal : request.goals) {
        if (goal >= count || grid.blocked[goal] != 0) {
            return error(ErrorCode::invalid_goal, goal, "Goals must name traversable cells inside the grid.");
        }
    }
    return {};
}

GridBuildResult make_grid_from_slowness(
    GridGeometry geometry, DomainIdentity identity,
    std::span<const std::uint8_t> blocked, std::span<const double> slowness) {
    GridBuildResult result;
    result.grid.geometry = geometry;
    result.grid.identity = identity;
    if (auto issue = validate_geometry(geometry)) {
        result.error = std::move(issue);
        return result;
    }
    const std::size_t count = geometry.width * geometry.height;
    if (blocked.size() != count || slowness.size() != count) {
        result.error = error(ErrorCode::array_size_mismatch, no_cell, "Occupancy and slowness must match the grid cell count.");
        return result;
    }
    for (CellIndex cell = 0; cell < count; ++cell) {
        if (blocked[cell] > 1) {
            result.error = error(ErrorCode::invalid_occupancy, cell, "Blocked entries must be zero or one.");
            return result;
        }
        if (!(slowness[cell] > 0.0) || !std::isfinite(slowness[cell])) {
            result.error = error(ErrorCode::invalid_slowness, cell, "Slowness must be finite and strictly positive seconds per metre.");
            return result;
        }
    }
    result.grid.blocked.assign(blocked.begin(), blocked.end());
    result.grid.edges.resize(count);
    for (CellIndex cell = 0; cell < count; ++cell) {
        if (blocked[cell] != 0) {
            continue;
        }
        for (std::size_t ordinal = 0; ordinal < direction_count; ++ordinal) {
            const auto direction = static_cast<Direction>(ordinal);
            const auto next = neighbor(geometry, cell, direction);
            if (!next || blocked[*next] != 0 || !diagonal_is_clear(result.grid, cell, direction)) {
                continue;
            }
            const auto [dx, dy] = offsets[ordinal];
            const double length = geometry.spacing * (dx != 0 && dy != 0 ? std::sqrt(2.0) : 1.0);
            const double cost = length * std::midpoint(slowness[cell], slowness[*next]);
            if (!(cost > 0.0) || !std::isfinite(cost)) {
                result.grid.blocked.clear();
                result.grid.edges.clear();
                result.error = error(ErrorCode::numerical_overflow, cell, "Edge travel time is outside the finite positive double range.");
                return result;
            }
            result.grid.edges[cell].present |= direction_bit(direction);
            result.grid.edges[cell].cost[ordinal] = cost;
        }
    }
    return result;
}

GuidanceSample SolveResult::sample(Vec2 position, DomainIdentity current_domain) const noexcept {
    GuidanceSample result;
    if (status_ != SolveStatus::complete || current_domain.id != domain_identity_.id
        || current_domain.revision != domain_identity_.revision
        || !std::isfinite(position.x) || !std::isfinite(position.y)) {
        return result;
    }
    const auto cell = world_to_cell(geometry_, position);
    if (!cell) {
        result.status = SampleStatus::outside;
        return result;
    }
    if (*cell >= states_.size() || *cell >= values_.size() || *cell >= successors_.size()) {
        return result;
    }
    result.cell = *cell;
    if (states_[*cell] == CellState::blocked) {
        result.status = SampleStatus::blocked;
    } else if (states_[*cell] == CellState::unreachable) {
        result.status = SampleStatus::unreachable;
    } else {
        result.value = values_[*cell];
        result.successor = successors_[*cell];
        if (result.successor != no_cell) {
            result.status = SampleStatus::guidance;
        } else if (std::binary_search(goals_.begin(), goals_.end(), *cell)) {
            result.status = SampleStatus::arrived;
        }
    }
    return result;
}

} // namespace flow_navigation
