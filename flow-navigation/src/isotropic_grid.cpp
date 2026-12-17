#include <flow_navigation/eikonal.hpp>

#include <cmath>
#include <utility>

namespace flow_navigation {
namespace {

EikonalError geometry_error(const GridGeometry& geometry) {
    if (auto issue = validate_geometry(geometry)) {
        return {EikonalErrorCode::invalid_geometry, issue.cell, std::move(issue.message)};
    }
    return {};
}

} // namespace

EikonalError validate_isotropic_grid(const IsotropicGrid& grid) {
    if (auto issue = geometry_error(grid.geometry)) {
        return issue;
    }
    const std::size_t count = grid.geometry.width * grid.geometry.height;
    if (grid.blocked.size() != count || grid.slowness.size() != count) {
        return {EikonalErrorCode::array_size_mismatch, no_cell,
                "Occupancy and slowness arrays must match the grid cell count."};
    }
    for (CellIndex cell = 0; cell < count; ++cell) {
        if (grid.blocked[cell] > 1) {
            return {EikonalErrorCode::invalid_occupancy, cell, "Blocked entries must be zero or one."};
        }
        if (!(grid.slowness[cell] > 0.0) || !std::isfinite(grid.slowness[cell])) {
            return {EikonalErrorCode::invalid_slowness, cell,
                    "Every slowness sample must be finite and strictly positive seconds per metre."};
        }
        if (grid.blocked[cell] == 0) {
            const double distance_time = grid.geometry.spacing * grid.slowness[cell];
            if (!(distance_time > 0.0) || !std::isfinite(distance_time)) {
                return {EikonalErrorCode::numerical_range, cell,
                        "Traversable h * slowness must remain finite and strictly positive."};
            }
        }
    }
    return {};
}

EikonalError validate_isotropic_request(const IsotropicGrid& grid, const SolveRequest& request) {
    if (auto issue = geometry_error(grid.geometry)) {
        return issue;
    }
    const std::size_t count = grid.geometry.width * grid.geometry.height;
    if (grid.blocked.size() != count) {
        return {EikonalErrorCode::array_size_mismatch, no_cell,
                "Occupancy must match the grid cell count."};
    }
    if (request.goals.empty()) {
        return {EikonalErrorCode::empty_goal_set, no_cell, "At least one traversable goal is required."};
    }
    for (CellIndex goal : request.goals) {
        if (goal >= count || grid.blocked[goal] != 0) {
            return {EikonalErrorCode::invalid_goal, goal,
                    "Goals must name traversable cells inside the grid."};
        }
    }
    return {};
}

} // namespace flow_navigation
