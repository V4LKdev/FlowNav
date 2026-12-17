#include <flow_navigation/eikonal.hpp>

#include <algorithm>
#include <cmath>
#include <queue>

namespace flow_navigation {
namespace {

constexpr std::array<Direction, 4> cardinal_directions{
    Direction::east, Direction::north, Direction::west, Direction::south
};

struct FrontierEntry {
    double value;
    CellIndex cell;
};

struct LaterEntry {
    bool operator()(const FrontierEntry& left, const FrontierEntry& right) const noexcept {
        if (left.value != right.value) {
            return left.value > right.value;
        }
        return left.cell > right.cell;
    }
};

enum class UpdateState { unavailable, valid, pending_one_axis_overflow, numerical_range };

struct LocalUpdate {
    UpdateState state = UpdateState::unavailable;
    double value = std::numeric_limits<double>::infinity();
    CellIndex parent = no_cell;
    const char* message = "";
};

LocalUpdate evaluate_local_update(
    const IsotropicGrid& grid, CellIndex cell,
    std::span<const double> values, std::span<const std::uint8_t> accepted) {
    std::array<double, 2> axis_times{
        std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity()
    };
    double parent_time = std::numeric_limits<double>::infinity();
    CellIndex parent = no_cell;
    for (std::size_t direction_index = 0; direction_index < cardinal_directions.size(); ++direction_index) {
        const auto adjacent = neighbor(grid.geometry, cell, cardinal_directions[direction_index]);
        if (!adjacent || accepted[*adjacent] == 0) {
            continue;
        }
        const double time = values[*adjacent];
        const auto axis = direction_index % 2;
        axis_times[axis] = std::min(axis_times[axis], time);
        if (time < parent_time) {
            parent_time = time;
            parent = *adjacent;
        }
    }
    if (parent == no_cell) {
        return {};
    }

    double a = axis_times[0];
    double b = axis_times[1];
    if (b < a) {
        std::swap(a, b);
    }
    const double d = grid.geometry.spacing * grid.slowness[cell];
    const bool one_axis = !std::isfinite(b);
    const double delta = one_axis ? 0.0 : b - a;
    const bool two_axis_update = !one_axis && delta < d;
    double candidate;
    if (two_axis_update) {
        const double ratio = delta / d;
        // Scaling before the final addition avoids squared times and a+b.
        // Halve the bounded factor, not d: d/2 could underflow prematurely.
        const double factor = 0.5 * (ratio + std::sqrt(2.0 - ratio * ratio));
        candidate = a + d * factor;
    } else {
        candidate = a + d;
    }

    if (!std::isfinite(candidate)) {
        return {one_axis ? UpdateState::pending_one_axis_overflow : UpdateState::numerical_range,
            candidate, parent, "A local Eikonal travel time exceeded the finite double range."};
    }
    if (candidate <= a) {
        return {UpdateState::numerical_range, candidate, parent,
            "A positive local Eikonal increment lost representable progress."};
    }
    if (two_axis_update && candidate < b) {
        return {UpdateState::numerical_range, candidate, parent,
            "A two-axis Eikonal update could not preserve numerical causality."};
    }
    return {UpdateState::valid, candidate, parent, ""};
}

} // namespace

EikonalResult solve_fast_marching(const IsotropicGrid& grid, const SolveRequest& request) {
    EikonalResult result;
    result.geometry_ = grid.geometry;
    result.domain_identity_ = grid.identity;
    result.request_identity_ = request.identity;

    result.error_ = validate_isotropic_grid(grid);
    if (result.error_) {
        if (result.error_.code == EikonalErrorCode::numerical_range) {
            result.status_ = EikonalStatus::numerical_range_failure;
        }
        return result;
    }
    result.error_ = validate_isotropic_request(grid, request);
    if (result.error_) {
        return result;
    }

    result.goals_ = request.goals;
    std::sort(result.goals_.begin(), result.goals_.end());
    result.goals_.erase(std::unique(result.goals_.begin(), result.goals_.end()), result.goals_.end());

    const auto cell_count = grid.blocked.size();
    result.values_.assign(cell_count, std::numeric_limits<double>::infinity());
    result.causal_parents_.assign(cell_count, no_cell);
    result.states_.resize(cell_count);
    for (CellIndex cell = 0; cell < cell_count; ++cell) {
        result.states_[cell] = grid.blocked[cell] != 0 ? CellState::blocked : CellState::unreachable;
    }

    const auto update_owned_capacity = [&result] {
        result.diagnostics_.owned_array_capacity_bytes =
            result.goals_.capacity() * sizeof(CellIndex) +
            result.values_.capacity() * sizeof(double) +
            result.states_.capacity() * sizeof(CellState) +
            result.causal_parents_.capacity() * sizeof(CellIndex);
    };
    const auto fail_numerically = [&result, &update_owned_capacity](CellIndex cell, const char* message) {
        result.status_ = EikonalStatus::numerical_range_failure;
        result.error_ = {EikonalErrorCode::numerical_range, cell, message};
        std::vector<double>{}.swap(result.values_);
        std::vector<CellState>{}.swap(result.states_);
        std::vector<CellIndex>{}.swap(result.causal_parents_);
        update_owned_capacity();
    };

    std::vector<std::uint8_t> accepted(cell_count, 0);
    std::vector<std::uint8_t> pending_one_axis_overflow(cell_count, 0);
    std::priority_queue<FrontierEntry, std::vector<FrontierEntry>, LaterEntry> frontier;
    for (const auto goal : result.goals_) {
        result.values_[goal] = 0.0;
        frontier.push({0.0, goal});
        ++result.diagnostics_.queue_pushes;
    }

    while (!frontier.empty()) {
        const auto current = frontier.top();
        frontier.pop();
        if (accepted[current.cell] != 0 || current.value != result.values_[current.cell]) {
            continue;
        }
        accepted[current.cell] = 1;
        pending_one_axis_overflow[current.cell] = 0;
        result.states_[current.cell] = CellState::reachable;
        ++result.diagnostics_.accepted_cells;

        for (const auto direction : cardinal_directions) {
            const auto adjacent = neighbor(grid.geometry, current.cell, direction);
            if (!adjacent || grid.blocked[*adjacent] != 0 || accepted[*adjacent] != 0) {
                continue;
            }
            // Prescribed point-source values are not recomputed while awaiting acceptance.
            if (result.values_[*adjacent] == 0.0) {
                continue;
            }
            const auto update = evaluate_local_update(grid, *adjacent, result.values_, accepted);
            if (update.state == UpdateState::unavailable) {
                continue;
            }
            ++result.diagnostics_.local_updates;
            if (update.state == UpdateState::pending_one_axis_overflow) {
                // A later second accepted axis can yield a finite two-axis root.
                // Keep this cell unavailable until that happens. It is not unreachable.
                pending_one_axis_overflow[*adjacent] = 1;
                continue;
            }
            if (update.state == UpdateState::numerical_range) {
                fail_numerically(*adjacent, update.message);
                return result;
            }

            pending_one_axis_overflow[*adjacent] = 0;
            if (update.value < result.values_[*adjacent]) {
                result.values_[*adjacent] = update.value;
                // The lowest-time accepted cardinal parent supports safe recovery.
                // It is not a Bellman graph-policy edge or the continuous characteristic.
                result.causal_parents_[*adjacent] = update.parent;
                frontier.push({update.value, *adjacent});
                ++result.diagnostics_.queue_pushes;
            }
        }
    }

    const auto unresolved = std::find(pending_one_axis_overflow.begin(), pending_one_axis_overflow.end(), 1);
    if (unresolved != pending_one_axis_overflow.end()) {
        const auto cell = static_cast<CellIndex>(unresolved - pending_one_axis_overflow.begin());
        fail_numerically(cell, "A reachable cell still required an overflowing one-axis update after marching ended.");
        return result;
    }

    // Only exhausted marching with no unresolved numeric frontier proves unreachability.
    result.status_ = EikonalStatus::complete;
    update_owned_capacity();
    return result;
}

} // namespace flow_navigation
