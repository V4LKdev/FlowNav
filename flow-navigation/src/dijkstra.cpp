#include <flow_navigation/flow_navigation.hpp>

#include <algorithm>
#include <cmath>
#include <queue>

namespace flow_navigation {
namespace {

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

} // namespace

SolveResult solve_reverse_dijkstra(const DirectedGrid& grid, const SolveRequest& request) {
    SolveResult result;
    result.geometry_ = grid.geometry;
    result.domain_identity_ = grid.identity;
    result.request_identity_ = request.identity;

    result.error_ = validate_grid(grid);
    if (result.error_) {
        return result;
    }
    result.error_ = validate_request(grid, request);
    if (result.error_) {
        return result;
    }

    result.goals_ = request.goals;
    std::sort(result.goals_.begin(), result.goals_.end());
    result.goals_.erase(std::unique(result.goals_.begin(), result.goals_.end()), result.goals_.end());

    const auto cell_count = grid.blocked.size();
    result.values_.assign(cell_count, std::numeric_limits<double>::infinity());
    result.successors_.assign(cell_count, no_cell);
    result.states_.resize(cell_count);
    for (CellIndex cell = 0; cell < cell_count; ++cell) {
        result.states_[cell] = grid.blocked[cell] != 0 ? CellState::blocked : CellState::unreachable;
    }

    const auto update_owned_capacity = [&result] {
        result.diagnostics_.owned_array_capacity_bytes =
            result.goals_.capacity() * sizeof(CellIndex) +
            result.values_.capacity() * sizeof(double) +
            result.successors_.capacity() * sizeof(CellIndex) +
            result.states_.capacity() * sizeof(CellState);
    };

    std::vector<std::uint8_t> settled(cell_count, 0);
    std::priority_queue<FrontierEntry, std::vector<FrontierEntry>, LaterEntry> frontier;
    for (const auto goal : result.goals_) {
        result.values_[goal] = 0.0;
        frontier.push({0.0, goal});
        ++result.diagnostics_.queue_pushes;
    }

    while (!frontier.empty()) {
        const auto current = frontier.top();
        frontier.pop();
        if (settled[current.cell] != 0 || current.value != result.values_[current.cell]) {
            continue;
        }

        settled[current.cell] = 1;
        result.states_[current.cell] = CellState::reachable;
        ++result.diagnostics_.settled_cells;

        // Each direction describes the original predecessor -> current move.
        // Reverse search changes which node is visited, never the edge permission.
        for (std::size_t direction_index = 0; direction_index < direction_count; ++direction_index) {
            const auto direction = static_cast<Direction>(direction_index);
            const auto predecessor = neighbor(grid.geometry, current.cell, opposite(direction));
            if (!predecessor) {
                continue;
            }
            const auto& edges = grid.edges[*predecessor];
            if ((edges.present & direction_bit(direction)) == 0) {
                continue;
            }
            ++result.diagnostics_.examined_edges;
            if (settled[*predecessor] != 0) {
                continue;
            }

            const double candidate = current.value + edges.cost[direction_index];
            if (!std::isfinite(candidate)) {
                result.status_ = SolveStatus::numerical_overflow;
                result.error_ = {ErrorCode::numerical_overflow, *predecessor,
                    "A reachable path cost exceeded the finite double range."};
                // Preserve request metadata and work counts, but expose no partial field.
                std::vector<double>{}.swap(result.values_);
                std::vector<CellIndex>{}.swap(result.successors_);
                std::vector<CellState>{}.swap(result.states_);
                update_owned_capacity();
                return result;
            }
            if (candidate < result.values_[*predecessor]) {
                result.values_[*predecessor] = candidate;
                result.successors_[*predecessor] = current.cell;
                frontier.push({candidate, *predecessor});
                ++result.diagnostics_.relaxed_edges;
                ++result.diagnostics_.queue_pushes;
            }
            // Keep the first exact tie. The stored successor settled earlier,
            // so policy cannot cycle even when positive additions round to a plateau.
        }
    }

    // Only an exhausted frontier establishes that the remaining free cells are unreachable.
    result.status_ = SolveStatus::complete;
    update_owned_capacity();
    return result;
}

} // namespace flow_navigation
