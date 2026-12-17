#include <flow_navigation/isotropic_field.hpp>

#include <algorithm>
#include <bit>
#include <cmath>
#include <utility>

namespace flow_navigation {
namespace {
// The solver validates the full grid before entering this loop. These offsets
// preserve cardinal tie order for every rectangular shape, including one row or column.
std::array<CellIndex, 4> adjacent_cells(CellIndex cell, std::size_t width, std::size_t count) {
    const auto x = std::has_single_bit(width) ? cell & (width - 1) : cell % width;
    return {x + 1 < width ? cell + 1 : no_cell, cell < count - width ? cell + width : no_cell,
        x > 0 ? cell - 1 : no_cell, cell >= width ? cell - width : no_cell};
}
constexpr std::array<Vec2, 4> normal{{{1, 0}, {0, 1}, {-1, 0}, {0, -1}}};
constexpr double infinity = std::numeric_limits<double>::infinity();
struct Entry { double value; CellIndex cell; };
struct Later {
    bool operator()(const Entry& a, const Entry& b) const noexcept {
        return a.value != b.value ? a.value > b.value : a.cell > b.cell;
    }
};
// A trial cell has a single heap entry. A better upwind offer moves that
// same entry toward the root. Ties follow the scalar value and cell index.
class TrialHeap {
public:
    explicit TrialHeap(std::size_t count) : positions(count, no_cell) {}
    bool empty() const { return entries.empty(); }
    void push(Entry entry) {
        auto slot = positions[entry.cell];
        if (slot == no_cell) { slot = entries.size(); entries.emplace_back(); }
        while (slot) {
            const auto parent = (slot - 1) / 4;
            if (!Later{}(entries[parent], entry)) break;
            entries[slot] = entries[parent];
            positions[entries[slot].cell] = slot;
            slot = parent;
        }
        entries[slot] = entry;
        positions[entry.cell] = slot;
    }
    Entry pop() {
        const auto first = entries.front(), last = entries.back();
        positions[first.cell] = no_cell;
        entries.pop_back();
        if (entries.empty()) return first;
        std::size_t slot = 0;
        for (auto child = 4 * slot + 1; child < entries.size(); child = 4 * slot + 1) {
            auto best = child;
            const auto end = std::min(child + 4, entries.size());
            while (++child < end)
                if (Later{}(entries[best], entries[child])) best = child;
            if (!Later{}(last, entries[best])) break;
            entries[slot] = entries[best];
            positions[entries[slot].cell] = slot;
            slot = best;
        }
        entries[slot] = last;
        positions[last.cell] = slot;
        return first;
    }
private:
    std::vector<std::size_t> positions;
    std::vector<Entry> entries;
};
bool same_seed(const BoundarySeed& a, const BoundarySeed& b) {
    return a.cell == b.cell && a.value == b.value && a.id == b.id && a.kind == b.kind;
}
struct Axis { double value = infinity; std::size_t face = 0; };
struct Update {
    double value = infinity;
    CellIndex parent = no_cell;
    Vec2 direction{};
    bool range_error = false;
};

template<bool WithDirections>
Update update(const IsotropicGrid& grid, CellIndex cell, std::span<const double> values,
    std::span<const CellState> states) {
    std::array<Axis, 2> axes{};
    Update result;
    double least = infinity;
    const auto neighbors = adjacent_cells(cell, grid.geometry.width, values.size());
    for (std::size_t face = 0; face < neighbors.size(); ++face) {
        const auto next = neighbors[face];
        if (next == no_cell || states[next] != CellState::reachable) continue;
        if (values[next] < axes[face % 2].value) axes[face % 2] = {values[next], face};
        if (values[next] < least) { least = values[next]; result.parent = next; }
    }
    if (result.parent == no_cell) return result;
    double a = axes[0].value, b = axes[1].value;
    if (b < a) std::swap(a, b);
    const double step = grid.geometry.spacing * grid.slowness[cell];
    const bool two = std::isfinite(b) && b - a < step;
    if (two) {
        const double ratio = (b - a) / step;
        result.value = a + step * (0.5 * (ratio + std::sqrt(2.0 - ratio * ratio)));
    } else result.value = a + step;
    if (!std::isfinite(result.value)) return result; // May resolve after another accepted parent.
    if (result.value <= a || (two && result.value < b)) {
        result.range_error = true;
        return result;
    }
    if constexpr (!WithDirections) return result;
    // A one-axis update has exactly the unit heading of its least accepted neighbor.
    if (result.value <= b) {
        result.direction = normal[axes[0].value <= axes[1].value ? axes[0].face : axes[1].face];
        return result;
    }
    long double x = 0, y = 0;
    for (const auto axis : axes) {
        if (!std::isfinite(axis.value)) continue;
        const long double component = std::max(0.0L, static_cast<long double>(result.value) - axis.value);
        x += component * normal[axis.face].x;
        y += component * normal[axis.face].y;
    }
    const long double magnitude = std::hypot(x, y);
    if (!(magnitude > 0) || !std::isfinite(magnitude)) result.range_error = true;
    else result.direction = {static_cast<double>(x / magnitude), static_cast<double>(y / magnitude)};
    return result;
}
struct MarchResult {
    FieldBuildStatus status = FieldBuildStatus::invalid_input;
    EikonalError error;
    std::vector<BoundarySeed> boundaries;
    std::vector<double> values;
    std::vector<CellState> states;
    std::vector<CellIndex> parents;
    std::vector<Vec2> directions;
    EikonalDiagnostics diagnostics;
};

// Both outputs use the same heap, exact upwind update, tie order and validation.
// Only the full publication builds the steering and predecessor arrays.
template<bool FullField>
MarchResult march(const IsotropicGrid& grid, const IsotropicFieldDefinition& definition,
    std::span<const CellIndex> requested, std::stop_token stop) {
    MarchResult result;
    if (stop.stop_requested()) { result.status = FieldBuildStatus::cancelled; return result; }
    result.error = validate_isotropic_grid(grid);
    if (result.error) {
        if (result.error.code == EikonalErrorCode::numerical_range) result.status = FieldBuildStatus::numerical_overflow;
        return result;
    }
    if (definition.boundaries.empty()) {
        result.error = {EikonalErrorCode::empty_goal_set, no_cell, "An isotropic field requires a boundary offer."};
        return result;
    }
    result.boundaries = definition.boundaries;
    for (auto& seed : result.boundaries) {
        if (stop.stop_requested()) { result.status = FieldBuildStatus::cancelled; return result; }
        if (seed.cell >= grid.blocked.size() || grid.blocked[seed.cell] || !std::isfinite(seed.value) || seed.value < 0 ||
            (seed.kind != BoundaryKind::terminal && seed.kind != BoundaryKind::continuation)) {
            result.error = {EikonalErrorCode::invalid_goal, seed.cell, "Invalid weighted isotropic boundary offer."};
            return result;
        }
        if (seed.value == 0) seed.value = 0;
    }
    std::sort(result.boundaries.begin(), result.boundaries.end(),
        [](const BoundarySeed& a, const BoundarySeed& b) { return a.cell < b.cell; });
    for (std::size_t i = 1; i < result.boundaries.size(); ++i) {
        if (result.boundaries[i - 1].cell == result.boundaries[i].cell &&
            !same_seed(result.boundaries[i - 1], result.boundaries[i])) {
            result.error = {EikonalErrorCode::invalid_goal, result.boundaries[i].cell, "Conflicting same-cell boundary offers."};
            return result;
        }
    }
    result.boundaries.erase(std::unique(result.boundaries.begin(), result.boundaries.end(), same_seed), result.boundaries.end());
    const auto count = grid.blocked.size();
    result.values.assign(count, infinity);
    result.states.assign(count, CellState::unreachable);
    if constexpr (FullField) {
        result.parents.assign(count, no_cell);
        result.directions.assign(count, {});
    }
    for (CellIndex cell = 0; cell < count; ++cell)
        if (grid.blocked[cell]) result.states[cell] = CellState::blocked;

    std::vector<std::uint8_t> wanted;
    std::size_t remaining = 0;
    bool stop_at_frontier = false;
    if constexpr (!FullField) {
        wanted.assign(count, 0);
        for (const CellIndex cell : requested) {
            if (cell >= count) {
                result.error = {EikonalErrorCode::invalid_goal, cell, "Requested cell lies outside the grid."};
                return result;
            }
            if (!grid.blocked[cell] && !wanted[cell]) { wanted[cell] = 1; ++remaining; }
        }
        // If a remote cell could exhaust the numerical range or lose precision,
        // drain the march so it reports the same failure as a full publication.
        const auto [low, high] = std::minmax_element(grid.slowness.begin(), grid.slowness.end());
        const auto largest = std::max_element(result.boundaries.begin(), result.boundaries.end(),
            [](const auto& a, const auto& b) { return a.value < b.value; });
        const long double bound = largest->value + static_cast<long double>(count) * grid.geometry.spacing * *high;
        const double min_step = grid.geometry.spacing * *low;
        stop_at_frontier = bound < std::numeric_limits<double>::max() / 4.
            && min_step > 64.L * std::numeric_limits<double>::epsilon() * bound;
    }

    std::vector<std::uint8_t> pending(count, 0);
    TrialHeap queue(count);
    for (const auto& seed : result.boundaries) {
        result.values[seed.cell] = seed.value;
        queue.push({seed.value, seed.cell});
        ++result.diagnostics.queue_pushes;
    }
    while (!queue.empty()) {
        if (stop.stop_requested()) { result.status = FieldBuildStatus::cancelled; return result; }
        if constexpr (!FullField) if (!remaining && stop_at_frontier) break;
        const auto current = queue.pop();
        pending[current.cell] = 0;
        result.states[current.cell] = CellState::reachable;
        ++result.diagnostics.accepted_cells;
        if constexpr (!FullField) {
            if (wanted[current.cell] && --remaining == 0 && stop_at_frontier) break;
        }
        for (const auto adjacent : adjacent_cells(current.cell, grid.geometry.width, count)) {
            if (adjacent == no_cell || result.states[adjacent] != CellState::unreachable) continue;
            const auto proposed = FullField || !stop_at_frontier
                ? update<true>(grid, adjacent, result.values, result.states)
                : update<false>(grid, adjacent, result.values, result.states);
            if (proposed.parent == no_cell || result.values[adjacent] <= result.values[proposed.parent]) continue;
            ++result.diagnostics.local_updates;
            if (proposed.range_error) {
                result.status = FieldBuildStatus::numerical_overflow;
                result.error = {EikonalErrorCode::numerical_range, adjacent, "A positive isotropic increment lost numerical progress or causality."};
                return result;
            }
            if (!std::isfinite(proposed.value)) {
                if (!std::isfinite(result.values[adjacent])) pending[adjacent] = 1;
                continue;
            }
            pending[adjacent] = 0;
            if (proposed.value < result.values[adjacent]) {
                result.values[adjacent] = proposed.value;
                if constexpr (FullField) {
                    result.parents[adjacent] = proposed.parent;
                    result.directions[adjacent] = proposed.direction;
                }
                queue.push({proposed.value, adjacent});
                ++result.diagnostics.queue_pushes;
            }
        }
    }
    for (CellIndex cell = 0; cell < count; ++cell) {
        if (pending[cell]) {
            result.status = FieldBuildStatus::numerical_overflow;
            result.error = {EikonalErrorCode::numerical_range, cell, "A reachable isotropic value remains outside the finite range."};
            return result;
        }
    }
    result.status = stop.stop_requested() ? FieldBuildStatus::cancelled : FieldBuildStatus::complete;
    return result;
}
} // namespace

IsotropicFieldBuildResult build_isotropic_field(const IsotropicGrid& grid,
    const IsotropicFieldDefinition& definition, std::stop_token stop) {
    auto work = march<true>(grid, definition, {}, stop);
    if (!work.values.empty()) work.diagnostics.owned_array_capacity_bytes = work.boundaries.capacity() * sizeof(BoundarySeed)
        + work.values.capacity() * sizeof(double) + work.states.capacity() * sizeof(CellState)
        + work.parents.capacity() * sizeof(CellIndex) + work.directions.capacity() * sizeof(Vec2);
    IsotropicFieldBuildResult result;
    result.status = work.status;
    result.error = std::move(work.error);
    result.diagnostics = work.diagnostics;
    if (result.status != FieldBuildStatus::complete) return result;
    auto field = std::shared_ptr<IsotropicField>{new IsotropicField};
    field->geometry_ = grid.geometry;
    field->domain_ = grid.identity;
    field->identity_ = definition.identity;
    field->boundaries_ = std::move(work.boundaries);
    field->values_ = std::move(work.values);
    field->states_ = std::move(work.states);
    field->parents_ = std::move(work.parents);
    field->directions_ = std::move(work.directions);
    field->diagnostics_ = result.diagnostics;
    result.field = std::move(field);
    return result;
}

IsotropicBoundaryResult solve_isotropic_boundary_values(const IsotropicGrid& grid,
    const IsotropicFieldDefinition& definition, std::span<const CellIndex> cells, std::stop_token stop) {
    auto work = march<false>(grid, definition, cells, stop);
    IsotropicBoundaryResult result;
    result.status = work.status;
    result.error = std::move(work.error);
    if (!result.ok()) return result;
    result.values.reserve(cells.size());
    for (const auto cell : cells) result.values.push_back({work.states[cell], work.values[cell]});
    return result;
}

IsotropicFieldSample IsotropicField::sample(Vec2 position, DomainIdentity current_domain) const noexcept {
    IsotropicFieldSample result;
    if (current_domain.id != domain_.id || current_domain.revision != domain_.revision) {
        result.status = FieldSampleStatus::stale_domain; return result;
    }
    if (!std::isfinite(position.x) || !std::isfinite(position.y)) return result;
    const auto cell = world_to_cell(geometry_, position);
    if (!cell) { result.status = FieldSampleStatus::outside; return result; }
    result.cell = *cell;
    if (states_[*cell] == CellState::blocked) { result.status = FieldSampleStatus::blocked; return result; }
    if (states_[*cell] == CellState::unreachable) { result.status = FieldSampleStatus::unreachable; return result; }
    result.value = values_[*cell];
    // Every reachable non-winning cell was accepted from a strictly cheaper
    // parent. Only winning offers need a lookup in the sparse, sorted seed list.
    if (parents_[*cell] == no_cell) {
        const auto& seed = *std::lower_bound(boundaries_.begin(), boundaries_.end(), *cell,
            [](const BoundarySeed& candidate, CellIndex index) { return candidate.cell < index; });
        result.boundary = BoundaryAction{seed.id, seed.kind, seed.cell};
        result.status = seed.kind == BoundaryKind::terminal ? FieldSampleStatus::arrived : FieldSampleStatus::boundary_reached;
        return result;
    }
    result.status = FieldSampleStatus::guidance;
    result.unit_direction = directions_[*cell];
    const double gx = (position.x - geometry_.origin.x) / geometry_.spacing - 0.5;
    const double gy = (position.y - geometry_.origin.y) / geometry_.spacing - 0.5;
    const double bx = std::floor(gx), by = std::floor(gy);
    if (bx < 0 || by < 0 || bx + 1 >= static_cast<double>(geometry_.width) || by + 1 >= static_cast<double>(geometry_.height)) return result;
    const auto lower = static_cast<CellIndex>(by) * geometry_.width + static_cast<CellIndex>(bx);
    const std::array<CellIndex, 4> stencil{lower, lower + 1, lower + 1 + geometry_.width, lower + geometry_.width};
    for (const auto index : stencil) if (states_[index] != CellState::reachable) return result;
    const double dx = gx - bx, dy = gy - by;
    const std::array<double, 4> weights{(1 - dx) * (1 - dy), dx * (1 - dy), dx * dy, (1 - dx) * dy};
    long double vx = 0, vy = 0, value = 0;
    double minimum = infinity, maximum = 0;
    for (std::size_t i = 0; i < stencil.size(); ++i) {
        vx += static_cast<long double>(weights[i]) * directions_[stencil[i]].x;
        vy += static_cast<long double>(weights[i]) * directions_[stencil[i]].y;
        value += static_cast<long double>(weights[i]) * values_[stencil[i]];
        minimum = std::min(minimum, values_[stencil[i]]);
        maximum = std::max(maximum, values_[stencil[i]]);
    }
    const long double magnitude = std::hypot(vx, vy);
    if (magnitude > 0 && std::isfinite(magnitude)) {
        result.unit_direction = {static_cast<double>(vx / magnitude), static_cast<double>(vy / magnitude)};
        // Roundoff in the bilinear weight sum must not escape its convex hull,
        // especially when valid weighted offsets approach the finite limit.
        result.value = static_cast<double>(std::clamp(value,
            static_cast<long double>(minimum), static_cast<long double>(maximum)));
    }
    return result;
}

} // namespace flow_navigation
