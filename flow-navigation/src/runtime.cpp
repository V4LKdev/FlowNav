#include <flow_navigation/runtime.hpp>

#include <algorithm>
#include <cmath>
#include <queue>
#include <utility>

namespace flow_navigation {
namespace {
template<class Identity> bool same(Identity a, Identity b) noexcept {
    return a.id == b.id && a.revision == b.revision;
}
struct FrontierEntry { double value; CellIndex cell; };
struct LaterEntry {
    bool operator()(const FrontierEntry& a, const FrontierEntry& b) const noexcept {
        return a.value != b.value ? a.value > b.value : a.cell > b.cell;
    }
};
bool equal_seed(const BoundarySeed& a, const BoundarySeed& b) noexcept {
    return a.cell == b.cell && a.value == b.value && a.id == b.id && a.kind == b.kind;
}
} // namespace

struct GraphBuildJob::State {
    std::shared_ptr<const DirectedGrid> grid;
    std::stop_token stop;
    std::shared_ptr<GraphField> working;
    std::vector<std::uint8_t> settled;
    std::priority_queue<FrontierEntry, std::vector<FrontierEntry>, LaterEntry> frontier;
    GraphFieldBuildResult output;
    std::size_t pops = 0;
};

GraphBuildJob::GraphBuildJob(std::unique_ptr<State> state) noexcept : state_(std::move(state)) {}
GraphBuildJob::GraphBuildJob(GraphBuildJob&&) noexcept = default;
GraphBuildJob& GraphBuildJob::operator=(GraphBuildJob&&) noexcept = default;
GraphBuildJob::~GraphBuildJob() = default;

void GraphBuildJob::finish(FieldBuildStatus status, ValidationError error) {
    auto& state = *state_;
    state.output.diagnostics = diagnostics();
    state.output.status = status;
    state.output.error = std::move(error);
    if (status == FieldBuildStatus::complete) state.output.field = std::move(state.working);
    else {
        state.working.reset();
        state.output.diagnostics.owned_array_capacity_bytes = 0;
    }
    state.grid.reset();
    std::vector<std::uint8_t>{}.swap(state.settled);
    decltype(state.frontier){}.swap(state.frontier);
}

GraphBuildJob GraphBuildJob::create(std::shared_ptr<const DirectedGrid> grid,
    GraphFieldDefinition definition, std::stop_token stop) {
    GraphBuildJob job{std::make_unique<State>()};
    auto& state = *job.state_;
    state.grid = std::move(grid);
    state.stop = stop;
    state.output.status = FieldBuildStatus::pending;
    if (stop.stop_requested()) {
        job.finish(FieldBuildStatus::cancelled);
        return job;
    }
    if (!state.grid) {
        job.finish(FieldBuildStatus::invalid_input,
            {ErrorCode::invalid_dimensions, no_cell, "A graph build job requires an immutable input snapshot."});
        return job;
    }
    const auto& input = *state.grid;
    if (auto error = validate_grid(input)) {
        job.finish(FieldBuildStatus::invalid_input, std::move(error));
        return job;
    }
    if (definition.boundaries.empty()) {
        job.finish(FieldBuildStatus::invalid_input,
            {ErrorCode::empty_goal_set, no_cell, "A graph field requires a boundary offer."});
        return job;
    }
    state.working = std::shared_ptr<GraphField>{new GraphField};
    auto& field = state.working;
    field->geometry_ = input.geometry;
    field->domain_ = input.identity;
    field->identity_ = definition.identity;
    field->boundaries_ = std::move(definition.boundaries);
    for (auto& seed : field->boundaries_) {
        if (stop.stop_requested()) {
            job.finish(FieldBuildStatus::cancelled);
            return job;
        }
        if (seed.cell >= input.blocked.size() || input.blocked[seed.cell] != 0
            || !std::isfinite(seed.value) || seed.value < 0.0
            || (seed.kind != BoundaryKind::terminal && seed.kind != BoundaryKind::continuation)) {
            job.finish(FieldBuildStatus::invalid_input, {ErrorCode::invalid_goal, seed.cell,
                "Boundary offers need a free cell, finite nonnegative value and valid kind."});
            return job;
        }
        if (seed.value == 0.0) seed.value = 0.0;
    }
    std::sort(field->boundaries_.begin(), field->boundaries_.end(),
        [](const BoundarySeed& a, const BoundarySeed& b) { return a.cell < b.cell; });
    for (std::size_t i = 1; i < field->boundaries_.size(); ++i) {
        if (field->boundaries_[i - 1].cell == field->boundaries_[i].cell
            && !equal_seed(field->boundaries_[i - 1], field->boundaries_[i])) {
            job.finish(FieldBuildStatus::invalid_input, {ErrorCode::invalid_goal, field->boundaries_[i].cell,
                "Conflicting boundary offers at one cell are not supported."});
            return job;
        }
    }
    field->boundaries_.erase(std::unique(field->boundaries_.begin(),
        field->boundaries_.end(), equal_seed), field->boundaries_.end());
    if (stop.stop_requested()) {
        job.finish(FieldBuildStatus::cancelled);
        return job;
    }
    const auto count = input.blocked.size();
    field->values_.assign(count, std::numeric_limits<double>::infinity());
    field->successors_.assign(count, no_cell);
    field->selected_boundary_.assign(count, no_cell);
    field->states_.resize(count);
    for (CellIndex cell = 0; cell < count; ++cell)
        field->states_[cell] = input.blocked[cell] ? CellState::blocked : CellState::unreachable;
    field->diagnostics_.owned_array_capacity_bytes =
        field->boundaries_.capacity() * sizeof(BoundarySeed)
        + field->values_.capacity() * sizeof(double)
        + field->successors_.capacity() * sizeof(CellIndex)
        + field->states_.capacity() * sizeof(CellState)
        + field->selected_boundary_.capacity() * sizeof(std::size_t);
    state.settled.assign(count, 0);
    for (std::size_t i = 0; i < field->boundaries_.size(); ++i) {
        if (stop.stop_requested()) {
            job.finish(FieldBuildStatus::cancelled);
            return job;
        }
        const auto& seed = field->boundaries_[i];
        field->values_[seed.cell] = seed.value;
        field->selected_boundary_[seed.cell] = i;
        state.frontier.push({seed.value, seed.cell});
        ++field->diagnostics_.queue_pushes;
    }
    return job;
}

FieldBuildStatus GraphBuildJob::advance(std::size_t maximum_queue_pops, std::stop_token stop) try {
    if (!state_ || state_->output.status != FieldBuildStatus::pending || maximum_queue_pops == 0)
        return status();
    auto& state = *state_;
    auto& field = state.working;
    const auto& grid = *state.grid;
    std::size_t advanced = 0;
    while (advanced < maximum_queue_pops && !state.frontier.empty()) {
        if (state.stop.stop_requested() || stop.stop_requested()) {
            finish(FieldBuildStatus::cancelled);
            return status();
        }
        const auto current = state.frontier.top();
        state.frontier.pop();
        ++advanced;
        ++state.pops;
        if (state.settled[current.cell] || current.value != field->values_[current.cell]) continue;
        state.settled[current.cell] = 1;
        field->states_[current.cell] = CellState::reachable;
        ++field->diagnostics_.settled_cells;
        for (std::size_t index = 0; index < direction_count; ++index) {
            const auto direction = static_cast<Direction>(index);
            const auto predecessor = neighbor(grid.geometry, current.cell, opposite(direction));
            if (!predecessor) continue;
            const auto& edges = grid.edges[*predecessor];
            if ((edges.present & direction_bit(direction)) == 0) continue;
            ++field->diagnostics_.examined_edges;
            if (state.settled[*predecessor]) continue;
            const double candidate = current.value + edges.cost[index];
            if (!std::isfinite(candidate)) {
                finish(FieldBuildStatus::numerical_overflow, {ErrorCode::numerical_overflow, *predecessor,
                    "A reachable graph-field candidate exceeded finite double range."});
                return status();
            }
            if (candidate < field->values_[*predecessor]) {
                field->values_[*predecessor] = candidate;
                field->successors_[*predecessor] = current.cell;
                field->selected_boundary_[*predecessor] = no_cell;
                state.frontier.push({candidate, *predecessor});
                ++field->diagnostics_.relaxed_edges;
                ++field->diagnostics_.queue_pushes;
            }
        }
    }
    if (state.stop.stop_requested() || stop.stop_requested()) finish(FieldBuildStatus::cancelled);
    else if (state.frontier.empty()) finish(FieldBuildStatus::complete);
    return status();
} catch (...) {
    state_.reset();
    throw;
}

FieldBuildStatus GraphBuildJob::status() const noexcept {
    return state_ ? state_->output.status : FieldBuildStatus::invalid_input;
}
std::size_t GraphBuildJob::queue_pops() const noexcept { return state_ ? state_->pops : 0; }
SolveDiagnostics GraphBuildJob::diagnostics() const noexcept {
    if (!state_) return {};
    return state_->working ? state_->working->diagnostics_ : state_->output.diagnostics;
}
GraphFieldBuildResult GraphBuildJob::result() const {
    if (!state_) return {};
    auto output = state_->output;
    output.diagnostics = diagnostics();
    return output;
}

GraphFieldBuildResult build_graph_field(const DirectedGrid& grid,
    const GraphFieldDefinition& definition, std::stop_token stop) {
    // Only this call owns the non-owning alias. The job cannot escape and the
    // completed payload has no grid dependency, avoiding a whole-grid copy.
    auto job = GraphBuildJob::create(std::shared_ptr<const DirectedGrid>(&grid,
        [](const DirectedGrid*) noexcept {}), definition, stop);
    while (job.status() == FieldBuildStatus::pending)
        static_cast<void>(job.advance(std::numeric_limits<std::size_t>::max()));
    return job.result();
}

FieldSample GraphField::sample(Vec2 position, DomainIdentity current_domain) const noexcept {
    FieldSample sample;
    if (!same(domain_, current_domain)) {
        sample.status = FieldSampleStatus::stale_domain;
        return sample;
    }
    if (!std::isfinite(position.x) || !std::isfinite(position.y)) return sample;
    const auto cell = world_to_cell(geometry_, position);
    if (!cell) {
        sample.status = FieldSampleStatus::outside;
        return sample;
    }
    sample.cell = *cell;
    if (states_[*cell] == CellState::blocked) sample.status = FieldSampleStatus::blocked;
    else if (states_[*cell] == CellState::unreachable) sample.status = FieldSampleStatus::unreachable;
    else {
        sample.value = values_[*cell];
        sample.successor = successors_[*cell];
        if (sample.successor != no_cell) sample.status = FieldSampleStatus::guidance;
        else if (selected_boundary_[*cell] != no_cell) {
            const auto& boundary = boundaries_[selected_boundary_[*cell]];
            sample.boundary = BoundaryAction{boundary.id, boundary.kind, boundary.cell};
            sample.status = boundary.kind == BoundaryKind::terminal
                ? FieldSampleStatus::arrived : FieldSampleStatus::boundary_reached;
        }
    }
    return sample;
}


} // namespace flow_navigation
