#include <flow_navigation/continuum_field.hpp>

#include <algorithm>
#include <cmath>
#include <unordered_set>

namespace flow_navigation {
namespace {
ContinuumFieldResult failure(continuum::ErrorCode code, CellIndex cell, const char* message) {
    return {{}, {code, cell, message}};
}
bool finite(Vec2 p) noexcept { return std::isfinite(p.x) && std::isfinite(p.y); }
bool positive_infinity(double value) noexcept {
    return value == std::numeric_limits<double>::infinity();
}
constexpr long double speed_envelope = 1.0L + 8.0L * std::numeric_limits<double>::epsilon();
bool bounded_speed(Vec2 velocity, double speed) noexcept {
    const long double x = static_cast<long double>(velocity.x) / speed;
    const long double y = static_cast<long double>(velocity.y) / speed;
    const auto ratio = std::hypot(x, y);
    return std::isfinite(ratio) && ratio <= speed_envelope;
}
constexpr std::array<Direction, 4> directions{
    Direction::east, Direction::north, Direction::west, Direction::south};
} // namespace

ContinuumFieldResult make_continuum_field(std::shared_ptr<const continuum::Snapshot> snapshot,
    std::uint32_t group, DomainIdentity domain, FieldIdentity identity) {
    if (!snapshot || !snapshot->complete)
        return failure(continuum::ErrorCode::invalid_world, no_cell, "A complete feedback snapshot is required.");
    if (const auto geometry = validate_geometry(snapshot->geometry))
        return {{}, {continuum::ErrorCode::invalid_world, geometry.cell, geometry.message}};
    const auto count = snapshot->geometry.width * snapshot->geometry.height;
    if (snapshot->blocked.size() != count || snapshot->density.size() != count
        || snapshot->mean_velocity.size() != count)
        return failure(continuum::ErrorCode::invalid_world, no_cell, "Shared feedback arrays must match geometry.");
    for (CellIndex cell = 0; cell < count; ++cell) {
        if (snapshot->blocked[cell] > 1 || !std::isfinite(snapshot->density[cell])
            || snapshot->density[cell] < 0.0 || !finite(snapshot->mean_velocity[cell]))
            return failure(continuum::ErrorCode::invalid_world, cell,
                "Feedback occupancy/density/mean velocity is malformed.");
    }
    std::unordered_set<std::uint32_t> groups;
    groups.reserve(snapshot->fields.size());
    std::size_t selected = snapshot->fields.size();
    for (std::size_t index = 0; index < snapshot->fields.size(); ++index) {
        const auto& field = snapshot->fields[index];
        if (!groups.insert(field.group).second)
            return failure(continuum::ErrorCode::invalid_group, no_cell, "Feedback group IDs must be unique.");
        if (field.speeds.size() != count || field.costs.size() != count
            || field.potential.size() != count || field.desired_velocity.size() != count
            || field.reachable.size() != count || field.goal_mask.size() != count)
            return failure(continuum::ErrorCode::invalid_group, no_cell, "Every group array must match geometry.");
        if (field.group == group) selected = index;
    }
    if (selected == snapshot->fields.size())
        return failure(continuum::ErrorCode::invalid_group, no_cell, "The requested feedback group does not exist.");
    const auto& field = snapshot->fields[selected];
    if (!std::isfinite(field.free_speed) || !(field.free_speed > 0.0) || field.goals.empty())
        return failure(continuum::ErrorCode::invalid_group, no_cell, "Selected group needs positive finite speed and goals.");
    for (std::size_t i = 0; i < field.goals.size(); ++i) {
        if (field.goals[i] >= count || snapshot->blocked[field.goals[i]]
            || (i > 0 && field.goals[i - 1] >= field.goals[i]))
            return failure(continuum::ErrorCode::invalid_group, field.goals[i],
                "Selected goals must be sorted unique free cells.");
    }
    std::size_t goal_index = 0;
    for (CellIndex cell = 0; cell < count; ++cell) {
        const bool goal = goal_index < field.goals.size() && field.goals[goal_index] == cell;
        if (goal) ++goal_index;
        if (field.reachable[cell] > 1 || field.goal_mask[cell] > 1
            || static_cast<bool>(field.goal_mask[cell]) != goal
            || (snapshot->blocked[cell] && field.reachable[cell]))
            return failure(continuum::ErrorCode::invalid_group, cell, "Selected goal/reachability masks are inconsistent.");
        const auto potential = field.potential[cell];
        if ((field.reachable[cell] && (!std::isfinite(potential) || potential < 0.0))
            || (!field.reachable[cell] && !positive_infinity(potential))
            || (goal && (!field.reachable[cell] || potential != 0.0))
            || (!goal && field.reachable[cell] && !(potential > 0.0)))
            return failure(continuum::ErrorCode::invalid_group, cell, "Selected potential does not match reachability/goals.");
        const auto velocity = field.desired_velocity[cell];
        if (!finite(velocity) || !bounded_speed(velocity, field.free_speed)
            || ((!field.reachable[cell] || goal) && (velocity.x != 0.0 || velocity.y != 0.0)))
            return failure(continuum::ErrorCode::invalid_group, cell,
                "Selected velocity is nonfinite, exceeds free speed or commands an inactive/terminal cell.");
        for (std::size_t face = 0; face < directions.size(); ++face) {
            const auto speed = field.speeds[cell][face], cost = field.costs[cell][face];
            const auto next = neighbor(snapshot->geometry, cell, directions[face]);
            const bool present = !snapshot->blocked[cell] && next && !snapshot->blocked[*next];
            if (!std::isfinite(speed) || speed < 0.0
                || static_cast<long double>(speed) / field.free_speed > speed_envelope
                || (!present && speed != 0.0)
                || (speed == 0.0 && !positive_infinity(cost))
                || (speed > 0.0 && (!std::isfinite(cost) || !(cost > 0.0))))
                return failure(continuum::ErrorCode::invalid_group, cell, "Selected face speed/cost is inconsistent.");
        }
    }
    auto wrapper = std::shared_ptr<ContinuumField>{new ContinuumField};
    wrapper->snapshot_ = std::move(snapshot);
    wrapper->index_ = selected;
    wrapper->group_ = group;
    wrapper->domain_ = domain;
    wrapper->identity_ = identity;
    return {std::move(wrapper), {}};
}

ContinuumFieldSample ContinuumField::sample(Vec2 position, DomainIdentity current_domain) const noexcept {
    ContinuumFieldSample result;
    if (current_domain.id != domain_.id || current_domain.revision != domain_.revision) {
        result.status = FieldSampleStatus::stale_domain;
        return result;
    }
    if (!finite(position)) return result;
    const auto value = continuum::sample(*snapshot_, group_, position);
    switch (value.status) {
    case SampleStatus::guidance: result.status = FieldSampleStatus::guidance; break;
    case SampleStatus::arrived: result.status = FieldSampleStatus::arrived; break;
    case SampleStatus::blocked: result.status = FieldSampleStatus::blocked; break;
    case SampleStatus::unreachable: result.status = FieldSampleStatus::unreachable; break;
    case SampleStatus::outside: result.status = FieldSampleStatus::outside; break;
    case SampleStatus::unavailable: result.status = FieldSampleStatus::unavailable; break;
    }
    result.cell = value.cell;
    result.velocity = value.velocity;
    result.potential = value.potential;
    return result;
}

} // namespace flow_navigation
