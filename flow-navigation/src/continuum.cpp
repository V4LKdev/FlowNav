#include <flow_navigation/continuum.hpp>
#include "profiling.hpp"

#include <algorithm>
#include <cmath>
#include <queue>
#include <utility>

namespace flow_navigation::continuum {
namespace {

constexpr double infinity = std::numeric_limits<double>::infinity();
constexpr std::array<Direction, 4> directions{
    Direction::east, Direction::north, Direction::west, Direction::south};
constexpr std::array<Vec2, 4> normals{{{1, 0}, {0, 1}, {-1, 0}, {0, -1}}};

bool finite(Vec2 value) { return std::isfinite(value.x) && std::isfinite(value.y); }
bool positive(double value) { return std::isfinite(value) && value > 0; }
bool nonnegative(double value) { return std::isfinite(value) && value >= 0; }

BuildResult failure(ErrorCode code, CellIndex cell, const char* message) {
    BuildResult result;
    result.error = {code, cell, message};
    return result;
}

bool representable_positive(long double value) {
    return std::isfinite(value) && value > 0 &&
        value <= std::numeric_limits<double>::max() && static_cast<double>(value) > 0;
}

struct Axis {
    double value = infinity;
    double step = infinity;
    std::size_t face = 0;
    bool present = false;
};

std::array<Axis, 2> select_axes(const GridGeometry& geometry, const Field& field,
    CellIndex cell, std::span<const std::uint8_t> accepted) {
    std::array<Axis, 2> result{};
    for (std::size_t face = 0; face < 4; ++face) {
        const auto next = neighbor(geometry, cell, directions[face]);
        if (!next || (!accepted.empty() && !accepted[*next]) ||
            !std::isfinite(field.potential[*next]) || !std::isfinite(field.costs[cell][face])) {
            continue;
        }
        const double step = geometry.spacing * field.costs[cell][face];
        auto& axis = result[face % 2];
        const long double total = static_cast<long double>(field.potential[*next]) + step;
        const long double previous = static_cast<long double>(axis.value) + axis.step;
        if (!axis.present || total < previous) {
            axis = {field.potential[*next], step, face, true};
        }
    }
    return result;
}

// Corrected paper Eq. 11, with physical h*C denominators. The causal root is
// accepted only above both parents. Otherwise use the best one-axis update.
long double candidate_value(const std::array<Axis, 2>& axes) {
    long double best = std::numeric_limits<long double>::infinity();
    for (const auto& axis : axes) {
        if (axis.present) {
            best = std::min(best, static_cast<long double>(axis.value) + axis.step);
        }
    }
    if (!axes[0].present || !axes[1].present) return best;
    const long double high = std::max(axes[0].value, axes[1].value);
    const long double dx = axes[0].step, dy = axes[1].step;
    const long double px = (high - axes[0].value) / dx;
    const long double py = (high - axes[1].value) / dy;
    const long double residual_at_high = px * px + py * py;
    if (!std::isfinite(residual_at_high) || residual_at_high > 1) return best;
    const long double scale = std::min(dx, dy);
    const long double ax = scale / dx, ay = scale / dy;
    const long double a = ax * ax + ay * ay;
    const long double b = 2 * (px * ax + py * ay);
    const long double c = residual_at_high - 1;
    const long double discriminant = b * b - 4 * a * c;
    if (!std::isfinite(discriminant) || discriminant < 0) return best;
    const long double denominator = b + std::sqrt(discriminant);
    const long double increment = c == 0 ? 0 : (-2 * c / denominator) * scale;
    const long double root = high + increment;
    return root >= high ? std::min(best, root) : best;
}

struct Entry { double value; CellIndex cell; };
struct Later {
    bool operator()(const Entry& a, const Entry& b) const {
        return a.value != b.value ? a.value > b.value : a.cell > b.cell;
    }
};

Error solve(const GridGeometry& geometry, Field& field, Diagnostics& diagnostics) {
    const auto count = field.potential.size();
    std::vector<std::uint8_t> accepted(count, 0), pending_range(count, 0);
    std::vector<std::array<Axis, 2>> winning_axes(count);
    std::priority_queue<Entry, std::vector<Entry>, Later> queue;
    for (const auto goal : field.goals) {
        field.potential[goal] = 0;
        field.goal_mask[goal] = 1;
        queue.push({0, goal});
        ++diagnostics.queue_pushes;
    }
    while (!queue.empty()) {
        const auto current = queue.top();
        queue.pop();
        if (accepted[current.cell] || current.value != field.potential[current.cell]) continue;
        accepted[current.cell] = 1;
        field.reachable[current.cell] = 1;
        pending_range[current.cell] = 0;
        ++diagnostics.accepted_cells;
        if (!field.goal_mask[current.cell]) {
            // Keep exactly the tuple that produced the stored potential. Even
            // a later accepted parent can win the one-axis phi+h*C comparison
            // while giving a worse two-axis root. Reselecting would then make
            // the extracted velocity inconsistent with the stored potential.
            const auto& axes = winning_axes[current.cell];
            std::array<long double, 2> components{};
            for (std::size_t axis = 0; axis < 2; ++axis) {
                if (axes[axis].present) {
                    components[axis] = std::max(0.0L,
                        (static_cast<long double>(current.value) - axes[axis].value) / geometry.spacing);
                }
            }
            const long double norm = std::hypot(components[0], components[1]);
            if (!(norm > 0) || !std::isfinite(norm)) {
                return {ErrorCode::numerical_range, current.cell,
                    "A reachable non-goal has no finite descending gradient."};
            }
            Vec2 velocity{};
            for (std::size_t axis = 0; axis < 2; ++axis) {
                if (!axes[axis].present) continue;
                const auto face = axes[axis].face;
                const double component = static_cast<double>(components[axis] / norm) *
                    field.speeds[current.cell][face];
                velocity.x += normals[face].x * component;
                velocity.y += normals[face].y * component;
            }
            const double length = std::hypot(velocity.x, velocity.y);
            if (!finite(velocity) || !std::isfinite(length)) {
                return {ErrorCode::numerical_range, current.cell,
                    "Velocity extraction exceeded the representable range."};
            }
            if (length > field.free_speed) {
                velocity.x *= field.free_speed / length;
                velocity.y *= field.free_speed / length;
            }
            field.desired_velocity[current.cell] = velocity;
        }
        for (const auto direction : directions) {
            const auto adjacent = neighbor(geometry, current.cell, direction);
            if (!adjacent || accepted[*adjacent] || field.goal_mask[*adjacent]) continue;
            const auto axes = select_axes(geometry, field, *adjacent, accepted);
            if (!axes[0].present && !axes[1].present) continue;
            ++diagnostics.local_updates;
            const long double value = candidate_value(axes);
            if (!representable_positive(value)) {
                pending_range[*adjacent] = 1;
                continue;
            }
            const double candidate = static_cast<double>(value);
            double smallest_parent = infinity;
            for (const auto& axis : axes) {
                if (axis.present) smallest_parent = std::min(smallest_parent, axis.value);
            }
            if (candidate <= smallest_parent) {
                return {ErrorCode::numerical_range, *adjacent,
                    "A positive potential increment lost representable progress."};
            }
            if (candidate < field.potential[*adjacent]) {
                field.potential[*adjacent] = candidate;
                winning_axes[*adjacent] = axes;
                pending_range[*adjacent] = 0;
                queue.push({candidate, *adjacent});
                ++diagnostics.queue_pushes;
            }
        }
    }
    for (CellIndex cell = 0; cell < count; ++cell) {
        if (pending_range[cell] && !accepted[cell]) {
            return {ErrorCode::numerical_range, cell, "A reachable potential exceeded the representable range."};
        }
    }
    return {};
}

} // namespace

const char* feedback_label(FeedbackMode mode) noexcept {
    switch (mode) {
    case FeedbackMode::none: return "none";
    case FeedbackMode::scalar_density: return "scalar_density";
    case FeedbackMode::directional_velocity: return "directional_velocity";
    }
    return "invalid";
}

BuildResult build_fields(const World& world, std::span<const Body> bodies,
    std::span<const Group> groups, const Parameters& p) {
    FLOW_PROFILE_SCOPE("continuum build");
    if (const auto error = validate_geometry(world.geometry)) {
        return failure(ErrorCode::invalid_world, no_cell, error.message.c_str());
    }
    const auto count = world.geometry.width * world.geometry.height;
    if (world.blocked.size() != count || (!world.height.empty() && world.height.size() != count) ||
        (!world.discomfort.empty() && world.discomfort.size() != count)) {
        return failure(ErrorCode::invalid_world, no_cell, "World array sizes do not match the grid.");
    }
    for (CellIndex cell = 0; cell < count; ++cell) {
        if (world.blocked[cell] > 1 || (!world.height.empty() && !std::isfinite(world.height[cell])) ||
            (!world.discomfort.empty() && !nonnegative(world.discomfort[cell]))) {
            return failure(ErrorCode::invalid_world, cell, "Invalid occupancy, height, or discomfort.");
        }
    }
    if (!nonnegative(p.alpha) || !nonnegative(p.beta) || !nonnegative(p.gamma) ||
        (p.alpha == 0 && p.beta == 0) || !positive(p.density_exponent) ||
        !nonnegative(p.density_min) || !positive(p.density_max) || p.density_max <= p.density_min ||
        !std::isfinite(p.slope_min) || !std::isfinite(p.slope_max) || p.slope_max <= p.slope_min ||
        !positive(p.uphill_speed_fraction) || p.uphill_speed_fraction > 1 ||
        (p.feedback != FeedbackMode::none && p.feedback != FeedbackMode::scalar_density &&
            p.feedback != FeedbackMode::directional_velocity)) {
        return failure(ErrorCode::invalid_parameters, no_cell, "Invalid continuum model parameters.");
    }
    const double self_threshold = std::pow(0.5, p.density_exponent);
    if (p.density_min < self_threshold) {
        return failure(ErrorCode::invalid_parameters, no_cell,
            "density_min must be at least 2^(-density_exponent), preventing single-body self obstruction.");
    }
    if (groups.empty()) return failure(ErrorCode::invalid_group, no_cell, "At least one group is required.");
    for (std::size_t index = 0; index < groups.size(); ++index) {
        const auto& group = groups[index];
        if (!positive(group.free_speed) || group.goals.empty()) {
            return failure(ErrorCode::invalid_group, no_cell, "A group needs positive free_speed and goals.");
        }
        for (std::size_t earlier = 0; earlier < index; ++earlier) {
            if (groups[earlier].id == group.id) {
                return failure(ErrorCode::invalid_group, no_cell, "Group IDs must be unique.");
            }
        }
        for (const auto goal : group.goals) {
            if (goal >= count || world.blocked[goal]) {
                return failure(ErrorCode::invalid_group, goal, "Every goal must be a free cell.");
            }
        }
    }
    for (const auto& body : bodies) {
        const auto cell = world_to_cell(world.geometry, body.position);
        if (!cell || world.blocked[*cell] || !finite(body.velocity) || !positive(body.radius)) {
            return failure(ErrorCode::invalid_body, cell.value_or(no_cell),
                "Bodies require a free in-domain position, finite actual velocity, and positive radius.");
        }
        if (std::none_of(groups.begin(), groups.end(), [&](const Group& group) { return group.id == body.group; })) {
            return failure(ErrorCode::invalid_body, *cell, "Body refers to an undeclared group.");
        }
    }

    BuildResult result;
    auto& snapshot = result.snapshot;
    snapshot.geometry = world.geometry;
    snapshot.blocked = world.blocked;
    snapshot.density.assign(count, 0);
    snapshot.mean_velocity.assign(count, {});
    // Paper section 4.1: four-centre min-weight splatting. These weights need
    // not sum to one. Renormalizing would change its self-obstruction threshold.
    {
    FLOW_PROFILE_SCOPE("density and actual velocity deposition");
    for (const auto& body : bodies) {
        const double gx = (body.position.x - world.geometry.origin.x) / world.geometry.spacing - 0.5;
        const double gy = (body.position.y - world.geometry.origin.y) / world.geometry.spacing - 0.5;
        const double bx = std::floor(gx), by = std::floor(gy);
        const double dx = gx - bx, dy = gy - by;
        const std::array<double, 4> weights{
            std::pow(std::min(1 - dx, 1 - dy), p.density_exponent),
            std::pow(std::min(dx, 1 - dy), p.density_exponent),
            std::pow(std::min(dx, dy), p.density_exponent),
            std::pow(std::min(1 - dx, dy), p.density_exponent)};
        constexpr std::array<int, 4> ox{0, 1, 1, 0}, oy{0, 0, 1, 1};
        for (std::size_t corner = 0; corner < 4; ++corner) {
            const double x = bx + ox[corner], y = by + oy[corner];
            if (x < 0 || y < 0 || x >= static_cast<double>(world.geometry.width) ||
                y >= static_cast<double>(world.geometry.height) || weights[corner] == 0) continue;
            const CellIndex cell = static_cast<std::size_t>(y) * world.geometry.width + static_cast<std::size_t>(x);
            const double weight = weights[corner];
            const double old_density = snapshot.density[cell];
            const long double new_density = static_cast<long double>(old_density) + weight;
            if (!representable_positive(new_density)) {
                return failure(ErrorCode::numerical_range, cell, "Accumulated density exceeded the representable range.");
            }
            // Online weighted averaging avoids overflow in sum(weight*velocity).
            const long double old_fraction = old_density / new_density;
            const long double new_fraction = weight / new_density;
            auto& velocity = snapshot.mean_velocity[cell];
            velocity.x = static_cast<double>(old_fraction * velocity.x + new_fraction * body.velocity.x);
            velocity.y = static_cast<double>(old_fraction * velocity.y + new_fraction * body.velocity.y);
            snapshot.density[cell] = static_cast<double>(new_density);
            if (!finite(velocity)) return failure(ErrorCode::numerical_range, cell, "Mean velocity overflowed.");
            ++snapshot.diagnostics.density_contributions;
        }
    }

    }
    snapshot.fields.reserve(groups.size());
    for (const auto& group : groups) {
        FLOW_PROFILE_SCOPE("group field");
        Field field;
        field.group = group.id;
        field.free_speed = group.free_speed;
        field.goals = group.goals;
        std::sort(field.goals.begin(), field.goals.end());
        field.goals.erase(std::unique(field.goals.begin(), field.goals.end()), field.goals.end());
        field.speeds.assign(count, FaceValues{});
        field.costs.assign(count, FaceValues{infinity, infinity, infinity, infinity});
        field.potential.assign(count, infinity);
        field.desired_velocity.assign(count, {});
        field.reachable.assign(count, 0);
        field.goal_mask.assign(count, 0);
        {
        FLOW_PROFILE_SCOPE("directional speed and cost");
        for (CellIndex cell = 0; cell < count; ++cell) {
            if (world.blocked[cell]) continue;
            for (std::size_t face = 0; face < 4; ++face) {
                const auto next = neighbor(world.geometry, cell, directions[face]);
                if (!next || world.blocked[*next]) continue;
                const long double slope = world.height.empty() ? 0 :
                    (static_cast<long double>(world.height[*next]) - world.height[cell]) / world.geometry.spacing;
                if (!std::isfinite(slope)) {
                    return failure(ErrorCode::numerical_range, cell, "Terrain slope exceeded the representable range.");
                }
                const long double terrain_fraction = std::clamp(
                    (slope - p.slope_min) / (static_cast<long double>(p.slope_max) - p.slope_min), 0.0L, 1.0L);
                const long double terrain_speed_exact = static_cast<long double>(group.free_speed) *
                    ((1 - terrain_fraction) + terrain_fraction * p.uphill_speed_fraction);
                if (!representable_positive(terrain_speed_exact)) {
                    return failure(ErrorCode::numerical_range, cell, "Positive terrain speed is not representable.");
                }
                const double terrain_speed = static_cast<double>(terrain_speed_exact);
                double speed = terrain_speed;
                if (p.feedback != FeedbackMode::none) {
                    const double blend = static_cast<double>(std::clamp(
                        (static_cast<long double>(snapshot.density[*next]) - p.density_min) /
                        (static_cast<long double>(p.density_max) - p.density_min), 0.0L, 1.0L));
                    const auto velocity = snapshot.mean_velocity[*next];
                    const double projection = velocity.x * normals[face].x + velocity.y * normals[face].y;
                    const double flow_speed = p.feedback == FeedbackMode::directional_velocity ?
                        std::clamp(projection, 0.0, group.free_speed) : 0;
                    const long double blended_speed = (1 - static_cast<long double>(blend)) * terrain_speed +
                        static_cast<long double>(blend) * flow_speed;
                    if (blended_speed > 0 && !representable_positive(blended_speed)) {
                        return failure(ErrorCode::numerical_range, cell, "Positive blended speed is not representable.");
                    }
                    speed = static_cast<double>(blended_speed);
                }
                if (!std::isfinite(speed) || speed < 0) {
                    return failure(ErrorCode::numerical_range, cell, "Directional speed is not representable.");
                }
                field.speeds[cell][face] = speed;
                if (speed == 0) {
                    ++snapshot.diagnostics.zero_speed_faces;
                    continue;
                }
                const double discomfort = world.discomfort.empty() ? 0 : world.discomfort[*next];
                const long double cost = p.alpha +
                    (static_cast<long double>(p.beta) + static_cast<long double>(p.gamma) * discomfort) / speed;
                if (!representable_positive(cost) ||
                    !representable_positive(cost * world.geometry.spacing)) {
                    return failure(ErrorCode::numerical_range, cell, "Positive directional cost or h*cost is not representable.");
                }
                field.costs[cell][face] = static_cast<double>(cost);
                const double represented_step = field.costs[cell][face] * world.geometry.spacing;
                if (!positive(represented_step)) {
                    return failure(ErrorCode::numerical_range, cell, "Rounded h*cost is not representable.");
                }
            }
        }
        }
        FLOW_PROFILE_SCOPE("potential and preferred velocity solve");
        if (const auto error = solve(world.geometry, field, snapshot.diagnostics)) {
            return failure(error.code, error.cell, error.message.c_str());
        }
        snapshot.fields.push_back(std::move(field));
    }
    snapshot.complete = true;
    return result;
}

Sample sample(const Snapshot& snapshot, std::uint32_t group, Vec2 position) noexcept {
    Sample result;
    if (!snapshot.complete) return result;
    const auto found = std::find_if(snapshot.fields.begin(), snapshot.fields.end(),
        [group](const Field& field) { return field.group == group; });
    if (found == snapshot.fields.end()) return result;
    const auto& field = *found;
    const auto cell = world_to_cell(snapshot.geometry, position);
    if (!cell) { result.status = SampleStatus::outside; return result; }
    result.cell = *cell;
    const auto count = snapshot.blocked.size();
    if (*cell >= count || field.reachable.size() != count || field.goal_mask.size() != count ||
        field.potential.size() != count || field.desired_velocity.size() != count) return result;
    if (snapshot.blocked[*cell]) { result.status = SampleStatus::blocked; return result; }
    if (!field.reachable[*cell]) { result.status = SampleStatus::unreachable; return result; }
    result.potential = field.potential[*cell];
    if (field.goal_mask[*cell]) { result.status = SampleStatus::arrived; return result; }
    result.status = SampleStatus::guidance;
    result.velocity = field.desired_velocity[*cell];
    const double gx = (position.x - snapshot.geometry.origin.x) / snapshot.geometry.spacing - 0.5;
    const double gy = (position.y - snapshot.geometry.origin.y) / snapshot.geometry.spacing - 0.5;
    const double bx = std::floor(gx), by = std::floor(gy);
    if (bx < 0 || by < 0 || bx + 1 >= static_cast<double>(snapshot.geometry.width) ||
        by + 1 >= static_cast<double>(snapshot.geometry.height)) return result;
    const auto x = static_cast<std::size_t>(bx), y = static_cast<std::size_t>(by);
    const CellIndex lower = y * snapshot.geometry.width + x;
    const std::array<CellIndex, 4> stencil{
        lower, lower + 1, lower + 1 + snapshot.geometry.width, lower + snapshot.geometry.width};
    for (const auto index : stencil) {
        if (index >= count || snapshot.blocked[index] || !field.reachable[index]) return result;
    }
    const double dx = gx - bx, dy = gy - by;
    // Nested convex interpolation stays finite even at DBL_MAX. Summing four
    // rounded weights can overflow a constant field when their sum exceeds one.
    const auto interpolate = [dx, dy](double sw, double se, double ne, double nw) {
        return std::lerp(std::lerp(sw, se, dx), std::lerp(nw, ne, dx), dy);
    };
    const auto sw = field.desired_velocity[stencil[0]], se = field.desired_velocity[stencil[1]];
    const auto ne = field.desired_velocity[stencil[2]], nw = field.desired_velocity[stencil[3]];
    Vec2 velocity{interpolate(sw.x, se.x, ne.x, nw.x), interpolate(sw.y, se.y, ne.y, nw.y)};
    const double potential = interpolate(field.potential[stencil[0]], field.potential[stencil[1]],
        field.potential[stencil[2]], field.potential[stencil[3]]);
    if (!finite(velocity) || !std::isfinite(potential)) {
        return Sample{};
    }
    const double scale = std::max(std::abs(velocity.x), std::abs(velocity.y));
    // Opposing routes can cancel at a separatrix. Keep the containing cell's
    // descending preference instead of creating a stationary non-goal sample.
    if (scale == 0) return result;
    const double scaled_length = std::hypot(velocity.x / scale, velocity.y / scale);
    const double scaled_limit = field.free_speed / scale;
    if (scaled_length > scaled_limit) {
        velocity.x *= scaled_limit / scaled_length;
        velocity.y *= scaled_limit / scaled_length;
    }
    result.velocity = velocity;
    result.potential = potential;
    return result;
}

} // namespace flow_navigation::continuum
