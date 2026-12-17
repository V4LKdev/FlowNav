#include <flow_navigation/layered_routing.hpp>

#include <algorithm>
#include <cmath>
#include <queue>
#include <utility>

namespace flow_navigation::world {
namespace {
constexpr double infinity = std::numeric_limits<double>::infinity();
bool same(Endpoint a, Endpoint b) { return a.layer == b.layer && a.cell == b.cell; }
bool less(Endpoint a, Endpoint b) { return a.layer != b.layer ? a.layer < b.layer : a.cell < b.cell; }
struct Entry { double value; std::size_t node; };
struct Later {
    bool operator()(const Entry& a, const Entry& b) const {
        return a.value != b.value ? a.value > b.value : a.node > b.node;
    }
};
bool offer_less(const BoundarySeed& a, const BoundarySeed& b) {
    if (a.value != b.value) return a.value < b.value;
    if (a.id != b.id) return a.id < b.id;
    return a.kind == BoundaryKind::terminal && b.kind == BoundaryKind::continuation;
}
} // namespace

const LayerBoundaryDefinition* LayeredRoutingPlan::find_layer_definition(LayerId id) const noexcept {
    const auto found = std::lower_bound(layers_.begin(), layers_.end(), id,
        [](const LayerBoundaryDefinition& layer, LayerId value) { return layer.layer < value; });
    return found != layers_.end() && found->layer == id ? &*found : nullptr;
}

LayeredRoutingBuildResult build_layered_routing(std::shared_ptr<const PreparedWorld> input,
    const LayeredRoutingRequest& request, const LayeredRoutingLimits& limits, std::stop_token stop) {
    LayeredRoutingBuildResult result;
    const auto fail = [&](LayeredRoutingStatus status, std::string message,
        std::optional<LayerId> layer = {}, CellIndex cell = no_cell) {
        result.status = status;
        result.error = {std::move(message), layer, cell};
        return result;
    };
    if (stop.stop_requested()) return fail(LayeredRoutingStatus::cancelled, "Layer routing was cancelled.");
    if (!input) return fail(LayeredRoutingStatus::invalid_input, "A prepared world snapshot is required.");
    if (const auto error = validate_prepared_world(*input, limits.world_limits)) {
        return fail(error.code == ErrorCode::limit_exceeded ? LayeredRoutingStatus::limit_exceeded : LayeredRoutingStatus::invalid_input,
            error.message, error.layer, error.cell);
    }
    if (request.goals.empty()) return fail(LayeredRoutingStatus::invalid_input, "At least one layered goal is required.");
    if (limits.maximum_portal_nodes == 0 || limits.maximum_local_solves == 0)
        return fail(LayeredRoutingStatus::limit_exceeded, "Layer routing limits cannot admit a goal node.");
    auto plan = std::shared_ptr<LayeredRoutingPlan>{new LayeredRoutingPlan};
    plan->world_ = input;
    plan->identity_ = request.identity;
    const auto add_node = [&](Endpoint endpoint) {
        if (std::any_of(plan->nodes_.begin(), plan->nodes_.end(),
            [&](const PortalRouteNode& node) { return same(node.endpoint, endpoint); })) return true;
        if (plan->nodes_.size() >= limits.maximum_portal_nodes) return false;
        plan->nodes_.push_back({endpoint, infinity});
        return true;
    };
    for (const auto& link : input->links) {
        if (stop.stop_requested()) return fail(LayeredRoutingStatus::cancelled, "Layer routing was cancelled.");
        if (!add_node(link.from) || !add_node(link.to))
            return fail(LayeredRoutingStatus::limit_exceeded, "Unique link endpoints exceed maximum_portal_nodes.");
    }
    for (const auto& goal : request.goals) {
        if (stop.stop_requested()) return fail(LayeredRoutingStatus::cancelled, "Layer routing was cancelled.");
        const auto* layer = find_layer(*input, goal.endpoint.layer);
        if (!layer || goal.endpoint.cell >= layer->navigation.blocked.size() || layer->navigation.blocked[goal.endpoint.cell])
            return fail(LayeredRoutingStatus::invalid_input, "A layered goal must name a free existing cell.", goal.endpoint.layer, goal.endpoint.cell);
        if (!add_node(goal.endpoint))
            return fail(LayeredRoutingStatus::limit_exceeded, "Goals exceed maximum_portal_nodes.");
        auto existing = std::find_if(plan->goals_.begin(), plan->goals_.end(),
            [&](const LayeredGoal& value) { return same(value.endpoint, goal.endpoint); });
        if (existing == plan->goals_.end()) plan->goals_.push_back(goal);
        else existing->id = std::min(existing->id, goal.id);
    }
    std::sort(plan->nodes_.begin(), plan->nodes_.end(), [](const PortalRouteNode& a, const PortalRouteNode& b) { return less(a.endpoint, b.endpoint); });
    std::sort(plan->goals_.begin(), plan->goals_.end(), [](const LayeredGoal& a, const LayeredGoal& b) { return less(a.endpoint, b.endpoint); });
    const auto count = plan->nodes_.size();
    result.diagnostics.portal_nodes = count;
    if (count > limits.maximum_local_solves)
        return fail(LayeredRoutingStatus::limit_exceeded, "Required endpoint solves exceed maximum_local_solves.");
    if (count > std::numeric_limits<std::size_t>::max() / count ||
        count * count > std::numeric_limits<std::size_t>::max() / sizeof(double))
        return fail(LayeredRoutingStatus::limit_exceeded, "Compact matrix size is not representable.");
    std::vector<double> costs(count * count, infinity);
    const auto node_index = [&](Endpoint endpoint) {
        const auto found = std::lower_bound(plan->nodes_.begin(), plan->nodes_.end(), endpoint,
            [](const PortalRouteNode& node, Endpoint value) { return less(node.endpoint, value); });
        return static_cast<std::size_t>(found - plan->nodes_.begin());
    };
    for (std::size_t target = 0; target < count; ++target) {
        if (stop.stop_requested()) return fail(LayeredRoutingStatus::cancelled, "Layer routing was cancelled.");
        const auto endpoint = plan->nodes_[target].endpoint;
        const auto* layer = find_layer(*input, endpoint.layer);
        const auto local = build_graph_field(layer->navigation,
            {request.identity, {{endpoint.cell, 0, static_cast<std::uint64_t>(target), BoundaryKind::terminal}}}, stop);
        ++result.diagnostics.local_solves;
        if (!local.ok()) {
            const auto status = local.status == FieldBuildStatus::cancelled ? LayeredRoutingStatus::cancelled :
                (local.status == FieldBuildStatus::numerical_overflow ? LayeredRoutingStatus::numerical_overflow : LayeredRoutingStatus::local_solve_failed);
            return fail(status, "Intralayer reverse solve failed: " + local.error.message, endpoint.layer, local.error.cell);
        }
        for (std::size_t source = 0; source < count; ++source)
            if (plan->nodes_[source].endpoint.layer == endpoint.layer)
                costs[source * count + target] = local.field->values()[plan->nodes_[source].endpoint.cell];
    }
    for (const auto& link : input->links) {
        if (stop.stop_requested()) return fail(LayeredRoutingStatus::cancelled, "Layer routing was cancelled.");
        auto& cost = costs[node_index(link.from) * count + node_index(link.to)];
        cost = std::min(cost, link.travel_seconds);
    }
    for (std::size_t from = 0; from < count; ++from) for (std::size_t to = 0; to < count; ++to)
        if (from != to && std::isfinite(costs[from * count + to])) ++result.diagnostics.compact_edges;
    std::vector<std::uint8_t> accepted(count, 0);
    std::priority_queue<Entry, std::vector<Entry>, Later> queue;
    for (const auto& goal : plan->goals_) {
        const auto index = node_index(goal.endpoint);
        plan->nodes_[index].remaining_seconds = 0;
        queue.push({0, index});
    }
    while (!queue.empty()) {
        if (stop.stop_requested()) return fail(LayeredRoutingStatus::cancelled, "Layer routing was cancelled.");
        const auto current = queue.top(); queue.pop();
        if (accepted[current.node] || plan->nodes_[current.node].remaining_seconds != current.value) continue;
        accepted[current.node] = 1;
        ++result.diagnostics.settled_nodes;
        for (std::size_t before = 0; before < count; ++before) {
            const double cost = costs[before * count + current.node];
            if (accepted[before] || !std::isfinite(cost)) continue;
            const double candidate = cost + current.value;
            if (!std::isfinite(candidate)) return fail(LayeredRoutingStatus::numerical_overflow,
                "Compact-route candidate overflow (conservative failure).", plan->nodes_[before].endpoint.layer, plan->nodes_[before].endpoint.cell);
            if (candidate < plan->nodes_[before].remaining_seconds) {
                plan->nodes_[before].remaining_seconds = candidate;
                queue.push({candidate, before});
            }
        }
    }
    plan->layers_.reserve(input->layers.size());
    for (const auto& layer : input->layers) plan->layers_.push_back({layer.id, {request.identity, {}}});
    std::sort(plan->layers_.begin(), plan->layers_.end(), [](const auto& a, const auto& b) { return a.layer < b.layer; });
    const auto offer = [&](LayerId id, BoundarySeed seed) {
        auto target = std::lower_bound(plan->layers_.begin(), plan->layers_.end(), id,
            [](const LayerBoundaryDefinition& layer, LayerId value) { return layer.layer < value; });
        auto& boundaries = target->field.boundaries;
        auto existing = std::find_if(boundaries.begin(), boundaries.end(),
            [&](const BoundarySeed& value) { return value.cell == seed.cell; });
        if (existing == boundaries.end()) boundaries.push_back(seed);
        else if (offer_less(seed, *existing)) *existing = seed;
    };
    for (const auto& goal : plan->goals_) offer(goal.endpoint.layer, {goal.endpoint.cell, 0, goal.id, BoundaryKind::terminal});
    for (const auto& link : input->links) {
        if (stop.stop_requested()) return fail(LayeredRoutingStatus::cancelled, "Layer routing was cancelled.");
        const double remaining = plan->nodes_[node_index(link.to)].remaining_seconds;
        if (!std::isfinite(remaining)) continue;
        const double value = link.travel_seconds + remaining;
        if (!std::isfinite(value)) return fail(LayeredRoutingStatus::numerical_overflow,
            "Weighted link-boundary candidate overflow (conservative failure).", link.from.layer, link.from.cell);
        if (value <= remaining) return fail(LayeredRoutingStatus::numerical_overflow,
            "Positive link cost lost representable progress (conservative failure).", link.from.layer, link.from.cell);
        offer(link.from.layer, {link.from.cell, value, link.id, BoundaryKind::continuation});
    }
    for (auto& layer : plan->layers_) std::sort(layer.field.boundaries.begin(), layer.field.boundaries.end(),
        [](const BoundarySeed& a, const BoundarySeed& b) { return a.cell < b.cell; });
    if (stop.stop_requested()) return fail(LayeredRoutingStatus::cancelled, "Layer routing was cancelled.");
    plan->diagnostics_ = result.diagnostics;
    result.status = LayeredRoutingStatus::complete;
    result.plan = std::move(plan);
    return result;
}

} // namespace flow_navigation::world
