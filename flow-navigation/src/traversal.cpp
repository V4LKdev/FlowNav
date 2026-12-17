#include <flow_navigation/traversal.hpp>

#include <cmath>
#include <utility>

namespace flow_navigation::world {
namespace {
template<class T> bool same(T a, T b) { return a.id == b.id && a.revision == b.revision; }
bool same_endpoint(Endpoint a, Endpoint b) { return a.layer == b.layer && a.cell == b.cell; }
bool same_link(const TraversalLink& a, const TraversalLink& b) {
    return a.id == b.id && same_endpoint(a.from, b.from) && same_endpoint(a.to, b.to)
        && a.travel_seconds == b.travel_seconds && a.host_action_id == b.host_action_id;
}
}

TraversalStart TraversalOperation::begin(const PreparedWorld& world,
    const GraphRequestSlot& source, LayerId observed_layer, Vec2 observed_position) {
    const auto binding = source.pin();
    if (!binding) return {nullptr, "Traversal requires a current published source field."};
    const auto sample = binding->sample(observed_position, binding->ticket());
    if (sample.status != FieldSampleStatus::boundary_reached || !sample.boundary
        || sample.boundary->kind != BoundaryKind::continuation)
        return {nullptr, "The observed source position has not reached a continuation boundary."};
    const auto* link = find_link(world, sample.boundary->id);
    if (!link || link->from.layer != observed_layer || link->from.cell != sample.cell)
        return {nullptr, "The selected boundary is not a link from the observed source layer/cell."};
    const auto* from = find_layer(world, link->from.layer);
    const auto* to = find_layer(world, link->to.layer);
    if (!from || !to || !same(from->navigation.identity, binding->ticket().domain)
        || link->to.cell >= to->navigation.blocked.size() || to->navigation.blocked[link->to.cell])
        return {nullptr, "The source binding or destination does not match this prepared world."};
    TraversalTicket ticket{world.identity, world.profile.identity, binding->ticket(), to->navigation.identity, *link};
    return {std::unique_ptr<TraversalOperation>{new TraversalOperation(ticket)}, {}};
}

TraversalAcknowledgement TraversalOperation::acknowledge(const PreparedWorld& current,
    const GraphRequestSlot& source, LayerId layer, GroundPoint position) noexcept {
    if (status_ != TraversalStatus::pending) return TraversalAcknowledgement::not_pending;
    if (!same(current.identity, ticket_.world) || !same(current.profile.identity, ticket_.profile))
        return TraversalAcknowledgement::stale_world;
    const auto* link = find_link(current, ticket_.link.id);
    const auto* origin = find_layer(current, ticket_.link.from.layer);
    const auto* destination = find_layer(current, ticket_.link.to.layer);
    if (!link || !same_link(*link, ticket_.link) || !origin || !destination
        || !same(origin->navigation.identity, ticket_.source_request.domain)
        || !same(destination->navigation.identity, ticket_.destination_domain))
        return TraversalAcknowledgement::stale_world;
    if (!source.is_current(ticket_.source_request)) return TraversalAcknowledgement::stale_request;
    const auto cell = world_to_cell(destination->navigation.geometry, position.position);
    if (layer != ticket_.link.to.layer || !std::isfinite(position.height) || !cell
        || *cell != ticket_.link.to.cell || *cell >= destination->navigation.blocked.size()
        || destination->navigation.blocked[*cell]) return TraversalAcknowledgement::wrong_destination;
    completed_position_ = position;
    status_ = TraversalStatus::completed;
    return TraversalAcknowledgement::completed;
}

bool TraversalOperation::fail(std::string reason) {
    if (status_ != TraversalStatus::pending) return false;
    failure_ = std::move(reason);
    status_ = TraversalStatus::failed;
    return true;
}

} // namespace flow_navigation::world
