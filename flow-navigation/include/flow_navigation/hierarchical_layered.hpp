#pragma once

#include <flow_navigation/hierarchy.hpp>
#include <flow_navigation/layered_routing.hpp>

namespace flow_navigation::world {

struct HierarchicalLayeredGoal {
    Endpoint endpoint{};
    double value = 0;
    std::uint64_t id = 0;
    BoundaryKind kind = BoundaryKind::terminal;
};
struct HierarchicalLayeredRequest { FieldIdentity identity{}; std::vector<HierarchicalLayeredGoal> goals; };
struct HierarchicalLayeredLimits { HierarchyLimits spatial{}; LayeredRoutingLimits routing{}; };
struct HierarchicalLayeredDiagnostics {
    std::size_t layers = 0, portal_nodes = 0;
    std::size_t templates_built = 0, templates_reused = 0, source_tiles_changed = 0;
    std::size_t endpoint_routes = 0, endpoint_routes_reused = 0, endpoint_tiles = 0;
    std::size_t local_queue_pops = 0, spatial_work_units = 0;
    std::size_t compact_edges = 0, compact_queue_pops = 0, compact_edge_examinations = 0;
    std::size_t work_units = 0;
};
namespace hierarchical_layered_detail { struct Data; }
struct HierarchicalLayeredAccess;

// Exact directed linked-ground routing, using spatial tile hierarchies for all
// intralayer distances. No whole-layer or whole-world field is constructed.
// All input arrays and identities must remain immutable for their pinned lifetime.
class HierarchicalLayeredPlan {
public:
    [[nodiscard]] const std::shared_ptr<const PreparedWorld>& world() const noexcept;
    [[nodiscard]] FieldIdentity identity() const noexcept;
    [[nodiscard]] std::span<const HierarchicalLayeredGoal> goals() const noexcept;
    [[nodiscard]] std::span<const PortalRouteNode> nodes() const noexcept;
    [[nodiscard]] std::span<const LayerBoundaryDefinition> layers() const noexcept;
    [[nodiscard]] const LayerBoundaryDefinition* find_layer_definition(LayerId layer) const noexcept;
    [[nodiscard]] std::shared_ptr<const TileHierarchy> layer_hierarchy(LayerId layer) const noexcept;
    [[nodiscard]] const HierarchicalLayeredDiagnostics& diagnostics() const noexcept;
    // Includes world revision: a link-only edit can leave every layer domain
    // unchanged while invalidating global guidance. Honest identities required.
    [[nodiscard]] bool is_current(const PreparedWorld& current, FieldIdentity field) const noexcept;
private:
    friend struct HierarchicalLayeredAccess;
    HierarchicalLayeredPlan() = default;
    std::shared_ptr<const hierarchical_layered_detail::Data> data_;
};
struct HierarchicalLayeredResult {
    HierarchyStatus status = HierarchyStatus::invalid_input;
    std::string error;
    HierarchicalLayeredDiagnostics diagnostics;
    std::shared_ptr<const HierarchicalLayeredPlan> plan;
    [[nodiscard]] bool ok() const noexcept { return status == HierarchyStatus::complete && plan; }
};

class HierarchicalLayeredJob {
public:
    // Setup validates the prepared world and allocates a bounded endpoint matrix.
    // The previous plan supplies exact tile-template reuse. Endpoint matrices
    // additionally require identical graph content, complete movement profile,
    // and the same local endpoint set. Domain identities alone never imply reuse.
    // Spatial limits apply per layer. Routing/world limits bound the total input.
    // maximum_local_solves bounds endpoint queries (including reused queries).
    [[nodiscard]] static HierarchicalLayeredJob create(std::shared_ptr<const PreparedWorld> world,
        HierarchicalLayeredRequest request, const HierarchicalLayeredLimits& limits = {},
        std::shared_ptr<const HierarchicalLayeredPlan> previous = {}, std::stop_token stop = {});
    HierarchicalLayeredJob(HierarchicalLayeredJob&&) noexcept;
    HierarchicalLayeredJob& operator=(HierarchicalLayeredJob&&) noexcept;
    ~HierarchicalLayeredJob();
    HierarchicalLayeredJob(const HierarchicalLayeredJob&) = delete;
    HierarchicalLayeredJob& operator=(const HierarchicalLayeredJob&) = delete;
    // Counts nested hierarchy work, each endpoint distance extraction, each
    // compact heap pop (including stale), every matrix arc examined, and each
    // final link/goal offer. Rows are resumable. Setup/allocation/key comparison
    // and local final policy checks are outside these units, not wall-time bounded.
    // Zero does nothing. Cancellation publishes no partial plan. An exception
    // invalidates the job before propagating. Create a new job instead of
    // resuming a partially processed compact node.
    [[nodiscard]] HierarchyStatus advance(std::size_t maximum_work, std::stop_token stop = {});
    [[nodiscard]] HierarchicalLayeredResult result() const;
private:
    struct State;
    std::unique_ptr<State> state_;
    explicit HierarchicalLayeredJob(std::unique_ptr<State>) noexcept;
};

// Two-step lazy sampling: build a HierarchyRouteJob using the plan's hierarchy
// and matching LayerBoundaryDefinition, then request tiles through the ordinary
// HierarchyTileCache. Empty layer boundaries mean globally unreachable: no route
// build is needed. Bind completed leases here before executing current guidance.
// Continuation IDs emitted for links are TraversalLink IDs. Resolve their host
// action in plan.world(). External continuation goal IDs must not collide with
// any link ID. This layer never executes a link, teleports or validates movement.
class HierarchicalLayeredLease {
public:
    [[nodiscard]] TileSample sample(Endpoint endpoint, const PreparedWorld& current,
        FieldIdentity current_field) const noexcept;
    [[nodiscard]] const std::shared_ptr<const HierarchicalLayeredPlan>& plan() const noexcept { return plan_; }
    [[nodiscard]] const HierarchyTileLease& tile() const noexcept { return tile_; }
private:
    friend struct HierarchicalLayeredAccess;
    std::shared_ptr<const HierarchicalLayeredPlan> plan_;
    LayerId layer_ = 0;
    HierarchyTileLease tile_;
};
struct HierarchicalLayeredBindResult {
    std::optional<HierarchicalLayeredLease> lease;
    std::string error;
    [[nodiscard]] bool ok() const noexcept { return lease.has_value(); }
};
[[nodiscard]] HierarchicalLayeredBindResult bind_hierarchical_tile(
    std::shared_ptr<const HierarchicalLayeredPlan> plan, LayerId layer, HierarchyTileLease tile);

} // namespace flow_navigation::world
