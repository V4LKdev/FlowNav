#pragma once

#include <flow_navigation/prepared.hpp>
#include <flow_navigation/runtime.hpp>

namespace flow_navigation::world {

struct LayeredGoal { Endpoint endpoint{}; std::uint64_t id = 0; };
struct LayeredRoutingRequest { FieldIdentity identity{}; std::vector<LayeredGoal> goals; };
struct LayeredRoutingLimits {
    std::size_t maximum_portal_nodes = 128;
    std::size_t maximum_local_solves = 128;
    Limits world_limits{};
};
struct PortalRouteNode { Endpoint endpoint{}; double remaining_seconds = std::numeric_limits<double>::infinity(); };
struct LayerBoundaryDefinition {
    LayerId layer = 0;
    GraphFieldDefinition field;
    // Empty boundaries mean this layer cannot reach any requested goal.
};
struct LayeredRoutingDiagnostics {
    std::size_t portal_nodes = 0;
    std::size_t local_solves = 0;
    std::size_t compact_edges = 0;
    std::size_t settled_nodes = 0;
};
enum class LayeredRoutingStatus { complete, invalid_input, limit_exceeded, numerical_overflow, cancelled, local_solve_failed };
struct LayeredRoutingError {
    std::string message;
    std::optional<LayerId> layer;
    CellIndex cell = no_cell;
};
struct LayeredRoutingBuildResult;

// Exact compact routing for the supplied directed layer graphs and explicit
// links, subject to ordinary floating-point arithmetic. This is NOT a compact
// tiled portal approximation. The plan pins one prepared world/profile snapshot.
class LayeredRoutingPlan {
public:
    LayeredRoutingPlan(const LayeredRoutingPlan&) = delete;
    LayeredRoutingPlan& operator=(const LayeredRoutingPlan&) = delete;
    [[nodiscard]] const std::shared_ptr<const PreparedWorld>& world() const noexcept { return world_; }
    [[nodiscard]] FieldIdentity identity() const noexcept { return identity_; }
    [[nodiscard]] std::span<const LayeredGoal> goals() const noexcept { return goals_; }
    [[nodiscard]] std::span<const PortalRouteNode> nodes() const noexcept { return nodes_; }
    [[nodiscard]] std::span<const LayerBoundaryDefinition> layers() const noexcept { return layers_; }
    [[nodiscard]] const LayeredRoutingDiagnostics& diagnostics() const noexcept { return diagnostics_; }
    [[nodiscard]] const LayerBoundaryDefinition* find_layer_definition(LayerId layer) const noexcept;
private:
    LayeredRoutingPlan() = default;
    friend LayeredRoutingBuildResult build_layered_routing(std::shared_ptr<const PreparedWorld>,
        const LayeredRoutingRequest&, const LayeredRoutingLimits&, std::stop_token);
    std::shared_ptr<const PreparedWorld> world_;
    FieldIdentity identity_{};
    std::vector<LayeredGoal> goals_;
    std::vector<PortalRouteNode> nodes_;
    std::vector<LayerBoundaryDefinition> layers_;
    LayeredRoutingDiagnostics diagnostics_{};
};
struct LayeredRoutingBuildResult {
    LayeredRoutingStatus status = LayeredRoutingStatus::invalid_input;
    LayeredRoutingError error;
    LayeredRoutingDiagnostics diagnostics;
    std::shared_ptr<const LayeredRoutingPlan> plan;
    [[nodiscard]] bool ok() const noexcept { return status == LayeredRoutingStatus::complete && plan; }
};

// One reverse graph solve per unique link endpoint/goal, then reverse Dijkstra
// on a bounded dense compact graph. Temporary local payloads are discarded after
// extracting endpoint distances. Per-layer FINAL field definitions are returned,
// building those fields is separate caller work, not included in local_solves.
// Continuation boundary IDs are TraversalLink IDs. Execution remains host-owned.
// Same-cell offers choose (value, id, kind) in that order. Terminal kind wins the
// last tie. All final goals have zero cost. Nodes/layers/goals are canonicalized.
// Validation and counts precede matrix/local-solve allocations. Failure/cancel
// exposes no partial plan. Candidate overflow is conservatively fatal even if
// another finite route might exist. Likewise every emitted link offer must
// preserve strictly positive representable progress to its target. Rounded-flat
// handoffs are rejected to avoid cross-layer action cycles. Cancellation is
// cooperative, not timed.
// Allocation exceptions propagate. The pinned world must never be mutated.
[[nodiscard]] LayeredRoutingBuildResult build_layered_routing(std::shared_ptr<const PreparedWorld> world,
    const LayeredRoutingRequest& request, const LayeredRoutingLimits& limits = {}, std::stop_token stop = {});

} // namespace flow_navigation::world
