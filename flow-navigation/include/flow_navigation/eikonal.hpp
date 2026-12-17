#pragma once

#include <flow_navigation/flow_navigation.hpp>

namespace flow_navigation {

// A free cell certifies its entire prepared safe square, not just its centre.
// Geometry is metres. Slowness is finite positive seconds/metre, even in blockers.
// This isotropic input cannot encode directed edges, directional costs or layers.
struct IsotropicGrid {
    GridGeometry geometry{};
    DomainIdentity identity{};
    std::vector<std::uint8_t> blocked;
    std::vector<double> slowness;
};

enum class EikonalErrorCode {
    none,
    invalid_geometry,
    array_size_mismatch,
    invalid_occupancy,
    invalid_slowness,
    empty_goal_set,
    invalid_goal,
    numerical_range
};

struct EikonalError {
    EikonalErrorCode code = EikonalErrorCode::none;
    CellIndex cell = no_cell;
    std::string message;
    [[nodiscard]] explicit operator bool() const noexcept { return code != EikonalErrorCode::none; }
};

// Includes representability of h * slowness at every traversable cell.
[[nodiscard]] EikonalError validate_isotropic_grid(const IsotropicGrid& grid);
// Cheap geometry/occupancy shape/goal check. Validate the full grid separately.
[[nodiscard]] EikonalError validate_isotropic_request(const IsotropicGrid& grid, const SolveRequest& request);

enum class EikonalStatus { complete, invalid_input, numerical_range_failure };
enum class EikonalModel { first_order_isotropic_four_axis };

struct EikonalDiagnostics {
    std::size_t accepted_cells = 0; // Unique accepted nodes, including goals.
    std::size_t local_updates = 0; // Local update evaluations with an accepted parent.
    std::size_t queue_pushes = 0; // Includes goal and replacement entries.
    std::size_t owned_array_capacity_bytes = 0; // Goals/values/states/parents, not RSS.
};

enum class EikonalGuidanceMode { downwind, goal_center, cell_center_recovery, parent_recovery };

struct EikonalSample {
    SampleStatus status = SampleStatus::unavailable;
    CellIndex cell = no_cell;
    Vec2 unit_direction{}; // Nonzero unit vector only when status is guidance.
    double value = std::numeric_limits<double>::infinity(); // Current cell-centre value.
    EikonalGuidanceMode mode = EikonalGuidanceMode::downwind;
    std::optional<Vec2> waypoint; // Commit this waypoint when using centre/parent recovery.
};

// Owns the completed scalar field and all metadata needed for safe sampling.
// Failed solves expose no consumable arrays. Spans live with this unmoved object.
class EikonalResult {
public:
    [[nodiscard]] EikonalStatus status() const noexcept { return status_; }
    [[nodiscard]] EikonalModel model() const noexcept { return EikonalModel::first_order_isotropic_four_axis; }
    [[nodiscard]] const EikonalError& error() const noexcept { return error_; }
    [[nodiscard]] const GridGeometry& geometry() const noexcept { return geometry_; }
    [[nodiscard]] DomainIdentity domain_identity() const noexcept { return domain_identity_; }
    [[nodiscard]] RequestIdentity request_identity() const noexcept { return request_identity_; }
    [[nodiscard]] std::span<const CellIndex> goals() const noexcept { return goals_; }
    [[nodiscard]] std::span<const double> values() const noexcept { return values_; }
    [[nodiscard]] std::span<const CellState> cell_states() const noexcept { return states_; }
    // Earlier-accepted cardinal parent for recovery only. No_cell at goals/unreachable/blockers.
    [[nodiscard]] std::span<const CellIndex> causal_parents() const noexcept { return causal_parents_; }
    [[nodiscard]] const EikonalDiagnostics& diagnostics() const noexcept { return diagnostics_; }

    // Radius is finite, positive metres and at most 0.25 * spacing.
    // Arrival is distance to a goal centre, not simply entering a goal cell.
    // Nonfinite/stale/failed inputs and invalid radii return unavailable.
    [[nodiscard]] EikonalSample sample(
        Vec2 position, DomainIdentity current_domain, double arrival_radius) const noexcept;

    // Every square touched by the whole segment must be free/reachable.
    // Closed blocked squares reject corner/grid-line grazing. Outside/stale/failed => false.
    [[nodiscard]] bool segment_is_clear(
        Vec2 from, Vec2 to, DomainIdentity current_domain) const noexcept;

private:
    friend EikonalResult solve_fast_marching(const IsotropicGrid&, const SolveRequest&);
    EikonalStatus status_ = EikonalStatus::invalid_input;
    EikonalError error_{};
    GridGeometry geometry_{};
    DomainIdentity domain_identity_{};
    RequestIdentity request_identity_{};
    std::vector<CellIndex> goals_;
    std::vector<double> values_;
    std::vector<CellState> states_;
    std::vector<CellIndex> causal_parents_;
    EikonalDiagnostics diagnostics_{};
};

// Synchronous first-order cell-centred four-axis isotropic Fast Marching.
// d = h * c(current). Goal centres have prescribed zero time. Stable heap (time,index).
// Numeric underflow/overflow/lost progress/causality failure => numerical_range_failure.
[[nodiscard]] EikonalResult solve_fast_marching(const IsotropicGrid& grid, const SolveRequest& request);

} // namespace flow_navigation
