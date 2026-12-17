#pragma once

#include <flow_navigation/eikonal.hpp>
#include <flow_navigation/runtime.hpp>

namespace flow_navigation {

struct IsotropicFieldDefinition {
    FieldIdentity identity{};
    std::vector<BoundarySeed> boundaries;
};

struct IsotropicFieldSample {
    FieldSampleStatus status = FieldSampleStatus::unavailable;
    CellIndex cell = no_cell;
    double value = std::numeric_limits<double>::infinity();
    Vec2 unit_direction{}; // Preference only. Not a swept-movement certificate.
    std::optional<BoundaryAction> boundary;
};

struct IsotropicFieldBuildResult;

// Request-independent, immutable first-order isotropic field. Shared ownership
// pins all spans. Distinct from the legacy point-goal EikonalResult and from the
// directional continuum experiment. All stored input data is owned.
class IsotropicField {
public:
    IsotropicField(const IsotropicField&) = delete;
    IsotropicField& operator=(const IsotropicField&) = delete;
    [[nodiscard]] const GridGeometry& geometry() const noexcept { return geometry_; }
    [[nodiscard]] DomainIdentity domain_identity() const noexcept { return domain_; }
    [[nodiscard]] FieldIdentity identity() const noexcept { return identity_; }
    [[nodiscard]] std::span<const BoundarySeed> boundaries() const noexcept { return boundaries_; }
    [[nodiscard]] std::span<const double> values() const noexcept { return values_; }
    [[nodiscard]] std::span<const CellState> cell_states() const noexcept { return states_; }
    [[nodiscard]] std::span<const CellIndex> causal_parents() const noexcept { return parents_; }
    [[nodiscard]] std::span<const Vec2> cell_directions() const noexcept { return directions_; }
    [[nodiscard]] const EikonalDiagnostics& diagnostics() const noexcept { return diagnostics_; }

    // Winning boundary cells are whole-cell terminal/handoff regions, including
    // nonzero offers. Dominated offers do not trigger a boundary action. Else a
    // normalized bilinear direction is sampled only over four free reachable
    // centres. Incomplete/cancelling stencils use the containing-cell direction.
    // The caller must separately check its footprint and actual swept movement.
    [[nodiscard]] IsotropicFieldSample sample(Vec2 position, DomainIdentity current_domain) const noexcept;

private:
    IsotropicField() = default;
    friend IsotropicFieldBuildResult build_isotropic_field(const IsotropicGrid&,
        const IsotropicFieldDefinition&, std::stop_token);
    GridGeometry geometry_{};
    DomainIdentity domain_{};
    FieldIdentity identity_{};
    std::vector<BoundarySeed> boundaries_;
    std::vector<double> values_;
    std::vector<CellState> states_;
    std::vector<CellIndex> parents_;
    std::vector<Vec2> directions_;
    EikonalDiagnostics diagnostics_{};
};

struct IsotropicFieldBuildResult {
    FieldBuildStatus status = FieldBuildStatus::invalid_input;
    EikonalError error{};
    std::shared_ptr<const IsotropicField> field;
    EikonalDiagnostics diagnostics{};
    [[nodiscard]] bool ok() const noexcept { return status == FieldBuildStatus::complete && field; }
};

// BoundarySeed values are nonnegative remaining-time OFFERS in seconds, not
// immutable Dirichlet values. Cheaper arrivals can replace a seed before it is
// accepted. Exact ties retain its boundary action. Conflicting same-cell offers
// are rejected. Exact duplicates collapse. Positive local increments must remain
// representable, unlike graph-policy plateaus. Failure/cancellation publishes no
// field. Cancellation is cooperative, not a wall-time bound. Allocations may
// throw. Neither input may mutate during this call.
[[nodiscard]] IsotropicFieldBuildResult build_isotropic_field(const IsotropicGrid& grid,
    const IsotropicFieldDefinition& definition, std::stop_token stop = {});

struct IsotropicBoundaryValue {
    CellState state = CellState::unreachable;
    double value = std::numeric_limits<double>::infinity();
};

struct IsotropicBoundaryResult {
    FieldBuildStatus status = FieldBuildStatus::invalid_input;
    EikonalError error{};
    std::vector<IsotropicBoundaryValue> values;
    [[nodiscard]] bool ok() const noexcept { return status == FieldBuildStatus::complete; }
};

// Report finalized costs and occupancy in the caller's order, including duplicates.
// This query constructs no movement directions. Unreachable free queries exhaust
// the reachable region. Invalid input, cancellation or numerical failure returns no values.
[[nodiscard]] IsotropicBoundaryResult solve_isotropic_boundary_values(const IsotropicGrid& grid,
    const IsotropicFieldDefinition& definition, std::span<const CellIndex> cells, std::stop_token stop = {});

} // namespace flow_navigation
