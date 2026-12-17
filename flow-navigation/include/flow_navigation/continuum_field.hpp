#pragma once

#include <flow_navigation/continuum.hpp>
#include <flow_navigation/runtime.hpp>

namespace flow_navigation {

struct ContinuumFieldSample {
    FieldSampleStatus status = FieldSampleStatus::unavailable;
    CellIndex cell = no_cell;
    Vec2 velocity{}; // Physical metres/second preference. Never normalized to unit length.
    double potential = std::numeric_limits<double>::infinity(); // Mixed objective, NOT seconds.
};

struct ContinuumFieldResult;

// Immutable group view which shares the WHOLE feedback snapshot with other groups.
// No field arrays are copied. Host-owned aliases may not mutate the pinned snapshot.
// Domain identity labels prepared geometry. Field identity must advance when this
// feedback/group field changes, even while geometry/domain stays unchanged.
class ContinuumField {
public:
    ContinuumField(const ContinuumField&) = delete;
    ContinuumField& operator=(const ContinuumField&) = delete;
    [[nodiscard]] DomainIdentity domain_identity() const noexcept { return domain_; }
    [[nodiscard]] FieldIdentity identity() const noexcept { return identity_; }
    [[nodiscard]] std::uint32_t group() const noexcept { return group_; }
    [[nodiscard]] const std::shared_ptr<const continuum::Snapshot>& snapshot() const noexcept { return snapshot_; }
    [[nodiscard]] const continuum::Field& field() const noexcept { return snapshot_->fields[index_]; }
    [[nodiscard]] ContinuumFieldSample sample(Vec2 position, DomainIdentity current_domain) const noexcept;
private:
    ContinuumField() = default;
    friend ContinuumFieldResult make_continuum_field(std::shared_ptr<const continuum::Snapshot>,
        std::uint32_t, DomainIdentity, FieldIdentity);
    std::shared_ptr<const continuum::Snapshot> snapshot_;
    std::size_t index_ = 0;
    std::uint32_t group_ = 0;
    DomainIdentity domain_{};
    FieldIdentity identity_{};
};

struct ContinuumFieldResult {
    std::shared_ptr<const ContinuumField> field;
    continuum::Error error;
    [[nodiscard]] bool ok() const noexcept { return field && !static_cast<bool>(error); }
};

// Snapshot is a public value type, so complete=true alone is insufficient.
// Validate geometry/shared arrays/all group shapes and unique group IDs, then
// selected-group numeric values, masks/goals and velocity limits. Speeds allow
// only an eight-double-epsilon relative rounding envelope around free_speed.
// Invalid input exposes no wrapper. Validation/allocations happen once here, not
// in the batch loop. Allocations may throw. No array contents are copied or tuned.
// Sampling delegates the existing interpolation and retains its O(group count)
// group lookup. These preferences still need host physical/swept-motion checks.
[[nodiscard]] ContinuumFieldResult make_continuum_field(
    std::shared_ptr<const continuum::Snapshot> snapshot, std::uint32_t group,
    DomainIdentity domain, FieldIdentity identity);

using ContinuumFieldBinding = FieldBinding<ContinuumField>;
using ContinuumRequestSlot = FieldRequestSlot<ContinuumField>;

} // namespace flow_navigation
