#pragma once

#include <flow_navigation/eikonal.hpp>

#include <memory>
#include <optional>
#include <span>

namespace flow_navigation {

using StampId = std::uint64_t; // Zero is reserved invalid. Domain IDs are unchanged.

// Nonempty, in-bounds half-open cell rectangle. No world-space rasterization.
struct CellRectangle {
    std::size_t min_x = 0;
    std::size_t min_y = 0;
    std::size_t max_x = 0;
    std::size_t max_y = 0;
};

struct Stamp {
    CellRectangle cells{};
    bool hard = false;
    double delta_slowness = 0.0; // Finite nonnegative seconds/metre.
};

// A value creates/replaces this ID. Nullopt removes it.
struct StampEdit {
    StampId id = 0;
    std::optional<Stamp> stamp;
};

enum class StampErrorCode {
    none,
    invalid_base,
    invalid_id,
    invalid_rectangle,
    invalid_penalty,
    not_found,
    numerical_range,
    revision_exhausted
};

struct StampError {
    StampErrorCode code = StampErrorCode::none;
    CellIndex cell = no_cell;
    std::string message;
    [[nodiscard]] explicit operator bool() const noexcept { return code != StampErrorCode::none; }
};

enum class StampEditStatus { applied, no_change, rejected };

struct StampEditResult {
    StampEditStatus status = StampEditStatus::rejected;
    StampError error{};
    [[nodiscard]] bool ok() const noexcept { return status != StampEditStatus::rejected; }
};

struct StampComposerBuildResult;

// One exclusive revision authority over an immutable owned scalar base.
// Transfer the unique_ptr returned by create. The authority itself cannot be copied/moved.
// Operations are synchronous. Simultaneous mutation/access requires external exclusion.
class StampComposer {
public:
    [[nodiscard]] static StampComposerBuildResult create(IsotropicGrid base);
    ~StampComposer() = default;
    StampComposer(const StampComposer&) = delete;
    StampComposer& operator=(const StampComposer&) = delete;
    StampComposer(StampComposer&&) = delete;
    StampComposer& operator=(StampComposer&&) = delete;

    // Create or replace one ID. Identical replacement has no effect/revision change.
    // Every applied logical change advances revision, even if arrays are unchanged.
    // Rejected edits/allocation exceptions preserve contributors/snapshot/revision.
    [[nodiscard]] StampEditResult set(StampId id, Stamp stamp);
    [[nodiscard]] StampEditResult remove(StampId id); // Missing ID => rejected/not_found.

    // Apply caller-ordered edits (including duplicate IDs) to one private candidate.
    // Every operation is validated. A removal must exist at that point in the batch.
    // Empty/identical final registries are no_change, even at the maximum revision.
    // Otherwise compose only the final registry in ascending ID order and publish
    // one revision, even when the flattened arrays are unchanged. Rejection or
    // allocation failure preserves the entire current registry and snapshot.
    [[nodiscard]] StampEditResult apply(std::span<const StampEdit> edits);
    [[nodiscard]] std::optional<Stamp> find(StampId id) const noexcept;
    [[nodiscard]] std::size_t stamp_count() const noexcept { return stamps_.size(); }

    // Owning immutable snapshots survive later edits and destruction of the composer.
    [[nodiscard]] std::shared_ptr<const IsotropicGrid> snapshot() const noexcept { return current_; }

    // Distinct base/current vector capacities + registry record capacity, counted once.
    // Excludes control blocks, allocator metadata, scratch and caller-only old snapshots.
    // This is an estimated retained buffer size, not RSS or peak memory.
    [[nodiscard]] std::size_t owned_buffer_capacity_bytes() const noexcept;

private:
    struct Entry {
        StampId id;
        Stamp stamp;
    };

    explicit StampComposer(std::shared_ptr<const IsotropicGrid> base) noexcept;
    [[nodiscard]] StampEditResult compose_and_commit(std::vector<Entry> candidate);

    std::shared_ptr<const IsotropicGrid> base_;
    std::shared_ptr<const IsotropicGrid> current_;
    std::vector<Entry> stamps_; // Ascending ID. Recomposition never subtracts.
};

struct StampComposerBuildResult {
    std::unique_ptr<StampComposer> composer;
    StampError error{};
    [[nodiscard]] bool ok() const noexcept { return static_cast<bool>(composer); }
};

} // namespace flow_navigation
