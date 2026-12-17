#include <flow_navigation/stamps.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace flow_navigation {
namespace {

StampError validate_scalar_terrain(const IsotropicGrid& grid) {
    if (auto issue = validate_isotropic_grid(grid)) {
        const auto code = issue.code == EikonalErrorCode::numerical_range
            ? StampErrorCode::numerical_range : StampErrorCode::invalid_base;
        return {code, issue.cell, std::move(issue.message)};
    }
    // Composer snapshots are stricter than solver inputs: a future hard removal
    // must not expose an invalid h*c hidden beneath a blocker.
    for (CellIndex cell = 0; cell < grid.slowness.size(); ++cell) {
        const double distance_time = grid.geometry.spacing * grid.slowness[cell];
        if (!(distance_time > 0.0) || !std::isfinite(distance_time)) {
            return {StampErrorCode::numerical_range, cell,
                    "Every composed cell, including blockers, requires finite positive h * slowness."};
        }
    }
    return {};
}

StampEditResult reject(StampErrorCode code, const char* message, CellIndex cell = no_cell) {
    return {StampEditStatus::rejected, {code, cell, message}};
}

bool same_stamp(const Stamp& a, const Stamp& b) noexcept {
    return a.cells.min_x == b.cells.min_x && a.cells.min_y == b.cells.min_y
        && a.cells.max_x == b.cells.max_x && a.cells.max_y == b.cells.max_y
        && a.hard == b.hard && a.delta_slowness == b.delta_slowness;
}

StampError validate_stamp(Stamp& stamp, const GridGeometry& geometry) {
    const auto& cells = stamp.cells;
    if (cells.min_x >= cells.max_x || cells.min_y >= cells.max_y
        || cells.max_x > geometry.width || cells.max_y > geometry.height) {
        return {StampErrorCode::invalid_rectangle, no_cell,
                "Stamp rectangle must be nonempty, half-open and inside the grid."};
    }
    if (!(stamp.delta_slowness >= 0.0) || !std::isfinite(stamp.delta_slowness)) {
        return {StampErrorCode::invalid_penalty, no_cell,
                "Extra slowness must be finite nonnegative seconds per metre."};
    }
    if (stamp.delta_slowness == 0.0) {
        stamp.delta_slowness = 0.0; // Canonicalize negative zero.
    }
    return {};
}

std::size_t grid_buffer_bytes(const IsotropicGrid& grid) noexcept {
    return grid.blocked.capacity() * sizeof(std::uint8_t)
        + grid.slowness.capacity() * sizeof(double);
}

} // namespace

StampComposer::StampComposer(std::shared_ptr<const IsotropicGrid> base) noexcept
    : base_(std::move(base)), current_(base_) {}

StampComposerBuildResult StampComposer::create(IsotropicGrid base) {
    if (auto issue = validate_scalar_terrain(base)) {
        return {nullptr, std::move(issue)};
    }
    auto initial = std::make_shared<const IsotropicGrid>(std::move(base));
    std::unique_ptr<StampComposer> composer(new StampComposer(std::move(initial)));
    return {std::move(composer), {}};
}

StampEditResult StampComposer::set(StampId id, Stamp stamp) {
    if (id == 0) {
        return reject(StampErrorCode::invalid_id, "Stamp ID zero is reserved invalid.");
    }
    if (auto issue = validate_stamp(stamp, base_->geometry)) {
        return {StampEditStatus::rejected, std::move(issue)};
    }
    const auto found = std::lower_bound(stamps_.begin(), stamps_.end(), id,
        [](const Entry& entry, StampId key) { return entry.id < key; });
    if (found != stamps_.end() && found->id == id && same_stamp(found->stamp, stamp)) {
        return {StampEditStatus::no_change, {}};
    }
    if (current_->identity.revision == std::numeric_limits<std::uint64_t>::max()) {
        return reject(StampErrorCode::revision_exhausted, "Domain revision cannot advance without wrapping.");
    }

    auto candidate = stamps_;
    const auto position = std::lower_bound(candidate.begin(), candidate.end(), id,
        [](const Entry& entry, StampId key) { return entry.id < key; });
    if (position != candidate.end() && position->id == id) {
        position->stamp = stamp;
    } else {
        candidate.insert(position, Entry{id, stamp});
    }
    return compose_and_commit(std::move(candidate));
}

StampEditResult StampComposer::remove(StampId id) {
    if (id == 0) {
        return reject(StampErrorCode::invalid_id, "Stamp ID zero is reserved invalid.");
    }
    const auto found = std::lower_bound(stamps_.begin(), stamps_.end(), id,
        [](const Entry& entry, StampId key) { return entry.id < key; });
    if (found == stamps_.end() || found->id != id) {
        return reject(StampErrorCode::not_found, "No current stamp has that ID.");
    }
    if (current_->identity.revision == std::numeric_limits<std::uint64_t>::max()) {
        return reject(StampErrorCode::revision_exhausted, "Domain revision cannot advance without wrapping.");
    }

    auto candidate = stamps_;
    const auto position = std::lower_bound(candidate.begin(), candidate.end(), id,
        [](const Entry& entry, StampId key) { return entry.id < key; });
    candidate.erase(position);
    return compose_and_commit(std::move(candidate));
}

StampEditResult StampComposer::apply(std::span<const StampEdit> edits) {
    if (edits.empty()) {
        return {StampEditStatus::no_change, {}};
    }
    auto candidate = stamps_;
    for (const auto& edit : edits) {
        if (edit.id == 0) {
            return reject(StampErrorCode::invalid_id, "Stamp ID zero is reserved invalid.");
        }
        if (edit.stamp) {
            Stamp stamp = *edit.stamp;
            if (auto issue = validate_stamp(stamp, base_->geometry)) {
                return {StampEditStatus::rejected, std::move(issue)};
            }
            const auto position = std::lower_bound(candidate.begin(), candidate.end(), edit.id,
                [](const Entry& entry, StampId key) { return entry.id < key; });
            if (position != candidate.end() && position->id == edit.id) {
                position->stamp = stamp;
            } else {
                candidate.insert(position, Entry{edit.id, stamp});
            }
        } else {
            const auto position = std::lower_bound(candidate.begin(), candidate.end(), edit.id,
                [](const Entry& entry, StampId key) { return entry.id < key; });
            if (position == candidate.end() || position->id != edit.id) {
                return reject(StampErrorCode::not_found, "No current stamp has that ID.");
            }
            candidate.erase(position);
        }
    }
    if (candidate.size() == stamps_.size()
        && std::equal(candidate.begin(), candidate.end(), stamps_.begin(),
            [](const Entry& a, const Entry& b) { return a.id == b.id && same_stamp(a.stamp, b.stamp); })) {
        return {StampEditStatus::no_change, {}};
    }
    if (current_->identity.revision == std::numeric_limits<std::uint64_t>::max()) {
        return reject(StampErrorCode::revision_exhausted, "Domain revision cannot advance without wrapping.");
    }
    return compose_and_commit(std::move(candidate));
}

StampEditResult StampComposer::compose_and_commit(std::vector<Entry> candidate) {
    IsotropicGrid composed = *base_;
    composed.identity = {current_->identity.id, current_->identity.revision + 1};
    for (const auto& entry : candidate) {
        const auto& stamp = entry.stamp;
        for (std::size_t y = stamp.cells.min_y; y < stamp.cells.max_y; ++y) {
            for (std::size_t x = stamp.cells.min_x; x < stamp.cells.max_x; ++x) {
                const CellIndex cell = y * composed.geometry.width + x;
                if (stamp.hard) {
                    composed.blocked[cell] = 1;
                }
                const double slowness = composed.slowness[cell] + stamp.delta_slowness;
                if (!std::isfinite(slowness)) {
                    return reject(StampErrorCode::numerical_range, "Composed slowness exceeds the finite double range.", cell);
                }
                composed.slowness[cell] = slowness;
            }
        }
    }
    if (auto issue = validate_scalar_terrain(composed)) {
        return {StampEditStatus::rejected, std::move(issue)};
    }
    auto next = std::make_shared<const IsotropicGrid>(std::move(composed));
    StampEditResult result{StampEditStatus::applied, {}};
    // All potentially throwing work is finished. These swaps commit one revision.
    stamps_.swap(candidate);
    current_.swap(next);
    return result;
}

std::optional<Stamp> StampComposer::find(StampId id) const noexcept {
    const auto found = std::lower_bound(stamps_.begin(), stamps_.end(), id,
        [](const Entry& entry, StampId key) { return entry.id < key; });
    if (found == stamps_.end() || found->id != id) {
        return std::nullopt;
    }
    return found->stamp;
}

std::size_t StampComposer::owned_buffer_capacity_bytes() const noexcept {
    std::size_t bytes = grid_buffer_bytes(*base_) + stamps_.capacity() * sizeof(Entry);
    if (current_.get() != base_.get()) {
        bytes += grid_buffer_bytes(*current_);
    }
    return bytes;
}

} // namespace flow_navigation
