#include <flow_navigation/continuum_world.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace flow_navigation::continuum {
namespace {
constexpr std::size_t maximum_entries = 4096, maximum_indices = 4'000'000;
InfluenceError issue(InfluenceErrorCode code, const char* message, CellIndex cell = no_cell) {
    return {code, cell, message};
}
InfluenceEditResult rejected(InfluenceError error) {
    InfluenceEditResult result;
    result.error = std::move(error);
    return result;
}
InfluenceEditResult unchanged() {
    InfluenceEditResult result;
    result.status = InfluenceEditStatus::no_change;
    return result;
}
} // namespace

WorldComposer::WorldComposer(std::shared_ptr<const WorldSnapshot> base) noexcept
    : base_(std::move(base)), current_(base_) {}

WorldComposerBuildResult WorldComposer::create(World base, DomainIdentity identity, std::size_t tile_side) {
    if (validate_geometry(base.geometry))
        return {nullptr, issue(InfluenceErrorCode::invalid_geometry, "Invalid continuum world geometry.")};
    const auto count = base.geometry.width * base.geometry.height;
    if (count > influence_maximum_cells || tile_side == 0 || tile_side > 1024)
        return {nullptr, issue(InfluenceErrorCode::budget_exceeded, "World composer supports at most 1M cells and tile sides1..1024.")};
    if (base.blocked.size() != count || (!base.height.empty() && base.height.size() != count) ||
        (!base.discomfort.empty() && base.discomfort.size() != count))
        return {nullptr, issue(InfluenceErrorCode::invalid_base, "World occupancy/height/discomfort sizes disagree.")};
    for (CellIndex cell = 0; cell < count; ++cell) {
        if (base.blocked[cell] > 1 || (!base.height.empty() && !std::isfinite(base.height[cell])) ||
            (!base.discomfort.empty() && (!std::isfinite(base.discomfort[cell]) || base.discomfort[cell] < 0)))
            return {nullptr, issue(InfluenceErrorCode::invalid_base, "World values must have binary occupancy, finite heights and nonnegative finite discomfort.", cell)};
    }
    if (base.discomfort.empty()) base.discomfort.resize(count, 0.0);
    auto snapshot = std::make_shared<const WorldSnapshot>(WorldSnapshot{identity, std::move(base), tile_side});
    return {std::unique_ptr<WorldComposer>(new WorldComposer(std::move(snapshot))), {}};
}

InfluenceEditResult WorldComposer::set(InfluenceId id, const WorldStamp& stamp) {
    // The caller-provided shape is copied into this one-element edit. apply's
    // public rasterizer validates shape bounds before making its own copy.
    if (const auto* mask = std::get_if<CellMask>(&stamp.shape); mask && mask->cells.size() > maximum_indices)
        return rejected(issue(InfluenceErrorCode::budget_exceeded, "Explicit shape mask exceeds4M indices."));
    if (const auto* polygon = std::get_if<ConvexPolygon>(&stamp.shape);
        polygon && polygon->vertices.size() > influence_maximum_polygon_vertices + 1)
        return rejected(issue(InfluenceErrorCode::budget_exceeded, "Polygon exceeds64 vertices plus an optional closing vertex."));
    const WorldEdit edit{id, stamp};
    return apply(std::span<const WorldEdit>(&edit, 1));
}
InfluenceEditResult WorldComposer::remove(InfluenceId id) {
    const WorldEdit edit{id, std::nullopt};
    return apply(std::span<const WorldEdit>(&edit, 1));
}
bool WorldComposer::contains(InfluenceId id) const noexcept {
    const auto it = std::lower_bound(entries_.begin(), entries_.end(), id,
        [](const Entry& entry, InfluenceId key) { return entry.id < key; });
    return it != entries_.end() && it->id == id;
}

InfluenceEditResult WorldComposer::apply(std::span<const WorldEdit> edits) {
    if (edits.empty()) return unchanged();
    if (edits.size() > maximum_entries)
        return rejected(issue(InfluenceErrorCode::budget_exceeded, "World edit batch exceeds4096 entries."));
    auto candidate = entries_;
    std::size_t index_count = 0;
    for (const auto& entry : candidate) index_count += entry.hard_cells.size() + entry.soft_cells.size();
    for (const auto& edit : edits) {
        if (edit.id == 0) return rejected(issue(InfluenceErrorCode::invalid_id, "World stamp ID zero is invalid."));
        const auto position = std::lower_bound(candidate.begin(), candidate.end(), edit.id,
            [](const Entry& entry, InfluenceId key) { return entry.id < key; });
        const bool existing = position != candidate.end() && position->id == edit.id;
        const auto old_size = existing ? position->hard_cells.size() + position->soft_cells.size() : 0;
        if (!edit.stamp) {
            if (!existing) return rejected(issue(InfluenceErrorCode::not_found, "Removed world stamp does not exist at this batch step."));
            index_count -= old_size;
            candidate.erase(position);
            continue;
        }
        const auto& stamp = *edit.stamp;
        if (!std::isfinite(stamp.delta_discomfort) || stamp.delta_discomfort < 0)
            return rejected(issue(InfluenceErrorCode::invalid_penalty, "Discomfort must be finite and nonnegative."));
        if (!existing && candidate.size() == maximum_entries)
            return rejected(issue(InfluenceErrorCode::budget_exceeded, "World registry exceeds4096 stamps."));
        Entry entry;
        entry.id = edit.id;
        entry.hard = stamp.hard;
        entry.discomfort = stamp.delta_discomfort == 0 ? 0.0 : stamp.delta_discomfort;
        // Validate even a stamp with no active channels. Only the canonical cell
        // sets needed by its channels are retained in the bounded registry.
        auto centres = rasterize_region(base_->world.geometry, stamp.shape, RasterPolicy::cell_centres);
        if (!centres.ok()) return rejected(std::move(centres.error));
        if (entry.discomfort != 0) entry.soft_cells = std::move(centres.cells);
        if (entry.hard) {
            auto hard = rasterize_region(base_->world.geometry, stamp.shape, RasterPolicy::conservative_intersection);
            if (!hard.ok()) return rejected(std::move(hard.error));
            entry.hard_cells = std::move(hard.cells);
        }
        const auto retained = index_count - old_size;
        const auto new_size = entry.hard_cells.size() + entry.soft_cells.size();
        if (new_size > maximum_indices - retained)
            return rejected(issue(InfluenceErrorCode::budget_exceeded, "Stored world stamp rasters exceed4M indices."));
        index_count = retained + new_size;
        if (existing) *position = std::move(entry);
        else candidate.insert(position, std::move(entry));
    }
    const auto equal = [](const Entry& a, const Entry& b) {
        return a.id == b.id && a.hard == b.hard && a.discomfort == b.discomfort &&
            a.hard_cells == b.hard_cells && a.soft_cells == b.soft_cells;
    };
    if (candidate.size() == entries_.size() && std::equal(candidate.begin(), candidate.end(), entries_.begin(), equal))
        return unchanged();
    if (current_->identity.revision == std::numeric_limits<std::uint64_t>::max())
        return rejected(issue(InfluenceErrorCode::revision_exhausted, "World revision cannot wrap."));
    auto composed = *base_;
    composed.identity.revision = current_->identity.revision + 1;
    for (const auto& entry : candidate) {
        for (const auto cell : entry.hard_cells) composed.world.blocked[cell] = 1;
        for (const auto cell : entry.soft_cells) {
            auto& discomfort = composed.world.discomfort[cell];
            discomfort += entry.discomfort;
            if (!std::isfinite(discomfort))
                return rejected(issue(InfluenceErrorCode::numerical_range, "Ordered discomfort sum exceeded the finite range.", cell));
        }
    }
    InfluenceEditResult result;
    result.status = InfluenceEditStatus::applied;
    const auto width = composed.world.geometry.width, height = composed.world.geometry.height;
    const auto tile = composed.tile_side, tile_columns = 1 + (width - 1) / tile;
    const auto tile_count = tile_columns * (1 + (height - 1) / tile);
    std::vector<std::uint8_t> changed(tile_count), dirty(tile_count);
    const auto tile_id = [=](std::size_t x, std::size_t y) { return (y / tile) * tile_columns + x / tile; };
    for (CellIndex cell = 0; cell < composed.world.blocked.size(); ++cell) {
        if (composed.world.blocked[cell] == current_->world.blocked[cell] &&
            composed.world.discomfort[cell] == current_->world.discomfort[cell]) continue;
        result.changed_cells.push_back(cell);
        const auto x = cell % width, y = cell / width;
        changed[tile_id(x, y)] = 1;
        for (auto yy = y == 0 ? 0 : y - 1; yy <= std::min(height - 1, y + 1); ++yy)
            for (auto xx = x == 0 ? 0 : x - 1; xx <= std::min(width - 1, x + 1); ++xx)
                dirty[tile_id(xx, yy)] = 1;
    }
    for (std::size_t tile_index = 0; tile_index < tile_count; ++tile_index) {
        if (changed[tile_index]) result.changed_tiles.push_back(tile_index);
        if (dirty[tile_index]) result.dirty_tiles.push_back(tile_index);
    }
    auto next = std::make_shared<const WorldSnapshot>(std::move(composed));
    entries_.swap(candidate);
    current_.swap(next);
    return result;
}

} // namespace flow_navigation::continuum
