#pragma once

#include <flow_navigation/continuum.hpp>
#include <flow_navigation/influences.hpp>

namespace flow_navigation::continuum {

// Discomfort is the CC objective's g channel, NOT graph slowness or a speed.
// Hard shapes select intersecting closed cell squares. Discomfort selects centres.
// Radius/clearance preparation remains a host responsibility.
struct WorldStamp {
    InfluenceShape shape;
    bool hard = false;
    double delta_discomfort = 0.0;
};
struct WorldEdit { InfluenceId id = 0; std::optional<WorldStamp> stamp; };
struct WorldSnapshot {
    DomainIdentity identity{};
    World world;
    std::size_t tile_side = 32;
};
struct WorldComposerBuildResult;

// Single synchronous owner. Immutable pins survive edits/owner destruction.
// No thread or runtime is owned. After an edit, configure the host runtime using
// the new world AND identity. This utility cannot revoke a separate runtime.
// Limits: 1M cells, 4096 registered stamps/edits, 4M stored raster indices.
class WorldComposer {
public:
    [[nodiscard]] static WorldComposerBuildResult create(World base,
        DomainIdentity identity, std::size_t tile_side = 32);
    WorldComposer(const WorldComposer&) = delete;
    WorldComposer& operator=(const WorldComposer&) = delete;
    WorldComposer(WorldComposer&&) = delete;
    WorldComposer& operator=(WorldComposer&&) = delete;

    [[nodiscard]] InfluenceEditResult set(InfluenceId id, const WorldStamp& stamp);
    [[nodiscard]] InfluenceEditResult remove(InfluenceId id);
    // Caller-ordered transactional edits. Unknown removals and every invalid
    // intermediate edit reject the entire batch. Stored representations are
    // canonical raster sets + channels, not original shape descriptions.
    // Identical final canonical registry is a no-op. Other registry changes
    // advance identity.revision once, including edits outside the domain.
    // Ascending-ID full recomposition never subtracts overlapping contributions.
    // Rejection/allocation exceptions leave registry, revision and pins intact.
    [[nodiscard]] InfluenceEditResult apply(std::span<const WorldEdit> edits);
    [[nodiscard]] bool contains(InfluenceId id) const noexcept;
    [[nodiscard]] std::size_t influence_count() const noexcept { return entries_.size(); }
    [[nodiscard]] std::shared_ptr<const WorldSnapshot> snapshot() const noexcept { return current_; }

private:
    struct Entry {
        InfluenceId id = 0;
        bool hard = false;
        double discomfort = 0;
        std::vector<CellIndex> hard_cells, soft_cells;
    };
    explicit WorldComposer(std::shared_ptr<const WorldSnapshot> base) noexcept;
    std::shared_ptr<const WorldSnapshot> base_, current_;
    std::vector<Entry> entries_;
};
struct WorldComposerBuildResult {
    std::unique_ptr<WorldComposer> composer;
    InfluenceError error;
    [[nodiscard]] bool ok() const noexcept { return static_cast<bool>(composer); }
};

// Edit diagnostics describe changed occupancy/discomfort payload, including costs
// hidden by hard masks, and a one-cell tile halo. They do NOT certify unchanged
// global potentials or supply incremental CC repair. Base height is preserved,
// empty base discomfort is materialized as zeros, not mapped from graph costs.

} // namespace flow_navigation::continuum
