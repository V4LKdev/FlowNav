#pragma once

#include <flow_navigation/prepared.hpp>
#include <flow_navigation/runtime.hpp>

namespace flow_navigation {

struct TileCacheLimits {
    std::size_t tile_side = 32;
    std::size_t maximum_bytes = 32 * 1024 * 1024;
    std::size_t maximum_entries = 256;
};
enum class TileSampleStatus {
    guidance, tile_exit, arrived, boundary_reached, blocked, unreachable, outside,
    unavailable, stale_domain, stale_field, stale_profile
};
struct TileSample {
    TileSampleStatus status = TileSampleStatus::unavailable;
    CellIndex cell = no_cell, successor = no_cell; // GLOBAL cell indices.
    double value = std::numeric_limits<double>::infinity();
    std::optional<BoundaryAction> boundary; // Original external action, never a synthetic tile ID.
};
struct TilePayload;

// An immutable local payload bound to one authoritative global snapshot/objective.
// Existing leases survive eviction. Cell-index queries avoid world-origin roundoff.
// Sampling describes centre-to-centre graph policy, not physical movement.
class TileLease {
public:
    [[nodiscard]] const std::shared_ptr<const GraphField>& local_field() const noexcept;
    [[nodiscard]] DomainIdentity global_domain() const noexcept { return global_domain_; }
    [[nodiscard]] FieldIdentity global_field() const noexcept { return global_field_; }
    [[nodiscard]] world::ProfileIdentity profile() const noexcept { return profile_; }
    [[nodiscard]] TileSample sample(CellIndex global_cell, DomainIdentity current_domain,
        FieldIdentity current_field, world::ProfileIdentity current_profile) const noexcept;
private:
    friend class ReferenceTileCache;
    std::shared_ptr<const TilePayload> payload_;
    GridGeometry global_geometry_{};
    DomainIdentity global_domain_{};
    FieldIdentity global_field_{};
    world::ProfileIdentity profile_{};
};
enum class TileAcquireStatus { complete, invalid_input, numerical_range, reference_mismatch, cancelled, local_solve_failed };
struct TileAcquireResult {
    TileAcquireStatus status = TileAcquireStatus::invalid_input;
    std::string error;
    std::optional<TileLease> lease;
    bool cache_hit = false;
    bool retained = false; // Oversize/budget-zero results can be successful uncached leases.
    [[nodiscard]] bool ok() const noexcept { return status == TileAcquireStatus::complete && lease.has_value(); }
};
struct TileCacheDiagnostics {
    std::size_t entries = 0;
    std::size_t retained_bytes = 0; // Entry/key/owned array capacities, not RSS or externally pinned memory.
    std::size_t hits = 0, misses = 0, evictions = 0, uncached = 0;
};

// Single-owner synchronous cache. Copies of returned leases are safe readers.
// private_domain_id must be nonzero and distinct from all world/other-cache IDs.
// The caller supplies a matching COMPLETE GLOBAL reference for every acquisition.
// The grid must be validated, immutable and honestly identified as the reference's
// input. Local occupancy/edge checks do not revalidate unrelated global content.
// Its cost is not eliminated by this cache. The objective FieldIdentity may stay
// constant across domain revisions only while its meaning remains unchanged.
class ReferenceTileCache {
public:
    explicit ReferenceTileCache(std::uint64_t private_domain_id, TileCacheLimits limits = {});
    ~ReferenceTileCache();
    ReferenceTileCache(const ReferenceTileCache&) = delete;
    ReferenceTileCache& operator=(const ReferenceTileCache&) = delete;
    [[nodiscard]] TileAcquireResult acquire(std::shared_ptr<const DirectedGrid> grid,
        std::shared_ptr<const GraphField> reference, world::ProfileIdentity profile,
        CellIndex global_cell, std::stop_token stop = {});
    [[nodiscard]] TileCacheDiagnostics diagnostics() const noexcept;
    // Evicts cached references only. Outstanding leases remain valid.
    void clear() noexcept;
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace flow_navigation
