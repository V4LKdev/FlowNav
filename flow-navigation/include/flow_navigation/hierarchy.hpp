#pragma once

#include <flow_navigation/tile_cache.hpp>

namespace flow_navigation {

struct HierarchyLimits {
    std::size_t tile_side = 32; // 2..64. Partial outer tiles are supported.
    std::size_t maximum_cells = 1'000'000;
    std::size_t maximum_tiles = 16'384;
    std::size_t maximum_portals = 262'144;
    std::size_t maximum_matrix_entries = 8'000'000; // Distinct shared templates only.
};
enum class HierarchyStatus { pending, complete, invalid_input, limit_exceeded, cancelled, numerical_overflow };
struct HierarchyDiagnostics {
    std::size_t tiles = 0, portal_nodes = 0, crossing_edges = 0;
    std::size_t distinct_templates = 0, templates_built = 0, templates_reused = 0;
    std::size_t source_tiles_changed = 0, matrix_entries = 0;
    std::size_t local_solves = 0, local_queue_pops = 0;
    std::size_t compact_queue_pops = 0, compact_edge_examinations = 0;
    std::size_t work_units = 0;
};
namespace hierarchy_detail { struct Data; struct Route; struct Payload; }
struct HierarchyAccess;
class HierarchyBuildJob;
class HierarchyRouteJob;
class HierarchyTileJob;

// Exact reduction of the supplied directed graph in real arithmetic. Every free
// perimeter cell is retained. No representative portal sampling is performed.
// Identical tile interiors share one directed portal-distance matrix. This is
// neither a continuum discretization nor a whole-domain field in disguise.
class TileHierarchy {
public:
    [[nodiscard]] const std::shared_ptr<const DirectedGrid>& grid() const noexcept;
    [[nodiscard]] world::ProfileIdentity profile() const noexcept;
    [[nodiscard]] const HierarchyLimits& limits() const noexcept;
    [[nodiscard]] const HierarchyDiagnostics& diagnostics() const noexcept;
    [[nodiscard]] std::size_t tile_count() const noexcept;
    [[nodiscard]] std::optional<std::size_t> tile_at(CellIndex global_cell) const noexcept;
    [[nodiscard]] std::span<const CellIndex> portal_cells() const noexcept;
private:
    friend struct HierarchyAccess;
    TileHierarchy() = default;
    std::shared_ptr<const hierarchy_detail::Data> data_;
};
struct HierarchyBuildResult {
    HierarchyStatus status = HierarchyStatus::invalid_input;
    std::string error;
    HierarchyDiagnostics diagnostics;
    std::shared_ptr<const TileHierarchy> hierarchy;
    [[nodiscard]] bool ok() const noexcept { return status == HierarchyStatus::complete && hierarchy; }
};

class HierarchyBuildJob {
public:
    // Setup validates/scans immutable input, extracts local graphs and allocates
    // bounded matrices OUTSIDE the advance budget. Previous snapshots supply
    // exact unchanged-template reuse, including reuse across tile placements.
    // This scan is O(global cells). It is not a global shortest-path solve.
    [[nodiscard]] static HierarchyBuildJob create(std::shared_ptr<const DirectedGrid> grid,
        world::ProfileIdentity profile, const HierarchyLimits& limits = {},
        std::shared_ptr<const TileHierarchy> previous = {}, std::stop_token stop = {});
    HierarchyBuildJob(HierarchyBuildJob&&) noexcept;
    HierarchyBuildJob& operator=(HierarchyBuildJob&&) noexcept;
    ~HierarchyBuildJob();
    HierarchyBuildJob(const HierarchyBuildJob&) = delete;
    HierarchyBuildJob& operator=(const HierarchyBuildJob&) = delete;
    // One work unit is a local heap pop (at most eight primitive edges) or one
    // extracted matrix entry. Local solve validation/allocation is bounded by
    // tile size but outside these units. Zero is a no-op. No wall-time promise.
    [[nodiscard]] HierarchyStatus advance(std::size_t maximum_work, std::stop_token stop = {});
    [[nodiscard]] HierarchyBuildResult result() const;
private:
    struct State;
    std::unique_ptr<State> state_;
    explicit HierarchyBuildJob(std::unique_ptr<State>) noexcept;
};

class HierarchyRoutePlan {
public:
    [[nodiscard]] const std::shared_ptr<const TileHierarchy>& hierarchy() const noexcept;
    [[nodiscard]] const GraphFieldDefinition& definition() const noexcept;
    [[nodiscard]] std::span<const double> portal_values() const noexcept;
    [[nodiscard]] const HierarchyDiagnostics& diagnostics() const noexcept;
private:
    friend struct HierarchyAccess;
    HierarchyRoutePlan() = default;
    std::shared_ptr<const hierarchy_detail::Route> data_;
};
struct HierarchyRouteResult {
    HierarchyStatus status = HierarchyStatus::invalid_input;
    std::string error;
    HierarchyDiagnostics diagnostics;
    std::shared_ptr<const HierarchyRoutePlan> plan;
    [[nodiscard]] bool ok() const noexcept { return status == HierarchyStatus::complete && plan; }
};
class HierarchyRouteJob {
public:
    // Only goal-containing tiles are solved to seed the compact portal graph.
    // Original weighted terminal/continuation offers retain their semantics.
    [[nodiscard]] static HierarchyRouteJob create(std::shared_ptr<const TileHierarchy> hierarchy,
        GraphFieldDefinition definition, std::stop_token stop = {});
    HierarchyRouteJob(HierarchyRouteJob&&) noexcept;
    HierarchyRouteJob& operator=(HierarchyRouteJob&&) noexcept;
    ~HierarchyRouteJob();
    HierarchyRouteJob(const HierarchyRouteJob&) = delete;
    HierarchyRouteJob& operator=(const HierarchyRouteJob&) = delete;
    // Counts every local/compact heap pop, portal seed read and compact edge
    // examination, including stale entries and absent matrix arcs. Dense rows
    // are resumable across calls. Setup/allocation is outside the work budget.
    [[nodiscard]] HierarchyStatus advance(std::size_t maximum_work, std::stop_token stop = {});
    [[nodiscard]] HierarchyRouteResult result() const;
private:
    struct State;
    std::unique_ptr<State> state_;
    explicit HierarchyRouteJob(std::unique_ptr<State>) noexcept;
};

class HierarchyTileLease {
public:
    [[nodiscard]] TileSample sample(CellIndex global_cell, DomainIdentity current_domain,
        FieldIdentity current_field, world::ProfileIdentity current_profile) const noexcept;
    [[nodiscard]] std::size_t tile_id() const noexcept;
    [[nodiscard]] std::span<const double> local_values() const noexcept;
    [[nodiscard]] const std::shared_ptr<const HierarchyRoutePlan>& plan() const noexcept { return plan_; }
private:
    friend struct HierarchyAccess;
    std::shared_ptr<const hierarchy_detail::Payload> payload_;
    std::shared_ptr<const HierarchyRoutePlan> plan_;
};
struct HierarchyTileResult {
    HierarchyStatus status = HierarchyStatus::invalid_input;
    std::string error;
    HierarchyDiagnostics diagnostics;
    std::optional<HierarchyTileLease> lease;
    bool cache_hit = false;
    [[nodiscard]] bool ok() const noexcept { return status == HierarchyStatus::complete && lease.has_value(); }
};
class HierarchyTileJob {
public:
    [[nodiscard]] static HierarchyTileJob create(std::shared_ptr<const HierarchyRoutePlan> plan,
        CellIndex requested_cell, std::stop_token stop = {});
    HierarchyTileJob(HierarchyTileJob&&) noexcept;
    HierarchyTileJob& operator=(HierarchyTileJob&&) noexcept;
    ~HierarchyTileJob();
    HierarchyTileJob(const HierarchyTileJob&) = delete;
    HierarchyTileJob& operator=(const HierarchyTileJob&) = delete;
    // Builds only the requested tile, using actual outgoing cut edges plus its
    // original goal offers. GraphBuildJob supplies the heap-pop budget. Local
    // setup and final linear tile-policy checks are outside that budget. Final
    // checks reject uncertain/rounded-flat seam progress rather than publishing
    // a possible stitched cycle. No partial field is exposed.
    [[nodiscard]] HierarchyStatus advance(std::size_t maximum_queue_pops, std::stop_token stop = {});
    [[nodiscard]] HierarchyTileResult result() const;
private:
    friend class HierarchyTileCache;
    struct State;
    std::unique_ptr<State> state_;
    explicit HierarchyTileJob(std::unique_ptr<State>) noexcept;
};

struct HierarchyCacheLimits { std::size_t maximum_bytes = 32 * 1024 * 1024, maximum_entries = 256; };
// Owner-only exact-key LRU. begin does lookup only. Returned jobs own immutable
// inputs and never access the cache. retain is an explicit owner-side operation.
// The key includes local content, profile and complete weighted boundary/action
// vector, NOT a global revision shortcut. A remote route change can miss a cache
// entry without changing local terrain. Eviction does not invalidate old pins.
class HierarchyTileCache {
public:
    explicit HierarchyTileCache(HierarchyCacheLimits limits = {});
    ~HierarchyTileCache();
    HierarchyTileCache(const HierarchyTileCache&) = delete;
    HierarchyTileCache& operator=(const HierarchyTileCache&) = delete;
    [[nodiscard]] HierarchyTileJob begin(std::shared_ptr<const HierarchyRoutePlan> plan,
        CellIndex requested_cell, std::stop_token stop = {});
    [[nodiscard]] bool retain(const HierarchyTileResult& result);
    [[nodiscard]] TileCacheDiagnostics diagnostics() const noexcept;
    void clear() noexcept;
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace flow_navigation
