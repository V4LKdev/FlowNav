#pragma once

#include <flow_navigation/flow_navigation.hpp>

#include <memory>
#include <optional>
#include <variant>

namespace flow_navigation {

inline constexpr std::size_t influence_maximum_cells = 1'000'000;
inline constexpr std::size_t influence_maximum_polygon_vertices = 64;
using InfluenceId = std::uint64_t; // Zero is invalid.
using DirectionalPenalty = std::array<double, direction_count>;

struct WorldCircle { Vec2 centre{}; double radius = 0.0; };
struct WorldRectangle { Vec2 min{}, max{}; };
struct ConvexPolygon { std::vector<Vec2> vertices; };
struct CellMask { std::vector<CellIndex> cells; };
using InfluenceShape = std::variant<WorldCircle, WorldRectangle, ConvexPolygon, CellMask>;

// Shapes are closed. Hard geometry uses cell intersection including touching,
// soft costs/guidance and goal-region masks normally use centre containment.
// Explicit cell masks are unchanged by policy. Outside shapes may select none.
enum class RasterPolicy { cell_centres, conservative_intersection };
enum class InfluenceErrorCode {
    none, invalid_geometry, invalid_base, invalid_shape, invalid_id,
    invalid_penalty, invalid_guidance, not_found, budget_exceeded,
    numerical_range, revision_exhausted
};
struct InfluenceError {
    InfluenceErrorCode code = InfluenceErrorCode::none;
    CellIndex cell = no_cell;
    std::string message;
    [[nodiscard]] explicit operator bool() const noexcept { return code != InfluenceErrorCode::none; }
};
struct RasterResult {
    std::vector<CellIndex> cells; // Sorted unique. Empty is a valid raster result.
    InfluenceError error;
    [[nodiscard]] bool ok() const noexcept { return !static_cast<bool>(error); }
};
[[nodiscard]] RasterResult rasterize_region(const GridGeometry& geometry,
    const InfluenceShape& shape, RasterPolicy policy = RasterPolicy::cell_centres);

struct Influence {
    InfluenceShape shape;
    bool hard = false; // OR with immutable prepared base and other hard influences.
    double delta_slowness = 0.0; // Finite nonnegative seconds/metre.
    DirectionalPenalty delta_directional{}; // Same units, outgoing existing Direction order.
    Vec2 delta_guidance{}; // Signed dimensionless additive authoring preference.
};
struct InfluenceEdit { InfluenceId id = 0; std::optional<Influence> influence; };

struct InfluenceSnapshot {
    GridGeometry geometry{};
    DomainIdentity identity{};
    std::vector<std::uint8_t> blocked;
    std::vector<double> slowness; // Strictly positive seconds/metre, including blocked cells.
    std::vector<DirectionalPenalty> directional; // Nonnegative seconds/metre.
    std::vector<Vec2> guidance; // Finite. Final mathematical norm strictly less than 1.
    std::size_t tile_side = 32; // Row-major square tile IDs. Boundary tiles may be partial.
};

enum class InfluenceEditStatus { applied, no_change, rejected };
struct InfluenceEditResult {
    InfluenceEditStatus status = InfluenceEditStatus::rejected;
    InfluenceError error;
    std::vector<CellIndex> changed_cells; // Exact flattened payload changes, including hidden costs.
    std::vector<std::size_t> changed_tiles; // Tiles containing those payload cells.
    std::vector<std::size_t> dirty_tiles; // Also includes their one-cell edge dependency halo.
    [[nodiscard]] bool ok() const noexcept { return status != InfluenceEditStatus::rejected; }
};
struct InfluenceComposerBuildResult;

// Unique synchronous mutation authority. Readers pin immutable owning snapshots,
// obtaining a snapshot concurrently with mutation requires external exclusion.
// Existing pinned snapshots can be read concurrently and outlive the authority.
class InfluenceComposer {
public:
    // Empty base directional/guidance arrays mean zero and are materialized.
    // Base occupancy and scalar arrays must already describe a prepared profile.
    [[nodiscard]] static InfluenceComposerBuildResult create(InfluenceSnapshot base,
        std::size_t tile_side = 32);
    ~InfluenceComposer() = default;
    InfluenceComposer(const InfluenceComposer&) = delete;
    InfluenceComposer& operator=(const InfluenceComposer&) = delete;
    InfluenceComposer(InfluenceComposer&&) = delete;
    InfluenceComposer& operator=(InfluenceComposer&&) = delete;

    [[nodiscard]] InfluenceEditResult set(InfluenceId id, Influence influence);
    [[nodiscard]] InfluenceEditResult remove(InfluenceId id);
    // Caller-ordered batch, including repeated IDs. Every edit must be valid,
    // removals require an existing ID at that point. Only the final registry
    // is composed in ascending ID order. One logical change => one revision,
    // even if rasterized arrays do not change. Identical final registry => no-op.
    // Rejection and allocation exceptions preserve registry, snapshot and revision.
    [[nodiscard]] InfluenceEditResult apply(std::span<const InfluenceEdit> edits);
    [[nodiscard]] bool contains(InfluenceId id) const noexcept;
    [[nodiscard]] std::size_t influence_count() const noexcept { return influences_.size(); }
    [[nodiscard]] std::shared_ptr<const InfluenceSnapshot> snapshot() const noexcept { return current_; }

private:
    struct Entry { InfluenceId id; Influence influence; };
    explicit InfluenceComposer(std::shared_ptr<const InfluenceSnapshot> base) noexcept;
    std::shared_ptr<const InfluenceSnapshot> base_, current_;
    std::vector<Entry> influences_; // Sorted IDs. Full recomposition never subtracts.
};
struct InfluenceComposerBuildResult {
    std::unique_ptr<InfluenceComposer> composer;
    InfluenceError error;
    [[nodiscard]] bool ok() const noexcept { return static_cast<bool>(composer); }
};

// Existing eight-neighbor graph semantics, including blocked diagonal corners.
// Edge seconds = planar length * (mean endpoint scalar + source outgoing penalty),
// followed by the public bounded guidance transform. Hard geometry does not
// inflate by an agent radius. The host owns preparation/clearance for each profile.
// This helper creates ordinary bidirectional geometric permissions. It does not
// import separate one-way topology or links. Failure returns an empty grid.
[[nodiscard]] GridBuildResult make_grid_from_influences(const InfluenceSnapshot& snapshot);

} // namespace flow_navigation
