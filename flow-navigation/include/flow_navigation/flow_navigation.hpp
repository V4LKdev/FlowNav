#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace flow_navigation {

using CellIndex = std::size_t;
inline constexpr CellIndex no_cell = std::numeric_limits<CellIndex>::max();

struct Vec2 {
    double x = 0.0;
    double y = 0.0;
};

// Coordinates and spacing are metres. Origin is the lower-left corner.
// Coverage is half-open. Y increases upward.
struct GridGeometry {
    std::size_t width = 0;
    std::size_t height = 0;
    double spacing = 1.0;
    Vec2 origin{};
};

struct DomainIdentity {
    std::uint64_t id = 0;
    std::uint64_t revision = 0;
};

struct RequestIdentity {
    std::uint64_t id = 0;
    std::uint64_t revision = 0;
};

// Fixed order supplies stable tie behavior. Indices are y * width + x.
enum class Direction : std::uint8_t {
    east, north_east, north, north_west, west, south_west, south, south_east
};
inline constexpr std::size_t direction_count = 8;

struct CellEdges {
    std::uint8_t present = 0;
    std::array<double, direction_count> cost{};
};

// Owned editable input. Validate before solving. Concurrent mutation is unsupported.
// blocked has exactly width * height entries, each 0 or 1.
// Present directed edges carry finite strictly positive travel times in seconds.
struct DirectedGrid {
    GridGeometry geometry{};
    DomainIdentity identity{};
    std::vector<std::uint8_t> blocked;
    std::vector<CellEdges> edges;
};

struct SolveRequest {
    RequestIdentity identity{};
    std::vector<CellIndex> goals;
};

enum class ErrorCode {
    none,
    invalid_dimensions,
    invalid_spacing,
    invalid_origin,
    invalid_extent,
    array_size_mismatch,
    invalid_occupancy,
    invalid_edge_cost,
    illegal_edge,
    invalid_slowness,
    empty_goal_set,
    invalid_goal,
    numerical_overflow,
    invalid_guidance
};

struct ValidationError {
    ErrorCode code = ErrorCode::none;
    CellIndex cell = no_cell;
    std::string message;
    [[nodiscard]] explicit operator bool() const noexcept { return code != ErrorCode::none; }
};

[[nodiscard]] constexpr std::uint8_t direction_bit(Direction direction) noexcept {
    const auto index = static_cast<unsigned>(direction);
    return index < direction_count ? static_cast<std::uint8_t>(1U << index) : 0;
}
[[nodiscard]] constexpr Direction opposite(Direction direction) noexcept {
    const auto index = static_cast<unsigned>(direction);
    return index < direction_count
        ? static_cast<Direction>((index + 4U) % direction_count) : direction;
}
// Index-only helper: dimensions and direction are checked. Spacing/origin are unused.
[[nodiscard]] std::optional<CellIndex> neighbor(
    const GridGeometry& geometry, CellIndex cell, Direction direction) noexcept;
[[nodiscard]] std::optional<CellIndex> world_to_cell(
    const GridGeometry& geometry, Vec2 position) noexcept;
[[nodiscard]] std::optional<Vec2> cell_center(
    const GridGeometry& geometry, CellIndex cell) noexcept;
[[nodiscard]] ValidationError validate_geometry(const GridGeometry& geometry);
[[nodiscard]] ValidationError validate_grid(const DirectedGrid& grid);
// Checks geometry/occupancy shape and goals. Validate the full grid separately.
[[nodiscard]] ValidationError validate_request(const DirectedGrid& grid, const SolveRequest& request);

struct GridBuildResult {
    DirectedGrid grid;
    ValidationError error;
    [[nodiscard]] bool ok() const noexcept { return !static_cast<bool>(error); }
};

// Graph-only convenience builder: horizontal length * mean endpoint slowness.
// Slowness is seconds/metre. Both orthogonal side cells must be free for a diagonal.
// All supplied slowness samples must be finite and strictly positive.
[[nodiscard]] GridBuildResult make_grid_from_slowness(
    GridGeometry geometry, DomainIdentity identity,
    std::span<const std::uint8_t> blocked, std::span<const double> slowness);

enum class SolveStatus { complete, invalid_input, numerical_overflow };
enum class NavigationModel { directed_grid };
enum class CellState { blocked, reachable, unreachable };
enum class SampleStatus { guidance, arrived, blocked, unreachable, outside, unavailable };

struct GuidanceSample {
    SampleStatus status = SampleStatus::unavailable;
    CellIndex cell = no_cell;
    CellIndex successor = no_cell;
    double value = std::numeric_limits<double>::infinity();
};

// Work counters and an owned-array capacity estimate, not measured process memory.
struct SolveDiagnostics {
    std::size_t settled_cells = 0; // Unique settled nodes, including goals.
    std::size_t examined_edges = 0; // Present incoming edges encountered from settled nodes.
    std::size_t relaxed_edges = 0; // Strict value improvements, excluding goal initialization.
    std::size_t queue_pushes = 0; // Includes goals and replacement entries.
    std::size_t owned_array_capacity_bytes = 0; // Goals/values/successors/states, not RSS.
};

// Owns all metadata and arrays. Accessors remain valid for this object's lifetime.
// Failed solves contain no consumable values or policy. Results are not live grid views.
class SolveResult {
public:
    [[nodiscard]] SolveStatus status() const noexcept { return status_; }
    [[nodiscard]] NavigationModel model() const noexcept { return NavigationModel::directed_grid; }
    [[nodiscard]] const ValidationError& error() const noexcept { return error_; }
    [[nodiscard]] const GridGeometry& geometry() const noexcept { return geometry_; }
    [[nodiscard]] DomainIdentity domain_identity() const noexcept { return domain_identity_; }
    [[nodiscard]] RequestIdentity request_identity() const noexcept { return request_identity_; }
    [[nodiscard]] std::span<const CellIndex> goals() const noexcept { return goals_; }
    [[nodiscard]] std::span<const double> values() const noexcept { return values_; }
    [[nodiscard]] std::span<const CellIndex> successors() const noexcept { return successors_; }
    [[nodiscard]] std::span<const CellState> cell_states() const noexcept { return states_; }
    [[nodiscard]] const SolveDiagnostics& diagnostics() const noexcept { return diagnostics_; }
    // Revision mismatch returns unavailable. Historical arrays remain readable.
    [[nodiscard]] GuidanceSample sample(Vec2 position, DomainIdentity current_domain) const noexcept;

private:
    friend SolveResult solve_reverse_dijkstra(const DirectedGrid&, const SolveRequest&);
    SolveStatus status_ = SolveStatus::invalid_input;
    ValidationError error_{};
    GridGeometry geometry_{};
    DomainIdentity domain_identity_{};
    RequestIdentity request_identity_{};
    std::vector<CellIndex> goals_;
    std::vector<double> values_;
    std::vector<CellIndex> successors_;
    std::vector<CellState> states_;
    SolveDiagnostics diagnostics_{};
};

// Synchronous full reverse solve. Enumerate predecessors using original forward edges.
// Heap ordering is (value, cell index). Keep the first policy on exact equality.
// A successor is assigned only from an already settled node, including rounded plateaus.
[[nodiscard]] SolveResult solve_reverse_dijkstra(const DirectedGrid& grid, const SolveRequest& request);

} // namespace flow_navigation
