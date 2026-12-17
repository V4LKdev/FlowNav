#pragma once

#include <flow_navigation/flow_navigation.hpp>

#include <array>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

namespace flow_navigation::continuum {

// Corrected Continuum Crowds four-face model, distinct from the isotropic API.
// The caller owns publication. Pin a shared_ptr<const Snapshot> for worker batches.
enum class Face : std::uint8_t { east, north, west, south };
using FaceValues = std::array<double, 4>;
enum class FeedbackMode { none, scalar_density, directional_velocity };
[[nodiscard]] const char* feedback_label(FeedbackMode mode) noexcept;

struct Body {
    Vec2 position{}; // Metres, inside a free cell.
    Vec2 velocity{}; // Actual committed metres/second, not desired velocity.
    double radius = 0.2; // Positive metres. Host collision handling owns this footprint.
    std::uint32_t group = 0;
};

struct World {
    GridGeometry geometry{};
    std::vector<std::uint8_t> blocked;
    std::vector<double> height; // Metres. Empty means flat.
    std::vector<double> discomfort; // Nonnegative objective units. Empty means zero.
};

struct Group {
    std::uint32_t id = 0;
    std::vector<CellIndex> goals; // Whole-cell goal regions, not point arrival targets.
    double free_speed = 1.3; // Maximum physical speed, metres/second.
};

struct Parameters {
    double alpha = 1.0; // Distance weight in the declared mixed objective.
    double beta = 1.0; // Time weight. Alpha/beta/gamma are not physical constants.
    double gamma = 1.0; // Discomfort-time weight.
    double density_min = 0.5;
    double density_max = 2.0;
    double density_exponent = 1.0; // Paper's dimensionless four-centre splat exponent.
    double slope_min = -1.0; // Height/planar-distance, used by the terrain-speed ramp.
    double slope_max = 1.0;
    double uphill_speed_fraction = 1.0; // At slope_max, 1 disables slope slowdown.
    FeedbackMode feedback = FeedbackMode::directional_velocity;
};

struct Diagnostics {
    std::size_t density_contributions = 0;
    std::size_t accepted_cells = 0; // Summed across groups, includes goals.
    std::size_t local_updates = 0;
    std::size_t queue_pushes = 0;
    std::size_t zero_speed_faces = 0;
};

struct Field {
    std::uint32_t group = 0;
    double free_speed = 0.0;
    std::vector<CellIndex> goals;
    std::vector<FaceValues> speeds; // Outgoing E,N,W,S. Metres/second.
    std::vector<FaceValues> costs; // Cost/metre. Infinity for absent or zero-speed faces.
    std::vector<double> potential; // Zero at goals. Infinity if unreachable.
    std::vector<Vec2> desired_velocity; // Metres/second. Length <= free_speed.
    std::vector<std::uint8_t> reachable;
    std::vector<std::uint8_t> goal_mask;
};

struct Snapshot {
    bool complete = false;
    GridGeometry geometry{};
    std::vector<std::uint8_t> blocked;
    std::vector<double> density; // Dimensionless. Deliberately not persons/metre squared.
    std::vector<Vec2> mean_velocity; // Density-weighted actual metres/second.
    std::vector<Field> fields;
    Diagnostics diagnostics{};
};

enum class ErrorCode { none, invalid_world, invalid_body, invalid_group, invalid_parameters, numerical_range };
struct Error {
    ErrorCode code = ErrorCode::none;
    CellIndex cell = no_cell;
    std::string message;
    [[nodiscard]] explicit operator bool() const noexcept { return code != ErrorCode::none; }
};
struct BuildResult {
    Snapshot snapshot;
    Error error;
    [[nodiscard]] bool ok() const noexcept { return snapshot.complete && !static_cast<bool>(error); }
};

// Inputs are read-only for this call. Every group uses the same density/velocity
// snapshot. Invalid inputs/numerical failure expose no consumable partial fields.
[[nodiscard]] BuildResult build_fields(const World& world, std::span<const Body> bodies,
    std::span<const Group> groups, const Parameters& parameters = {});

struct Sample {
    SampleStatus status = SampleStatus::unavailable;
    Vec2 velocity{};
    double potential = std::numeric_limits<double>::infinity();
    CellIndex cell = no_cell;
};

// Bilinear sampling only through a fully free, reachable four-centre rectangle.
// Near boundaries/blockers it uses the containing cell, avoiding blends through
// blocked corners. Exact cancellation between opposing routes also retains the
// containing-cell preference. Finite convex interpolation avoids weight-sum
// overflow. A velocity is a preference, never a collision certificate.
// Goal-cell membership means arrived. Exact slot/point arrival belongs to the host.
[[nodiscard]] Sample sample(const Snapshot& snapshot, std::uint32_t group, Vec2 position) noexcept;

} // namespace flow_navigation::continuum
