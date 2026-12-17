#pragma once

#include <flow_navigation/flow_navigation.hpp>

#include <memory>

namespace flow_navigation::world {

using LayerId = std::uint64_t;
using LinkId = std::uint64_t;

struct WorldIdentity { std::uint64_t id = 0, revision = 0; };
struct ProfileIdentity { std::uint64_t id = 0, revision = 0; };

// Describes the host's preparation contract. Validation does NOT apply erosion,
// slope filtering or step filtering. The host must author matching prepared data.
struct MovementProfile {
    ProfileIdentity identity{};
    double radius_metres = 0.0;
    double max_slope_radians = 1.5707963267948966;
    double max_step_metres = 0.0;
};

struct GroundLayer {
    LayerId id = 0;
    DirectedGrid navigation;
    // Finite metre heights at every cell centre, including blocked cells.
    // These samples do not turn planar graph edges into 3D motion certificates.
    std::vector<double> ground_height;
};

struct Endpoint {
    LayerId layer = 0;
    CellIndex cell = no_cell;
};

// Directed, host-executed transition. The reverse direction needs another link.
// Cost is finite positive seconds. This record never moves or teleports an agent.
struct TraversalLink {
    LinkId id = 0;
    Endpoint from{};
    Endpoint to{};
    double travel_seconds = 1.0;
    std::uint64_t host_action_id = 0;
};

// Editable owned input, one movement profile per world. Layer XY extents may
// overlap. Layer domain IDs must differ. Across worlds/profiles the host likewise
// assigns distinct domain identities whenever effective domain meaning differs.
struct PreparedWorld {
    WorldIdentity identity{};
    MovementProfile profile{};
    std::vector<GroundLayer> layers;
    std::vector<TraversalLink> links;
};

struct Limits {
    std::size_t maximum_layers = 1024;
    std::size_t maximum_cells_per_layer = 1'048'576;
    std::size_t maximum_total_cells = 4'194'304;
    std::size_t maximum_links = 1'000'000;
    std::size_t maximum_serialized_bytes = 536'870'912;
};

enum class ErrorCode {
    none, empty_world, invalid_profile, duplicate_layer, duplicate_domain,
    invalid_layer, invalid_height, duplicate_link, invalid_link,
    limit_exceeded, invalid_format, unsupported_version
};

struct Error {
    ErrorCode code = ErrorCode::none;
    std::string message;
    std::optional<LayerId> layer;
    std::optional<LinkId> link;
    CellIndex cell = no_cell;
    [[nodiscard]] explicit operator bool() const noexcept { return code != ErrorCode::none; }
};

struct BuildResult {
    std::shared_ptr<const PreparedWorld> world;
    Error error;
    [[nodiscard]] bool ok() const noexcept { return world && !static_cast<bool>(error); }
};

// No input mutation. Allocation exceptions propagate. Counts are checked before
// auxiliary allocations. The entire graph and every link endpoint are validated.
[[nodiscard]] Error validate_prepared_world(const PreparedWorld& input, const Limits& limits = {});
// Takes ownership by value, validates, then sorts layers/links by stable ID.
// Invalid input exposes no snapshot. Concurrent mutation through retained aliases
// into moved input storage is unsupported, just as for other owned core inputs.
[[nodiscard]] BuildResult make_prepared_world(PreparedWorld input, const Limits& limits = {});

// Work on editable or canonical inputs. Resolve once per batch: lookup is linear.
// Returned pointers are borrowed from the supplied world's lifetime.
[[nodiscard]] const GroundLayer* find_layer(const PreparedWorld& input, LayerId id) noexcept;
[[nodiscard]] const TraversalLink* find_link(const PreparedWorld& input, LinkId id) noexcept;

struct GroundPoint { Vec2 position{}; double height = 0.0; };
[[nodiscard]] std::optional<GroundPoint> endpoint_position(
    const PreparedWorld& input, Endpoint endpoint) noexcept;

// Conservative XY occupied-square supercover, with closed blocked boundaries and
// half-open world coverage. Zero-length segments also test blocked contacts.
// Rejects stale/nonfinite/outside inputs and uncertain numeric crossings.
// O(crossed cells), without a whole-grid validation scan. Use a validated layer.
// This ignores graph edge permissions and vertical geometry. Physical clearance
// additionally requires the host to certify whole free squares for this profile,
// radius/slope metadata alone is NOT a clearance certificate.
[[nodiscard]] bool segment_is_clear(const GroundLayer& layer, Vec2 from, Vec2 to,
    DomainIdentity current_domain) noexcept;

inline constexpr std::uint32_t serialized_schema_version = 1;
struct SerializationResult {
    std::vector<std::byte> bytes;
    Error error;
    [[nodiscard]] bool ok() const noexcept { return !static_cast<bool>(error); }
};

// Canonical little-endian fixed-width schema, independent of native struct layout.
// IEEE binary64 doubles, canonical +0 and zeroed absent-edge costs. Layers/links
// are ordered by stable ID. No request, pointer, engine type or live state is saved.
[[nodiscard]] SerializationResult serialize_world(const PreparedWorld& input, const Limits& limits = {});
// Bounds byte/count conversions before allocation, rejects trailing/short bytes
// and unsupported schemas, then validates the entire candidate before publication.
[[nodiscard]] BuildResult deserialize_world(std::span<const std::byte> bytes, const Limits& limits = {});

} // namespace flow_navigation::world
