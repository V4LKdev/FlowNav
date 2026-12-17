#include <flow_navigation/prepared.hpp>

#include <algorithm>
#include <array>
#include <bit>
#include <type_traits>

namespace flow_navigation::world {
namespace {
static_assert(sizeof(double) == 8 && std::numeric_limits<double>::is_iec559);
static_assert(sizeof(std::size_t) <= sizeof(std::uint64_t));
constexpr std::array<std::uint8_t, 8> magic{'F', 'L', 'W', 'N', 'A', 'V', 'W', 0};
constexpr std::size_t header_bytes = 84, layer_header_bytes = 72, cell_bytes = 74, link_bytes = 56;

Error issue(ErrorCode code, const char* message) { return {code, message, {}, {}, no_cell}; }
BuildResult failure(ErrorCode code, const char* message) { return {{}, issue(code, message)}; }

bool add_product(std::size_t& total, std::size_t count, std::size_t stride) noexcept {
    if (count > (std::numeric_limits<std::size_t>::max() - total) / stride) return false;
    total += count * stride;
    return true;
}

class Writer {
public:
    explicit Writer(std::size_t size) { bytes.reserve(size); }
    template<class Integer> void integer(Integer value) {
        static_assert(std::is_unsigned_v<Integer>);
        for (std::size_t i = 0; i < sizeof(Integer); ++i)
            bytes.push_back(static_cast<std::byte>((value >> (8 * i)) & Integer{0xff}));
    }
    void real(double value) {
        if (value == 0.0) value = 0.0;
        integer(std::bit_cast<std::uint64_t>(value));
    }
    std::vector<std::byte> bytes;
};

class Reader {
public:
    explicit Reader(std::span<const std::byte> input) : bytes_(input) {}
    template<class Integer> bool integer(Integer& value) noexcept {
        static_assert(std::is_unsigned_v<Integer>);
        if (sizeof(Integer) > remaining()) return false;
        std::uint64_t decoded = 0;
        for (std::size_t i = 0; i < sizeof(Integer); ++i)
            decoded |= static_cast<std::uint64_t>(std::to_integer<std::uint8_t>(bytes_[offset_ + i])) << (8 * i);
        offset_ += sizeof(Integer);
        value = static_cast<Integer>(decoded);
        return true;
    }
    bool real(double& value) noexcept {
        std::uint64_t bits = 0;
        if (!integer(bits)) return false;
        value = std::bit_cast<double>(bits);
        return true;
    }
    [[nodiscard]] std::size_t remaining() const noexcept { return bytes_.size() - offset_; }
private:
    std::span<const std::byte> bytes_;
    std::size_t offset_ = 0;
};

bool count_fits(std::uint64_t value, std::size_t limit) noexcept {
    return value <= static_cast<std::uint64_t>(limit)
        && value <= static_cast<std::uint64_t>(std::numeric_limits<std::size_t>::max());
}
} // namespace

SerializationResult serialize_world(const PreparedWorld& input, const Limits& limits) {
    SerializationResult result;
    result.error = validate_prepared_world(input, limits);
    if (result.error) return result;
    std::size_t size = header_bytes;
    if (!add_product(size, input.layers.size(), layer_header_bytes)
        || !add_product(size, input.links.size(), link_bytes)) {
        result.error = issue(ErrorCode::limit_exceeded, "Encoded world size overflows size_t.");
        return result;
    }
    for (const auto& layer : input.layers) {
        if (!add_product(size, layer.navigation.blocked.size(), cell_bytes)) {
            result.error = issue(ErrorCode::limit_exceeded, "Encoded cell data overflows size_t.");
            return result;
        }
    }
    if (size > limits.maximum_serialized_bytes) {
        result.error = issue(ErrorCode::limit_exceeded, "Encoded world exceeds the caller's byte limit.");
        return result;
    }
    std::vector<const GroundLayer*> layers;
    layers.reserve(input.layers.size());
    for (const auto& layer : input.layers) layers.push_back(&layer);
    std::sort(layers.begin(), layers.end(), [](const GroundLayer* a, const GroundLayer* b) { return a->id < b->id; });
    std::vector<const TraversalLink*> links;
    links.reserve(input.links.size());
    for (const auto& link : input.links) links.push_back(&link);
    std::sort(links.begin(), links.end(), [](const TraversalLink* a, const TraversalLink* b) { return a->id < b->id; });

    Writer writer{size};
    for (const auto byte : magic) writer.integer(byte);
    writer.integer(serialized_schema_version);
    writer.integer(input.identity.id);
    writer.integer(input.identity.revision);
    writer.integer(input.profile.identity.id);
    writer.integer(input.profile.identity.revision);
    writer.real(input.profile.radius_metres);
    writer.real(input.profile.max_slope_radians);
    writer.real(input.profile.max_step_metres);
    writer.integer(static_cast<std::uint64_t>(layers.size()));
    writer.integer(static_cast<std::uint64_t>(links.size()));
    for (const auto* layer : layers) {
        const auto& grid = layer->navigation;
        writer.integer(layer->id);
        writer.integer(grid.identity.id);
        writer.integer(grid.identity.revision);
        writer.integer(static_cast<std::uint64_t>(grid.geometry.width));
        writer.integer(static_cast<std::uint64_t>(grid.geometry.height));
        writer.real(grid.geometry.spacing);
        writer.real(grid.geometry.origin.x);
        writer.real(grid.geometry.origin.y);
        writer.integer(static_cast<std::uint64_t>(grid.blocked.size()));
        for (CellIndex cell = 0; cell < grid.blocked.size(); ++cell) {
            writer.integer(grid.blocked[cell]);
            writer.integer(grid.edges[cell].present);
            for (std::size_t direction = 0; direction < direction_count; ++direction)
                writer.real((grid.edges[cell].present & direction_bit(static_cast<Direction>(direction))) != 0
                    ? grid.edges[cell].cost[direction] : 0.0);
            writer.real(layer->ground_height[cell]);
        }
    }
    for (const auto* link : links) {
        writer.integer(link->id);
        writer.integer(link->from.layer);
        writer.integer(static_cast<std::uint64_t>(link->from.cell));
        writer.integer(link->to.layer);
        writer.integer(static_cast<std::uint64_t>(link->to.cell));
        writer.real(link->travel_seconds);
        writer.integer(link->host_action_id);
    }
    result.bytes = std::move(writer.bytes);
    return result;
}

BuildResult deserialize_world(std::span<const std::byte> bytes, const Limits& limits) {
    if (bytes.size() > limits.maximum_serialized_bytes)
        return failure(ErrorCode::limit_exceeded, "Input exceeds the caller's byte limit.");
    if (bytes.size() < header_bytes) return failure(ErrorCode::invalid_format, "Truncated prepared-world header.");
    Reader reader{bytes};
    for (const auto expected : magic) {
        std::uint8_t actual = 0;
        if (!reader.integer(actual) || actual != expected)
            return failure(ErrorCode::invalid_format, "Prepared-world magic does not match.");
    }
    std::uint32_t version = 0;
    if (!reader.integer(version)) return failure(ErrorCode::invalid_format, "Truncated schema version.");
    if (version != serialized_schema_version)
        return failure(ErrorCode::unsupported_version, "Unsupported prepared-world schema version.");
    PreparedWorld candidate;
    std::uint64_t layer_count = 0, link_count = 0;
    if (!reader.integer(candidate.identity.id) || !reader.integer(candidate.identity.revision)
        || !reader.integer(candidate.profile.identity.id) || !reader.integer(candidate.profile.identity.revision)
        || !reader.real(candidate.profile.radius_metres) || !reader.real(candidate.profile.max_slope_radians)
        || !reader.real(candidate.profile.max_step_metres)
        || !reader.integer(layer_count) || !reader.integer(link_count))
        return failure(ErrorCode::invalid_format, "Truncated prepared-world metadata.");
    if (!count_fits(layer_count, limits.maximum_layers) || !count_fits(link_count, limits.maximum_links))
        return failure(ErrorCode::limit_exceeded, "Declared layer/link count exceeds the caller's limit.");
    if (layer_count > reader.remaining() / layer_header_bytes
        || link_count > reader.remaining() / link_bytes)
        return failure(ErrorCode::invalid_format, "Declared layer/link count cannot fit the input.");
    candidate.layers.reserve(static_cast<std::size_t>(layer_count));
    std::size_t total_cells = 0;
    for (std::uint64_t index = 0; index < layer_count; ++index) {
        GroundLayer layer;
        auto& grid = layer.navigation;
        std::uint64_t width = 0, height = 0, count = 0;
        if (!reader.integer(layer.id) || !reader.integer(grid.identity.id) || !reader.integer(grid.identity.revision)
            || !reader.integer(width) || !reader.integer(height) || !reader.real(grid.geometry.spacing)
            || !reader.real(grid.geometry.origin.x) || !reader.real(grid.geometry.origin.y) || !reader.integer(count))
            return failure(ErrorCode::invalid_format, "Truncated layer metadata.");
        if (!count_fits(width, limits.maximum_cells_per_layer) || !count_fits(height, limits.maximum_cells_per_layer)
            || !count_fits(count, limits.maximum_cells_per_layer)
            || count > static_cast<std::uint64_t>(limits.maximum_total_cells - total_cells))
            return failure(ErrorCode::limit_exceeded, "Declared layer cells exceed the caller's limit.");
        if (width == 0 || height == 0 || width > std::numeric_limits<std::uint64_t>::max() / height
            || width * height != count)
            return failure(ErrorCode::invalid_format, "Layer dimensions and declared cell count disagree.");
        if (count > reader.remaining() / cell_bytes)
            return failure(ErrorCode::invalid_format, "Declared cell payload cannot fit the input.");
        grid.geometry.width = static_cast<std::size_t>(width);
        grid.geometry.height = static_cast<std::size_t>(height);
        if (const auto geometry_error = validate_geometry(grid.geometry))
            return {{}, {ErrorCode::invalid_layer, geometry_error.message, layer.id, {}, geometry_error.cell}};
        const auto cell_count = static_cast<std::size_t>(count);
        total_cells += cell_count;
        grid.blocked.resize(cell_count);
        grid.edges.resize(cell_count);
        layer.ground_height.resize(cell_count);
        for (CellIndex cell = 0; cell < cell_count; ++cell) {
            if (!reader.integer(grid.blocked[cell]) || !reader.integer(grid.edges[cell].present))
                return failure(ErrorCode::invalid_format, "Truncated cell flags.");
            for (auto& value : grid.edges[cell].cost)
                if (!reader.real(value)) return failure(ErrorCode::invalid_format, "Truncated edge cost.");
            for (std::size_t direction = 0; direction < direction_count; ++direction)
                if ((grid.edges[cell].present & direction_bit(static_cast<Direction>(direction))) == 0
                    && grid.edges[cell].cost[direction] != 0.0)
                    return failure(ErrorCode::invalid_format, "Absent-edge costs must use the schema's zero representation.");
            if (!reader.real(layer.ground_height[cell]))
                return failure(ErrorCode::invalid_format, "Truncated ground height.");
        }
        candidate.layers.push_back(std::move(layer));
    }
    if (link_count > reader.remaining() / link_bytes)
        return failure(ErrorCode::invalid_format, "Declared links cannot fit the remaining input.");
    candidate.links.reserve(static_cast<std::size_t>(link_count));
    for (std::uint64_t index = 0; index < link_count; ++index) {
        TraversalLink link;
        std::uint64_t from_cell = 0, to_cell = 0;
        if (!reader.integer(link.id) || !reader.integer(link.from.layer) || !reader.integer(from_cell)
            || !reader.integer(link.to.layer) || !reader.integer(to_cell)
            || !reader.real(link.travel_seconds) || !reader.integer(link.host_action_id))
            return failure(ErrorCode::invalid_format, "Truncated directed link.");
        if (!count_fits(from_cell, std::numeric_limits<CellIndex>::max())
            || !count_fits(to_cell, std::numeric_limits<CellIndex>::max()))
            return failure(ErrorCode::limit_exceeded, "A link cell index does not fit this platform.");
        link.from.cell = static_cast<CellIndex>(from_cell);
        link.to.cell = static_cast<CellIndex>(to_cell);
        candidate.links.push_back(link);
    }
    if (reader.remaining() != 0) return failure(ErrorCode::invalid_format, "Trailing prepared-world bytes are not supported.");
    return make_prepared_world(std::move(candidate), limits);
}

} // namespace flow_navigation::world
