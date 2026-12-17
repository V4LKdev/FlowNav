#include <flow_navigation/prepared.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <unordered_map>
#include <unordered_set>

namespace flow_navigation::world {
namespace {
Error error(ErrorCode code, std::string message, std::optional<LayerId> layer = {},
    std::optional<LinkId> link = {}, CellIndex cell = no_cell) {
    return {code, std::move(message), layer, link, cell};
}
bool same(DomainIdentity a, DomainIdentity b) noexcept {
    return a.id == b.id && a.revision == b.revision;
}
bool finite(Vec2 p) noexcept { return std::isfinite(p.x) && std::isfinite(p.y); }
bool clear_cell(const GroundLayer& layer, std::size_t x, std::size_t y) noexcept {
    const auto& geometry = layer.navigation.geometry;
    if (x >= geometry.width || y >= geometry.height) return false;
    const auto index = y * geometry.width + x;
    return index < layer.navigation.blocked.size() && layer.navigation.blocked[index] == 0;
}
bool clear_point(const GroundLayer& layer, Vec2 point, CellIndex cell) noexcept {
    const auto& geometry = layer.navigation.geometry;
    const auto x = cell % geometry.width, y = cell / geometry.width;
    const bool left = x > 0 && point.x == geometry.origin.x + static_cast<double>(x) * geometry.spacing;
    const bool below = y > 0 && point.y == geometry.origin.y + static_cast<double>(y) * geometry.spacing;
    return clear_cell(layer, x, y) && (!left || clear_cell(layer, x - 1, y))
        && (!below || clear_cell(layer, x, y - 1))
        && (!left || !below || clear_cell(layer, x - 1, y - 1));
}
struct Interval { double lower, upper; };
Interval positive_difference(double high, double low) noexcept {
    const auto difference = high - low;
    return {std::max(0.0, std::nextafter(difference, -std::numeric_limits<double>::infinity())),
        std::nextafter(difference, std::numeric_limits<double>::infinity())};
}
Interval crossing_time(double boundary, double from, double to, int direction) noexcept {
    const auto numerator = direction > 0 ? positive_difference(boundary, from)
        : positive_difference(from, boundary);
    const auto denominator = direction > 0 ? positive_difference(to, from)
        : positive_difference(from, to);
    if (!(denominator.lower > 0.0) || !std::isfinite(denominator.upper)
        || !std::isfinite(numerator.upper))
        return {0.0, std::numeric_limits<double>::infinity()};
    return {
        std::max(0.0, std::nextafter(numerator.lower / denominator.upper,
            -std::numeric_limits<double>::infinity())),
        std::nextafter(numerator.upper / denominator.lower, std::numeric_limits<double>::infinity())};
}
std::size_t step_index(std::size_t index, int direction) noexcept {
    return direction > 0 ? index + 1 : index - 1;
}
} // namespace

Error validate_prepared_world(const PreparedWorld& input, const Limits& limits) {
    if (input.layers.empty()) return error(ErrorCode::empty_world, "A prepared world requires a ground layer.");
    if (input.layers.size() > limits.maximum_layers || input.links.size() > limits.maximum_links)
        return error(ErrorCode::limit_exceeded, "Layer or link count exceeds the caller's limit.");
    const auto& profile = input.profile;
    if (!std::isfinite(profile.radius_metres) || profile.radius_metres < 0.0
        || !std::isfinite(profile.max_slope_radians) || profile.max_slope_radians < 0.0
        || profile.max_slope_radians > std::numbers::pi / 2.0
        || !std::isfinite(profile.max_step_metres) || profile.max_step_metres < 0.0)
        return error(ErrorCode::invalid_profile, "Profile radius/step must be finite nonnegative. Slope must be in [0,pi/2].");
    std::size_t total_cells = 0;
    for (const auto& layer : input.layers) {
        const auto& geometry = layer.navigation.geometry;
        if (geometry.width != 0 && geometry.height > std::numeric_limits<std::size_t>::max() / geometry.width)
            return error(ErrorCode::invalid_layer, "Layer cell count overflows size_t.", layer.id);
        const auto count = geometry.width * geometry.height;
        if (count > limits.maximum_cells_per_layer || count > limits.maximum_total_cells - total_cells)
            return error(ErrorCode::limit_exceeded, "Prepared cell count exceeds the caller's limit.", layer.id);
        total_cells += count;
    }
    std::unordered_map<LayerId, const GroundLayer*> layers;
    layers.reserve(input.layers.size());
    std::unordered_set<std::uint64_t> domains;
    domains.reserve(input.layers.size());
    for (const auto& layer : input.layers) {
        if (!layers.emplace(layer.id, &layer).second)
            return error(ErrorCode::duplicate_layer, "Layer IDs must be unique.", layer.id);
        if (!domains.insert(layer.navigation.identity.id).second)
            return error(ErrorCode::duplicate_domain, "Different layers need different domain IDs.", layer.id);
        if (const auto issue = validate_grid(layer.navigation))
            return error(ErrorCode::invalid_layer, issue.message, layer.id, {}, issue.cell);
        if (layer.ground_height.size() != layer.navigation.blocked.size())
            return error(ErrorCode::invalid_height, "Every cell needs one finite centre height.", layer.id);
        for (CellIndex cell = 0; cell < layer.ground_height.size(); ++cell)
            if (!std::isfinite(layer.ground_height[cell]))
                return error(ErrorCode::invalid_height, "Ground heights must be finite metres.", layer.id, {}, cell);
    }
    std::unordered_set<LinkId> links;
    links.reserve(input.links.size());
    for (const auto& link : input.links) {
        if (!links.insert(link.id).second)
            return error(ErrorCode::duplicate_link, "Link IDs must be unique.", {}, link.id);
        if (!std::isfinite(link.travel_seconds) || !(link.travel_seconds > 0.0)
            || (link.from.layer == link.to.layer && link.from.cell == link.to.cell))
            return error(ErrorCode::invalid_link, "A link needs positive finite time and different endpoints.", {}, link.id);
        for (const auto endpoint : {link.from, link.to}) {
            const auto layer = layers.find(endpoint.layer);
            if (layer == layers.end() || endpoint.cell >= layer->second->navigation.blocked.size()
                || layer->second->navigation.blocked[endpoint.cell] != 0)
                return error(ErrorCode::invalid_link, "A link endpoint must name a free cell in an existing layer.",
                    endpoint.layer, link.id, endpoint.cell);
        }
    }
    return {};
}

BuildResult make_prepared_world(PreparedWorld input, const Limits& limits) {
    BuildResult result;
    result.error = validate_prepared_world(input, limits);
    if (result.error) return result;
    std::sort(input.layers.begin(), input.layers.end(), [](const GroundLayer& a, const GroundLayer& b) {
        return a.id < b.id;
    });
    std::sort(input.links.begin(), input.links.end(), [](const TraversalLink& a, const TraversalLink& b) {
        return a.id < b.id;
    });
    result.world = std::make_shared<const PreparedWorld>(std::move(input));
    return result;
}

const GroundLayer* find_layer(const PreparedWorld& input, LayerId id) noexcept {
    const auto found = std::find_if(input.layers.begin(), input.layers.end(),
        [id](const GroundLayer& layer) { return layer.id == id; });
    return found == input.layers.end() ? nullptr : &*found;
}

const TraversalLink* find_link(const PreparedWorld& input, LinkId id) noexcept {
    const auto found = std::find_if(input.links.begin(), input.links.end(),
        [id](const TraversalLink& link) { return link.id == id; });
    return found == input.links.end() ? nullptr : &*found;
}

std::optional<GroundPoint> endpoint_position(const PreparedWorld& input, Endpoint endpoint) noexcept {
    const auto* layer = find_layer(input, endpoint.layer);
    if (!layer || endpoint.cell >= layer->navigation.blocked.size()
        || layer->navigation.blocked[endpoint.cell] != 0 || endpoint.cell >= layer->ground_height.size()
        || !std::isfinite(layer->ground_height[endpoint.cell])) return std::nullopt;
    const auto center = cell_center(layer->navigation.geometry, endpoint.cell);
    if (!center) return std::nullopt;
    return GroundPoint{*center, layer->ground_height[endpoint.cell]};
}

bool segment_is_clear(const GroundLayer& layer, Vec2 from, Vec2 to, DomainIdentity current_domain) noexcept {
    if (!same(layer.navigation.identity, current_domain) || !finite(from) || !finite(to)) return false;
    const auto& geometry = layer.navigation.geometry;
    const auto start = world_to_cell(geometry, from), finish = world_to_cell(geometry, to);
    if (!start || !finish || layer.navigation.blocked.size() != geometry.width * geometry.height
        || !clear_point(layer, from, *start) || !clear_point(layer, to, *finish)) return false;
    auto x = *start % geometry.width, y = *start / geometry.width;
    const auto end_x = *finish % geometry.width, end_y = *finish / geometry.width;
    const int direction_x = to.x > from.x ? 1 : (to.x < from.x ? -1 : 0);
    const int direction_y = to.y > from.y ? 1 : (to.y < from.y ? -1 : 0);
    const bool vertical_contact = direction_x == 0 && x > 0
        && from.x == geometry.origin.x + static_cast<double>(x) * geometry.spacing;
    const bool horizontal_contact = direction_y == 0 && y > 0
        && from.y == geometry.origin.y + static_cast<double>(y) * geometry.spacing;
    const auto clear_contacts = [&](std::size_t column, std::size_t row) {
        return clear_cell(layer, column, row)
            && (!vertical_contact || clear_cell(layer, column - 1, row))
            && (!horizontal_contact || clear_cell(layer, column, row - 1))
            && (!vertical_contact || !horizontal_contact || clear_cell(layer, column - 1, row - 1));
    };
    while (x != end_x || y != end_y) {
        const bool crosses_x = x != end_x, crosses_y = y != end_y;
        const double infinity = std::numeric_limits<double>::infinity();
        Interval time_x{infinity, infinity}, time_y{infinity, infinity};
        if (crosses_x) {
            const auto boundary = direction_x > 0 ? x + 1 : x;
            time_x = crossing_time(geometry.origin.x + static_cast<double>(boundary) * geometry.spacing,
                from.x, to.x, direction_x);
        }
        if (crosses_y) {
            const auto boundary = direction_y > 0 ? y + 1 : y;
            time_y = crossing_time(geometry.origin.y + static_cast<double>(boundary) * geometry.spacing,
                from.y, to.y, direction_y);
        }
        if ((crosses_x && !std::isfinite(time_x.upper)) || (crosses_y && !std::isfinite(time_y.upper))) return false;
        if (crosses_x && (!crosses_y || time_x.upper < time_y.lower)) x = step_index(x, direction_x);
        else if (crosses_y && (!crosses_x || time_y.upper < time_x.lower)) y = step_index(y, direction_y);
        else {
            const auto next_x = step_index(x, direction_x), next_y = step_index(y, direction_y);
            if (!clear_contacts(next_x, y) || !clear_contacts(x, next_y)) return false;
            x = next_x;
            y = next_y;
        }
        if (!clear_contacts(x, y)) return false;
    }
    return true;
}

} // namespace flow_navigation::world
