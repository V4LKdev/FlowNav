#include <flow_navigation/influences.hpp>
#include <flow_navigation/directional_costs.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <utility>

namespace flow_navigation {
namespace {
constexpr std::size_t maximum_influences = 4096;
constexpr std::size_t maximum_mask_entries = 4 * influence_maximum_cells;
constexpr long double maximum_local_coordinate = 1e12L;
struct Point { long double x, y; };
struct Bounds { long double min_x, min_y, max_x, max_y; };
struct AxisInterval { Point normal; long double min, max; };
struct Prepared {
    Bounds bounds{};
    Point centre{};
    long double radius = 0;
    long double margin = 0;
    std::vector<Point> polygon;
    std::vector<AxisInterval> axes;
};

bool finite(Vec2 point) { return std::isfinite(point.x) && std::isfinite(point.y); }
bool same(Vec2 a, Vec2 b) { return a.x == b.x && a.y == b.y; }
void canonical_zero(double& value) { if (value == 0) value = 0; }
void canonical_zero(Vec2& point) { canonical_zero(point.x); canonical_zero(point.y); }
InfluenceError error(InfluenceErrorCode code, const char* message, CellIndex cell = no_cell) {
    return {code, cell, message};
}
InfluenceEditResult reject(InfluenceError issue) {
    InfluenceEditResult result;
    result.error = std::move(issue);
    return result;
}
bool representable_positive(long double value) {
    return std::isfinite(value) && value > 0 && value <= std::numeric_limits<double>::max() &&
           static_cast<double>(value) > 0;
}
InfluenceError geometry_error(const GridGeometry& geometry) {
    if (auto issue = validate_geometry(geometry))
        return {InfluenceErrorCode::invalid_geometry, issue.cell, std::move(issue.message)};
    if (geometry.width * geometry.height > influence_maximum_cells)
        return error(InfluenceErrorCode::budget_exceeded, "Influence rasters are limited to one million cells.");
    return {};
}
Point local(Vec2 point, const GridGeometry& geometry) {
    return {(static_cast<long double>(point.x) - geometry.origin.x) / geometry.spacing,
            (static_cast<long double>(point.y) - geometry.origin.y) / geometry.spacing};
}
bool in_range(Point point) {
    return std::isfinite(point.x) && std::isfinite(point.y) &&
        std::abs(point.x) <= maximum_local_coordinate && std::abs(point.y) <= maximum_local_coordinate;
}
long double dot(Point a, Point b) { return a.x * b.x + a.y * b.y; }
long double roundoff(long double scale) {
    return 64 * std::numeric_limits<long double>::epsilon() * std::max(1.0L, scale);
}
std::size_t mask_size(const InfluenceShape& shape) {
    const auto* mask = std::get_if<CellMask>(&shape);
    return mask ? mask->cells.size() : 0;
}
InfluenceError shape_size_error(const InfluenceShape& shape) {
    if (mask_size(shape) > maximum_mask_entries)
        return error(InfluenceErrorCode::budget_exceeded, "Explicit mask input exceeds its bounded entry count.");
    if (const auto* polygon = std::get_if<ConvexPolygon>(&shape)) {
        if (polygon->vertices.size() > influence_maximum_polygon_vertices + 1)
            return error(InfluenceErrorCode::invalid_shape, "Polygon exceeds 64 vertices plus an optional closing vertex.");
    }
    return {};
}

InfluenceError canonicalize(InfluenceShape& shape, const GridGeometry& geometry) {
    if (auto* mask = std::get_if<CellMask>(&shape)) {
        if (mask->cells.size() > maximum_mask_entries)
            return error(InfluenceErrorCode::budget_exceeded, "Explicit mask input exceeds its bounded entry count.");
        for (const auto cell : mask->cells)
            if (cell >= geometry.width * geometry.height)
                return error(InfluenceErrorCode::invalid_shape, "Cell mask contains an outside index.", cell);
        std::sort(mask->cells.begin(), mask->cells.end());
        mask->cells.erase(std::unique(mask->cells.begin(), mask->cells.end()), mask->cells.end());
        return {};
    }
    if (auto* circle = std::get_if<WorldCircle>(&shape)) {
        if (!finite(circle->centre) || !std::isfinite(circle->radius) || circle->radius <= 0)
            return error(InfluenceErrorCode::invalid_shape, "A circle needs a finite centre and positive radius.");
        const long double radius = static_cast<long double>(circle->radius) / geometry.spacing;
        if (!in_range(local(circle->centre, geometry)) || !std::isfinite(radius) ||
            radius > maximum_local_coordinate || radius <= 0)
            return error(InfluenceErrorCode::numerical_range, "Circle exceeds the supported local coordinate range.");
        canonical_zero(circle->centre);
        return {};
    }
    if (auto* rectangle = std::get_if<WorldRectangle>(&shape)) {
        if (!finite(rectangle->min) || !finite(rectangle->max) || rectangle->min.x >= rectangle->max.x ||
            rectangle->min.y >= rectangle->max.y)
            return error(InfluenceErrorCode::invalid_shape, "A rectangle needs finite ordered bounds and positive area.");
        if (!in_range(local(rectangle->min, geometry)) || !in_range(local(rectangle->max, geometry)))
            return error(InfluenceErrorCode::numerical_range, "Rectangle exceeds the supported local coordinate range.");
        canonical_zero(rectangle->min); canonical_zero(rectangle->max);
        return {};
    }
    auto& vertices = std::get<ConvexPolygon>(shape).vertices;
    if (vertices.size() > 1 && same(vertices.front(), vertices.back())) vertices.pop_back();
    if (vertices.size() < 3 || vertices.size() > influence_maximum_polygon_vertices)
        return error(InfluenceErrorCode::invalid_shape, "A convex polygon needs 3 to 64 distinct vertices.");
    std::vector<Point> points;
    points.reserve(vertices.size());
    for (auto& vertex : vertices) {
        if (!finite(vertex)) return error(InfluenceErrorCode::invalid_shape, "Polygon vertices must be finite.");
        canonical_zero(vertex);
        const auto point = local(vertex, geometry);
        if (!in_range(point)) return error(InfluenceErrorCode::numerical_range, "Polygon exceeds the supported local coordinate range.");
        points.push_back(point);
    }
    int orientation = 0;
    // Requiring every other vertex to lie strictly on the same side of each
    // edge excludes stars, repeated vertices, concavity and collinear edges.
    for (std::size_t i = 0; i < points.size(); ++i) {
        const auto a = points[i], b = points[(i + 1) % points.size()];
        for (std::size_t j = 0; j < points.size(); ++j) {
            if (j == i || j == (i + 1) % points.size()) continue;
            const auto c = points[j];
            const long double first = (b.x - a.x) * (c.y - a.y);
            const long double second = (b.y - a.y) * (c.x - a.x);
            const long double cross = first - second;
            if (std::abs(cross) <= roundoff(std::abs(first) + std::abs(second)))
                return error(InfluenceErrorCode::invalid_shape, "Polygon must be strictly convex and numerically nondegenerate.");
            const int sign = cross > 0 ? 1 : -1;
            if (orientation != 0 && orientation != sign)
                return error(InfluenceErrorCode::invalid_shape, "Polygon vertices must trace one convex boundary.");
            orientation = sign;
        }
    }
    if (orientation < 0) std::reverse(vertices.begin(), vertices.end());
    const auto first = std::min_element(vertices.begin(), vertices.end(), [](Vec2 a, Vec2 b) {
        return a.x != b.x ? a.x < b.x : a.y < b.y;
    });
    std::rotate(vertices.begin(), first, vertices.end());
    return {};
}

Prepared prepare(const InfluenceShape& shape, const GridGeometry& geometry) {
    Prepared result;
    if (const auto* circle = std::get_if<WorldCircle>(&shape)) {
        result.centre = local(circle->centre, geometry);
        result.radius = static_cast<long double>(circle->radius) / geometry.spacing;
        result.bounds = {result.centre.x - result.radius, result.centre.y - result.radius,
                         result.centre.x + result.radius, result.centre.y + result.radius};
    } else if (const auto* rectangle = std::get_if<WorldRectangle>(&shape)) {
        const auto lo = local(rectangle->min, geometry), hi = local(rectangle->max, geometry);
        result.bounds = {lo.x, lo.y, hi.x, hi.y};
    } else {
        const auto& polygon = std::get<ConvexPolygon>(shape);
        for (const auto vertex : polygon.vertices) result.polygon.push_back(local(vertex, geometry));
        const auto first = result.polygon.front();
        result.bounds = {first.x, first.y, first.x, first.y};
        for (const auto point : result.polygon) {
            result.bounds.min_x = std::min(result.bounds.min_x, point.x);
            result.bounds.min_y = std::min(result.bounds.min_y, point.y);
            result.bounds.max_x = std::max(result.bounds.max_x, point.x);
            result.bounds.max_y = std::max(result.bounds.max_y, point.y);
        }
        for (std::size_t edge = 0; edge < result.polygon.size(); ++edge) {
            const auto a = result.polygon[edge], b = result.polygon[(edge + 1) % result.polygon.size()];
            const long double length = std::hypot(b.x - a.x, b.y - a.y);
            const Point normal{-(b.y - a.y) / length, (b.x - a.x) / length};
            AxisInterval interval{normal, dot(normal, first), dot(normal, first)};
            for (const auto point : result.polygon) {
                const auto projection = dot(normal, point);
                interval.min = std::min(interval.min, projection);
                interval.max = std::max(interval.max, projection);
            }
            result.axes.push_back(interval);
        }
    }
    const auto& b = result.bounds;
    result.margin = roundoff(std::max({std::abs(b.min_x), std::abs(b.min_y), std::abs(b.max_x), std::abs(b.max_y)}));
    return result;
}

bool covers(const InfluenceShape& shape, const Prepared& prepared, std::size_t x, std::size_t y,
            RasterPolicy policy) {
    const long double cx = static_cast<long double>(x) + 0.5L, cy = static_cast<long double>(y) + 0.5L;
    const long double half = policy == RasterPolicy::conservative_intersection ? 0.5L : 0;
    const auto& bounds = prepared.bounds;
    const long double margin = prepared.margin;
    if (cx + half < bounds.min_x - margin || cx - half > bounds.max_x + margin ||
        cy + half < bounds.min_y - margin || cy - half > bounds.max_y + margin) return false;
    if (std::holds_alternative<WorldRectangle>(shape)) return true;
    if (std::holds_alternative<WorldCircle>(shape)) {
        const long double dx = std::max(0.0L, std::abs(cx - prepared.centre.x) - half);
        const long double dy = std::max(0.0L, std::abs(cy - prepared.centre.y) - half);
        return std::hypot(dx, dy) <= prepared.radius + margin;
    }
    for (const auto& axis : prepared.axes) {
        const long double centre = dot(axis.normal, {cx, cy});
        const long double extent = half * (std::abs(axis.normal.x) + std::abs(axis.normal.y));
        if (centre + extent < axis.min - margin || centre - extent > axis.max + margin) return false;
    }
    return true;
}

std::vector<CellIndex> raster(const GridGeometry& geometry, const InfluenceShape& shape, RasterPolicy policy) {
    if (const auto* mask = std::get_if<CellMask>(&shape)) return mask->cells;
    const auto prepared = prepare(shape, geometry);
    const auto bounded = [](long double value, std::size_t limit) {
        return static_cast<std::size_t>(std::clamp(value, 0.0L, static_cast<long double>(limit)));
    };
    // Extra cells are cheap candidates. The analytic test decides actual coverage.
    const auto min_x = bounded(std::floor(prepared.bounds.min_x - prepared.margin) - 1, geometry.width);
    const auto min_y = bounded(std::floor(prepared.bounds.min_y - prepared.margin) - 1, geometry.height);
    const auto max_x = bounded(std::floor(prepared.bounds.max_x + prepared.margin) + 2, geometry.width);
    const auto max_y = bounded(std::floor(prepared.bounds.max_y + prepared.margin) + 2, geometry.height);
    std::vector<CellIndex> cells;
    for (std::size_t y = min_y; y < max_y; ++y)
        for (std::size_t x = min_x; x < max_x; ++x)
            if (covers(shape, prepared, x, y, policy)) cells.push_back(y * geometry.width + x);
    return cells;
}

InfluenceError validate_snapshot(const InfluenceSnapshot& snapshot) {
    if (auto issue = geometry_error(snapshot.geometry)) return issue;
    const auto count = snapshot.geometry.width * snapshot.geometry.height;
    if (snapshot.blocked.size() != count || snapshot.slowness.size() != count ||
        snapshot.directional.size() != count || snapshot.guidance.size() != count ||
        snapshot.tile_side == 0 || snapshot.tile_side > influence_maximum_cells)
        return error(InfluenceErrorCode::invalid_base, "Snapshot arrays or tile size do not match the bounded geometry.");
    for (CellIndex cell = 0; cell < count; ++cell) {
        const double scalar = snapshot.slowness[cell];
        if (snapshot.blocked[cell] > 1 || !std::isfinite(scalar) || scalar <= 0)
            return error(InfluenceErrorCode::invalid_base, "Every base cell needs valid occupancy and positive scalar slowness.", cell);
        if (!representable_positive(static_cast<long double>(scalar) * snapshot.geometry.spacing))
            return error(InfluenceErrorCode::numerical_range, "Scalar h*slowness is not representable.", cell);
        for (const auto value : snapshot.directional[cell])
            if (!std::isfinite(value) || value < 0)
                return error(InfluenceErrorCode::invalid_penalty, "Directional penalties must be finite and nonnegative.", cell);
        const auto guidance = snapshot.guidance[cell];
        if (!finite(guidance) || std::hypot(static_cast<long double>(guidance.x),
                                          static_cast<long double>(guidance.y)) >= 1)
            return error(InfluenceErrorCode::invalid_guidance, "Composed guidance must have finite norm strictly below one.", cell);
    }
    // Validate even hidden geometric transitions: removing a hard influence may
    // expose them later. This does not claim the guidance-transformed cost fits.
    for (CellIndex cell = 0; cell < count; ++cell) {
        for (std::size_t d = 0; d < direction_count; ++d) {
            const auto next = neighbor(snapshot.geometry, cell, static_cast<Direction>(d));
            if (!next) continue;
            const double length = snapshot.geometry.spacing * (d % 2 ? std::sqrt(2.0) : 1.0);
            const long double unit_cost = static_cast<long double>(std::midpoint(snapshot.slowness[cell], snapshot.slowness[*next])) +
                                          snapshot.directional[cell][d];
            if (!std::isfinite(length) || !representable_positive(length * unit_cost))
                return error(InfluenceErrorCode::numerical_range, "Scalar plus outgoing directional edge cost is not representable.", cell);
        }
    }
    return {};
}

bool same_shape(const InfluenceShape& first, const InfluenceShape& second) {
    if (first.index() != second.index()) return false;
    if (const auto* a = std::get_if<WorldCircle>(&first)) {
        const auto& b = std::get<WorldCircle>(second);
        return same(a->centre, b.centre) && a->radius == b.radius;
    }
    if (const auto* a = std::get_if<WorldRectangle>(&first)) {
        const auto& b = std::get<WorldRectangle>(second);
        return same(a->min, b.min) && same(a->max, b.max);
    }
    if (const auto* a = std::get_if<CellMask>(&first)) return a->cells == std::get<CellMask>(second).cells;
    const auto& a = std::get<ConvexPolygon>(first).vertices;
    const auto& b = std::get<ConvexPolygon>(second).vertices;
    return a.size() == b.size() && std::equal(a.begin(), a.end(), b.begin(), [](Vec2 x, Vec2 y) { return same(x, y); });
}
bool same_influence(const Influence& a, const Influence& b) {
    return a.hard == b.hard && a.delta_slowness == b.delta_slowness && a.delta_directional == b.delta_directional &&
           same(a.delta_guidance, b.delta_guidance) && same_shape(a.shape, b.shape);
}
InfluenceError canonicalize(Influence& influence, const GridGeometry& geometry) {
    if (auto issue = canonicalize(influence.shape, geometry)) return issue;
    if (!std::isfinite(influence.delta_slowness) || influence.delta_slowness < 0)
        return error(InfluenceErrorCode::invalid_penalty, "Scalar influence must be finite nonnegative seconds/metre.");
    canonical_zero(influence.delta_slowness);
    for (auto& penalty : influence.delta_directional) {
        if (!std::isfinite(penalty) || penalty < 0)
            return error(InfluenceErrorCode::invalid_penalty, "Directional influence must be finite nonnegative seconds/metre.");
        canonical_zero(penalty);
    }
    if (!finite(influence.delta_guidance))
        return error(InfluenceErrorCode::invalid_guidance, "Guidance influence components must be finite.");
    canonical_zero(influence.delta_guidance);
    return {};
}
bool same_cell(const InfluenceSnapshot& a, const InfluenceSnapshot& b, CellIndex cell) {
    return a.blocked[cell] == b.blocked[cell] && a.slowness[cell] == b.slowness[cell] &&
        a.directional[cell] == b.directional[cell] && same(a.guidance[cell], b.guidance[cell]);
}
} // namespace

RasterResult rasterize_region(const GridGeometry& geometry, const InfluenceShape& shape, RasterPolicy policy) {
    if (auto issue = geometry_error(geometry)) return {{}, std::move(issue)};
    if (policy != RasterPolicy::cell_centres && policy != RasterPolicy::conservative_intersection)
        return {{}, error(InfluenceErrorCode::invalid_shape, "Unknown raster policy.")};
    if (auto issue = shape_size_error(shape)) return {{}, std::move(issue)};
    auto canonical = shape;
    if (auto issue = canonicalize(canonical, geometry)) return {{}, std::move(issue)};
    return {raster(geometry, canonical, policy), {}};
}

InfluenceComposer::InfluenceComposer(std::shared_ptr<const InfluenceSnapshot> base) noexcept
    : base_(std::move(base)), current_(base_) {}

InfluenceComposerBuildResult InfluenceComposer::create(InfluenceSnapshot base, std::size_t tile_side) {
    if (auto issue = geometry_error(base.geometry)) return {nullptr, std::move(issue)};
    const auto count = base.geometry.width * base.geometry.height;
    if (base.directional.empty()) base.directional.resize(count);
    if (base.guidance.empty()) base.guidance.resize(count);
    base.tile_side = tile_side;
    if (auto issue = validate_snapshot(base)) return {nullptr, std::move(issue)};
    auto snapshot = std::make_shared<const InfluenceSnapshot>(std::move(base));
    return {std::unique_ptr<InfluenceComposer>(new InfluenceComposer(std::move(snapshot))), {}};
}

InfluenceEditResult InfluenceComposer::set(InfluenceId id, Influence influence) {
    const InfluenceEdit edit{id, std::move(influence)};
    return apply(std::span<const InfluenceEdit>(&edit, 1));
}
InfluenceEditResult InfluenceComposer::remove(InfluenceId id) {
    const InfluenceEdit edit{id, std::nullopt};
    return apply(std::span<const InfluenceEdit>(&edit, 1));
}
bool InfluenceComposer::contains(InfluenceId id) const noexcept {
    const auto found = std::lower_bound(influences_.begin(), influences_.end(), id,
        [](const Entry& entry, InfluenceId key) { return entry.id < key; });
    return found != influences_.end() && found->id == id;
}

InfluenceEditResult InfluenceComposer::apply(std::span<const InfluenceEdit> edits) {
    if (edits.empty()) { InfluenceEditResult result; result.status = InfluenceEditStatus::no_change; return result; }
    if (edits.size() > maximum_influences)
        return reject(error(InfluenceErrorCode::budget_exceeded, "An influence batch is limited to 4096 edits."));
    auto candidate = influences_;
    std::size_t mask_entries = 0;
    for (const auto& entry : candidate) mask_entries += mask_size(entry.influence.shape);
    for (const auto& edit : edits) {
        if (edit.id == 0) return reject(error(InfluenceErrorCode::invalid_id, "Influence ID zero is invalid."));
        const auto position = std::lower_bound(candidate.begin(), candidate.end(), edit.id,
            [](const Entry& entry, InfluenceId key) { return entry.id < key; });
        if (!edit.influence) {
            if (position == candidate.end() || position->id != edit.id)
                return reject(error(InfluenceErrorCode::not_found, "Removed influence does not exist at this batch step."));
            mask_entries -= mask_size(position->influence.shape);
            candidate.erase(position);
        } else {
            if (auto issue = shape_size_error(edit.influence->shape)) return reject(std::move(issue));
            auto influence = *edit.influence;
            if (auto issue = canonicalize(influence, base_->geometry)) return reject(std::move(issue));
            const bool replacing = position != candidate.end() && position->id == edit.id;
            const auto old_size = replacing ? mask_size(position->influence.shape) : 0;
            const auto new_size = mask_size(influence.shape);
            const auto retained = mask_entries - old_size;
            if (new_size > maximum_mask_entries - retained)
                return reject(error(InfluenceErrorCode::budget_exceeded, "Stored explicit masks exceed four million indices."));
            if (!replacing && candidate.size() == maximum_influences)
                return reject(error(InfluenceErrorCode::budget_exceeded, "At most 4096 simultaneous influences are supported."));
            mask_entries = retained + new_size;
            if (replacing) position->influence = std::move(influence);
            else candidate.insert(position, Entry{edit.id, std::move(influence)});
        }
    }
    if (candidate.size() == influences_.size() && std::equal(candidate.begin(), candidate.end(), influences_.begin(),
        [](const Entry& a, const Entry& b) { return a.id == b.id && same_influence(a.influence, b.influence); })) {
        InfluenceEditResult result; result.status = InfluenceEditStatus::no_change; return result;
    }
    if (current_->identity.revision == std::numeric_limits<std::uint64_t>::max())
        return reject(error(InfluenceErrorCode::revision_exhausted, "Domain revision cannot wrap."));
    InfluenceSnapshot composed = *base_;
    composed.identity.revision = current_->identity.revision + 1;
    for (const auto& entry : candidate) {
        const auto& influence = entry.influence;
        if (influence.hard)
            for (const auto cell : raster(composed.geometry, influence.shape, RasterPolicy::conservative_intersection))
                composed.blocked[cell] = 1;
        if (influence.delta_slowness == 0 && same(influence.delta_guidance, {}) &&
            std::all_of(influence.delta_directional.begin(), influence.delta_directional.end(), [](double value) { return value == 0; }))
            continue;
        for (const auto cell : raster(composed.geometry, influence.shape, RasterPolicy::cell_centres)) {
            composed.slowness[cell] += influence.delta_slowness;
            for (std::size_t direction = 0; direction < direction_count; ++direction)
                composed.directional[cell][direction] += influence.delta_directional[direction];
            auto& guidance = composed.guidance[cell];
            guidance.x += influence.delta_guidance.x;
            guidance.y += influence.delta_guidance.y;
            if (!std::isfinite(composed.slowness[cell]) || !finite(guidance) ||
                std::any_of(composed.directional[cell].begin(), composed.directional[cell].end(),
                    [](double value) { return !std::isfinite(value); }))
                return reject(error(InfluenceErrorCode::numerical_range, "An ordered channel sum exceeded the finite range.", cell));
        }
    }
    if (auto issue = validate_snapshot(composed)) return reject(std::move(issue));
    InfluenceEditResult result;
    result.status = InfluenceEditStatus::applied;
    const auto width = composed.geometry.width, height = composed.geometry.height;
    const auto tile = composed.tile_side, tile_columns = 1 + (width - 1) / tile;
    const auto tile_count = tile_columns * (1 + (height - 1) / tile);
    std::vector<std::uint8_t> changed_tile_flags(tile_count), dirty_tile_flags(tile_count);
    const auto tile_id = [=](std::size_t x, std::size_t y) { return (y / tile) * tile_columns + x / tile; };
    for (CellIndex cell = 0; cell < composed.blocked.size(); ++cell) {
        if (same_cell(*current_, composed, cell)) continue;
        result.changed_cells.push_back(cell);
        const auto x = cell % width, y = cell / width;
        changed_tile_flags[tile_id(x, y)] = 1;
        for (std::size_t yy = y == 0 ? 0 : y - 1; yy <= std::min(height - 1, y + 1); ++yy)
            for (std::size_t xx = x == 0 ? 0 : x - 1; xx <= std::min(width - 1, x + 1); ++xx)
                dirty_tile_flags[tile_id(xx, yy)] = 1;
    }
    for (std::size_t id = 0; id < tile_count; ++id) {
        if (changed_tile_flags[id]) result.changed_tiles.push_back(id);
        if (dirty_tile_flags[id]) result.dirty_tiles.push_back(id);
    }
    auto next = std::make_shared<const InfluenceSnapshot>(std::move(composed));
    // All allocation and validation finished: both swaps are nonthrowing.
    influences_.swap(candidate);
    current_.swap(next);
    return result;
}

GridBuildResult make_grid_from_influences(const InfluenceSnapshot& snapshot) {
    if (auto issue = validate_snapshot(snapshot)) {
        const auto code = issue.code == InfluenceErrorCode::numerical_range ? ErrorCode::numerical_overflow :
            issue.code == InfluenceErrorCode::invalid_guidance ? ErrorCode::invalid_guidance : ErrorCode::invalid_slowness;
        return {{}, {code, issue.cell, std::move(issue.message)}};
    }
    auto built = make_grid_from_slowness(snapshot.geometry, snapshot.identity, snapshot.blocked, snapshot.slowness);
    if (!built.ok()) return {{}, std::move(built.error)};
    for (CellIndex cell = 0; cell < built.grid.edges.size(); ++cell) {
        for (std::size_t d = 0; d < direction_count; ++d) {
            if ((built.grid.edges[cell].present & direction_bit(static_cast<Direction>(d))) == 0) continue;
            const double length = snapshot.geometry.spacing * (d % 2 ? std::sqrt(2.0) : 1.0);
            const long double cost = static_cast<long double>(built.grid.edges[cell].cost[d]) +
                static_cast<long double>(length) * snapshot.directional[cell][d];
            if (!representable_positive(cost))
                return {{}, {ErrorCode::numerical_overflow, cell, "Outgoing influence edge is outside the positive finite range."}};
            built.grid.edges[cell].cost[d] = static_cast<double>(cost);
        }
    }
    if (std::all_of(snapshot.guidance.begin(), snapshot.guidance.end(), [](Vec2 value) { return value.x == 0 && value.y == 0; }))
        return built;
    auto guided = make_grid_with_guidance(built.grid, snapshot.identity, snapshot.guidance);
    if (!guided.ok()) return {{}, std::move(guided.error)};
    return guided;
}

} // namespace flow_navigation
