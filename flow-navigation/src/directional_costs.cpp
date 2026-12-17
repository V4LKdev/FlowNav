#include <flow_navigation/directional_costs.hpp>

#include <array>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

namespace flow_navigation {
namespace {
using Real = long double;
constexpr std::array<std::pair<int, int>, direction_count> offsets{{
    {1, 0}, {1, 1}, {0, 1}, {-1, 1}, {-1, 0}, {-1, -1}, {0, -1}, {1, -1}
}};

// A short error-free sum keeps the sign of 1-x*x-y*y at the unit boundary.
// Direct subtraction or hypot rounded to double can otherwise reject a valid
// vector, or accept a vector whose exact squared norm is just above one.
Real unit_gap(Vec2 vector) noexcept {
    if (!std::isfinite(vector.x) || !std::isfinite(vector.y)
        || std::abs(vector.x) >= 1.0 || std::abs(vector.y) >= 1.0) return 0.0L;
    const double xx = vector.x * vector.x;
    const double yy = vector.y * vector.y;
    const std::array<double, 4> terms{
        -xx, -std::fma(vector.x, vector.x, -xx),
        -yy, -std::fma(vector.y, vector.y, -yy)};
    std::array<double, 5> expansion{};
    expansion[0] = 1.0;
    std::size_t count = 1;
    for (const double term : terms) {
        std::array<double, 5> next{};
        std::size_t used = 0;
        double carry = term;
        for (std::size_t index = 0; index < count; ++index) {
            const double sum = carry + expansion[index];
            const double other = sum - carry;
            const double error = (carry - (sum - other)) + (expansion[index] - other);
            if (error != 0.0) next[used++] = error;
            carry = sum;
        }
        if (carry != 0.0 || used == 0) next[used++] = carry;
        expansion = next;
        count = used;
    }
    if (!(expansion[count - 1] > 0.0)) return 0.0L;
    Real gap = 0.0L;
    for (std::size_t index = 0; index < count; ++index) gap += expansion[index];
    return gap;
}

GridBuildResult failure(ValidationError error) {
    return {{}, std::move(error)};
}
GridBuildResult range_failure(CellIndex cell) {
    return failure({ErrorCode::numerical_overflow, cell,
        "Guided edge travel time is outside the finite positive double range."});
}

} // namespace

GridBuildResult make_grid_with_guidance(
    const DirectedGrid& base, DomainIdentity output_identity, std::span<const Vec2> guidance) {
    if (auto error = validate_grid(base)) return failure(std::move(error));
    if (guidance.size() != base.blocked.size()) {
        return failure({ErrorCode::array_size_mismatch, no_cell,
            "Guidance must contain one vector per base cell, including blockers."});
    }
    std::vector<Real> gaps(guidance.size());
    for (CellIndex cell = 0; cell < guidance.size(); ++cell) {
        gaps[cell] = unit_gap(guidance[cell]);
        if (!(gaps[cell] > 0.0L)) {
            return failure({ErrorCode::invalid_guidance, cell,
                "Every guidance vector must be finite with mathematical norm below one."});
        }
    }
    GridBuildResult result;
    result.grid = base;
    result.grid.identity = output_identity;
    for (CellIndex cell = 0; cell < base.edges.size(); ++cell) {
        for (std::size_t index = 0; index < direction_count; ++index) {
            const auto direction = static_cast<Direction>(index);
            if ((base.edges[cell].present & direction_bit(direction)) == 0) continue;
            const auto next = *neighbor(base.geometry, cell, direction);
            const Real gx = 0.5L * (static_cast<Real>(guidance[cell].x) + guidance[next].x);
            const Real gy = 0.5L * (static_cast<Real>(guidance[cell].y) + guidance[next].y);
            if (gx == 0.0L && gy == 0.0L) continue;
            const auto [dx, dy] = offsets[index];
            const Real length = std::hypot(static_cast<Real>(dx), static_cast<Real>(dy));
            const Real dot = gx * static_cast<Real>(dx) / length + gy * static_cast<Real>(dy) / length;
            // 1-|mean(a,b)|^2 = (gap(a)+gap(b))/2 + |a-b|^2/4.
            // Positive terms preserve near-unit progress without cancellation.
            const Real delta_x = static_cast<Real>(guidance[cell].x) - guidance[next].x;
            const Real delta_y = static_cast<Real>(guidance[cell].y) - guidance[next].y;
            const Real gap = 0.5L * (gaps[cell] + gaps[next])
                + 0.25L * (delta_x * delta_x + delta_y * delta_y);
            const Real root = std::sqrt(dot * dot + gap);
            const Real speed = dot >= 0.0L ? root + dot : gap / (root - dot);
            if (!(speed > 0.0L) || !std::isfinite(speed)) return range_failure(cell);
            const Real cost = static_cast<Real>(base.edges[cell].cost[index]) / speed;
            if (!(cost > 0.0L) || !std::isfinite(cost)
                || cost > std::numeric_limits<double>::max()) return range_failure(cell);
            const double represented = static_cast<double>(cost);
            if (!(represented > 0.0) || !std::isfinite(represented)) return range_failure(cell);
            result.grid.edges[cell].cost[index] = represented;
        }
    }
    return result;
}

} // namespace flow_navigation
