#pragma once

#include <flow_navigation/flow_navigation.hpp>

namespace flow_navigation {

// Pure positive directed-edge adaptation of bounded directional guidance.
// Guidance is dimensionless: one finite vector with mathematical norm < 1 per
// base cell, including blocked cells. For each present edge, endpoint-mean G
// and unit edge direction e give s = e.G + sqrt((e.G)^2 + 1 - G.G), and the new
// routing time is base time / s. This does not set an agent's physical speed.
//
// The returned grid owns the same geometry, occupancy and original permissions,
// absent edge entries are unchanged. Only present times and output identity can
// change. All-zero guidance preserves every base array value. The caller owns
// revision advancement when effective routing inputs change.
//
// Error precedence: validate_grid(base) first, then guidance array shape, then
// vectors in cell order, then present-edge numeric range in cell/direction order.
// Base errors retain their original code/cell. Shape errors use
// array_size_mismatch/no_cell. Nonfinite or norm >= 1 uses invalid_guidance at
// its cell. Unrepresentable positive times use numerical_overflow at the source
// cell. Every failure returns an empty grid. Allocation exceptions propagate,
// the const base and guidance are never modified.
[[nodiscard]] GridBuildResult make_grid_with_guidance(
    const DirectedGrid& base, DomainIdentity output_identity, std::span<const Vec2> guidance);

} // namespace flow_navigation
