#include <flow_navigation/formations.hpp>

#include <algorithm>
#include <cmath>

namespace flow_navigation::world {
namespace {
bool finite(Vec2 a) { return std::isfinite(a.x) && std::isfinite(a.y); }
template<class T> bool same(T a, T b) { return a.id == b.id && a.revision == b.revision; }
FormationResult failure(FormationError code, const char* message) { return {code, {}, message}; }
bool separated(Vec2 a, Vec2 b, Vec2 end_a, Vec2 end_b, double radius) {
    const long double px = static_cast<long double>(a.x) - b.x, py = static_cast<long double>(a.y) - b.y;
    const long double vx = (static_cast<long double>(end_a.x) - a.x) - (static_cast<long double>(end_b.x) - b.x);
    const long double vy = (static_cast<long double>(end_a.y) - a.y) - (static_cast<long double>(end_b.y) - b.y);
    const long double vv = vx * vx + vy * vy;
    const long double dot = px * vx + py * vy;
    if (!std::isfinite(px) || !std::isfinite(py) || !std::isfinite(vv) || !std::isfinite(dot)) return false;
    const long double t = vv == 0 ? 0 : std::clamp(-dot / vv, 0.0L, 1.0L);
    const long double distance = std::hypot(px + t * vx, py + t * vy);
    return std::isfinite(t) && std::isfinite(distance) && distance >= static_cast<long double>(radius);
}
}

FormationResult build_formation(const PreparedWorld& world, std::span<const FormationMember> members,
    FormationSpec spec, const FormationLayout* previous, std::span<const CellIndex> arrival_region) {
    const auto* layer = find_layer(world, spec.layer);
    if (!layer || members.empty() || members.size() > 256 || !finite(spec.anchor) || !finite(spec.forward)
        || !std::isfinite(spec.spacing) || spec.spacing <= 0
        || (spec.shape != FormationShape::line && spec.shape != FormationShape::column && spec.shape != FormationShape::wedge))
        return failure(FormationError::invalid_input, "Invalid formation input or group exceeds 256 members.");
    const double norm = std::hypot(spec.forward.x, spec.forward.y);
    if (!std::isfinite(norm) || norm == 0) return failure(FormationError::invalid_input, "Forward must have finite nonzero length.");
    spec.forward.x /= norm; spec.forward.y /= norm;
    auto layout = std::make_shared<FormationLayout>();
    layout->world = world.identity; layout->profile = world.profile.identity;
    layout->domain = layer->navigation.identity; layout->spec = spec;
    for (const auto member : members) {
        if (member.id == 0 || !std::isfinite(member.radius) || member.radius <= 0
            || member.radius > world.profile.radius_metres || member.radius > spec.spacing / 2)
            return failure(FormationError::invalid_input, "Member ID/radius/spacing does not match the prepared profile.");
        layout->slots.push_back({member, {}});
    }
    std::sort(layout->slots.begin(), layout->slots.end(), [](const auto& a, const auto& b) { return a.member.id < b.member.id; });
    for (std::size_t i = 1; i < layout->slots.size(); ++i)
        if (layout->slots[i - 1].member.id == layout->slots[i].member.id)
            return failure(FormationError::invalid_input, "Duplicate formation member ID.");
    if (previous && (!same(previous->world, world.identity) || !same(previous->profile, world.profile.identity)
        || !same(previous->domain, layer->navigation.identity) || previous->spec.layer != spec.layer
        || previous->slots.size() != layout->slots.size()))
        return failure(FormationError::incompatible_previous, "Previous formation belongs to another world/profile/layer/membership.");
    const Vec2 across{-spec.forward.y, spec.forward.x};
    for (std::size_t i = 0; i < layout->slots.size(); ++i) {
        auto& slot = layout->slots[i];
        if (previous && (previous->slots[i].member.id != slot.member.id || previous->slots[i].member.radius != slot.member.radius))
            return failure(FormationError::incompatible_previous, "Membership must remain stable during a shape transition.");
        double along = 0, lateral = 0;
        if (spec.shape == FormationShape::line)
            lateral = (static_cast<double>(i) - .5 * static_cast<double>(layout->slots.size() - 1)) * spec.spacing;
        else if (spec.shape == FormationShape::column) along = -static_cast<double>(i) * spec.spacing;
        else if (i != 0) {
            along = -static_cast<double>((i + 1) / 2) * spec.spacing;
            lateral = -along * (i % 2 ? -1 : 1);
        }
        slot.position = {spec.anchor.x + along * spec.forward.x + lateral * across.x,
            spec.anchor.y + along * spec.forward.y + lateral * across.y};
        const auto start = previous ? previous->slots[i].position : slot.position;
        if (!finite(slot.position) || !segment_is_clear(*layer, start, slot.position, layer->navigation.identity))
            return failure(FormationError::blocked_transition, "A slot or its direct transition touches blocked/outside prepared space.");
        const auto cell = world_to_cell(layer->navigation.geometry, slot.position);
        if (!arrival_region.empty() && (!cell || std::find(arrival_region.begin(), arrival_region.end(), *cell) == arrival_region.end()))
            return failure(FormationError::capacity, "The requested arrival region does not contain all separated slots.");
        for (std::size_t j = 0; j < i; ++j) {
            const auto other_start = previous ? previous->slots[j].position : layout->slots[j].position;
            if (!separated(start, other_start, slot.position, layout->slots[j].position, slot.member.radius + layout->slots[j].member.radius))
                return failure(FormationError::intersecting_transition, "Simultaneous direct slot transitions intersect.");
        }
    }
    return {FormationError::none, std::move(layout), {}};
}

FormationArrivalResult check_formation_arrivals(const FormationLayout& layout,
    std::span<const FormationPose> poses, double radius) {
    FormationArrivalResult result;
    if (poses.size() != layout.slots.size() || poses.empty() || poses.size() > 256 || !std::isfinite(radius) || radius < 0) return result;
    for (std::size_t i = 0; i < layout.slots.size(); ++i) {
        const auto& slot = layout.slots[i];
        if (!finite(slot.position) || slot.member.id == 0 || !std::isfinite(slot.member.radius) || slot.member.radius <= 0
            || (i && layout.slots[i - 1].member.id >= slot.member.id)) return result;
    }
    // Disjoint acceptance discs keep terminal capacity meaningful.
    for (std::size_t i = 0; i < layout.slots.size(); ++i) for (std::size_t j = 0; j < i; ++j)
        if (2 * radius >= std::hypot(layout.slots[i].position.x - layout.slots[j].position.x,
            layout.slots[i].position.y - layout.slots[j].position.y)) return result;
    std::vector<FormationPose> ordered(poses.begin(), poses.end());
    std::sort(ordered.begin(), ordered.end(), [](const auto& a, const auto& b) { return a.member < b.member; });
    result.arrived.resize(poses.size());
    result.all_arrived = true;
    for (std::size_t i = 0; i < ordered.size(); ++i) {
        if (!finite(ordered[i].position) || ordered[i].member != layout.slots[i].member.id) return {};
        for (std::size_t j = 0; j < i; ++j)
            if (!separated(ordered[i].position, ordered[j].position, ordered[i].position, ordered[j].position,
                layout.slots[i].member.radius + layout.slots[j].member.radius)) return {};
        result.arrived[i] = std::hypot(ordered[i].position.x - layout.slots[i].position.x,
            ordered[i].position.y - layout.slots[i].position.y) <= radius ? 1 : 0;
        result.all_arrived = result.all_arrived && result.arrived[i];
    }
    result.valid = true;
    return result;
}
} // namespace flow_navigation::world
