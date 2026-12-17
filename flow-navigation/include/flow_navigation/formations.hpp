#pragma once
#include <flow_navigation/prepared.hpp>

namespace flow_navigation::world {

enum class FormationShape { line, column, wedge };
struct FormationMember { std::uint64_t id = 0; double radius = 0; };
struct FormationSpec {
    FormationShape shape = FormationShape::line;
    LayerId layer = 0;
    Vec2 anchor{}, forward{1, 0};
    double spacing = 1;
};
struct FormationSlot { FormationMember member; Vec2 position; };
struct FormationLayout {
    WorldIdentity world{};
    ProfileIdentity profile{};
    DomainIdentity domain{};
    FormationSpec spec{};
    std::vector<FormationSlot> slots; // Stable ascending member ID, across shapes.
};
enum class FormationError { none, invalid_input, incompatible_previous, capacity, blocked_transition, intersecting_transition };
struct FormationResult {
    FormationError error = FormationError::invalid_input;
    std::shared_ptr<const FormationLayout> layout;
    std::string message;
    [[nodiscard]] bool ok() const noexcept { return error == FormationError::none && layout; }
};

// Finite template geometry, not an automatic tactical formation planner. At most
// 256 members. Spacing must accommodate every member. The world must already be
// prepared for at least their largest radius. A nonempty arrival region requires
// every physical slot centre to lie in one of those free cells. All slot discs
// remain separated, so a too-small region cannot silently overbook one position.
// With previous, validates all simultaneous straight slot transitions against
// terrain and other members. Membership, profile and layer must match. The host
// may propose intermediate layouts when a direct shape change is rejected.
[[nodiscard]] FormationResult build_formation(const PreparedWorld& world,
    std::span<const FormationMember> members, FormationSpec spec,
    const FormationLayout* previous = nullptr, std::span<const CellIndex> arrival_region = {});

struct FormationPose { std::uint64_t member = 0; Vec2 position{}; };
struct FormationArrivalResult {
    bool valid = false;
    bool all_arrived = false;
    std::vector<std::uint8_t> arrived; // Same stable order as layout.slots.
};
// Exact membership required, arbitrary input order. A member occupies only its
// assigned slot. Overlapping observed physical discs are rejected. Completion
// is a bounded distance check, not a move/teleport or terrain-motion certificate.
[[nodiscard]] FormationArrivalResult check_formation_arrivals(const FormationLayout& layout,
    std::span<const FormationPose> poses, double radius);

} // namespace flow_navigation::world
