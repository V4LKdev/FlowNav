#pragma once

#include <flow_navigation/prepared.hpp>
#include <flow_navigation/runtime.hpp>

namespace flow_navigation::world {

enum class TraversalStatus { pending, completed, failed };
enum class TraversalAcknowledgement { completed, not_pending, stale_world, stale_request, wrong_destination };

struct TraversalTicket {
    WorldIdentity world{};
    ProfileIdentity profile{};
    RequestTicket source_request{};
    DomainIdentity destination_domain{};
    TraversalLink link{};
};

struct TraversalStart;

// Owner-thread state for one external traversal (stairs, jump, lift, etc.). The
// library never moves an agent or guesses whether an external action finished.
// Keep the source request current until acknowledgement, then start the next
// layer's request. One operation cannot be reset, copied or reused for a new link.
class TraversalOperation {
public:
    TraversalOperation(const TraversalOperation&) = delete;
    TraversalOperation& operator=(const TraversalOperation&) = delete;
    [[nodiscard]] static TraversalStart begin(const PreparedWorld& world,
        const GraphRequestSlot& source, LayerId observed_layer, Vec2 observed_position);
    [[nodiscard]] TraversalStatus status() const noexcept { return status_; }
    [[nodiscard]] const TraversalTicket& ticket() const noexcept { return ticket_; }
    [[nodiscard]] const std::string& failure_reason() const noexcept { return failure_; }

    // Rechecks the original publication and world/profile/layer revisions. The
    // observed pose must be finite and in the destination's free target cell.
    // Height is recorded as observed. Physical ground contact is host-owned.
    [[nodiscard]] TraversalAcknowledgement acknowledge(const PreparedWorld& current_world,
        const GraphRequestSlot& source, LayerId observed_layer, GroundPoint observed_position) noexcept;
    [[nodiscard]] bool fail(std::string reason);
    [[nodiscard]] const std::optional<GroundPoint>& completed_position() const noexcept { return completed_position_; }

private:
    explicit TraversalOperation(TraversalTicket ticket) : ticket_(ticket) {}
    TraversalTicket ticket_{};
    TraversalStatus status_ = TraversalStatus::pending;
    std::string failure_;
    std::optional<GroundPoint> completed_position_;
};

struct TraversalStart {
    std::unique_ptr<TraversalOperation> operation;
    std::string error;
    [[nodiscard]] bool ok() const noexcept { return static_cast<bool>(operation); }
};

} // namespace flow_navigation::world
