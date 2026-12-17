#pragma once

#include <flow_navigation/flow_navigation.hpp>

#include <memory>
#include <stop_token>
#include <type_traits>
#include <utility>

namespace flow_navigation {

struct FieldIdentity {
    std::uint64_t id = 0;
    std::uint64_t revision = 0;
};

enum class BoundaryKind { terminal, continuation };

// An offered remaining cost in seconds, not an immutable Dirichlet constraint.
// A cheaper route through another seed may replace this offer. A continuation
// identifies a host-owned handoff. Reaching it does not finish the whole request.
struct BoundarySeed {
    CellIndex cell = no_cell;
    double value = 0.0;
    std::uint64_t id = 0;
    BoundaryKind kind = BoundaryKind::terminal;
};

struct GraphFieldDefinition {
    FieldIdentity identity{};
    std::vector<BoundarySeed> boundaries;
};

enum class FieldBuildStatus { complete, invalid_input, numerical_overflow, cancelled, pending };
enum class FieldSampleStatus {
    guidance, arrived, boundary_reached, blocked, unreachable, outside, unavailable,
    stale_domain, stale_request, stale_field
};

struct BoundaryAction {
    std::uint64_t id = 0;
    BoundaryKind kind = BoundaryKind::terminal;
    CellIndex cell = no_cell;
};

struct FieldSample {
    FieldSampleStatus status = FieldSampleStatus::unavailable;
    CellIndex cell = no_cell;
    CellIndex successor = no_cell;
    double value = std::numeric_limits<double>::infinity();
    std::optional<BoundaryAction> boundary;
};

class GraphField;
class GraphBuildJob;
struct GraphFieldBuildResult;

// Request-independent, immutable payload. No input or request lifetime is borrowed.
// A shared_ptr<const GraphField> pins all spans. No displacement is certified by
// sample(): arbitrary positions select cells, whose policy connects CELL CENTRES.
class GraphField {
public:
    GraphField(const GraphField&) = delete;
    GraphField& operator=(const GraphField&) = delete;
    [[nodiscard]] const GridGeometry& geometry() const noexcept { return geometry_; }
    [[nodiscard]] DomainIdentity domain_identity() const noexcept { return domain_; }
    [[nodiscard]] FieldIdentity identity() const noexcept { return identity_; }
    [[nodiscard]] std::span<const BoundarySeed> boundaries() const noexcept { return boundaries_; }
    [[nodiscard]] std::span<const double> values() const noexcept { return values_; }
    [[nodiscard]] std::span<const CellIndex> successors() const noexcept { return successors_; }
    [[nodiscard]] std::span<const CellState> cell_states() const noexcept { return states_; }
    [[nodiscard]] const SolveDiagnostics& diagnostics() const noexcept { return diagnostics_; }
    [[nodiscard]] FieldSample sample(Vec2 position, DomainIdentity current_domain) const noexcept;

private:
    GraphField() = default;
    friend class GraphBuildJob;
    GridGeometry geometry_{};
    DomainIdentity domain_{};
    FieldIdentity identity_{};
    std::vector<BoundarySeed> boundaries_;
    std::vector<double> values_;
    std::vector<CellIndex> successors_;
    std::vector<CellState> states_;
    std::vector<std::size_t> selected_boundary_;
    SolveDiagnostics diagnostics_{};
};

struct GraphFieldBuildResult {
    FieldBuildStatus status = FieldBuildStatus::invalid_input;
    ValidationError error{};
    std::shared_ptr<const GraphField> field;
    SolveDiagnostics diagnostics{};
    [[nodiscard]] bool ok() const noexcept { return status == FieldBuildStatus::complete && field; }
};

// Caller-owned, move-only reverse solve. Creation validates input, canonicalizes
// owned boundary data, allocates arrays and seeds the heap OUTSIDE the work budget.
// The immutable grid is pinned until a terminal status. Aliases must not mutate it.
// No task/thread is created. The factory stop token remains active for this job.
class GraphBuildJob {
public:
    [[nodiscard]] static GraphBuildJob create(std::shared_ptr<const DirectedGrid> grid,
        GraphFieldDefinition definition, std::stop_token stop = {});
    GraphBuildJob(GraphBuildJob&&) noexcept;
    GraphBuildJob& operator=(GraphBuildJob&&) noexcept;
    GraphBuildJob(const GraphBuildJob&) = delete;
    GraphBuildJob& operator=(const GraphBuildJob&) = delete;
    ~GraphBuildJob();

    // Every queue pop consumes one unit, including stale entries. One live pop
    // examines at most eight incoming directions. Zero budget changes nothing,
    // including cancellation state. There is no wall-clock latency guarantee.
    // An exception discards/invalidates the job before propagating. Start a new
    // job after an exception instead of resuming a partially processed cell.
    [[nodiscard]] FieldBuildStatus advance(std::size_t maximum_queue_pops,
        std::stop_token stop = {});
    [[nodiscard]] FieldBuildStatus status() const noexcept;
    [[nodiscard]] std::size_t queue_pops() const noexcept;
    [[nodiscard]] SolveDiagnostics diagnostics() const noexcept;
    // Pending results expose counters only, never working arrays/policy. Completed
    // results cheaply share their immutable payload. Cancellation/failure discards
    // all working arrays. A moved-from job is safely invalid and cannot advance.
    [[nodiscard]] GraphFieldBuildResult result() const;

private:
    struct State;
    std::unique_ptr<State> state_;
    explicit GraphBuildJob(std::unique_ptr<State>) noexcept;
    void finish(FieldBuildStatus status, ValidationError error = {});
};

// Full reverse Dijkstra using ORIGINAL forward permissions/costs. Stable (value,
// cell) heap and strict improvement. Exact ties retain an existing boundary offer.
// Seeds must have finite nonnegative values and free in-range cells. Exact
// duplicates collapse. Conflicting offers at one cell are rejected in this API.
// A boundary ID may identify several cells of one aperture. Failed/cancelled
// builds expose no field. Cancellation is cooperative, with no worker creation.
// Allocation exceptions propagate. Neither input may mutate during the call.
// This drains GraphBuildJob using a call-local borrowed input pin. No job escapes
// the synchronous call and the completed field owns everything it needs.
[[nodiscard]] GraphFieldBuildResult build_graph_field(const DirectedGrid& grid,
    const GraphFieldDefinition& definition, std::stop_token stop = {});

// The caller advances identities whenever the corresponding meaning changes.
// Generation prevents an older completion from publishing after this slot begins
// another request, even if the caller accidentally repeats the other identities.
struct RequestTicket {
    RequestIdentity request{};
    DomainIdentity domain{};
    FieldIdentity field{};
    std::uint64_t generation = 0;
};

enum class RequestStatus { idle, pending, ready, failed, cancelled };
enum class PublicationStatus {
    published, stale_ticket, not_pending, null_field, domain_mismatch, field_mismatch
};
enum class BatchSampleStatus {
    complete, size_mismatch, stale_domain, stale_request, stale_field, unavailable
};

namespace runtime_detail {
template<class Identity> bool same_identity(Identity a, Identity b) noexcept {
    return a.id == b.id && a.revision == b.revision;
}
inline bool same_ticket(const RequestTicket& a, const RequestTicket& b) noexcept {
    return a.generation == b.generation && same_identity(a.request, b.request)
        && same_identity(a.domain, b.domain) && same_identity(a.field, b.field);
}
inline FieldSampleStatus binding_status(const RequestTicket& bound, const RequestTicket& current) noexcept {
    if (!same_identity(bound.domain, current.domain)) return FieldSampleStatus::stale_domain;
    if (!same_identity(bound.request, current.request) || bound.generation != current.generation)
        return FieldSampleStatus::stale_request;
    if (!same_identity(bound.field, current.field)) return FieldSampleStatus::stale_field;
    return FieldSampleStatus::guidance;
}
} // namespace runtime_detail

template<class Payload> class FieldRequestSlot;

// Cheap copyable worker snapshot. Payload supplies noexcept domain_identity(),
// identity(), and sample(Vec2,DomainIdentity). Its value-type sample has the common
// FieldSampleStatus .status plus any model-specific data, which batching preserves.
// No virtual interface or model conversion is introduced.
//
// Historical pins do not observe later owner cancellation. Workers capture a
// ticket. The owner must check is_current(ticket) before committing their output.
template<class Payload> class FieldBinding {
public:
    using Sample = decltype(std::declval<const Payload&>().sample(Vec2{}, DomainIdentity{}));
    static_assert(noexcept(std::declval<const Payload&>().sample(Vec2{}, DomainIdentity{})));
    static_assert(std::is_same_v<decltype(Sample{}.status), FieldSampleStatus>);
    static_assert(std::is_nothrow_default_constructible_v<Sample>
        && std::is_nothrow_move_constructible_v<Sample> && std::is_nothrow_move_assignable_v<Sample>);

    [[nodiscard]] const RequestTicket& ticket() const noexcept { return ticket_; }
    [[nodiscard]] const std::shared_ptr<const Payload>& payload() const noexcept { return field_; }
    [[nodiscard]] Sample sample(Vec2 position, const RequestTicket& current) const noexcept {
        if (!field_) return {};
        const auto status = runtime_detail::binding_status(ticket_, current);
        if (status != FieldSampleStatus::guidance) {
            Sample sample;
            sample.status = status;
            return sample;
        }
        return field_->sample(position, current.domain);
    }
    // No allocation. A size/binding error leaves EVERY output element untouched.
    // Per-position errors are written as individual sample statuses.
    [[nodiscard]] BatchSampleStatus sample_batch(std::span<const Vec2> positions,
        const RequestTicket& current, std::span<Sample> output) const noexcept {
        if (positions.size() != output.size()) return BatchSampleStatus::size_mismatch;
        if (!field_) return BatchSampleStatus::unavailable;
        switch (runtime_detail::binding_status(ticket_, current)) {
        case FieldSampleStatus::stale_domain: return BatchSampleStatus::stale_domain;
        case FieldSampleStatus::stale_request: return BatchSampleStatus::stale_request;
        case FieldSampleStatus::stale_field: return BatchSampleStatus::stale_field;
        case FieldSampleStatus::guidance: break;
        default: return BatchSampleStatus::unavailable;
        }
        for (std::size_t i = 0; i < positions.size(); ++i)
            output[i] = field_->sample(positions[i], current.domain);
        return BatchSampleStatus::complete;
    }
private:
    friend class FieldRequestSlot<Payload>;
    FieldBinding(RequestTicket ticket, std::shared_ptr<const Payload> field) noexcept
        : ticket_(ticket), field_(std::move(field)) {}
    RequestTicket ticket_{};
    std::shared_ptr<const Payload> field_;
};

// Single-owner-thread state, not a scheduler, registry or concurrent container.
// Pin on the owner thread, then pass copies to readers. Never access this slot
// concurrently with its mutation. Request identities must be unique across all
// surviving slots/tickets/pins/workers. Recreating a slot resets its local
// generation: advance the external request revision before reusing its ID.
// Tickets belong to the slot lifetime which issued them. Publication validates
// the whole candidate first. Rejected publication changes nothing.
template<class Payload> class FieldRequestSlot {
public:
    static_assert(noexcept(std::declval<const Payload&>().domain_identity())
        && noexcept(std::declval<const Payload&>().identity()));
    static_assert(std::is_same_v<decltype(std::declval<const Payload&>().domain_identity()), DomainIdentity>
        && std::is_same_v<decltype(std::declval<const Payload&>().identity()), FieldIdentity>);
    FieldRequestSlot() = default;
    FieldRequestSlot(const FieldRequestSlot&) = delete;
    FieldRequestSlot& operator=(const FieldRequestSlot&) = delete;
    [[nodiscard]] RequestStatus status() const noexcept { return status_; }
    // Generation exhaustion leaves the slot unchanged. A new request releases
    // the old publication and becomes pending. Existing reader pins survive.
    [[nodiscard]] std::optional<RequestTicket> begin(
        RequestIdentity request, DomainIdentity domain, FieldIdentity field) noexcept {
        if (ticket_.generation == std::numeric_limits<std::uint64_t>::max()) return std::nullopt;
        ticket_ = {request, domain, field, ticket_.generation + 1};
        field_.reset();
        status_ = RequestStatus::pending;
        return ticket_;
    }
    [[nodiscard]] bool cancel(const RequestTicket& ticket) noexcept {
        if (!runtime_detail::same_ticket(ticket_, ticket)
            || (status_ != RequestStatus::pending && status_ != RequestStatus::ready)) return false;
        field_.reset();
        status_ = RequestStatus::cancelled;
        return true;
    }
    [[nodiscard]] bool fail(const RequestTicket& ticket) noexcept {
        if (!runtime_detail::same_ticket(ticket_, ticket) || status_ != RequestStatus::pending) return false;
        status_ = RequestStatus::failed;
        return true;
    }
    [[nodiscard]] PublicationStatus publish(
        const RequestTicket& ticket, std::shared_ptr<const Payload> field) noexcept {
        if (!runtime_detail::same_ticket(ticket_, ticket)) return PublicationStatus::stale_ticket;
        if (status_ != RequestStatus::pending) return PublicationStatus::not_pending;
        if (!field) return PublicationStatus::null_field;
        if (!runtime_detail::same_identity(field->domain_identity(), ticket.domain)) return PublicationStatus::domain_mismatch;
        if (!runtime_detail::same_identity(field->identity(), ticket.field)) return PublicationStatus::field_mismatch;
        field_ = std::move(field);
        status_ = RequestStatus::ready;
        return PublicationStatus::published;
    }
    [[nodiscard]] std::optional<FieldBinding<Payload>> pin() const noexcept {
        if (status_ != RequestStatus::ready || !field_) return std::nullopt;
        return FieldBinding<Payload>{ticket_, field_};
    }
    [[nodiscard]] bool is_current(const RequestTicket& ticket) const noexcept {
        return status_ == RequestStatus::ready && runtime_detail::same_ticket(ticket_, ticket);
    }
private:
    RequestStatus status_ = RequestStatus::idle;
    RequestTicket ticket_{};
    std::shared_ptr<const Payload> field_;
};

using GraphFieldBinding = FieldBinding<GraphField>;
using GraphRequestSlot = FieldRequestSlot<GraphField>;

} // namespace flow_navigation
