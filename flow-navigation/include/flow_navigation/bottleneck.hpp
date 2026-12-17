#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace flow_navigation {

struct BottleneckIdentity { std::uint64_t id = 0, revision = 0; };
enum class PassageDirection : std::uint8_t { forward, reverse };
struct BottleneckConfig {
    BottleneckIdentity identity{}; // Unique across all surviving coordinators/tickets.
    std::size_t capacity = 1;
    std::size_t maximum_batch_grants = 8;
    std::size_t maximum_waiting = 16'384;
};
struct PassageTicket {
    BottleneckIdentity passage{};
    std::uint64_t request = 0;
    std::uint64_t generation = 0;
};
enum class BottleneckCode {
    requested, advanced, cancelled, released, must_exit,
    invalid_input, duplicate_id, queue_full, stale_ticket, not_active,
    clock_regression, generation_exhausted
};
struct PassageRequestResult {
    BottleneckCode code = BottleneckCode::invalid_input;
    std::optional<PassageTicket> ticket;
};
struct PassageAdvanceResult {
    BottleneckCode code = BottleneckCode::invalid_input;
    std::vector<PassageTicket> granted; // New admissions only, never automatic movement.
};
struct PassageEntry {
    PassageTicket ticket{};
    PassageDirection direction = PassageDirection::forward;
    double requested_at = 0;
    double admitted_at = 0; // Meaningful only in snapshot.active.
    bool exit_requested = false;
};
struct BottleneckSnapshot {
    BottleneckConfig config{};
    double logical_time = 0;
    std::optional<PassageDirection> active_direction;
    std::size_t batch_grants = 0; // Saturates at the configured quota.
    bool batch_closed = false;
    bool waiting_on_exit = false; // A diagnostic condition, not a deadlock diagnosis.
    double longest_wait_seconds = 0;
    double longest_occupancy_seconds = 0;
    std::vector<PassageEntry> waiting; // Global enqueue order for inspection.
    std::vector<PassageEntry> active; // Physical capacity held until observed_exit.
};
struct BottleneckBuildResult;

// Owner-thread admission utility for one authored single-lane passage. No agent
// movement, collision avoidance, lane-side prescription or passage discovery.
// FIFO within each direction. The first batch takes the oldest request overall.
// While the opposite direction waits, at most the batch quota can be granted,
// then the active batch drains and the opposite direction gets the next turn.
// Occupants never expire. Fairness requires admitted agents eventually to exit.
class Bottleneck {
public:
    [[nodiscard]] static BottleneckBuildResult create(BottleneckConfig config);
    Bottleneck(const Bottleneck&) = delete;
    Bottleneck& operator=(const Bottleneck&) = delete;
    Bottleneck(Bottleneck&&) = delete;
    Bottleneck& operator=(Bottleneck&&) = delete;

    // Finite nonnegative caller logical seconds, monotonically nondecreasing.
    // Rejected operations do not change time or queue state. IDs can be reused
    // after cancellation/exit. Every accepted request gets a fresh generation.
    [[nodiscard]] PassageRequestResult request(std::uint64_t id, PassageDirection direction, double now);
    [[nodiscard]] PassageAdvanceResult advance(double now);
    // Active cancellation records exit_requested and returns must_exit. It NEVER
    // frees capacity. The host observes actual exit before calling observed_exit.
    [[nodiscard]] BottleneckCode cancel(PassageTicket ticket, double now) noexcept;
    [[nodiscard]] BottleneckCode observed_exit(PassageTicket ticket, double now) noexcept;
    // An owned value copy for debug readers. It remains valid after later edits.
    [[nodiscard]] BottleneckSnapshot snapshot() const;

private:
    explicit Bottleneck(BottleneckConfig config);
    [[nodiscard]] BottleneckCode clock_error(double now) const noexcept;
    [[nodiscard]] bool same(PassageTicket a, PassageTicket b) const noexcept;
    [[nodiscard]] bool live_id(std::uint64_t id) const noexcept;
    BottleneckConfig config_{};
    std::deque<PassageEntry> queues_[2];
    std::vector<PassageEntry> active_;
    std::optional<std::size_t> batch_direction_;
    std::size_t batch_grants_ = 0;
    std::uint64_t generation_ = 0;
    double time_ = 0;
};
struct BottleneckBuildResult {
    std::unique_ptr<Bottleneck> coordinator;
    std::string error;
    [[nodiscard]] bool ok() const noexcept { return static_cast<bool>(coordinator); }
};

} // namespace flow_navigation
