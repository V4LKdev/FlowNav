#pragma once

#include <flow_navigation/continuum_field.hpp>

namespace flow_navigation::crowd {

struct AgentIdentity { std::uint64_t id = 0, generation = 0; };
enum class Intent { moving, parked };
struct AgentState {
    AgentIdentity identity{};
    continuum::Body actual{};
    // Parked means no requested locomotion, NOT absent. External displacement
    // may give parked bodies nonzero actual velocity. Feedback preserves it.
    Intent intent = Intent::moving;
};

struct Configuration {
    DomainIdentity domain{};
    continuum::World world;
    std::vector<continuum::Group> groups;
    continuum::Parameters parameters;
};

enum class Status {
    complete, invalid_configuration, invalid_agents, unavailable, stale,
    cancelled, expired_feedback, invalid_motion, generation_exhausted, solve_failed
};

namespace detail { struct Owner; struct Frame; struct Batch; struct Terrain; }
class Runtime;
struct RefreshResult;

// Owned immutable worker input: no borrowed entity/chunk spans or runtime access.
class RefreshInput {
public:
    [[nodiscard]] const Configuration& configuration() const noexcept { return *configuration_; }
    [[nodiscard]] std::span<const AgentState> agents() const noexcept;
    [[nodiscard]] std::uint64_t feedback_sequence() const noexcept;
private:
    friend class Runtime;
    friend RefreshResult build_refresh(const RefreshInput&, std::stop_token);
    std::shared_ptr<const detail::Owner> owner_;
    std::shared_ptr<const Configuration> configuration_;
    std::shared_ptr<const detail::Frame> frame_;
    std::uint64_t generation_ = 0;
    RefreshInput() = default;
};

struct RefreshResult {
    Status status = Status::unavailable;
    continuum::Error error;
    [[nodiscard]] bool ok() const noexcept { return status == Status::complete && snapshot_; }
    [[nodiscard]] const std::shared_ptr<const continuum::Snapshot>& snapshot() const noexcept { return snapshot_; }
private:
    friend class Runtime;
    friend RefreshResult build_refresh(const RefreshInput&, std::stop_token);
    std::optional<RefreshInput> input_;
    std::shared_ptr<const continuum::Snapshot> snapshot_;
    std::shared_ptr<const detail::Batch> batch_;
};

// One synchronous all-group kernel call. Cancellation is checked before and
// after that call. It does not interrupt the kernel. No scheduler/thread is owned.
[[nodiscard]] RefreshResult build_refresh(const RefreshInput& input, std::stop_token stop = {});

class MotionFrame {
public:
    [[nodiscard]] const Configuration& configuration() const noexcept { return *configuration_; }
    [[nodiscard]] std::span<const AgentState> agents() const noexcept;
    [[nodiscard]] const std::shared_ptr<const continuum::Snapshot>& snapshot() const noexcept;
    [[nodiscard]] std::uint64_t feedback_sequence() const noexcept;
    [[nodiscard]] std::uint64_t field_feedback_sequence() const noexcept;
    // Raw field diagnostics remain visible for parked agents. Out-of-range
    // indices return unavailable/zero. Only preferred_velocity applies intent.
    [[nodiscard]] ContinuumFieldSample sample(std::size_t index) const noexcept;
    [[nodiscard]] Vec2 preferred_velocity(std::size_t index) const noexcept;
private:
    friend class Runtime;
    std::shared_ptr<const detail::Owner> owner_;
    std::shared_ptr<const Configuration> configuration_;
    std::shared_ptr<const detail::Frame> frame_;
    std::shared_ptr<const detail::Batch> batch_;
    MotionFrame() = default;
};

// Single owner thread only. Pin immutable inputs/frames on the owner and pass
// copies to workers. Historical pins remain readable but cannot authorize commit.
// Allocation exceptions leave owner state unchanged. Caller IDs/generations must
// distinguish physical entity lifetimes, IDs are unique in each observed cohort.
class Runtime {
public:
    Runtime();
    Runtime(const Runtime&) = delete;
    Runtime& operator=(const Runtime&) = delete;
    // A successful configuration change revokes ALL prior work and clears the
    // cohort. Observe again afterward. Advance domain revision on terrain edits.
    // Rejection preserves old state. If the external world already changed,
    // cancel()/withdraw execution until a valid matching configuration is ready.
    [[nodiscard]] Status configure(Configuration configuration);
    // Authoritative full roster/actual feedback (including parked bodies).
    // This is also the explicit spawn/despawn/retarget/external-displacement path.
    // Invalid input changes nothing. Accepted observations revoke old motion work
    // but do not cancel compatible pending refreshes or an age-valid active batch.
    // If rejected input describes a REAL external change, cancel() before any
    // old worker can commit: the previous frame no longer describes reality.
    [[nodiscard]] Status observe(std::span<const AgentState> agents);
    [[nodiscard]] std::optional<RefreshInput> begin_refresh();
    // Latest refresh wins. Age is in successful observe/accept_motion frames,
    // NOT wall time. The bound also limits subsequent retention of this batch.
    // Rejected/cancelled/failed results never replace the active batch.
    [[nodiscard]] Status publish(const RefreshResult& result, std::uint64_t maximum_feedback_age);
    [[nodiscard]] bool cancel_refresh() noexcept;
    // Revokes pending work and active motion. Preserves configuration/cohort.
    void cancel() noexcept;
    [[nodiscard]] std::optional<MotionFrame> pin_motion() const noexcept;
    [[nodiscard]] bool is_current(const MotionFrame& frame) const noexcept;
    // For a host that integrates positions itself. Membership/order/identity,
    // radius/group/intent stay unchanged. Actual velocity must equal the average
    // accepted displacement/dt within represented arithmetic tolerance. External
    // movement systems can instead call observe with their measured velocity.
    // Checks CURRENT prepared occupied-square sweeps, but does NOT certify agent
    // separation, radius clearance, speed, acceleration, support or graph edges.
    // The caller must validate these before commit. Park/unpark using observe.
    [[nodiscard]] Status accept_motion(const MotionFrame& frame,
        std::span<const AgentState> accepted, double dt);
private:
    std::shared_ptr<const detail::Owner> owner_;
    std::shared_ptr<const Configuration> configuration_;
    std::shared_ptr<const detail::Frame> frame_;
    std::shared_ptr<const detail::Batch> batch_;
    std::shared_ptr<const detail::Terrain> terrain_;
    std::optional<RefreshInput> pending_;
    std::uint64_t next_frame_ = 0;
    std::uint64_t next_refresh_ = 0;
    std::uint64_t maximum_age_ = 0;
    [[nodiscard]] bool active_is_usable() const noexcept;
};

} // namespace flow_navigation::crowd
