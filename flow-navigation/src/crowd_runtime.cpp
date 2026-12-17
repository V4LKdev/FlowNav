#include <flow_navigation/crowd_runtime.hpp>
#include <flow_navigation/prepared.hpp>
#include "profiling.hpp"

#include <algorithm>
#include <cmath>

namespace flow_navigation::crowd {
namespace detail {
struct Owner {};
struct Terrain { world::GroundLayer layer; };
struct Frame { std::uint64_t sequence = 0; std::vector<AgentState> agents; };
struct Batch {
    std::shared_ptr<const continuum::Snapshot> snapshot;
    std::vector<std::shared_ptr<const ContinuumField>> fields;
    std::uint64_t feedback_sequence = 0;
};
} // namespace detail
namespace {
bool finite(Vec2 value) { return std::isfinite(value.x) && std::isfinite(value.y); }
bool positive(double value) { return std::isfinite(value) && value > 0; }
bool nonnegative(double value) { return std::isfinite(value) && value >= 0; }
bool same(AgentIdentity a, AgentIdentity b) { return a.id == b.id && a.generation == b.generation; }

const continuum::Group* group(const Configuration& configuration, std::uint32_t id) {
    const auto it = std::lower_bound(configuration.groups.begin(), configuration.groups.end(), id,
        [](const auto& value, auto key) { return value.id < key; });
    return it != configuration.groups.end() && it->id == id ? &*it : nullptr;
}

// Mirrors the public kernel's INPUT contract only. No solve or hidden empty-crowd
// build is performed during owner configuration. build_refresh remains the
// authoritative numerical validator, and its failure cannot replace a batch.
bool valid_configuration(Configuration& c) {
    if (validate_geometry(c.world.geometry)) return false;
    const auto count = c.world.geometry.width * c.world.geometry.height;
    if (c.world.blocked.size() != count || (!c.world.height.empty() && c.world.height.size() != count)
        || (!c.world.discomfort.empty() && c.world.discomfort.size() != count)) return false;
    for (std::size_t i = 0; i < count; ++i)
        if (c.world.blocked[i] > 1 || (!c.world.height.empty() && !std::isfinite(c.world.height[i]))
            || (!c.world.discomfort.empty() && !nonnegative(c.world.discomfort[i]))) return false;
    const auto& p = c.parameters;
    if (!nonnegative(p.alpha) || !nonnegative(p.beta) || !nonnegative(p.gamma)
        || (p.alpha == 0 && p.beta == 0) || !positive(p.density_exponent)
        || !nonnegative(p.density_min) || !positive(p.density_max) || p.density_max <= p.density_min
        || !std::isfinite(p.slope_min) || !std::isfinite(p.slope_max) || p.slope_max <= p.slope_min
        || !positive(p.uphill_speed_fraction) || p.uphill_speed_fraction > 1
        || p.density_min < std::pow(0.5, p.density_exponent)
        || (p.feedback != continuum::FeedbackMode::none && p.feedback != continuum::FeedbackMode::scalar_density
            && p.feedback != continuum::FeedbackMode::directional_velocity)) return false;
    if (c.groups.empty()) return false;
    std::sort(c.groups.begin(), c.groups.end(), [](const auto& a, const auto& b) { return a.id < b.id; });
    for (std::size_t i = 0; i < c.groups.size(); ++i) {
        auto& value = c.groups[i];
        if (!positive(value.free_speed) || value.goals.empty() || (i && c.groups[i - 1].id == value.id)) return false;
        for (auto cell : value.goals) if (cell >= count || c.world.blocked[cell]) return false;
        std::sort(value.goals.begin(), value.goals.end());
        value.goals.erase(std::unique(value.goals.begin(), value.goals.end()), value.goals.end());
    }
    return true;
}

bool valid_agent(const Configuration& c, const AgentState& agent) {
    const auto cell = world_to_cell(c.world.geometry, agent.actual.position);
    return cell && !c.world.blocked[*cell] && finite(agent.actual.velocity)
        && positive(agent.actual.radius) && group(c, agent.actual.group)
        && (agent.intent == Intent::moving || agent.intent == Intent::parked);
}
bool valid_agents(const Configuration& c, std::span<const AgentState> agents) {
    std::vector<std::uint64_t> ids;
    ids.reserve(agents.size());
    for (const auto& agent : agents) {
        if (!valid_agent(c, agent)) return false;
        ids.push_back(agent.identity.id);
    }
    std::sort(ids.begin(), ids.end());
    return std::adjacent_find(ids.begin(), ids.end()) == ids.end();
}

bool average_component(double from, double to, double velocity, double dt) {
    const long double expected = (static_cast<long double>(to) - from) / dt;
    if (!std::isfinite(expected) || std::abs(expected) > std::numeric_limits<double>::max()) return false;
    // These are already-represented accepted positions. A large world origin
    // must not excuse a fictitious nonzero velocity for an unchanged position.
    const long double scale = std::max(std::abs(expected), std::abs(static_cast<long double>(velocity)));
    const long double tolerance = 8 * std::numeric_limits<double>::epsilon() * scale
        + std::numeric_limits<double>::denorm_min();
    return std::abs(expected - velocity) <= tolerance;
}
} // namespace

std::span<const AgentState> RefreshInput::agents() const noexcept { return frame_->agents; }
std::uint64_t RefreshInput::feedback_sequence() const noexcept { return frame_->sequence; }

RefreshResult build_refresh(const RefreshInput& input, std::stop_token stop) {
    FLOW_PROFILE_SCOPE("crowd refresh");
    RefreshResult result;
    if (!input.owner_ || !input.configuration_ || !input.frame_) return result;
    result.input_ = input;
    if (stop.stop_requested()) { result.status = Status::cancelled; return result; }
    std::vector<continuum::Body> bodies;
    bodies.reserve(input.frame_->agents.size());
    for (const auto& agent : input.frame_->agents) bodies.push_back(agent.actual);
    const auto& c = *input.configuration_;
    auto built = continuum::build_fields(c.world, bodies, c.groups, c.parameters);
    if (stop.stop_requested()) { result.status = Status::cancelled; return result; }
    if (!built.ok()) { result.status = Status::solve_failed; result.error = std::move(built.error); return result; }
    FLOW_PROFILE_SCOPE("wrap coherent fields");
    auto batch = std::make_shared<detail::Batch>();
    batch->snapshot = std::make_shared<const continuum::Snapshot>(std::move(built.snapshot));
    batch->feedback_sequence = input.frame_->sequence;
    batch->fields.reserve(c.groups.size());
    for (const auto& value : c.groups) {
        auto wrapped = make_continuum_field(batch->snapshot, value.id, c.domain, {value.id, input.generation_});
        if (!wrapped.ok()) {
            result.status = Status::solve_failed;
            result.error = std::move(wrapped.error);
            return result;
        }
        batch->fields.push_back(std::move(wrapped.field));
    }
    if (stop.stop_requested()) { result.status = Status::cancelled; return result; }
    result.snapshot_ = batch->snapshot;
    result.batch_ = std::move(batch);
    result.status = Status::complete;
    return result;
}

std::span<const AgentState> MotionFrame::agents() const noexcept { return frame_->agents; }
const std::shared_ptr<const continuum::Snapshot>& MotionFrame::snapshot() const noexcept { return batch_->snapshot; }
std::uint64_t MotionFrame::feedback_sequence() const noexcept { return frame_->sequence; }
std::uint64_t MotionFrame::field_feedback_sequence() const noexcept { return batch_->feedback_sequence; }
ContinuumFieldSample MotionFrame::sample(std::size_t index) const noexcept {
    if (index >= frame_->agents.size()) return {};
    const auto& agent = frame_->agents[index];
    const auto it = std::lower_bound(batch_->fields.begin(), batch_->fields.end(), agent.actual.group,
        [](const auto& field, auto id) { return field->group() < id; });
    if (it == batch_->fields.end() || (*it)->group() != agent.actual.group) return {};
    return (*it)->sample(agent.actual.position, configuration_->domain);
}
Vec2 MotionFrame::preferred_velocity(std::size_t index) const noexcept {
    if (index >= frame_->agents.size() || frame_->agents[index].intent == Intent::parked) return {};
    return sample(index).velocity;
}

Runtime::Runtime() : owner_(std::make_shared<const detail::Owner>()) {}
Status Runtime::configure(Configuration configuration) {
    if (!valid_configuration(configuration)) return Status::invalid_configuration;
    auto candidate = std::make_shared<const Configuration>(std::move(configuration));
    auto terrain = std::make_shared<detail::Terrain>();
    terrain->layer.navigation.geometry = candidate->world.geometry;
    terrain->layer.navigation.identity = candidate->domain;
    terrain->layer.navigation.blocked = candidate->world.blocked;
    configuration_ = std::move(candidate);
    terrain_ = std::move(terrain);
    frame_.reset();
    cancel();
    return Status::complete;
}
Status Runtime::observe(std::span<const AgentState> agents) {
    FLOW_PROFILE_SCOPE("runtime observe roster");
    if (!configuration_) return Status::unavailable;
    if (!valid_agents(*configuration_, agents)) return Status::invalid_agents;
    if (next_frame_ == std::numeric_limits<std::uint64_t>::max()) return Status::generation_exhausted;
    auto next = std::make_shared<detail::Frame>();
    next->sequence = next_frame_ + 1;
    next->agents.assign(agents.begin(), agents.end());
    frame_ = std::move(next);
    ++next_frame_;
    return Status::complete;
}
std::optional<RefreshInput> Runtime::begin_refresh() {
    if (!configuration_ || !frame_ || next_refresh_ == std::numeric_limits<std::uint64_t>::max()) return std::nullopt;
    RefreshInput input;
    input.owner_ = owner_;
    input.configuration_ = configuration_;
    input.frame_ = frame_;
    input.generation_ = ++next_refresh_;
    pending_ = input;
    return input;
}
Status Runtime::publish(const RefreshResult& result, std::uint64_t maximum_feedback_age) {
    FLOW_PROFILE_SCOPE("runtime publication");
    if (!result.input_ || !pending_ || result.input_->owner_ != owner_
        || result.input_->configuration_ != configuration_
        || result.input_->generation_ != pending_->generation_) return Status::stale;
    if (result.status != Status::complete || !result.batch_) return result.status == Status::complete ? Status::solve_failed : result.status;
    if (!frame_ || result.input_->frame_->sequence > frame_->sequence
        || frame_->sequence - result.input_->frame_->sequence > maximum_feedback_age) return Status::expired_feedback;
    // Numerical/shape validation and wrappers were completed on the build side.
    // Owner publication changes shared ownership only, never rescans field arrays.
    batch_ = result.batch_;
    maximum_age_ = maximum_feedback_age;
    pending_.reset();
    return Status::complete;
}
bool Runtime::cancel_refresh() noexcept {
    const bool was_pending = pending_.has_value();
    pending_.reset();
    return was_pending;
}
void Runtime::cancel() noexcept { pending_.reset(); batch_.reset(); }
bool Runtime::active_is_usable() const noexcept {
    return batch_ && frame_ && frame_->sequence >= batch_->feedback_sequence
        && frame_->sequence - batch_->feedback_sequence <= maximum_age_;
}
std::optional<MotionFrame> Runtime::pin_motion() const noexcept {
    if (!active_is_usable()) return std::nullopt;
    MotionFrame result;
    result.owner_ = owner_;
    result.configuration_ = configuration_;
    result.frame_ = frame_;
    result.batch_ = batch_;
    return result;
}
bool Runtime::is_current(const MotionFrame& frame) const noexcept {
    return active_is_usable() && frame.owner_ == owner_ && frame.configuration_ == configuration_
        && frame.frame_ == frame_ && frame.batch_ == batch_;
}
Status Runtime::accept_motion(const MotionFrame& frame, std::span<const AgentState> accepted, double dt) {
    FLOW_PROFILE_SCOPE("runtime motion validation");
    if (!is_current(frame)) return Status::stale;
    if (!positive(dt) || accepted.size() != frame_->agents.size()) return Status::invalid_motion;
    for (std::size_t i = 0; i < accepted.size(); ++i) {
        const auto& before = frame_->agents[i];
        const auto& after = accepted[i];
        if (!valid_agent(*configuration_, after)) return Status::invalid_agents;
        if (!same(before.identity, after.identity) || before.actual.group != after.actual.group
            || before.actual.radius != after.actual.radius || before.intent != after.intent
            || !average_component(before.actual.position.x, after.actual.position.x, after.actual.velocity.x, dt)
            || !average_component(before.actual.position.y, after.actual.position.y, after.actual.velocity.y, dt)
            || !world::segment_is_clear(terrain_->layer, before.actual.position, after.actual.position, configuration_->domain))
            return Status::invalid_motion;
    }
    if (next_frame_ == std::numeric_limits<std::uint64_t>::max()) return Status::generation_exhausted;
    auto next = std::make_shared<detail::Frame>();
    next->sequence = next_frame_ + 1;
    next->agents.assign(accepted.begin(), accepted.end());
    frame_ = std::move(next);
    ++next_frame_;
    return Status::complete;
}

} // namespace flow_navigation::crowd
