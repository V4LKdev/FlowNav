#include <flow_navigation/bottleneck.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace flow_navigation {
namespace {
constexpr auto valid_clock = BottleneckCode::advanced;
}

Bottleneck::Bottleneck(BottleneckConfig config) : config_(config) {
    active_.reserve(config.capacity); // No admission allocation after the grant list is prepared.
}
BottleneckBuildResult Bottleneck::create(BottleneckConfig config) {
    if (config.identity.id == 0 || config.capacity == 0 || config.capacity > 4096 ||
        config.maximum_batch_grants == 0 || config.maximum_batch_grants > 1'000'000 ||
        config.maximum_waiting == 0 || config.maximum_waiting > 1'000'000)
        return {{}, "Passage needs a nonzero identity, capacity 1..4096, and batch/queue limits 1..1000000."};
    return {std::unique_ptr<Bottleneck>(new Bottleneck(config)), {}};
}
BottleneckCode Bottleneck::clock_error(double now) const noexcept {
    if (!std::isfinite(now) || now < 0) return BottleneckCode::invalid_input;
    if (now < time_) return BottleneckCode::clock_regression;
    return valid_clock;
}
bool Bottleneck::same(PassageTicket a, PassageTicket b) const noexcept {
    return a.passage.id == b.passage.id && a.passage.revision == b.passage.revision &&
           a.request == b.request && a.generation == b.generation;
}
bool Bottleneck::live_id(std::uint64_t id) const noexcept {
    const auto matches = [id](const PassageEntry& entry) { return entry.ticket.request == id; };
    return std::any_of(active_.begin(), active_.end(), matches) ||
           std::any_of(queues_[0].begin(), queues_[0].end(), matches) ||
           std::any_of(queues_[1].begin(), queues_[1].end(), matches);
}

PassageRequestResult Bottleneck::request(std::uint64_t id, PassageDirection direction, double now) {
    if (const auto code = clock_error(now); code != valid_clock) return {code, {}};
    if (id == 0 || (direction != PassageDirection::forward && direction != PassageDirection::reverse))
        return {BottleneckCode::invalid_input, {}};
    if (live_id(id)) return {BottleneckCode::duplicate_id, {}};
    if (queues_[0].size() + queues_[1].size() >= config_.maximum_waiting)
        return {BottleneckCode::queue_full, {}};
    if (generation_ == std::numeric_limits<std::uint64_t>::max())
        return {BottleneckCode::generation_exhausted, {}};
    const PassageTicket ticket{config_.identity, id, generation_ + 1};
    queues_[static_cast<std::size_t>(direction)].push_back({ticket, direction, now, 0, false});
    ++generation_;
    time_ = now;
    return {BottleneckCode::requested, ticket};
}

PassageAdvanceResult Bottleneck::advance(double now) {
    if (const auto code = clock_error(now); code != valid_clock) return {code, {}};
    auto direction = batch_direction_;
    auto grants_so_far = batch_grants_;
    if (active_.empty()) {
        if (direction && !queues_[1 - *direction].empty()) {
            direction = 1 - *direction;
            grants_so_far = 0;
        } else if (!direction || queues_[*direction].empty()) {
            direction.reset();
            grants_so_far = 0;
            if (!queues_[0].empty() || !queues_[1].empty())
                direction = queues_[0].empty() ? 1 : queues_[1].empty() ? 0 :
                    (queues_[0].front().ticket.generation < queues_[1].front().ticket.generation ? 0 : 1);
        }
    }
    std::size_t count = 0;
    if (direction) {
        count = std::min(config_.capacity - active_.size(), queues_[*direction].size());
        if (!queues_[1 - *direction].empty())
            count = std::min(count, config_.maximum_batch_grants - grants_so_far);
    }
    PassageAdvanceResult result{BottleneckCode::advanced, {}};
    result.granted.reserve(count); // All potentially throwing work precedes mutation.
    batch_direction_ = direction;
    batch_grants_ = grants_so_far;
    for (std::size_t i = 0; i < count; ++i) {
        auto entry = queues_[*direction].front();
        entry.admitted_at = now;
        active_.push_back(entry);
        result.granted.push_back(entry.ticket);
        queues_[*direction].pop_front();
        if (batch_grants_ < config_.maximum_batch_grants) ++batch_grants_;
    }
    time_ = now;
    return result;
}

BottleneckCode Bottleneck::cancel(PassageTicket ticket, double now) noexcept {
    if (const auto code = clock_error(now); code != valid_clock) return code;
    for (auto& entry : active_) {
        if (!same(entry.ticket, ticket)) continue;
        entry.exit_requested = true;
        time_ = now;
        return BottleneckCode::must_exit;
    }
    for (auto& queue : queues_) {
        const auto found = std::find_if(queue.begin(), queue.end(),
            [&](const PassageEntry& entry) { return same(entry.ticket, ticket); });
        if (found == queue.end()) continue;
        queue.erase(found);
        time_ = now;
        return BottleneckCode::cancelled;
    }
    return BottleneckCode::stale_ticket;
}

BottleneckCode Bottleneck::observed_exit(PassageTicket ticket, double now) noexcept {
    if (const auto code = clock_error(now); code != valid_clock) return code;
    const auto found = std::find_if(active_.begin(), active_.end(),
        [&](const PassageEntry& entry) { return same(entry.ticket, ticket); });
    if (found != active_.end()) {
        active_.erase(found);
        time_ = now;
        return BottleneckCode::released;
    }
    for (const auto& queue : queues_)
        if (std::any_of(queue.begin(), queue.end(), [&](const PassageEntry& entry) { return same(entry.ticket, ticket); }))
            return BottleneckCode::not_active;
    return BottleneckCode::stale_ticket;
}

BottleneckSnapshot Bottleneck::snapshot() const {
    BottleneckSnapshot result;
    result.config = config_;
    result.logical_time = time_;
    result.batch_grants = batch_grants_;
    result.active = active_;
    if (!active_.empty()) result.active_direction = active_.front().direction;
    result.waiting.reserve(queues_[0].size() + queues_[1].size());
    for (const auto& queue : queues_) result.waiting.insert(result.waiting.end(), queue.begin(), queue.end());
    std::sort(result.waiting.begin(), result.waiting.end(), [](const PassageEntry& a, const PassageEntry& b) {
        return a.ticket.generation < b.ticket.generation;
    });
    if (batch_direction_) {
        result.batch_closed = !queues_[1 - *batch_direction_].empty() && batch_grants_ >= config_.maximum_batch_grants;
        result.waiting_on_exit = !active_.empty() && !result.waiting.empty() &&
            (active_.size() == config_.capacity || result.batch_closed || queues_[*batch_direction_].empty());
    }
    for (const auto& entry : result.waiting)
        result.longest_wait_seconds = std::max(result.longest_wait_seconds, time_ - entry.requested_at);
    for (const auto& entry : result.active)
        result.longest_occupancy_seconds = std::max(result.longest_occupancy_seconds, time_ - entry.admitted_at);
    return result;
}

} // namespace flow_navigation
