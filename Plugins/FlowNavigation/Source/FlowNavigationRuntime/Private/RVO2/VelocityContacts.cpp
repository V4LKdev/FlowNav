// Short-range contact correction after the parallel reciprocal velocity solves.
#include "Agent.h"
#include <numeric>

namespace RVO {
namespace {
class Components {
public:
    explicit Components(size_t count) : parent(count) { std::iota(parent.begin(), parent.end(), size_t(0)); }
    size_t root(size_t i) {
        while (parent[i] != i) { parent[i] = parent[parent[i]]; i = parent[i]; }
        return i;
    }
    void join(size_t a, size_t b) { parent[root(b)] = root(a); }
private:
    std::vector<size_t> parent;
};
}

Vector2 Agent::boundContactVelocity(Vector2 velocity) const
{
    if (hasVelocityBounds_) velocity = Vector2(
        std::clamp(velocity.x(), minimumVelocity_.x(), maximumVelocity_.x()),
        std::clamp(velocity.y(), minimumVelocity_.y(), maximumVelocity_.y()));
    if (protectForward_ && velocity * progressDirection_ < 0.f) {
        const Vector2 heading = progressDirection_;
        const Vector2 tangent(-heading.y(), heading.x());
        const float side = velocity * tangent;
        const Vector2 direction = side >= 0.f ? tangent : -tangent;
        velocity = std::min(std::abs(side), speedAlong(direction)) * direction;
    }
    const float along = velocity * contactHeading_;
    if (along < minimumContactSpeed_) {
        const Vector2 corrected = velocity + (minimumContactSpeed_ - along) * contactHeading_;
        const bool inside = !hasVelocityBounds_ || (corrected.x() >= minimumVelocity_.x() && corrected.x() <= maximumVelocity_.x()
            && corrected.y() >= minimumVelocity_.y() && corrected.y() <= maximumVelocity_.y());
        // The segment back to zero stays inside every existing terrain/forward constraint.
        velocity = inside && (!protectForward_ || corrected * progressDirection_ >= 0.f)
            ? corrected : (minimumContactSpeed_ / along) * velocity;
    }
    return absSq(velocity) > sqr(maxSpeed_) ? maxSpeed_ * normalize(velocity) : velocity;
}

std::pair<size_t,size_t> RVOSimulator::getStepContact(size_t index) const
{
    const auto& c = contacts_[index];
    return {c.a->id_, c.b->id_};
}

void RVOSimulator::resolveContactVelocities(float maxReach)
{
    contacts_.clear();
    if (timeStep_ <= 0.f) return;
    const auto atWall = [](const Agent& agent) {
        const float reach = std::min(agent.maxSpeed_, agent.radius_ / agent.timeHorizon_);
        return agent.hasVelocityBounds_ && (agent.minimumVelocity_.x() > -reach || agent.minimumVelocity_.y() > -reach
            || agent.maximumVelocity_.x() < reach || agent.maximumVelocity_.y() < reach);
    };
    const auto stalled = [](const Agent& agent) {
        const float desired = abs(agent.previousRequest_);
        const float progress = agent.radius_ / agent.timeHorizon_;
        return desired > progress && agent.newVelocity_ * agent.previousRequest_ < desired * progress;
    };
    bool needsSolve = false;
    for (auto* a : agents_) {
        if (a->maxSpeed_ <= 0.f) continue;
        const float reachSq = sqr(a->radius_ + a->maxSpeed_ * timeStep_ + maxReach);
        for (const auto& entry : a->agentNeighbors_) {
            if (entry.first > reachSq) break; // The k-d tree returns nearest neighbours first.
            Agent* b = agents_[entry.second->id_];
            const float physical = a->radius_ + b->radius_;
            if (physical <= 0.f || entry.first > sqr(physical + (a->maxSpeed_ + b->maxSpeed_) * timeStep_)) continue;
            if (b->maxSpeed_ > 0.f && a->id_ > b->id_ && std::any_of(b->agentNeighbors_.begin(), b->agentNeighbors_.end(),
                [a](const auto& neighbour) { return neighbour.second == a; })) continue;
            const float distance = std::sqrt(entry.first);
            if (distance <= RVO_EPSILON) continue;

            const Vector2 offset = b->position_ - a->position_;
            const Vector2 step = timeStep_ * (a->newVelocity_ - b->newVelocity_);
            const float time = std::clamp(offset * step / std::max(sqr(RVO_EPSILON), absSq(step)), 0.f, 1.f);
            const bool collision = absSq(offset - time * step) < std::min(entry.first, sqr(physical));
            const bool wall = atWall(*a) || atWall(*b);
            const bool aStalled = stalled(*a), bStalled = stalled(*b);
            auto response = collision ? ContactResponse::Project : ContactResponse::Independent;
            if (aStalled || bStalled) {
                const bool finalApproach = !a->travelling_ && !b->travelling_ && b->maxSpeed_ > 0.f;
                if (finalApproach || (wall && a->travelling_ && b->travelling_ && a->goalDirection_ * b->goalDirection_ > 0.f))
                    response = ContactResponse::Merge;
                if (a->isCounterflow(*b) && ((aStalled && absSq(a->velocity_) < sqr(a->radius_ / a->timeHorizon_))
                    || (bStalled && absSq(b->velocity_) < sqr(b->radius_ / b->timeHorizon_))))
                    response = ContactResponse::Pass;
            }
            // Reserve part of the free space for rounding. A closed packing
            // cannot gain a full margin at every contact simultaneously.
            const float gap = std::max(0.f, distance - physical);
            const float limit = (gap - std::min(.5f * gap, contactMargin_)) / timeStep_;
            const float share = b->maxSpeed_ == 0.f ? 1.f : sqr(b->radius_) / (sqr(a->radius_) + sqr(b->radius_));
            contacts_.push_back({a, b, offset / distance, limit, share, 0.f, response, aStalled, bStalled, false});
            needsSolve |= response != ContactResponse::Independent;
        }
    }
    if (!needsSolve) return;

    // Only a connected set of physical contacts can transmit a correction.
    // An immovable obstacle constrains either side independently.
    Components physical(agents_.size()), stream(agents_.size());
    for (const auto& c : contacts_) {
        if (c.b->maxSpeed_ <= 0.f) continue;
        physical.join(c.a->id_, c.b->id_);
        if ((!c.a->travelling_ && !c.b->travelling_) || c.a->goalDirection_ * c.b->goalDirection_ > 0.f)
            stream.join(c.a->id_, c.b->id_);
    }
    std::vector<bool> active(agents_.size());
    std::vector<ContactResponse> request(agents_.size(), ContactResponse::Independent);
    for (const auto& c : contacts_) {
        const auto group = physical.root(c.a->id_);
        if (c.response != ContactResponse::Independent) active[group] = true;
    }
    // Keep every nearby pair for the final terrain/precision check. An
    // independent contact can become relevant if a bank clips one path.
    for (auto& c : contacts_) {
        c.active = active[physical.root(c.a->id_)];
        if (!c.active) continue;
        const bool passing = c.response == ContactResponse::Pass;
        if (!passing && c.response != ContactResponse::Merge) continue;
        if (passing || c.aStalled) {
            auto& action = request[stream.root(c.a->id_)];
            action = std::max(action, c.response);
        }
        if (passing || c.bStalled) {
            auto& action = request[stream.root(c.b->id_)];
            action = std::max(action, c.response);
        }
    }
    for (auto* agent : agents_) {
        const auto action = request[stream.root(agent->id_)];
        // A queue can transmit an impulse from several bodies away. Allow its
        // disjoint travellers to brake and sidestep, but accelerate against
        // their local route only from their measured speed over the horizon.
        if (action == ContactResponse::Merge && absSq(agent->contactHeading_) > sqr(RVO_EPSILON)) {
            agent->contactHeading_ = normalize(agent->contactHeading_);
            agent->minimumContactSpeed_ = std::min(0.f, agent->velocity_ * agent->contactHeading_)
                - agent->maxSpeed_ * std::min(1.f, timeStep_ / agent->timeHorizon_);
        } else {
            agent->contactHeading_ = Vector2();
            agent->minimumContactSpeed_ = 0.f;
        }
        if (action == ContactResponse::Merge) agent->newVelocity_ = agent->boundContactVelocity(agent->previousRequest_);
        if (action == ContactResponse::Pass) agent->newVelocity_ = agent->boundContactVelocity(agent->steeringVelocity_);
    }

    // Reciprocal normal corrections combine parallel proposals in each
    // touching group. Unreal verifies the result in world precision.
    constexpr int maxIterations = 64;
    constexpr float relaxation = 1.6f;
    for (int pass = 0; pass < maxIterations; ++pass) {
        float worst = 0.f;
        for (auto& c : contacts_) {
            if (!c.active) continue;
            const float excess = (c.a->newVelocity_ - c.b->newVelocity_) * c.normal - c.limit;
            const float impulse = std::max(0.f, c.impulse + relaxation * excess);
            const float correction = impulse - c.impulse;
            c.impulse = impulse;
            if (correction == 0.f) continue;
            worst = std::max(std::abs(correction), worst);
            c.a->newVelocity_ = c.a->boundContactVelocity(c.a->newVelocity_ - (correction * c.share) * c.normal);
            if (c.b->maxSpeed_ > 0.f)
                c.b->newVelocity_ = c.b->boundContactVelocity(c.b->newVelocity_ + (correction * (1.f - c.share)) * c.normal);
        }
        if (worst * timeStep_ <= std::max(RVO_EPSILON, .1f * contactMargin_)) break;
    }
}
}
