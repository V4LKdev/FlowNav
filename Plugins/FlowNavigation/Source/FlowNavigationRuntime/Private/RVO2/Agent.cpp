/*
 * Agent.cpp
 * Modified for UnrealFlow: terrain bounds, stationary neighbors and coincident-agent constraints.
 * RVO2 Library
 *
 * Copyright 2008 University of North Carolina at Chapel Hill
 *
 * Licensed under the Apache License, Version 2.0 (the "License"),
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 * Please send all bug reports to <geom@cs.unc.edu>.
 *
 * The authors may be contacted via:
 *
 * Jur van den Berg, Stephen J. Guy, Jamie Snape, Ming C. Lin, Dinesh Manocha
 * Dept. of Computer Science
 * 201 S. Columbia St.
 * Frederick P. Brooks, Jr. Computer Science Bldg.
 * Chapel Hill, N.C. 27599-3175
 * United States of America
 *
 * <http://gamma.cs.unc.edu/RVO2/>
 */

#include "Agent.h"

#include "KdTree.h"
#include "Obstacle.h"

namespace RVO {
	Agent::Agent(RVOSimulator *sim) : maxNeighbors_(0), maxSpeed_(0.0f), neighborDist_(0.0f), radius_(0.0f), sim_(sim), timeHorizon_(0.0f), timeHorizonObst_(0.0f), id_(0) { }

	void Agent::computeNeighbors()
	{
		obstacleNeighbors_.clear();
		float rangeSq = sqr(timeHorizonObst_ * maxSpeed_ + radius_);
		sim_->kdTree_->computeObstacleNeighbors(this, rangeSq);

		agentNeighbors_.clear();

		if (maxNeighbors_ > 0) {
			rangeSq = sqr(neighborDist_);
			sim_->kdTree_->computeAgentNeighbors(this, rangeSq);
		}
	}

    // Both sides of a reciprocal constraint can translate by the same amount
    // without changing their relative velocity. Share only the aligned part
    // of their requested changes. A stationary or opposing request contributes zero.
    Vector2 Agent::commonVelocityChange(const Agent &other) const
    {
        const float aligned = requestedChange_ * other.requestedChange_;
        if (aligned <= 0.0f) return Vector2();
        const float scale = std::max(absSq(requestedChange_), absSq(other.requestedChange_));
        return (0.5f * aligned / scale) * (requestedChange_ + other.requestedChange_);
    }

    // At unequal sizes, include the larger body's bounded navigation intention
    // in the predicted motion. The smaller body can start clearing the swept
    // path even if earlier neighbours have slowed the larger body to a crawl.
    Vector2 Agent::referenceVelocity(const Agent &other) const
    {
        const float ownArea = sqr(radius_);
        const float otherArea = sqr(other.radius_);
        if (nearRestPosition_ || ownArea <= otherArea || maxSpeed_ <= 0.f) return velocity_;
        return velocity_ + ((ownArea - otherArea) / (ownArea + otherArea)) * (previousRequest_ - velocity_);
    }

    // A body holding a position can yield within its immediate neighbourhood.
    // Use the nearest moving disc's bounded request to estimate the lateral
    // clearance for this step. The ordinary solver still enforces collisions.
    Vector2 Agent::restPreference() const
    {
        for (const auto &entry : agentNeighbors_) {
            const Agent &other = *entry.second;
            if (other.nearRestPosition_ || other.maxSpeed_ <= 0.f) continue;
            const float contact = contactDistance(other);
            if (entry.first > sqr(2.f * contact)) continue;
            const float speed = abs(other.previousRequest_);
            if (speed <= RVO_EPSILON) continue;
            const Vector2 axis = other.previousRequest_ / speed;
            const Vector2 offset = position_ - other.position_;
            const float along = offset * axis;
            if (along <= -contact || along > speed * timeHorizon_ + contact) continue;
            Vector2 outward(-axis.y(), axis.x());
            const float across = offset * outward;
            if (std::abs(across) > contact + radius_) continue;
            if (across < 0.f) outward = -outward;
            const float clearance = along < 0.f ? std::sqrt(std::max(0.f, sqr(contact) - sqr(along))) : contact;
            const float time = std::max(sim_->timeStep_, std::min(along / speed, timeHorizon_));
            const float required = (clearance - std::abs(across)) / time;
            const float correction = required - prefVelocity_ * outward;
            if (correction > 0.f) return prefVelocity_ + correction * outward;
        }
        return prefVelocity_;
    }

    Vector2 Agent::followingPreference() const
    {
        const float cruise = abs(prefVelocity_);
        if (!travelling_ || cruise <= RVO_EPSILON) return prefVelocity_;
        const Vector2 heading = prefVelocity_ / cruise;
        float speed = cruise;
        for (const auto &entry : agentNeighbors_) {
            const Agent &other = *entry.second;
            if (!other.travelling_ || other.nearRestPosition_) continue;
            const float leadRequest = other.previousRequest_ * heading;
            if (leadRequest <= 0.f || 2.f * sqr(leadRequest) < absSq(other.previousRequest_)) continue;
            const Vector2 offset = other.position_ - position_;
            const float along = offset * heading;
            const float contact = contactDistance(other);
            const float across = std::abs(det(heading, offset));
            if (along <= 0.f || across >= contact) continue;
            const float chord = std::sqrt(std::max(0.f, sqr(contact) - sqr(across)));
            const Vector2 leadVelocity = other.velocity_ + commonVelocityChange(other);
            const float lead = leadVelocity * heading;
            const float shortfall = std::clamp(1.f - lead / cruise, 0.f, 1.f);
            const float headway = 1.f + .5f * shortfall;
            // A neighbour already turning out of the corridor can clear it
            // before we arrive. Measure relative motion over the same horizon
            // as the following limit. ORCA still enforces the physical discs.
            const Vector2 closing = prefVelocity_ - leadVelocity;
            const float time = std::clamp((offset * closing) / std::max(absSq(closing), sqr(RVO_EPSILON)), 0.f, timeHorizon_);
            if (absSq(offset - time * closing) > sqr(contact * headway)) continue;
            const float limit = lead + (along - chord * headway) / timeHorizon_;
            speed = std::min(speed, std::max(0.f, limit));
        }
        return speed * heading;
    }

    float Agent::contactDistance(const Agent& other) const
    {
        return radius_ + other.radius_ + 2.f * sim_->contactMargin_;
    }

    bool Agent::isCounterflow(const Agent& other) const
    {
        // Tangents around the two banks of an opening can point straight at
        // one another even when both bodies are merging towards the same goal.
        return travelling_ && other.travelling_ && routeVelocity_ * other.routeVelocity_ < 0.f
            && goalDirection_ * other.goalDirection_ < 0.f;
    }

    // Speed attainable on a ray inside the terrain bounds and the speed disc.
    float Agent::speedAlong(const Vector2& direction) const
    {
        float speed = maxSpeed_;
        if (!hasVelocityBounds_) return speed;
        if (direction.x() > RVO_EPSILON) speed = std::min(speed, maximumVelocity_.x() / direction.x());
        else if (direction.x() < -RVO_EPSILON) speed = std::min(speed, minimumVelocity_.x() / direction.x());
        if (direction.y() > RVO_EPSILON) speed = std::min(speed, maximumVelocity_.y() / direction.y());
        else if (direction.y() < -RVO_EPSILON) speed = std::min(speed, minimumVelocity_.y() / direction.y());
        return std::max(0.f, speed);
    }

    // Largest projection along a contact normal within the speed disc, the
    // walkable velocity bounds, and the forward half-plane. The optimum is
    // either on the free half-disc or on one of the four terrain bounds.
    float Agent::forwardSupport(const Vector2& normal) const
    {
        const Vector2 forward = progressDirection_;
        const Vector2 tangent(-forward.y(), forward.x());
        const Vector2 best = maxSpeed_ * (normal * forward >= 0.f ? normal :
            (normal * tangent >= 0.f ? tangent : -tangent));
        if (!hasVelocityBounds_ || (best.x() >= minimumVelocity_.x() && best.x() <= maximumVelocity_.x()
            && best.y() >= minimumVelocity_.y() && best.y() <= maximumVelocity_.y())) return best * normal;

        float support = 0.f;
        const auto edge = [&](float fixed, float lower, float upper, float fFixed, float fFree, float nFixed, float nFree) {
            if (std::abs(fixed) > maxSpeed_) return;
            const float length = std::sqrt(std::max(0.f, sqr(maxSpeed_) - sqr(fixed)));
            lower = std::max(lower, -length);
            upper = std::min(upper, length);
            if (fFree > RVO_EPSILON) lower = std::max(lower, -fFixed * fixed / fFree);
            else if (fFree < -RVO_EPSILON) upper = std::min(upper, -fFixed * fixed / fFree);
            else if (fFixed * fixed < 0.f) return;
            if (lower <= upper) support = std::max(support, nFixed * fixed + nFree * (nFree >= 0.f ? upper : lower));
        };
        for (const float x : {minimumVelocity_.x(), maximumVelocity_.x()})
            edge(x, minimumVelocity_.y(), maximumVelocity_.y(), forward.x(), forward.y(), normal.x(), normal.y());
        for (const float y : {minimumVelocity_.y(), maximumVelocity_.y()})
            edge(y, minimumVelocity_.x(), maximumVelocity_.x(), forward.y(), forward.x(), normal.y(), normal.x());
        return support;
    }

    // Compare the two tangents around the most immediate predicted obstruction.
    Vector2 Agent::trafficPreference() const
    {
        if (nearRestPosition_) return restPreference();
        const Vector2 preferred = followingPreference();
        const float speedSq = absSq(preferred);
        if (speedSq <= sqr(RVO_EPSILON)) return preferred;
        // Resolve an imminent counterflow encounter in relative velocity space.
        // On centreline both travellers use the same handedness in their own
        // frame. Off centre they clear the nearer edge of the oncoming disc.
        const Vector2 forward = normalize(absSq(routeVelocity_) > sqr(RVO_EPSILON) ? routeVelocity_ : preferred);
        const Vector2 lateral(-forward.y(), forward.x());
        const float cruise = std::sqrt(speedSq);
        float lower = -cruise, upper = cruise;
        float meetingTime = timeHorizon_, meetingRadius = 0.f;
        for (const auto &entry : agentNeighbors_) {
            const Agent &other = *entry.second;
            if (!isCounterflow(other)) continue;
            const Vector2 relative = routeVelocity_ - other.routeVelocity_;
            const float relativeSpeed = abs(relative);
            if (relativeSpeed <= RVO_EPSILON) continue;
            const Vector2 direction = relative / relativeSpeed;
            const Vector2 offset = other.position_ - position_;
            const float along = offset * direction;
            if (along <= 0.f) continue;
            const float across = det(direction, offset);
            const float contact = contactDistance(other);
            if (std::abs(across) >= contact) continue;
            // ORCA already constrains a disc that will touch within its horizon,
            // even if the centres won't pass each other until just afterwards.
            const float chord = std::sqrt(std::max(0.f, sqr(contact) - sqr(across)));
            const float touchTime = std::max(0.f, (along - chord) / relativeSpeed);
            if (touchTime >= timeHorizon_) continue;
            const Vector2 normal(-direction.y(), direction.x());
            // Take the shorter tangent. At exact symmetry ORCA projects onto
            // the right leg, so the preference must use the same tie break.
            const float ownLeft = speedAlong(normal), ownRight = speedAlong(-normal);
            const float peerLeft = other.speedAlong(normal), peerRight = other.speedAlong(-normal);
            // Both bodies see the same clearance time, even at a wall. Move
            // toward the nearer edge only when the terrain gives room to do so.
            const float rightRoom = ownRight + peerLeft, leftRoom = ownLeft + peerRight;
            const bool aligned = std::abs(across) < std::min(radius_, other.radius_);
            const float side = aligned && rightRoom >= leftRoom ? -1.f :
                ((contact + across) * rightRoom < (contact - across) * leftRoom ? 1.f : -1.f);
            const float share = sqr(other.radius_) / (sqr(radius_) + sqr(other.radius_));
            const float nearestTime = along / relativeSpeed;
            const float planned = side * ((previousRequest_ - other.previousRequest_) * normal);
            const float need = std::max(0.f, (contact + side * across) / std::max(nearestTime, sim_->timeStep_) - planned);
            const float ownRoom = side > 0.f ? ownLeft : ownRight, peerRoom = side > 0.f ? peerRight : peerLeft;
            const float change = side * std::min(ownRoom, std::max(share * need, need - peerRoom));
            const Vector2 candidate = preferred + change * normal;
            const float correction = (candidate - preferred) * lateral;
            if (correction < 0.f) upper = std::min(upper, correction);
            else lower = std::max(lower, correction);
            meetingTime = std::min(meetingTime, touchTime);
            meetingRadius = std::max(meetingRadius, other.radius_);
        }
        if (meetingRadius > 0.f) {
            // All oncoming discs constrain the same lateral motion. When two
            // flanks overlap, aim for the middle of the remaining gap and
            // let the reciprocal speed solve supply the required braking.
            float sideSpeed = lower <= upper ? std::clamp(0.f, lower, upper) : .5f * (lower + upper);
            // While a real opposing disc is entering, abreast travellers can
            // open the gap between them. The required opening comes from the
            // three physical radii and one integration step of clearance.
            float leftDeficit = 0.f, rightDeficit = 0.f;
            float nearestLead = cruise * timeHorizon_ + radius_;
            float trackSpeed = preferred * lateral;
            for (const auto& entry : agentNeighbors_) {
                const Agent& other = *entry.second;
                if (!other.travelling_ || other.routeVelocity_ * forward <= 0.f) continue;
                const Vector2 offset = other.position_ - position_;
                const float ahead = offset * forward;
                const float along = std::abs(ahead), across = offset * lateral;
                const float peers = radius_ + other.radius_;
                if (ahead >= peers && ahead < nearestLead && std::abs(across) < peers
                    && other.velocity_ * forward > std::abs(other.velocity_ * lateral)) {
                    nearestLead = ahead;
                    trackSpeed = cruise * across / ahead;
                }
                if (along >= peers || std::abs(across) <= along) continue;
                const float gap = peers + 2.f * (meetingRadius + sim_->contactMargin_ + cruise * sim_->timeStep_);
                const float deficit = (gap - std::abs(across)) * (1.f - along / peers);
                if (across > 0.f) leftDeficit = std::max(leftDeficit, deficit);
                else rightDeficit = std::max(rightDeficit, deficit);
            }
            if (lower <= upper) sideSpeed = std::clamp(trackSpeed - preferred * lateral, lower, upper);
            sideSpeed += .5f * (rightDeficit - leftDeficit) / std::max(sim_->timeStep_, meetingTime);
            const Vector2 pass = preferred + sideSpeed * lateral;
            return absSq(pass) > speedSq ? cruise * normalize(pass) : pass;
        }

        const auto risk = [&](const Vector2 &v, const Agent *&blocker, const Agent *partner = nullptr,
                              Vector2 partnerChange = Vector2()) {
            float worst = 0.0f;
            for (const auto &entry : agentNeighbors_) {
                const Agent *other = entry.second;
                const Vector2 offset = other->position_ - position_;
                const Vector2 relative = v - other->referenceVelocity(*this) - commonVelocityChange(*other)
                    - (other == partner ? partnerChange : Vector2());
                const float along = offset * relative;
                if (along <= 0.0f) continue;
                const float time = std::min(timeHorizon_, along / std::max(absSq(relative), sqr(RVO_EPSILON)));
                const float clearance = contactDistance(*other);
                const float gapSq = absSq(offset - time * relative);
                if (gapSq >= sqr(clearance)) continue;
                const float loss = (1.0f - gapSq / sqr(clearance)) * (1.0f - 0.5f * time / timeHorizon_);
                if (loss > worst) { worst = loss; blocker = other; }
            }
            return worst;
        };
        const Agent *blocker = nullptr;
        const float obstruction = risk(preferred, blocker);
        if (!blocker) return preferred;

        const Vector2 offset = blocker->position_ - position_;
        const float distance = abs(offset);
        if (distance <= RVO_EPSILON) return preferred;
        const Vector2 axis = offset / distance;
        const Vector2 transverse(-axis.y(), axis.x());
        const float sine = std::min(1.0f, contactDistance(*blocker) / distance);
        const float cosine = std::sqrt(std::max(0.0f, 1.0f - sqr(sine)));
        const Vector2 relative = preferred - blocker->referenceVelocity(*this) - commonVelocityChange(*blocker);
        // A closing neighbour or a smaller movable neighbour can share the
        // turn. A fixed obstacle always leaves the whole correction to this body.
        const float otherArea = sqr(blocker->radius_);
        const float share = blocker->maxSpeed_ > 0.f && (blocker->velocity_ * axis < 0.0f || radius_ > blocker->radius_)
            ? otherArea / (sqr(radius_) + otherArea) : 1.0f;
        Vector2 best = preferred;
        float bestCost = 2.0f * obstruction;
        for (const float side : {1.0f, -1.0f}) {
            const Vector2 tangent = cosine * axis + (side * sine) * transverse;
            const Vector2 correction = abs(relative) * tangent - relative;
            Vector2 candidate = preferred + share * correction;
            if (absSq(candidate) > speedSq) candidate = std::sqrt(speedSq) * normalize(candidate);
            const Agent *unused = nullptr;
            const float deviation = absSq(candidate - preferred) / speedSq;
            const float turn = absSq(candidate - velocity_) - absSq(preferred - velocity_);
            const Vector2 partnerChange = -(1.0f - share) * correction;
            const float cost = deviation + 0.1f * turn / speedSq + 2.0f * risk(candidate, unused, blocker, partnerChange);
            if (cost < bestCost) { best = candidate; bestCost = cost; }
        }
        return best;
    }

	/* Search for the best new velocity. */
	void Agent::computeNewVelocity()
	{
		orcaLines_.clear();

		const float invTimeHorizonObst = 1.0f / timeHorizonObst_;

		/* Create obstacle ORCA lines. */
		for (size_t i = 0; i < obstacleNeighbors_.size(); ++i) {

			const Obstacle *obstacle1 = obstacleNeighbors_[i].second;
			const Obstacle *obstacle2 = obstacle1->nextObstacle_;

			const Vector2 relativePosition1 = obstacle1->point_ - position_;
			const Vector2 relativePosition2 = obstacle2->point_ - position_;

			/*
			 * Check if velocity obstacle of obstacle is already taken care of by
			 * previously constructed obstacle ORCA lines.
			 */
			bool alreadyCovered = false;

			for (size_t j = 0; j < orcaLines_.size(); ++j) {
				if (det(invTimeHorizonObst * relativePosition1 - orcaLines_[j].point, orcaLines_[j].direction) - invTimeHorizonObst * radius_ >= -RVO_EPSILON && det(invTimeHorizonObst * relativePosition2 - orcaLines_[j].point, orcaLines_[j].direction) - invTimeHorizonObst * radius_ >=  -RVO_EPSILON) {
					alreadyCovered = true;
					break;
				}
			}

			if (alreadyCovered) {
				continue;
			}

			/* Not yet covered. Check for collisions. */

			const float distSq1 = absSq(relativePosition1);
			const float distSq2 = absSq(relativePosition2);

			const float radiusSq = sqr(radius_);

			const Vector2 obstacleVector = obstacle2->point_ - obstacle1->point_;
			const float s = (-relativePosition1 * obstacleVector) / absSq(obstacleVector);
			const float distSqLine = absSq(-relativePosition1 - s * obstacleVector);

			Line line;

			if (s < 0.0f && distSq1 <= radiusSq) {
				/* Collision with left vertex. Ignore if non-convex. */
				if (obstacle1->isConvex_) {
					line.point = Vector2(0.0f, 0.0f);
					line.direction = normalize(Vector2(-relativePosition1.y(), relativePosition1.x()));
					orcaLines_.push_back(line);
				}

				continue;
			}
			else if (s > 1.0f && distSq2 <= radiusSq) {
				/* Collision with right vertex. Ignore if non-convex
				 * or if it will be taken care of by neighoring obstace */
				if (obstacle2->isConvex_ && det(relativePosition2, obstacle2->unitDir_) >= 0.0f) {
					line.point = Vector2(0.0f, 0.0f);
					line.direction = normalize(Vector2(-relativePosition2.y(), relativePosition2.x()));
					orcaLines_.push_back(line);
				}

				continue;
			}
			else if (s >= 0.0f && s < 1.0f && distSqLine <= radiusSq) {
				/* Collision with obstacle segment. */
				line.point = Vector2(0.0f, 0.0f);
				line.direction = -obstacle1->unitDir_;
				orcaLines_.push_back(line);
				continue;
			}

			/*
			 * No collision.
			 * Compute legs. When obliquely viewed, both legs can come from a single
			 * vertex. Legs extend cut-off line when nonconvex vertex.
			 */

			Vector2 leftLegDirection, rightLegDirection;

			if (s < 0.0f && distSqLine <= radiusSq) {
				/*
				 * Obstacle viewed obliquely so that left vertex
				 * defines velocity obstacle.
				 */
				if (!obstacle1->isConvex_) {
					/* Ignore obstacle. */
					continue;
				}

				obstacle2 = obstacle1;

				const float leg1 = std::sqrt(distSq1 - radiusSq);
				leftLegDirection = Vector2(relativePosition1.x() * leg1 - relativePosition1.y() * radius_, relativePosition1.x() * radius_ + relativePosition1.y() * leg1) / distSq1;
				rightLegDirection = Vector2(relativePosition1.x() * leg1 + relativePosition1.y() * radius_, -relativePosition1.x() * radius_ + relativePosition1.y() * leg1) / distSq1;
			}
			else if (s > 1.0f && distSqLine <= radiusSq) {
				/*
				 * Obstacle viewed obliquely so that
				 * right vertex defines velocity obstacle.
				 */
				if (!obstacle2->isConvex_) {
					/* Ignore obstacle. */
					continue;
				}

				obstacle1 = obstacle2;

				const float leg2 = std::sqrt(distSq2 - radiusSq);
				leftLegDirection = Vector2(relativePosition2.x() * leg2 - relativePosition2.y() * radius_, relativePosition2.x() * radius_ + relativePosition2.y() * leg2) / distSq2;
				rightLegDirection = Vector2(relativePosition2.x() * leg2 + relativePosition2.y() * radius_, -relativePosition2.x() * radius_ + relativePosition2.y() * leg2) / distSq2;
			}
			else {
				/* Usual situation. */
				if (obstacle1->isConvex_) {
					const float leg1 = std::sqrt(distSq1 - radiusSq);
					leftLegDirection = Vector2(relativePosition1.x() * leg1 - relativePosition1.y() * radius_, relativePosition1.x() * radius_ + relativePosition1.y() * leg1) / distSq1;
				}
				else {
					/* Left vertex non-convex. Left leg extends cut-off line. */
					leftLegDirection = -obstacle1->unitDir_;
				}

				if (obstacle2->isConvex_) {
					const float leg2 = std::sqrt(distSq2 - radiusSq);
					rightLegDirection = Vector2(relativePosition2.x() * leg2 + relativePosition2.y() * radius_, -relativePosition2.x() * radius_ + relativePosition2.y() * leg2) / distSq2;
				}
				else {
					/* Right vertex non-convex. Right leg extends cut-off line. */
					rightLegDirection = obstacle1->unitDir_;
				}
			}

			/*
			 * Legs can never point into neighboring edge when convex vertex,
			 * take cutoff-line of neighboring edge instead. If velocity projected on
			 * "foreign" leg, no constraint is added.
			 */

			const Obstacle *const leftNeighbor = obstacle1->prevObstacle_;

			bool isLeftLegForeign = false;
			bool isRightLegForeign = false;

			if (obstacle1->isConvex_ && det(leftLegDirection, -leftNeighbor->unitDir_) >= 0.0f) {
				/* Left leg points into obstacle. */
				leftLegDirection = -leftNeighbor->unitDir_;
				isLeftLegForeign = true;
			}

			if (obstacle2->isConvex_ && det(rightLegDirection, obstacle2->unitDir_) <= 0.0f) {
				/* Right leg points into obstacle. */
				rightLegDirection = obstacle2->unitDir_;
				isRightLegForeign = true;
			}

			/* Compute cut-off centers. */
			const Vector2 leftCutoff = invTimeHorizonObst * (obstacle1->point_ - position_);
			const Vector2 rightCutoff = invTimeHorizonObst * (obstacle2->point_ - position_);
			const Vector2 cutoffVec = rightCutoff - leftCutoff;

			/* Project current velocity on velocity obstacle. */

			/* Check if current velocity is projected on cutoff circles. */
			const float t = (obstacle1 == obstacle2 ? 0.5f : ((velocity_ - leftCutoff) * cutoffVec) / absSq(cutoffVec));
			const float tLeft = ((velocity_ - leftCutoff) * leftLegDirection);
			const float tRight = ((velocity_ - rightCutoff) * rightLegDirection);

			if ((t < 0.0f && tLeft < 0.0f) || (obstacle1 == obstacle2 && tLeft < 0.0f && tRight < 0.0f)) {
				/* Project on left cut-off circle. */
				const Vector2 unitW = normalize(velocity_ - leftCutoff);

				line.direction = Vector2(unitW.y(), -unitW.x());
				line.point = leftCutoff + radius_ * invTimeHorizonObst * unitW;
				orcaLines_.push_back(line);
				continue;
			}
			else if (t > 1.0f && tRight < 0.0f) {
				/* Project on right cut-off circle. */
				const Vector2 unitW = normalize(velocity_ - rightCutoff);

				line.direction = Vector2(unitW.y(), -unitW.x());
				line.point = rightCutoff + radius_ * invTimeHorizonObst * unitW;
				orcaLines_.push_back(line);
				continue;
			}

			/*
			 * Project on left leg, right leg, or cut-off line, whichever is closest
			 * to velocity.
			 */
			const float distSqCutoff = ((t < 0.0f || t > 1.0f || obstacle1 == obstacle2) ? std::numeric_limits<float>::infinity() : absSq(velocity_ - (leftCutoff + t * cutoffVec)));
			const float distSqLeft = ((tLeft < 0.0f) ? std::numeric_limits<float>::infinity() : absSq(velocity_ - (leftCutoff + tLeft * leftLegDirection)));
			const float distSqRight = ((tRight < 0.0f) ? std::numeric_limits<float>::infinity() : absSq(velocity_ - (rightCutoff + tRight * rightLegDirection)));

			if (distSqCutoff <= distSqLeft && distSqCutoff <= distSqRight) {
				/* Project on cut-off line. */
				line.direction = -obstacle1->unitDir_;
				line.point = leftCutoff + radius_ * invTimeHorizonObst * Vector2(-line.direction.y(), line.direction.x());
				orcaLines_.push_back(line);
				continue;
			}
			else if (distSqLeft <= distSqRight) {
				/* Project on left leg. */
				if (isLeftLegForeign) {
					continue;
				}

				line.direction = leftLegDirection;
				line.point = leftCutoff + radius_ * invTimeHorizonObst * Vector2(-line.direction.y(), line.direction.x());
				orcaLines_.push_back(line);
				continue;
			}
			else {
				/* Project on right leg. */
				if (isRightLegForeign) {
					continue;
				}

				line.direction = -rightLegDirection;
				line.point = rightCutoff + radius_ * invTimeHorizonObst * Vector2(-line.direction.y(), line.direction.x());
				orcaLines_.push_back(line);
				continue;
			}
		}

		if (hasVelocityBounds_) {
			// Terrain limits are hard constraints, ahead of reciprocal agent lines.
			if (minimumVelocity_.x() > -maxSpeed_) orcaLines_.push_back({Vector2(minimumVelocity_.x(), 0.0f), Vector2(0.0f, -1.0f)});
			if (maximumVelocity_.x() < maxSpeed_) orcaLines_.push_back({Vector2(maximumVelocity_.x(), 0.0f), Vector2(0.0f, 1.0f)});
			if (minimumVelocity_.y() > -maxSpeed_) orcaLines_.push_back({Vector2(0.0f, minimumVelocity_.y()), Vector2(1.0f, 0.0f)});
			if (maximumVelocity_.y() < maxSpeed_) orcaLines_.push_back({Vector2(0.0f, maximumVelocity_.y()), Vector2(-1.0f, 0.0f)});
		}

		const size_t numObstLines = orcaLines_.size();
        bool overlapping = false, opposing = false;

		/* Create agent ORCA lines. */
        for (size_t i = 0; i < agentNeighbors_.size(); ++i) {
            const Agent *const other = agentNeighbors_[i].second;
			const Vector2 relativePosition = other->position_ - position_;
            const Vector2 reference = referenceVelocity(*other);
            const Vector2 relativeVelocity = reference - other->referenceVelocity(*this);
			const float distSq = absSq(relativePosition);
            const float physicalContact = radius_ + other->radius_;
			const float combinedRadius = contactDistance(*other);
			const float combinedRadiusSq = sqr(combinedRadius);

			Line line;
			Vector2 u;

			if (distSq > combinedRadiusSq) {
				/* No collision. */
                float horizon = timeHorizon_;
                if (isCounterflow(*other) && relativeVelocity * relativePosition > 0.f) {
                    // Opposing travellers steer on the full prediction horizon.
                    // Commit the hard velocity constraint for the time it takes
                    // their measured relative motion to cross the contact disc.
                    horizon = std::max(sim_->timeStep_, std::min(horizon, 2.f * combinedRadius / abs(relativeVelocity)));
                }
                const float invTimeHorizon = 1.f / horizon;
				const Vector2 w = relativeVelocity - invTimeHorizon * relativePosition;
				/* Vector from cutoff center to relative velocity. */
				const float wLengthSq = absSq(w);

				const float dotProduct1 = w * relativePosition;

				if (dotProduct1 < 0.0f && sqr(dotProduct1) > combinedRadiusSq * wLengthSq) {
					/* Project on cut-off circle. */
					const float wLength = std::sqrt(wLengthSq);
					const Vector2 unitW = w / wLength;

					line.direction = Vector2(unitW.y(), -unitW.x());
					u = (combinedRadius * invTimeHorizon - wLength) * unitW;
				}
				else {
					/* Project on legs. */
					const float leg = std::sqrt(distSq - combinedRadiusSq);

                    bool leftLeg = det(relativePosition, w) > 0.0f;
                    if (leftLeg && isCounterflow(*other)
                        && relativeVelocity * relativePosition > 0.f) {
                        const float relativeSpeed = abs(relativeVelocity);
                        const float centre = std::min(radius_, other->radius_);
                        if (std::abs(det(relativeVelocity, relativePosition)) < centre * relativeSpeed) {
                            // When both projected centrelines enter a body, the
                            // shortest tangent is ill-conditioned. Both sides
                            // use the same leg in their travel frame, provided
                            // the terrain leaves as much room on that side.
                            const Vector2 normal(-relativeVelocity.y() / relativeSpeed, relativeVelocity.x() / relativeSpeed);
                            leftLeg = speedAlong(-normal) + other->speedAlong(normal)
                                < speedAlong(normal) + other->speedAlong(-normal);
                        }
                    }
					if (leftLeg) {
						/* Project on left leg. */
						line.direction = Vector2(relativePosition.x() * leg - relativePosition.y() * combinedRadius, relativePosition.x() * combinedRadius + relativePosition.y() * leg) / distSq;
					}
					else {
						/* Project on right leg. */
						line.direction = -Vector2(relativePosition.x() * leg + relativePosition.y() * combinedRadius, -relativePosition.x() * combinedRadius + relativePosition.y() * leg) / distSq;
					}

					const float dotProduct2 = relativeVelocity * line.direction;

					u = dotProduct2 * line.direction - relativeVelocity;
				}
			}
			else {
				/* Collision. Project on cut-off circle of time timeStep. */
                overlapping |= distSq < sqr(physicalContact);
				const float invTimeStep = 1.0f / sim_->timeStep_;

				/* Vector from cutoff center to relative velocity. */
				const Vector2 w = relativeVelocity - invTimeStep * relativePosition;

				const float wLength = abs(w);
				// A zero relative cutoff vector has no normal. At identical
				// positions use a deterministic, opposite normal for the pair.
				const Vector2 unitW = wLength > 0.0f ? w / wLength
					: distSq > 0.0f ? -relativePosition / std::sqrt(distSq)
					: Vector2(id_ < other->id_ ? -1.0f : 1.0f, 0.0f);

				line.direction = Vector2(unitW.y(), -unitW.x());
				u = (combinedRadius * invTimeStep - wLength) * unitW;
			}

            // Disc area supplies relative inertia. An immovable neighbour places
            // the entire avoidance constraint on the moving participant.
            const float otherArea = sqr(other->radius_);
            const float share = other->maxSpeed_ == 0.0f ? 1.0f : otherArea / (sqr(radius_) + otherArea);
            line.point = reference + commonVelocityChange(*other) + share * u;
            const bool opposedAtContact = travelling_ && other->travelling_ && goalDirection_ * other->goalDirection_ < 0.f
                && distSq <= sqr(2.f * physicalContact) && absSq(previousRequest_) > sqr(RVO_EPSILON)
                && absSq(other->previousRequest_) > sqr(RVO_EPSILON);
            if (distSq >= sqr(physicalContact) && (opposedAtContact ||
                (isCounterflow(*other) && previousRequest_ * other->previousRequest_ < 0.f))) {
                // Both travellers solve on a forward half-disc. Split the same
                // relative constraint inside their achievable projections, so
                // a larger body brakes when the smaller one can only sidestep.
                opposing = true;
                const Vector2 normal(-line.direction.y(), line.direction.x());
                const float relativeLimit = normal * (relativeVelocity + u);
                const float low = relativeLimit - other->forwardSupport(-normal);
                const float high = forwardSupport(normal);
                if (low <= high) {
                    const float plane = normal * line.point;
                    line.point = line.point + (std::clamp(plane, low, high) - plane) * normal;
                }
            }
			orcaLines_.push_back(line);
		}

        steeringVelocity_ = trafficPreference();
        size_t failed = linearProgram2(orcaLines_, maxSpeed_, steeringVelocity_, false, newVelocity_);
        if (failed < orcaLines_.size())
            linearProgram3(orcaLines_, numObstLines, failed, maxSpeed_, newVelocity_);
        contactHeading_ = travelling_ && !nearRestPosition_ && !overlapping ? previousRequest_ : Vector2();
        protectForward_ = opposing && !overlapping;
        if (protectForward_ && newVelocity_ * progressDirection_ < 0.f) {
            // Stopping and sidestepping remain available. Let existing penetrations
            // separate, even when that requires a step against the travel request.
            const Vector2 forward = progressDirection_;
            orcaLines_.insert(orcaLines_.begin() + numObstLines, {Vector2(), Vector2(forward.y(), -forward.x())});
            failed = linearProgram2(orcaLines_, maxSpeed_, steeringVelocity_, false, newVelocity_);
            if (failed < orcaLines_.size())
                linearProgram3(orcaLines_, numObstLines + 1, failed, maxSpeed_, newVelocity_);
        }

	}

	void Agent::insertAgentNeighbor(const Agent *agent, float &rangeSq)
	{
		if (this != agent) {
			const float distSq = absSq(position_ - agent->position_);

			if (distSq < rangeSq) {
				if (agentNeighbors_.size() < maxNeighbors_) {
					agentNeighbors_.push_back(std::make_pair(distSq, agent));
				}

				size_t i = agentNeighbors_.size() - 1;

				while (i != 0 && distSq < agentNeighbors_[i - 1].first) {
					agentNeighbors_[i] = agentNeighbors_[i - 1];
					--i;
				}

				agentNeighbors_[i] = std::make_pair(distSq, agent);

				if (agentNeighbors_.size() == maxNeighbors_) {
					rangeSq = agentNeighbors_.back().first;
				}
			}
		}
	}

	void Agent::insertObstacleNeighbor(const Obstacle *obstacle, float rangeSq)
	{
		const Obstacle *const nextObstacle = obstacle->nextObstacle_;

		const float distSq = distSqPointLineSegment(obstacle->point_, nextObstacle->point_, position_);

		if (distSq < rangeSq) {
			obstacleNeighbors_.push_back(std::make_pair(distSq, obstacle));

			size_t i = obstacleNeighbors_.size() - 1;

			while (i != 0 && distSq < obstacleNeighbors_[i - 1].first) {
				obstacleNeighbors_[i] = obstacleNeighbors_[i - 1];
				--i;
			}

			obstacleNeighbors_[i] = std::make_pair(distSq, obstacle);
		}
	}

	void Agent::update()
	{
		velocity_ = newVelocity_;
		position_ += velocity_ * sim_->timeStep_;
	}

	bool linearProgram1(const std::vector<Line> &lines, size_t lineNo, float radius, const Vector2 &optVelocity, bool directionOpt, Vector2 &result)
	{
		const float dotProduct = lines[lineNo].point * lines[lineNo].direction;
		const float discriminant = sqr(dotProduct) + sqr(radius) - absSq(lines[lineNo].point);

		if (discriminant < 0.0f) {
			/* Max speed circle fully invalidates line lineNo. */
			return false;
		}

		const float sqrtDiscriminant = std::sqrt(discriminant);
		float tLeft = -dotProduct - sqrtDiscriminant;
		float tRight = -dotProduct + sqrtDiscriminant;

		for (size_t i = 0; i < lineNo; ++i) {
			const float denominator = det(lines[lineNo].direction, lines[i].direction);
			const float numerator = det(lines[i].direction, lines[lineNo].point - lines[i].point);

			if (std::fabs(denominator) <= RVO_EPSILON) {
				/* Lines lineNo and i are (almost) parallel. */
				if (numerator < 0.0f) {
					return false;
				}
				else {
					continue;
				}
			}

			const float t = numerator / denominator;

			if (denominator >= 0.0f) {
				/* Line i bounds line lineNo on the right. */
				tRight = std::min(tRight, t);
			}
			else {
				/* Line i bounds line lineNo on the left. */
				tLeft = std::max(tLeft, t);
			}

			if (tLeft > tRight) {
				return false;
			}
		}

		if (directionOpt) {
			/* Optimize direction. */
			if (optVelocity * lines[lineNo].direction > 0.0f) {
				/* Take right extreme. */
				result = lines[lineNo].point + tRight * lines[lineNo].direction;
			}
			else {
				/* Take left extreme. */
				result = lines[lineNo].point + tLeft * lines[lineNo].direction;
			}
		}
		else {
			/* Optimize closest point. */
			const float t = lines[lineNo].direction * (optVelocity - lines[lineNo].point);

			if (t < tLeft) {
				result = lines[lineNo].point + tLeft * lines[lineNo].direction;
			}
			else if (t > tRight) {
				result = lines[lineNo].point + tRight * lines[lineNo].direction;
			}
			else {
				result = lines[lineNo].point + t * lines[lineNo].direction;
			}
		}

		return true;
	}

	size_t linearProgram2(const std::vector<Line> &lines, float radius, const Vector2 &optVelocity, bool directionOpt, Vector2 &result)
	{
		if (directionOpt) {
			/*
			 * Optimize direction. Note that the optimization velocity is of unit
			 * length in this case.
			 */
			result = optVelocity * radius;
		}
		else if (absSq(optVelocity) > sqr(radius)) {
			/* Optimize closest point and outside circle. */
			result = normalize(optVelocity) * radius;
		}
		else {
			/* Optimize closest point and inside circle. */
			result = optVelocity;
		}

		for (size_t i = 0; i < lines.size(); ++i) {
			if (det(lines[i].direction, lines[i].point - result) > 0.0f) {
				/* Result does not satisfy constraint i. Compute new optimal result. */
				const Vector2 tempResult = result;

				if (!linearProgram1(lines, i, radius, optVelocity, directionOpt, result)) {
					result = tempResult;
					return i;
				}
			}
		}

		return lines.size();
	}

	void linearProgram3(const std::vector<Line> &lines, size_t numObstLines, size_t beginLine, float radius, Vector2 &result)
	{
		float distance = 0.0f;

		for (size_t i = beginLine; i < lines.size(); ++i) {
			if (det(lines[i].direction, lines[i].point - result) > distance) {
				/* Result does not satisfy constraint of line i. */
				std::vector<Line> projLines(lines.begin(), lines.begin() + static_cast<ptrdiff_t>(numObstLines));

				for (size_t j = numObstLines; j < i; ++j) {
					Line line;

					float determinant = det(lines[i].direction, lines[j].direction);

					if (std::fabs(determinant) <= RVO_EPSILON) {
						/* Line i and line j are parallel. */
						if (lines[i].direction * lines[j].direction > 0.0f) {
							/* Line i and line j point in the same direction. */
							continue;
						}
						else {
							/* Line i and line j point in opposite direction. */
							line.point = 0.5f * (lines[i].point + lines[j].point);
						}
					}
					else {
						line.point = lines[i].point + (det(lines[j].direction, lines[i].point - lines[j].point) / determinant) * lines[i].direction;
					}

					line.direction = normalize(lines[j].direction - lines[i].direction);
					projLines.push_back(line);
				}

				const Vector2 tempResult = result;

				if (linearProgram2(projLines, radius, Vector2(-lines[i].direction.y(), lines[i].direction.x()), true, result) < projLines.size()) {
					/* This should in principle not happen.  The result is by definition
					 * already in the feasible region of this linear program. If it fails,
					 * it is due to small floating point error, and the current result is
					 * kept.
					 */
					result = tempResult;
				}

				distance = det(lines[i].direction, lines[i].point - result);
			}
		}
	}
}
