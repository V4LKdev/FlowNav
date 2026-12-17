#pragma once

#include <flow_navigation/crowd_runtime.hpp>
#include <flow_navigation/prepared.hpp>

namespace flow_navigation::world::formation {

enum class Shape { line, column, wedge, rectangle };
struct Template {
    Shape shape = Shape::rectangle;
    std::size_t columns = 1; // Rectangle only. Stable row-major slots.
    double travel_penalty = 0; // Nonnegative seconds per metre of anchor travel.
};
struct Member { crowd::AgentIdentity identity{}; double radius = 0; };
struct Configuration {
    Vec2 anchor{}; // Centroid of the nominal slots, in metres.
    std::size_t template_index = 0;
    unsigned heading = 0; // 0=east, then counter-clockwise in 45-degree steps.
};
struct PlanningLimits {
    std::size_t maximum_states = 1'048'576;
    std::size_t maximum_expanded = 250'000;
    std::size_t maximum_queue = 2'000'000;
    std::size_t maximum_waypoints = 65'536;
};
struct Request {
    LayerId layer = 0;
    std::vector<Member> members; // 1..256, unique IDs (zero allowed). Generations retained.
    // Geometric slot-rank -> member identity. Empty means ascending member ID.
    // Complete exact-generation permutation, retained across every shape change.
    std::vector<crowd::AgentIdentity> slot_order;
    std::vector<Template> templates; // 1..8 finite alternatives.
    Configuration start{}, goal{};
    double spacing = 1;
    double planning_speed = 1; // Cost model, not the controller speed cap.
    double transition_penalty = 1; // Seconds per shape or heading change.
    PlanningLimits limits{};
};
enum class PlanStatus { complete, invalid_input, no_route, limit_exceeded, cancelled, numerical_range };
struct PlanDiagnostics {
    std::size_t states = 0, expanded = 0, tested_transitions = 0, rejected_transitions = 0;
    std::size_t shape_changes = 0, heading_changes = 0;
    double cost_seconds = 0;
};
struct PlanResult;
class NavigationPlan {
public:
    [[nodiscard]] const std::shared_ptr<const PreparedWorld>& world() const noexcept { return world_; }
    [[nodiscard]] LayerId layer() const noexcept { return request_.layer; }
    [[nodiscard]] const Request& request() const noexcept { return request_; }
    [[nodiscard]] std::span<const Configuration> waypoints() const noexcept { return waypoints_; }
    [[nodiscard]] std::span<const Member> members() const noexcept { return request_.members; }
    [[nodiscard]] const PlanDiagnostics& diagnostics() const noexcept { return diagnostics_; }
    // Owned stable-member-order positions. Not observations or teleports.
    [[nodiscard]] std::vector<Vec2> slots(Configuration configuration) const;
private:
    NavigationPlan() = default;
    friend struct PlanResult;
    friend PlanResult build_navigation(std::shared_ptr<const PreparedWorld>, Request, std::stop_token);
    std::shared_ptr<const PreparedWorld> world_;
    Request request_;
    std::vector<std::vector<Vec2>> offsets_;
    std::vector<Configuration> waypoints_;
    PlanDiagnostics diagnostics_;
};
struct PlanResult {
    PlanStatus status = PlanStatus::invalid_input;
    std::shared_ptr<const NavigationPlan> plan;
    std::string message;
    [[nodiscard]] bool ok() const noexcept { return status == PlanStatus::complete && plan; }
};

// Automatic finite A* over (anchor cell, template, heading), followed by a linear
// scan of certified, non-increasing-cost shortcuts for routes with shape/heading
// changes. Homogeneous routes retain their original waypoint pacing. Lookahead is
// bounded to 256 original edges to bound repeated sweep work. Published segments
// can combine translation and shape/heading changes. Static geometry is certified
// using prepared whole-free squares and simultaneous straight member sweeps.
// Requires every geometrically legal neighbour edge in both directions,
// layers with one-way/forbidden neighbour transitions are explicitly rejected.
// Cost is geometric travel plus template/transition penalties, not graph weights.
// Traversal links and moving groups are not configuration-space transitions.
// An honestly prepared profile must already include radius/slope/step clearance.
// No claim of continuous-space completeness. Budget failure exposes no partial plan.
[[nodiscard]] PlanResult build_navigation(std::shared_ptr<const PreparedWorld> world,
    Request request, std::stop_token stop = {});

struct Observation { crowd::AgentIdentity identity{}; Vec2 position{}, velocity{}; };
struct AssignmentResult {
    PlanStatus status = PlanStatus::invalid_input;
    std::vector<crowd::AgentIdentity> slot_order;
    double total_distance = 0;
    std::string message;
    [[nodiscard]] bool ok() const noexcept { return status == PlanStatus::complete; }
};
// Deterministic O(N^3), N<=256, minimum SUM OF EUCLIDEAN DISTANCES from actual
// positions to the start-template slots. This computes a new initial assignment,
// request.slot_order is ignored. Set the returned order before build_navigation,
// then retain it for retargeting/replanning rather than silently reassigning roles.
// Assignment is geometric, not a collision-free rearrangement certificate.
[[nodiscard]] AssignmentResult assign_initial_slots(const Request& request,
    std::span<const Observation> actual);
struct Settings {
    double maximum_speed = 1.3, cruise_speed = 1.0;
    double correction_gain = .3; // Per second. Calibrated native-host default.
    double pace_error = 2; // Freeze progress at this worst-slot error, metres.
    double arrival_radius = .05, arrival_speed = .05, hold_seconds = 1;
    double maximum_dt = .25;
    std::size_t maximum_recovery_expanded = 16'384;
};
enum class StepStatus {
    moving, recovering, settling, parked, stopped, invalid_input,
    stale_world, recovery_unreachable, recovery_limit, numerical_range
};
struct Preferred { crowd::AgentIdentity identity{}; Vec2 velocity{}, slot{}; };
struct RecoveryPath { crowd::AgentIdentity identity{}; std::vector<Vec2> points; };
struct Step {
    StepStatus status = StepStatus::invalid_input;
    std::vector<Preferred> preferred; // Stable plan member order.
    std::vector<RecoveryPath> recovery_paths; // Outstanding exceptional paths only.
    std::size_t segment = 0, recovery_searches = 0;
    double segment_fraction = 0, maximum_slot_error = 0, held_seconds = 0;
    std::string message;
    [[nodiscard]] bool ok() const noexcept {
        return status == StepStatus::moving || status == StepStatus::recovering
            || status == StepStatus::settling || status == StepStatus::parked || status == StepStatus::stopped;
    }
};

// Single-owner controller. Observations are ACTUAL committed motion, including
// backwards avoidance, external displacement and parked-body drift. Preferences
// need host local avoidance and independent swept physical acceptance. No state
// is advanced on invalid/stale input or failed recovery. Stop/resume never moves
// members. Replacing a plan preserves identity through caller-supplied generations,
// a fresh controller recovers to the new plan's start before advancing.
class Controller {
public:
    explicit Controller(std::shared_ptr<const NavigationPlan> plan, Settings settings = {});
    [[nodiscard]] bool valid() const noexcept { return valid_; }
    void stop() noexcept { stopped_ = true; }
    void resume() noexcept { stopped_ = false; }
    [[nodiscard]] Step update(std::span<const Observation> actual, double dt,
        WorldIdentity world, ProfileIdentity profile, DomainIdentity domain);
    [[nodiscard]] const std::shared_ptr<const NavigationPlan>& plan() const noexcept { return plan_; }
private:
    std::shared_ptr<const NavigationPlan> plan_;
    Settings settings_{};
    bool valid_ = false, stopped_ = false;
    std::size_t segment_ = 0;
    double fraction_ = 0, held_ = 0;
    std::vector<std::vector<Vec2>> recovery_;
};

} // namespace flow_navigation::world::formation
