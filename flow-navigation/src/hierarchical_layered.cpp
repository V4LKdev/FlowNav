#include <flow_navigation/hierarchical_layered.hpp>

#include <algorithm>
#include <cmath>
#include <map>
#include <queue>

namespace flow_navigation::world {
namespace hierarchical_layered_detail {
struct EndpointCosts {
    std::vector<CellIndex> cells;
    std::vector<double> values; // source-major directed distances, no link costs.
};
struct Layer {
    LayerId id = 0;
    std::shared_ptr<const DirectedGrid> grid;
    std::shared_ptr<const TileHierarchy> hierarchy;
    std::shared_ptr<const EndpointCosts> costs;
    std::vector<std::size_t> nodes;
};
struct Data {
    std::shared_ptr<const PreparedWorld> world;
    FieldIdentity identity;
    std::vector<HierarchicalLayeredGoal> goals;
    std::vector<PortalRouteNode> nodes;
    std::vector<LayerBoundaryDefinition> definitions;
    std::vector<Layer> layers;
    HierarchicalLayeredDiagnostics diagnostics;
};
} // namespace hierarchical_layered_detail
struct HierarchicalLayeredAccess {
    static const hierarchical_layered_detail::Data& data(const HierarchicalLayeredPlan& value) { return *value.data_; }
    static std::shared_ptr<const HierarchicalLayeredPlan> plan(std::shared_ptr<const hierarchical_layered_detail::Data> data) {
        auto result = std::shared_ptr<HierarchicalLayeredPlan>(new HierarchicalLayeredPlan);
        result->data_ = std::move(data);
        return result;
    }
    static HierarchicalLayeredLease lease(std::shared_ptr<const HierarchicalLayeredPlan> plan,
        LayerId layer, HierarchyTileLease tile) {
        HierarchicalLayeredLease result;
        result.plan_ = std::move(plan); result.layer_ = layer; result.tile_ = std::move(tile);
        return result;
    }
};
namespace {
using namespace hierarchical_layered_detail;
constexpr double infinity = std::numeric_limits<double>::infinity();
template<class T> bool same_identity(T a, T b) { return a.id == b.id && a.revision == b.revision; }
bool same_endpoint(Endpoint a, Endpoint b) { return a.layer == b.layer && a.cell == b.cell; }
bool less_endpoint(Endpoint a, Endpoint b) { return a.layer != b.layer ? a.layer < b.layer : a.cell < b.cell; }
bool same_profile(const MovementProfile& a, const MovementProfile& b) {
    return same_identity(a.identity, b.identity) && a.radius_metres == b.radius_metres
        && a.max_slope_radians == b.max_slope_radians && a.max_step_metres == b.max_step_metres;
}
bool same_graph(const DirectedGrid& a, const DirectedGrid& b) {
    const auto& x = a.geometry; const auto& y = b.geometry;
    if (x.width != y.width || x.height != y.height || x.spacing != y.spacing
        || x.origin.x != y.origin.x || x.origin.y != y.origin.y || a.blocked != b.blocked
        || a.edges.size() != b.edges.size()) return false;
    for (std::size_t cell = 0; cell < a.edges.size(); ++cell) {
        if (a.edges[cell].present != b.edges[cell].present) return false;
        for (std::size_t d = 0; d < direction_count; ++d)
            if ((a.edges[cell].present & direction_bit(static_cast<Direction>(d)))
                && a.edges[cell].cost[d] != b.edges[cell].cost[d]) return false;
    }
    return true;
}
bool same_seed(const BoundarySeed& a, const BoundarySeed& b) {
    return a.cell == b.cell && a.value == b.value && a.id == b.id && a.kind == b.kind;
}
bool offer_less(const BoundarySeed& a, const BoundarySeed& b) {
    if (a.value != b.value) return a.value < b.value;
    if (a.id != b.id) return a.id < b.id;
    return a.kind == BoundaryKind::terminal && b.kind == BoundaryKind::continuation;
}
const Layer* layer_record(const Data& data, LayerId id) {
    const auto it = std::lower_bound(data.layers.begin(), data.layers.end(), id,
        [](const Layer& layer, LayerId key) { return layer.id < key; });
    return it != data.layers.end() && it->id == id ? &*it : nullptr;
}
std::size_t node_index(const Data& data, Endpoint endpoint) {
    return static_cast<std::size_t>(std::lower_bound(data.nodes.begin(), data.nodes.end(), endpoint,
        [](const PortalRouteNode& node, Endpoint key) { return less_endpoint(node.endpoint, key); }) - data.nodes.begin());
}
struct Entry { double value; std::size_t node; };
struct Later {
    bool operator()(const Entry& a, const Entry& b) const {
        return a.value != b.value ? a.value > b.value : a.node > b.node;
    }
};
} // namespace

const std::shared_ptr<const PreparedWorld>& HierarchicalLayeredPlan::world() const noexcept { return data_->world; }
FieldIdentity HierarchicalLayeredPlan::identity() const noexcept { return data_->identity; }
std::span<const HierarchicalLayeredGoal> HierarchicalLayeredPlan::goals() const noexcept { return data_->goals; }
std::span<const PortalRouteNode> HierarchicalLayeredPlan::nodes() const noexcept { return data_->nodes; }
std::span<const LayerBoundaryDefinition> HierarchicalLayeredPlan::layers() const noexcept { return data_->definitions; }
const HierarchicalLayeredDiagnostics& HierarchicalLayeredPlan::diagnostics() const noexcept { return data_->diagnostics; }
const LayerBoundaryDefinition* HierarchicalLayeredPlan::find_layer_definition(LayerId id) const noexcept {
    const auto it = std::lower_bound(data_->definitions.begin(), data_->definitions.end(), id,
        [](const auto& layer, LayerId key) { return layer.layer < key; });
    return it != data_->definitions.end() && it->layer == id ? &*it : nullptr;
}
std::shared_ptr<const TileHierarchy> HierarchicalLayeredPlan::layer_hierarchy(LayerId id) const noexcept {
    const auto* layer = layer_record(*data_, id);
    return layer ? layer->hierarchy : nullptr;
}
bool HierarchicalLayeredPlan::is_current(const PreparedWorld& current, FieldIdentity field) const noexcept {
    if (!same_identity(field, data_->identity) || !same_identity(current.identity, data_->world->identity)
        || !same_profile(current.profile, data_->world->profile) || current.layers.size() != data_->layers.size()) return false;
    for (const auto& layer : data_->layers) {
        const auto* actual = find_layer(current, layer.id);
        if (!actual || !same_identity(actual->navigation.identity, layer.grid->identity)) return false;
    }
    return true;
}

struct HierarchicalLayeredJob::State {
    enum class Phase { build_layers, endpoint_costs, links, seeds, compact, goals, offers, finish };
    HierarchicalLayeredResult output;
    std::shared_ptr<Data> data;
    std::shared_ptr<const HierarchicalLayeredPlan> previous;
    HierarchicalLayeredLimits limits;
    std::stop_token stop;
    Phase phase = Phase::build_layers;
    std::size_t layer = 0, target = 0, source = 0, cursor = 0;
    std::optional<HierarchyBuildJob> build;
    std::optional<HierarchyRouteJob> route;
    std::optional<HierarchyTileJob> tile;
    std::shared_ptr<const HierarchyRoutePlan> endpoint_route;
    std::map<std::size_t, HierarchyTileLease> tiles;
    std::shared_ptr<EndpointCosts> working;
    std::vector<double> costs;
    std::vector<std::uint8_t> accepted;
    std::priority_queue<Entry, std::vector<Entry>, Later> queue;
    std::optional<Entry> current;
    void fail(HierarchyStatus status, std::string message) {
        output.status = status; output.error = std::move(message); output.plan.reset();
    }
    void offer(LayerId id, BoundarySeed seed) {
        auto it = std::lower_bound(data->definitions.begin(), data->definitions.end(), id,
            [](const auto& layer_definition, LayerId key) { return layer_definition.layer < key; });
        auto& seeds = it->field.boundaries;
        auto found = std::find_if(seeds.begin(), seeds.end(), [&](const auto& old) { return old.cell == seed.cell; });
        if (found == seeds.end()) seeds.push_back(seed);
        else if (offer_less(seed, *found)) *found = seed;
    }
};
HierarchicalLayeredJob::HierarchicalLayeredJob(std::unique_ptr<State> state) noexcept : state_(std::move(state)) {}
HierarchicalLayeredJob::HierarchicalLayeredJob(HierarchicalLayeredJob&&) noexcept = default;
HierarchicalLayeredJob& HierarchicalLayeredJob::operator=(HierarchicalLayeredJob&&) noexcept = default;
HierarchicalLayeredJob::~HierarchicalLayeredJob() = default;

HierarchicalLayeredJob HierarchicalLayeredJob::create(std::shared_ptr<const PreparedWorld> input,
    HierarchicalLayeredRequest request, const HierarchicalLayeredLimits& limits,
    std::shared_ptr<const HierarchicalLayeredPlan> previous, std::stop_token stop) {
    HierarchicalLayeredJob job{std::make_unique<State>()};
    auto& s = *job.state_; s.stop = stop; s.limits = limits; s.previous = std::move(previous);
    if (stop.stop_requested()) { s.fail(HierarchyStatus::cancelled, "Linked hierarchy build cancelled."); return job; }
    if (!input) { s.output.error = "A prepared world snapshot is required."; return job; }
    if (const auto error = validate_prepared_world(*input, limits.routing.world_limits)) {
        s.fail(error.code == ErrorCode::limit_exceeded ? HierarchyStatus::limit_exceeded : HierarchyStatus::invalid_input, error.message);
        return job;
    }
    if (request.goals.empty()) { s.output.error = "At least one weighted layered goal is required."; return job; }
    s.data = std::make_shared<Data>();
    auto& data = *s.data;
    data.world = std::move(input); data.identity = request.identity;
    const auto add_node = [&](Endpoint endpoint) {
        if (std::any_of(data.nodes.begin(), data.nodes.end(), [&](const auto& node) { return same_endpoint(node.endpoint, endpoint); })) return true;
        if (data.nodes.size() >= limits.routing.maximum_portal_nodes) return false;
        data.nodes.push_back({endpoint, infinity});
        return true;
    };
    for (const auto& link : data.world->links) {
        if (!add_node(link.from) || !add_node(link.to)) {
            s.fail(HierarchyStatus::limit_exceeded, "Unique link endpoints exceed maximum_portal_nodes."); return job;
        }
    }
    for (auto goal : request.goals) {
        const auto* layer = find_layer(*data.world, goal.endpoint.layer);
        if (!layer || goal.endpoint.cell >= layer->navigation.blocked.size() || layer->navigation.blocked[goal.endpoint.cell]
            || !std::isfinite(goal.value) || goal.value < 0
            || (goal.kind != BoundaryKind::terminal && goal.kind != BoundaryKind::continuation)) {
            s.output.error = "Weighted layered goals must name free cells, finite nonnegative costs and valid action kinds."; return job;
        }
        if (goal.kind == BoundaryKind::continuation && find_link(*data.world, goal.id)) {
            s.output.error = "External continuation goal IDs must not collide with traversal-link IDs."; return job;
        }
        if (!add_node(goal.endpoint)) { s.fail(HierarchyStatus::limit_exceeded, "Goals exceed maximum_portal_nodes."); return job; }
        if (goal.value == 0) goal.value = 0;
        auto found = std::find_if(data.goals.begin(), data.goals.end(), [&](const auto& value) { return same_endpoint(value.endpoint, goal.endpoint); });
        if (found == data.goals.end()) data.goals.push_back(goal);
        else if (offer_less({goal.endpoint.cell, goal.value, goal.id, goal.kind},
            {found->endpoint.cell, found->value, found->id, found->kind})) *found = goal;
    }
    std::sort(data.goals.begin(), data.goals.end(), [](const auto& a, const auto& b) { return less_endpoint(a.endpoint, b.endpoint); });
    std::sort(data.nodes.begin(), data.nodes.end(), [](const auto& a, const auto& b) { return less_endpoint(a.endpoint, b.endpoint); });
    const auto count = data.nodes.size();
    if (count > limits.routing.maximum_local_solves || count > std::numeric_limits<std::size_t>::max() / count
        || count * count > std::numeric_limits<std::size_t>::max() / sizeof(double)) {
        s.fail(HierarchyStatus::limit_exceeded, "Endpoint solve or matrix limit exceeded."); return job;
    }
    s.costs.assign(count * count, infinity); s.accepted.assign(count, 0);
    for (const auto& layer : data.world->layers) {
        Layer record;
        record.id = layer.id;
        record.grid = std::shared_ptr<const DirectedGrid>(data.world, &layer.navigation);
        auto costs = std::make_shared<EndpointCosts>();
        for (std::size_t n = 0; n < count; ++n) if (data.nodes[n].endpoint.layer == layer.id) {
            record.nodes.push_back(n); costs->cells.push_back(data.nodes[n].endpoint.cell);
        }
        if (s.previous && same_profile(data.world->profile, s.previous->world()->profile)) {
            const auto* old = layer_record(HierarchicalLayeredAccess::data(*s.previous), layer.id);
            if (old && old->costs->cells == costs->cells && same_graph(*record.grid, *old->grid)) record.costs = old->costs;
        }
        data.layers.push_back(std::move(record));
        data.definitions.push_back({layer.id, {request.identity, {}}});
    }
    std::sort(data.layers.begin(), data.layers.end(), [](const auto& a, const auto& b) { return a.id < b.id; });
    std::sort(data.definitions.begin(), data.definitions.end(), [](const auto& a, const auto& b) { return a.layer < b.layer; });
    s.output.diagnostics.layers = data.layers.size(); s.output.diagnostics.portal_nodes = count;
    s.output.status = HierarchyStatus::pending;
    return job;
}

HierarchyStatus HierarchicalLayeredJob::advance(std::size_t maximum_work, std::stop_token stop) {
    if (!state_) return HierarchyStatus::invalid_input;
    auto& s = *state_;
    if (s.output.status != HierarchyStatus::pending || maximum_work == 0) return s.output.status;
    try {
        auto& data = *s.data; auto& diagnostic = s.output.diagnostics;
        const auto count = data.nodes.size();
        std::size_t used = 0;
        const auto unit = [&] { ++used; ++diagnostic.work_units; };
        const auto charge = [&](const HierarchyDiagnostics& before, const HierarchyDiagnostics& after) {
            const auto work = after.work_units - before.work_units;
            used += work; diagnostic.work_units += work; diagnostic.spatial_work_units += work;
            diagnostic.local_queue_pops += after.local_queue_pops - before.local_queue_pops;
        };
        while (used < maximum_work) {
            if (s.stop.stop_requested() || stop.stop_requested()) {
                s.fail(HierarchyStatus::cancelled, "Linked hierarchy build cancelled."); break;
            }
            if (s.phase == State::Phase::build_layers) {
                if (s.layer == data.layers.size()) { s.layer = 0; s.phase = State::Phase::endpoint_costs; continue; }
                auto& layer = data.layers[s.layer];
                if (!s.build) s.build.emplace(HierarchyBuildJob::create(layer.grid, data.world->profile.identity,
                    s.limits.spatial, s.previous ? s.previous->layer_hierarchy(layer.id) : nullptr, s.stop));
                const auto before = s.build->result().diagnostics;
                static_cast<void>(s.build->advance(maximum_work - used, stop));
                const auto result = s.build->result(); charge(before, result.diagnostics);
                if (result.status == HierarchyStatus::pending) break;
                if (!result.ok()) { s.fail(result.status, result.error); break; }
                layer.hierarchy = result.hierarchy;
                diagnostic.templates_built += result.diagnostics.templates_built;
                diagnostic.templates_reused += result.diagnostics.templates_reused;
                diagnostic.source_tiles_changed += result.diagnostics.source_tiles_changed;
                s.build.reset(); ++s.layer;
            } else if (s.phase == State::Phase::endpoint_costs) {
                if (s.layer == data.layers.size()) { s.cursor = 0; s.phase = State::Phase::links; continue; }
                auto& layer = data.layers[s.layer];
                const auto n = layer.nodes.size();
                if (layer.costs) {
                    if (s.cursor == 0) diagnostic.endpoint_routes_reused += n;
                    if (s.cursor == n * n) { ++s.layer; s.cursor = 0; continue; }
                    const auto source = s.cursor / n, target = s.cursor % n;
                    const double value = layer.costs->values[s.cursor++];
                    s.costs[layer.nodes[source] * count + layer.nodes[target]] = value;
                    if (source != target && std::isfinite(value)) ++diagnostic.compact_edges;
                    unit();
                    continue;
                }
                if (!s.working) {
                    s.working = std::make_shared<EndpointCosts>();
                    for (const auto node : layer.nodes) s.working->cells.push_back(data.nodes[node].endpoint.cell);
                    s.working->values.assign(n * n, infinity);
                }
                if (s.target == n) {
                    layer.costs = std::move(s.working); ++s.layer; s.target = 0; s.source = 0; continue;
                }
                if (!s.endpoint_route) {
                    if (!s.route) {
                        GraphFieldDefinition definition{{0, 0}, {{s.working->cells[s.target], 0, 0, BoundaryKind::terminal}}};
                        s.route.emplace(HierarchyRouteJob::create(layer.hierarchy, std::move(definition), s.stop));
                        ++diagnostic.endpoint_routes;
                    }
                    const auto before = s.route->result().diagnostics;
                    static_cast<void>(s.route->advance(maximum_work - used, stop));
                    const auto result = s.route->result(); charge(before, result.diagnostics);
                    if (result.status == HierarchyStatus::pending) break;
                    if (!result.ok()) { s.fail(result.status, result.error); break; }
                    s.endpoint_route = result.plan; s.route.reset();
                    continue;
                }
                if (s.source == n) {
                    ++s.target; s.source = 0; s.endpoint_route.reset(); s.tiles.clear(); continue;
                }
                const auto cell = s.working->cells[s.source];
                const auto tile_id = *layer.hierarchy->tile_at(cell);
                auto found = s.tiles.find(tile_id);
                if (found == s.tiles.end()) {
                    if (!s.tile) {
                        s.tile.emplace(HierarchyTileJob::create(s.endpoint_route, cell, s.stop));
                        ++diagnostic.endpoint_tiles;
                    }
                    const auto before = s.tile->result().diagnostics;
                    static_cast<void>(s.tile->advance(maximum_work - used, stop));
                    const auto result = s.tile->result(); charge(before, result.diagnostics);
                    if (result.status == HierarchyStatus::pending) break;
                    if (!result.ok()) { s.fail(result.status, result.error); break; }
                    s.tiles.emplace(tile_id, *result.lease); s.tile.reset();
                    continue;
                }
                const auto sampled = found->second.sample(cell, layer.grid->identity, {0, 0}, data.world->profile.identity);
                if (sampled.status != TileSampleStatus::guidance && sampled.status != TileSampleStatus::tile_exit
                    && sampled.status != TileSampleStatus::arrived && sampled.status != TileSampleStatus::unreachable) {
                    s.fail(HierarchyStatus::invalid_input, "Endpoint hierarchy query did not produce a valid distance."); break;
                }
                s.working->values[s.source * n + s.target] = sampled.value;
                s.costs[layer.nodes[s.source] * count + layer.nodes[s.target]] = sampled.value;
                if (s.source != s.target && std::isfinite(sampled.value)) ++diagnostic.compact_edges;
                ++s.source; unit();
            } else if (s.phase == State::Phase::links) {
                if (s.cursor == data.world->links.size()) { s.cursor = 0; s.phase = State::Phase::seeds; continue; }
                const auto& link = data.world->links[s.cursor++];
                const auto from = node_index(data, link.from), to = node_index(data, link.to);
                auto& cost = s.costs[from * count + to];
                if (!std::isfinite(cost) && from != to) ++diagnostic.compact_edges;
                cost = std::min(cost, link.travel_seconds); unit();
            } else if (s.phase == State::Phase::seeds) {
                if (s.cursor == data.goals.size()) { s.cursor = 0; s.phase = State::Phase::compact; continue; }
                const auto& goal = data.goals[s.cursor++];
                const auto index = node_index(data, goal.endpoint);
                if (goal.value < data.nodes[index].remaining_seconds) {
                    data.nodes[index].remaining_seconds = goal.value; s.queue.push({goal.value, index});
                }
                unit();
            } else if (s.phase == State::Phase::compact) {
                if (!s.current) {
                    if (s.queue.empty()) { s.cursor = 0; s.phase = State::Phase::goals; continue; }
                    const auto current = s.queue.top(); s.queue.pop(); ++diagnostic.compact_queue_pops; unit();
                    if (s.accepted[current.node] || data.nodes[current.node].remaining_seconds != current.value) continue;
                    s.accepted[current.node] = 1; s.current = current; s.cursor = 0;
                    continue;
                }
                if (s.cursor == count) { s.current.reset(); continue; }
                const auto before = s.cursor++;
                const double cost = s.costs[before * count + s.current->node];
                ++diagnostic.compact_edge_examinations; unit();
                if (s.accepted[before] || !std::isfinite(cost)) continue;
                const double candidate = cost + s.current->value;
                if (!std::isfinite(candidate) || candidate <= s.current->value) {
                    s.fail(HierarchyStatus::numerical_overflow, "Linked compact cost loses finite positive progress."); break;
                }
                if (candidate < data.nodes[before].remaining_seconds) {
                    data.nodes[before].remaining_seconds = candidate; s.queue.push({candidate, before});
                }
            } else if (s.phase == State::Phase::goals) {
                if (s.cursor == data.goals.size()) { s.cursor = 0; s.phase = State::Phase::offers; continue; }
                const auto& goal = data.goals[s.cursor++];
                s.offer(goal.endpoint.layer, {goal.endpoint.cell, goal.value, goal.id, goal.kind}); unit();
            } else if (s.phase == State::Phase::offers) {
                if (s.cursor == data.world->links.size()) { s.phase = State::Phase::finish; continue; }
                const auto& link = data.world->links[s.cursor++];
                const double remaining = data.nodes[node_index(data, link.to)].remaining_seconds;
                unit();
                if (!std::isfinite(remaining)) continue;
                const double offer = link.travel_seconds + remaining;
                if (!std::isfinite(offer) || offer <= remaining) {
                    s.fail(HierarchyStatus::numerical_overflow, "Link handoff cost loses finite positive progress."); break;
                }
                s.offer(link.from.layer, {link.from.cell, offer, link.id, BoundaryKind::continuation});
            } else {
                for (auto& layer : data.definitions) std::sort(layer.field.boundaries.begin(), layer.field.boundaries.end(),
                    [](const auto& a, const auto& b) { return a.cell < b.cell; });
                if (s.stop.stop_requested() || stop.stop_requested()) {
                    s.fail(HierarchyStatus::cancelled, "Linked hierarchy build cancelled."); break;
                }
                data.diagnostics = diagnostic;
                s.output.plan = HierarchicalLayeredAccess::plan(s.data); s.output.status = HierarchyStatus::complete;
                break;
            }
        }
    } catch (...) {
        // Recovery must not allocate: even formatting an error string can
        // throw again while a queue/value update is only partly complete.
        state_.reset();
        throw;
    }
    return s.output.status;
}
HierarchicalLayeredResult HierarchicalLayeredJob::result() const { return state_ ? state_->output : HierarchicalLayeredResult{}; }

HierarchicalLayeredBindResult bind_hierarchical_tile(std::shared_ptr<const HierarchicalLayeredPlan> plan,
    LayerId layer, HierarchyTileLease tile) {
    HierarchicalLayeredBindResult result;
    if (!plan || !tile.plan()) { result.error = "A complete linked plan and tile lease are required."; return result; }
    const auto* definition = plan->find_layer_definition(layer);
    const auto& actual = tile.plan()->definition();
    if (!definition || tile.plan()->hierarchy() != plan->layer_hierarchy(layer)
        || !same_identity(actual.identity, definition->field.identity)
        || actual.boundaries.size() != definition->field.boundaries.size()
        || !std::equal(actual.boundaries.begin(), actual.boundaries.end(), definition->field.boundaries.begin(), same_seed)) {
        result.error = "Tile lease does not belong to the exact final layer hierarchy and weighted action definition.";
        return result;
    }
    result.lease = HierarchicalLayeredAccess::lease(std::move(plan), layer, std::move(tile));
    return result;
}
TileSample HierarchicalLayeredLease::sample(Endpoint endpoint, const PreparedWorld& current,
    FieldIdentity current_field) const noexcept {
    TileSample result;
    if (!plan_) return result;
    if (!same_identity(current_field, plan_->identity())) { result.status = TileSampleStatus::stale_field; return result; }
    if (!same_profile(current.profile, plan_->world()->profile)) { result.status = TileSampleStatus::stale_profile; return result; }
    if (!same_identity(current.identity, plan_->world()->identity)) { result.status = TileSampleStatus::stale_domain; return result; }
    if (endpoint.layer != layer_) { result.status = TileSampleStatus::outside; return result; }
    const auto* layer = find_layer(current, layer_);
    if (!layer) { result.status = TileSampleStatus::stale_domain; return result; }
    // World revision is authoritative for remote changes. This local check also
    // rejects an explicitly updated active layer domain before sampling.
    return tile_.sample(endpoint.cell, layer->navigation.identity, current_field, current.profile.identity);
}

} // namespace flow_navigation::world
