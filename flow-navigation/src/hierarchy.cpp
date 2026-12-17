#include <flow_navigation/hierarchy.hpp>

#include <algorithm>
#include <bit>
#include <cmath>
#include <list>
#include <queue>
#include <unordered_map>
#include <unordered_set>

namespace flow_navigation {
namespace hierarchy_detail {
struct Template {
    std::shared_ptr<const DirectedGrid> graph;
    std::vector<CellIndex> portals;
    std::vector<std::size_t> portal_index;
    // Target-major: distances[target * P + source], for ORIGINAL forward edges.
    std::vector<double> distances;
    std::uint64_t hash = 0;
};
struct Tile {
    std::size_t x = 0, y = 0, portal_offset = 0, cut_begin = 0, cut_end = 0;
    std::shared_ptr<const Template> local;
};
struct Cut { std::size_t from, to; CellIndex source, target; double cost; };
struct Data {
    std::shared_ptr<const DirectedGrid> grid;
    world::ProfileIdentity profile;
    HierarchyLimits limits;
    HierarchyDiagnostics diagnostics;
    std::size_t columns = 0;
    std::vector<Tile> tiles;
    std::vector<CellIndex> portal_cells;
    std::vector<std::size_t> portal_tiles, portal_local;
    std::vector<Cut> cuts;
    std::vector<std::size_t> incoming_offsets, incoming_cuts;
};
struct Route {
    std::shared_ptr<const TileHierarchy> hierarchy;
    GraphFieldDefinition definition;
    std::vector<std::vector<BoundarySeed>> goals; // LOCAL cells per tile.
    std::vector<double> values;
    std::vector<std::size_t> rank;
    HierarchyDiagnostics diagnostics;
};
struct Offer {
    CellIndex cell = no_cell;
    double value = 0, crossing_cost = 0;
    bool exit = false;
    CellIndex target = no_cell;
    BoundaryAction external{};
};
struct Key {
    std::shared_ptr<const DirectedGrid> local;
    std::uint64_t hash = 0;
    GridGeometry global;
    world::ProfileIdentity profile;
    std::size_t tile = 0, x = 0, y = 0;
    std::vector<Offer> offers;
};
struct Payload {
    Key key;
    std::shared_ptr<const GraphField> field;
    std::vector<double> unreachable;
    std::vector<std::size_t> outcome;
    std::size_t bytes = 0;
};
} // namespace hierarchy_detail

struct HierarchyAccess {
    static const hierarchy_detail::Data& data(const TileHierarchy& value) { return *value.data_; }
    static const hierarchy_detail::Route& route(const HierarchyRoutePlan& value) { return *value.data_; }
    static std::shared_ptr<const TileHierarchy> hierarchy(std::shared_ptr<const hierarchy_detail::Data> data) {
        auto result = std::shared_ptr<TileHierarchy>(new TileHierarchy);
        result->data_ = std::move(data);
        return result;
    }
    static std::shared_ptr<const HierarchyRoutePlan> plan(std::shared_ptr<const hierarchy_detail::Route> data) {
        auto result = std::shared_ptr<HierarchyRoutePlan>(new HierarchyRoutePlan);
        result->data_ = std::move(data);
        return result;
    }
    static HierarchyTileLease lease(std::shared_ptr<const hierarchy_detail::Payload> payload,
        std::shared_ptr<const HierarchyRoutePlan> plan) {
        HierarchyTileLease result;
        result.payload_ = std::move(payload); result.plan_ = std::move(plan);
        return result;
    }
    static const std::shared_ptr<const hierarchy_detail::Payload>& payload(const HierarchyTileLease& lease) {
        return lease.payload_;
    }
};

namespace {
using namespace hierarchy_detail;
constexpr double infinity = std::numeric_limits<double>::infinity();
constexpr std::size_t absent = std::numeric_limits<std::size_t>::max();
template<class T> bool same(T a, T b) { return a.id == b.id && a.revision == b.revision; }
bool same_geometry(const GridGeometry& a, const GridGeometry& b) {
    return a.width == b.width && a.height == b.height && a.spacing == b.spacing
        && a.origin.x == b.origin.x && a.origin.y == b.origin.y;
}
std::size_t tile_at(const Data& data, CellIndex cell) {
    return (cell / data.grid->geometry.width / data.limits.tile_side) * data.columns
        + cell % data.grid->geometry.width / data.limits.tile_side;
}
CellIndex local_cell(const Data& data, const Tile& tile, CellIndex global) {
    return (global / data.grid->geometry.width - tile.y) * tile.local->graph->geometry.width
        + global % data.grid->geometry.width - tile.x;
}
CellIndex global_cell(const Data& data, const Tile& tile, CellIndex local) {
    return (tile.y + local / tile.local->graph->geometry.width) * data.grid->geometry.width
        + tile.x + local % tile.local->graph->geometry.width;
}
std::size_t portal_node(const Data& data, CellIndex cell) {
    const auto& tile = data.tiles[tile_at(data, cell)];
    const auto index = tile.local->portal_index[local_cell(data, tile, cell)];
    return index == absent ? absent : tile.portal_offset + index;
}
void mix(std::uint64_t& hash, std::uint64_t value) { hash ^= value; hash *= 1099511628211ULL; }
std::uint64_t hash_grid(const DirectedGrid& grid) {
    std::uint64_t hash = 1469598103934665603ULL;
    mix(hash, grid.geometry.width); mix(hash, grid.geometry.height);
    mix(hash, std::bit_cast<std::uint64_t>(grid.geometry.spacing));
    for (std::size_t i = 0; i < grid.blocked.size(); ++i) {
        mix(hash, grid.blocked[i]); mix(hash, grid.edges[i].present);
        for (const auto value : grid.edges[i].cost) mix(hash, std::bit_cast<std::uint64_t>(value));
    }
    return hash;
}
bool equal_grid(const DirectedGrid& a, const DirectedGrid& b) {
    if (!same_geometry(a.geometry, b.geometry) || a.blocked != b.blocked || a.edges.size() != b.edges.size()) return false;
    for (std::size_t i = 0; i < a.edges.size(); ++i)
        if (a.edges[i].present != b.edges[i].present || a.edges[i].cost != b.edges[i].cost) return false;
    return true;
}
HierarchyStatus field_status(FieldBuildStatus status) {
    if (status == FieldBuildStatus::complete) return HierarchyStatus::complete;
    if (status == FieldBuildStatus::pending) return HierarchyStatus::pending;
    if (status == FieldBuildStatus::cancelled) return HierarchyStatus::cancelled;
    if (status == FieldBuildStatus::numerical_overflow) return HierarchyStatus::numerical_overflow;
    return HierarchyStatus::invalid_input;
}
struct Entry { double value; std::size_t node; };
struct Later {
    bool operator()(const Entry& a, const Entry& b) const {
        return a.value != b.value ? a.value > b.value : a.node > b.node;
    }
};
bool equal_seed(const BoundarySeed& a, const BoundarySeed& b) {
    return a.cell == b.cell && a.value == b.value && a.id == b.id && a.kind == b.kind;
}
bool offer_less(const Offer& a, const Offer& b) {
    if (a.value != b.value) return a.value < b.value;
    if (a.exit != b.exit) return !a.exit;
    if (a.exit) return a.target < b.target;
    if (a.external.id != b.external.id) return a.external.id < b.external.id;
    return a.external.kind == BoundaryKind::terminal && b.external.kind == BoundaryKind::continuation;
}
bool equal_offer(const Offer& a, const Offer& b) {
    return a.cell == b.cell && a.value == b.value && a.crossing_cost == b.crossing_cost && a.exit == b.exit
        && a.target == b.target && a.external.id == b.external.id && a.external.kind == b.external.kind
        && a.external.cell == b.external.cell;
}
bool equal_key(const Key& a, const Key& b) {
    if (a.hash != b.hash || a.tile != b.tile || a.x != b.x || a.y != b.y
        || !same(a.profile, b.profile) || !same_geometry(a.global, b.global)
        || a.offers.size() != b.offers.size()) return false;
    if (a.local != b.local && !equal_grid(*a.local, *b.local)) return false;
    return std::equal(a.offers.begin(), a.offers.end(), b.offers.begin(), equal_offer);
}
} // namespace

const std::shared_ptr<const DirectedGrid>& TileHierarchy::grid() const noexcept { return data_->grid; }
world::ProfileIdentity TileHierarchy::profile() const noexcept { return data_->profile; }
const HierarchyLimits& TileHierarchy::limits() const noexcept { return data_->limits; }
const HierarchyDiagnostics& TileHierarchy::diagnostics() const noexcept { return data_->diagnostics; }
std::size_t TileHierarchy::tile_count() const noexcept { return data_->tiles.size(); }
std::optional<std::size_t> TileHierarchy::tile_at(CellIndex cell) const noexcept {
    if (cell >= data_->grid->blocked.size()) return std::nullopt;
    return flow_navigation::tile_at(*data_, cell);
}
std::span<const CellIndex> TileHierarchy::portal_cells() const noexcept { return data_->portal_cells; }
const std::shared_ptr<const TileHierarchy>& HierarchyRoutePlan::hierarchy() const noexcept { return data_->hierarchy; }
const GraphFieldDefinition& HierarchyRoutePlan::definition() const noexcept { return data_->definition; }
std::span<const double> HierarchyRoutePlan::portal_values() const noexcept { return data_->values; }
const HierarchyDiagnostics& HierarchyRoutePlan::diagnostics() const noexcept { return data_->diagnostics; }

struct HierarchyBuildJob::State {
    HierarchyBuildResult output;
    std::shared_ptr<Data> data;
    std::vector<std::shared_ptr<Template>> fresh;
    std::optional<GraphBuildJob> local;
    std::shared_ptr<const GraphField> solved;
    std::size_t current = 0, target = 0, extraction = 0;
    std::stop_token stop;
};
HierarchyBuildJob::HierarchyBuildJob(std::unique_ptr<State> state) noexcept : state_(std::move(state)) {}
HierarchyBuildJob::HierarchyBuildJob(HierarchyBuildJob&&) noexcept = default;
HierarchyBuildJob& HierarchyBuildJob::operator=(HierarchyBuildJob&&) noexcept = default;
HierarchyBuildJob::~HierarchyBuildJob() = default;

HierarchyBuildJob HierarchyBuildJob::create(std::shared_ptr<const DirectedGrid> grid, world::ProfileIdentity profile,
    const HierarchyLimits& limits, std::shared_ptr<const TileHierarchy> previous, std::stop_token stop) {
    HierarchyBuildJob job{std::make_unique<State>()};
    auto& s = *job.state_;
    s.stop = stop;
    const auto fail = [&](HierarchyStatus status, const char* message) {
        s.output.status = status; s.output.error = message;
    };
    if (stop.stop_requested()) { fail(HierarchyStatus::cancelled, "Hierarchy setup cancelled."); return job; }
    if (!grid || validate_geometry(grid->geometry)) { fail(HierarchyStatus::invalid_input, "Invalid hierarchy geometry."); return job; }
    const auto count = grid->geometry.width * grid->geometry.height;
    if (limits.tile_side < 2 || limits.tile_side > 64 || count > limits.maximum_cells) {
        fail(HierarchyStatus::limit_exceeded, "Hierarchy tile side/cell limit exceeded."); return job;
    }
    if (const auto error = validate_grid(*grid)) { s.output.error = error.message; return job; }
    s.data = std::make_shared<Data>();
    auto& data = *s.data;
    data.grid = std::move(grid); data.profile = profile; data.limits = limits;
    const auto& geometry = data.grid->geometry;
    data.columns = 1 + (geometry.width - 1) / limits.tile_side;
    const auto rows = 1 + (geometry.height - 1) / limits.tile_side;
    if (data.columns > limits.maximum_tiles / rows) {
        fail(HierarchyStatus::limit_exceeded, "Hierarchy tile count exceeds its limit."); return job;
    }
    data.tiles.reserve(data.columns * rows);
    std::unordered_map<std::uint64_t, std::vector<std::shared_ptr<const Template>>> pool;
    if (previous) {
        std::unordered_set<const Template*> seen;
        for (const auto& tile : HierarchyAccess::data(*previous).tiles)
            if (seen.insert(tile.local.get()).second) pool[tile.local->hash].push_back(tile.local);
    }
    std::unordered_set<const Template*> counted;
    const bool compare_previous = previous && same_geometry(previous->grid()->geometry, geometry)
        && previous->limits().tile_side == limits.tile_side;
    for (std::size_t ty = 0; ty < rows; ++ty) for (std::size_t tx = 0; tx < data.columns; ++tx) {
        if (stop.stop_requested()) { fail(HierarchyStatus::cancelled, "Hierarchy extraction cancelled."); return job; }
        Tile tile;
        tile.x = tx * limits.tile_side; tile.y = ty * limits.tile_side;
        auto local = std::make_shared<DirectedGrid>();
        local->geometry = {std::min(limits.tile_side, geometry.width - tile.x),
            std::min(limits.tile_side, geometry.height - tile.y), geometry.spacing, {}};
        const auto size = local->geometry.width * local->geometry.height;
        local->blocked.resize(size); local->edges.resize(size);
        bool changed = !compare_previous;
        for (CellIndex cell = 0; cell < size; ++cell) {
            const auto x = tile.x + cell % local->geometry.width, y = tile.y + cell / local->geometry.width;
            const auto global = y * geometry.width + x;
            local->blocked[cell] = data.grid->blocked[global];
            const auto& source = data.grid->edges[global];
            if (compare_previous && (previous->grid()->blocked[global] != local->blocked[cell]
                || previous->grid()->edges[global].present != source.present
                || previous->grid()->edges[global].cost != source.cost)) changed = true;
            for (std::size_t d = 0; d < direction_count; ++d) {
                const auto direction = static_cast<Direction>(d);
                if (!(source.present & direction_bit(direction))) continue;
                const auto target = neighbor(geometry, global, direction);
                const auto nx = *target % geometry.width, ny = *target / geometry.width;
                if (nx < tile.x || ny < tile.y || nx - tile.x >= local->geometry.width || ny - tile.y >= local->geometry.height) continue;
                local->edges[cell].present |= direction_bit(direction);
                local->edges[cell].cost[d] = source.cost[d];
            }
        }
        data.diagnostics.source_tiles_changed += changed ? 1 : 0;
        const auto hash = hash_grid(*local);
        auto& bucket = pool[hash];
        for (const auto& existing : bucket) if (equal_grid(*existing->graph, *local)) { tile.local = existing; break; }
        if (!tile.local) {
            auto made = std::make_shared<Template>();
            made->graph = std::move(local); made->hash = hash;
            made->portal_index.assign(size, absent);
            const auto w = made->graph->geometry.width, h = made->graph->geometry.height;
            for (CellIndex cell = 0; cell < size; ++cell) {
                const auto x = cell % w, y = cell / w;
                if (!made->graph->blocked[cell] && (x == 0 || y == 0 || x + 1 == w || y + 1 == h)) {
                    made->portal_index[cell] = made->portals.size(); made->portals.push_back(cell);
                }
            }
            tile.local = made;
            s.fresh.push_back(made); bucket.push_back(made);
            ++data.diagnostics.templates_built;
        }
        if (counted.insert(tile.local.get()).second) {
            const auto portals = tile.local->portals.size();
            if (portals != 0 && portals > (limits.maximum_matrix_entries - data.diagnostics.matrix_entries) / portals) {
                fail(HierarchyStatus::limit_exceeded, "Distinct portal matrices exceed their entry budget."); return job;
            }
            data.diagnostics.matrix_entries += portals * portals;
            ++data.diagnostics.distinct_templates;
        }
        tile.portal_offset = data.portal_cells.size();
        if (tile.local->portals.size() > limits.maximum_portals - data.portal_cells.size()) {
            fail(HierarchyStatus::limit_exceeded, "Hierarchy portal-node budget exceeded."); return job;
        }
        const auto tile_id = data.tiles.size();
        for (std::size_t p = 0; p < tile.local->portals.size(); ++p) {
            data.portal_cells.push_back(global_cell(data, tile, tile.local->portals[p]));
            data.portal_tiles.push_back(tile_id); data.portal_local.push_back(p);
        }
        data.tiles.push_back(std::move(tile));
    }
    data.diagnostics.templates_reused = data.diagnostics.distinct_templates - data.diagnostics.templates_built;
    for (auto& value : s.fresh) value->distances.assign(value->portals.size() * value->portals.size(), infinity);
    for (std::size_t index = 0; index < data.tiles.size(); ++index) {
        auto& tile = data.tiles[index]; tile.cut_begin = data.cuts.size();
        for (std::size_t p = 0; p < tile.local->portals.size(); ++p) {
            const auto source = global_cell(data, tile, tile.local->portals[p]);
            const auto& edges = data.grid->edges[source];
            for (std::size_t d = 0; d < direction_count; ++d) {
                const auto direction = static_cast<Direction>(d);
                if (!(edges.present & direction_bit(direction))) continue;
                const auto target = *neighbor(geometry, source, direction);
                if (tile_at(data, target) == index) continue;
                const auto target_node = portal_node(data, target);
                if (target_node == absent) { fail(HierarchyStatus::invalid_input, "Cross edge lacks a perimeter endpoint."); return job; }
                data.cuts.push_back({tile.portal_offset + p, target_node, source, target, edges.cost[d]});
            }
        }
        tile.cut_end = data.cuts.size();
    }
    data.incoming_offsets.assign(data.portal_cells.size() + 1, 0);
    for (const auto& cut : data.cuts) ++data.incoming_offsets[cut.to + 1];
    for (std::size_t i = 1; i < data.incoming_offsets.size(); ++i) data.incoming_offsets[i] += data.incoming_offsets[i - 1];
    auto cursor = data.incoming_offsets;
    data.incoming_cuts.resize(data.cuts.size());
    for (std::size_t i = 0; i < data.cuts.size(); ++i) data.incoming_cuts[cursor[data.cuts[i].to]++] = i;
    data.diagnostics.tiles = data.tiles.size(); data.diagnostics.portal_nodes = data.portal_cells.size();
    data.diagnostics.crossing_edges = data.cuts.size();
    s.output.diagnostics = data.diagnostics;
    s.output.status = HierarchyStatus::pending;
    return job;
}

HierarchyStatus HierarchyBuildJob::advance(std::size_t maximum_work, std::stop_token stop) {
    if (!state_) return HierarchyStatus::invalid_input;
    auto& s = *state_;
    if (s.output.status != HierarchyStatus::pending || maximum_work == 0) return s.output.status;
    if (s.stop.stop_requested() || stop.stop_requested()) { s.output.status = HierarchyStatus::cancelled; return s.output.status; }
    try {
        std::size_t used = 0;
        while (used < maximum_work && s.current < s.fresh.size()) {
            if (s.stop.stop_requested() || stop.stop_requested()) { s.output.status = HierarchyStatus::cancelled; return s.output.status; }
            auto& local = *s.fresh[s.current];
            const auto count = local.portals.size();
            if (s.target == count) { ++s.current; s.target = 0; continue; }
            if (!s.local && !s.solved) {
                s.local.emplace(GraphBuildJob::create(local.graph, {{}, {{local.portals[s.target], 0, 0, BoundaryKind::terminal}}}, s.stop));
                ++s.output.diagnostics.local_solves;
            }
            if (s.local) {
                const auto before = s.local->queue_pops();
                const auto status = s.local->advance(maximum_work - used, stop);
                const auto work = s.local->queue_pops() - before;
                used += work; s.output.diagnostics.local_queue_pops += work; s.output.diagnostics.work_units += work;
                if (status == FieldBuildStatus::pending) break;
                const auto result = s.local->result();
                if (!result.ok()) { s.output.status = field_status(result.status); s.output.error = result.error.message; return s.output.status; }
                s.solved = result.field; s.local.reset(); s.extraction = 0;
            }
            while (s.solved && s.extraction < count && used < maximum_work) {
                local.distances[s.target * count + s.extraction] = s.solved->values()[local.portals[s.extraction]];
                ++s.extraction; ++used; ++s.output.diagnostics.work_units;
            }
            if (s.solved && s.extraction == count) { s.solved.reset(); ++s.target; }
        }
        // Skip already finished/empty templates before publishing, including
        // when the final counted unit exactly exhausted the call's allowance.
        while (s.current < s.fresh.size() && s.target == s.fresh[s.current]->portals.size()) { ++s.current; s.target = 0; }
        if (s.current == s.fresh.size()) {
            s.data->diagnostics = s.output.diagnostics;
            s.output.hierarchy = HierarchyAccess::hierarchy(s.data);
            s.output.status = HierarchyStatus::complete;
        }
    } catch (...) { s.output.status = HierarchyStatus::invalid_input; s.output.hierarchy.reset(); throw; }
    return s.output.status;
}
HierarchyBuildResult HierarchyBuildJob::result() const { return state_ ? state_->output : HierarchyBuildResult{}; }

struct HierarchyRouteJob::State {
    HierarchyRouteResult output;
    std::shared_ptr<Route> route;
    std::vector<std::size_t> goal_tiles;
    std::optional<GraphBuildJob> local;
    std::shared_ptr<const GraphField> solved;
    std::size_t goal_tile = 0, seed = 0;
    std::priority_queue<Entry, std::vector<Entry>, Later> queue;
    std::optional<Entry> current;
    std::size_t matrix_cursor = 0, cut_cursor = 0, next_rank = 0;
    std::stop_token stop;
};
HierarchyRouteJob::HierarchyRouteJob(std::unique_ptr<State> state) noexcept : state_(std::move(state)) {}
HierarchyRouteJob::HierarchyRouteJob(HierarchyRouteJob&&) noexcept = default;
HierarchyRouteJob& HierarchyRouteJob::operator=(HierarchyRouteJob&&) noexcept = default;
HierarchyRouteJob::~HierarchyRouteJob() = default;

HierarchyRouteJob HierarchyRouteJob::create(std::shared_ptr<const TileHierarchy> hierarchy,
    GraphFieldDefinition definition, std::stop_token stop) {
    HierarchyRouteJob job{std::make_unique<State>()};
    auto& s = *job.state_; s.stop = stop;
    if (stop.stop_requested()) { s.output.status = HierarchyStatus::cancelled; return job; }
    if (!hierarchy || definition.boundaries.empty()) { s.output.error = "Hierarchy routing needs a hierarchy and boundary offers."; return job; }
    const auto& data = HierarchyAccess::data(*hierarchy);
    for (auto& goal : definition.boundaries) {
        if (goal.cell >= data.grid->blocked.size() || data.grid->blocked[goal.cell]
            || !std::isfinite(goal.value) || goal.value < 0
            || (goal.kind != BoundaryKind::terminal && goal.kind != BoundaryKind::continuation)) {
            s.output.error = "Invalid weighted hierarchy boundary."; return job;
        }
        if (goal.value == 0) goal.value = 0;
    }
    std::sort(definition.boundaries.begin(), definition.boundaries.end(),
        [](const auto& a, const auto& b) { return a.cell < b.cell; });
    for (std::size_t i = 1; i < definition.boundaries.size(); ++i)
        if (definition.boundaries[i].cell == definition.boundaries[i - 1].cell
            && !equal_seed(definition.boundaries[i], definition.boundaries[i - 1])) {
            s.output.error = "Conflicting hierarchy offers at one cell."; return job;
        }
    definition.boundaries.erase(std::unique(definition.boundaries.begin(), definition.boundaries.end(), equal_seed), definition.boundaries.end());
    s.route = std::make_shared<Route>();
    auto& route = *s.route;
    route.hierarchy = std::move(hierarchy); route.definition = std::move(definition);
    route.goals.resize(data.tiles.size());
    for (auto goal : route.definition.boundaries) {
        const auto tile = tile_at(data, goal.cell);
        goal.cell = local_cell(data, data.tiles[tile], goal.cell);
        route.goals[tile].push_back(goal);
    }
    for (std::size_t i = 0; i < route.goals.size(); ++i) if (!route.goals[i].empty()) s.goal_tiles.push_back(i);
    route.values.assign(data.portal_cells.size(), infinity);
    route.rank.assign(data.portal_cells.size(), absent);
    s.output.diagnostics.tiles = data.tiles.size();
    s.output.diagnostics.portal_nodes = data.portal_cells.size();
    s.output.diagnostics.crossing_edges = data.cuts.size();
    s.output.status = HierarchyStatus::pending;
    return job;
}

HierarchyStatus HierarchyRouteJob::advance(std::size_t maximum_work, std::stop_token stop) {
    if (!state_) return HierarchyStatus::invalid_input;
    auto& s = *state_;
    if (s.output.status != HierarchyStatus::pending || maximum_work == 0) return s.output.status;
    try {
        auto& route = *s.route;
        const auto& data = HierarchyAccess::data(*route.hierarchy);
        std::size_t used = 0;
        const auto unit = [&] { ++used; ++s.output.diagnostics.work_units; };
        const auto relax = [&](std::size_t source, double edge, double remaining) {
            if (!std::isfinite(edge)) return true;
            const double candidate = edge + remaining;
            if (!std::isfinite(candidate)) {
                s.output.status = HierarchyStatus::numerical_overflow;
                s.output.error = "Compact hierarchy candidate exceeded finite range.";
                return false;
            }
            if (route.rank[source] == absent && candidate < route.values[source]) {
                route.values[source] = candidate; s.queue.push({candidate, source});
            }
            return true;
        };
        while (used < maximum_work) {
            if (s.stop.stop_requested() || stop.stop_requested()) { s.output.status = HierarchyStatus::cancelled; return s.output.status; }
            if (s.goal_tile < s.goal_tiles.size()) {
                const auto index = s.goal_tiles[s.goal_tile];
                const auto& tile = data.tiles[index];
                if (!s.local && !s.solved) {
                    s.local.emplace(GraphBuildJob::create(tile.local->graph,
                        {route.definition.identity, route.goals[index]}, s.stop));
                    ++s.output.diagnostics.local_solves;
                }
                if (s.local) {
                    const auto before = s.local->queue_pops();
                    const auto status = s.local->advance(maximum_work - used, stop);
                    const auto work = s.local->queue_pops() - before;
                    used += work; s.output.diagnostics.local_queue_pops += work; s.output.diagnostics.work_units += work;
                    if (status == FieldBuildStatus::pending) break;
                    const auto result = s.local->result();
                    if (!result.ok()) { s.output.status = field_status(result.status); s.output.error = result.error.message; return s.output.status; }
                    s.solved = result.field; s.local.reset(); s.seed = 0;
                }
                while (s.seed < tile.local->portals.size() && used < maximum_work) {
                    const auto node = tile.portal_offset + s.seed;
                    const auto value = s.solved->values()[tile.local->portals[s.seed]];
                    if (value < route.values[node]) { route.values[node] = value; s.queue.push({value, node}); }
                    ++s.seed; unit();
                }
                if (s.seed == tile.local->portals.size()) { s.solved.reset(); ++s.goal_tile; }
                continue;
            }
            if (!s.current) {
                if (s.queue.empty()) {
                    route.diagnostics = s.output.diagnostics;
                    s.output.plan = HierarchyAccess::plan(s.route);
                    s.output.status = HierarchyStatus::complete;
                    break;
                }
                const auto entry = s.queue.top(); s.queue.pop(); unit(); ++s.output.diagnostics.compact_queue_pops;
                if (entry.value != route.values[entry.node] || route.rank[entry.node] != absent) continue;
                route.rank[entry.node] = s.next_rank++;
                s.current = entry; s.matrix_cursor = 0; s.cut_cursor = data.incoming_offsets[entry.node];
            }
            if (used == maximum_work) break;
            const auto entry = *s.current;
            const auto& tile = data.tiles[data.portal_tiles[entry.node]];
            const auto portals = tile.local->portals.size();
            while (s.matrix_cursor < portals && used < maximum_work) {
                const auto source_local = s.matrix_cursor++;
                unit(); ++s.output.diagnostics.compact_edge_examinations;
                if (source_local == data.portal_local[entry.node]) continue;
                const auto distance = tile.local->distances[data.portal_local[entry.node] * portals + source_local];
                if (!relax(tile.portal_offset + source_local, distance, entry.value)) return s.output.status;
            }
            while (s.matrix_cursor == portals && s.cut_cursor < data.incoming_offsets[entry.node + 1] && used < maximum_work) {
                const auto& cut = data.cuts[data.incoming_cuts[s.cut_cursor++]];
                unit(); ++s.output.diagnostics.compact_edge_examinations;
                if (!relax(cut.from, cut.cost, entry.value)) return s.output.status;
            }
            if (s.matrix_cursor == portals && s.cut_cursor == data.incoming_offsets[entry.node + 1]) s.current.reset();
        }
        if (s.output.status == HierarchyStatus::pending && s.goal_tile == s.goal_tiles.size() && !s.current && s.queue.empty()) {
            route.diagnostics = s.output.diagnostics;
            s.output.plan = HierarchyAccess::plan(s.route);
            s.output.status = HierarchyStatus::complete;
        }
    } catch (...) { s.output.status = HierarchyStatus::invalid_input; s.output.plan.reset(); throw; }
    return s.output.status;
}
HierarchyRouteResult HierarchyRouteJob::result() const { return state_ ? state_->output : HierarchyRouteResult{}; }

namespace {
bool make_key(const HierarchyRoutePlan& plan, std::size_t index, Key& key, std::string& error) {
    const auto& route = HierarchyAccess::route(plan);
    const auto& data = HierarchyAccess::data(*route.hierarchy);
    const auto& tile = data.tiles[index];
    key.local = tile.local->graph; key.hash = tile.local->hash;
    key.global = data.grid->geometry; key.profile = data.profile;
    key.tile = index; key.x = tile.x; key.y = tile.y;
    const auto count = key.local->blocked.size();
    std::vector<std::optional<Offer>> offered(count);
    const auto put = [&](Offer value) {
        auto& target = offered[value.cell];
        if (!target || offer_less(value, *target)) target = value;
    };
    for (const auto& goal : route.goals[index])
        put({goal.cell, goal.value, 0, false, no_cell,
            {goal.id, goal.kind, global_cell(data, tile, goal.cell)}});
    for (auto i = tile.cut_begin; i < tile.cut_end; ++i) {
        const auto& cut = data.cuts[i];
        const auto remaining = route.values[cut.to];
        if (!std::isfinite(remaining)) continue;
        const auto offered_value = cut.cost + remaining;
        if (!std::isfinite(offered_value) || offered_value <= remaining) {
            error = "A tile crossing lost strictly positive representable progress.";
            return false;
        }
        put({local_cell(data, tile, cut.source), offered_value, cut.cost, true, cut.target, {}});
    }
    for (const auto& value : offered) if (value) key.offers.push_back(*value);
    return true;
}
bool resolve_outcomes(Payload& payload) {
    const auto count = payload.key.local->blocked.size();
    payload.outcome.assign(count, absent);
    if (!payload.field) return true;
    std::vector<std::uint8_t> state(count, 0);
    std::vector<std::size_t> offer_at(count, absent), path;
    for (std::size_t i = 0; i < payload.key.offers.size(); ++i) offer_at[payload.key.offers[i].cell] = i;
    const auto successors = payload.field->successors();
    const auto cells = payload.field->cell_states();
    for (CellIndex start = 0; start < count; ++start) {
        if (state[start] == 2) continue;
        path.clear();
        auto current = start;
        while (state[current] == 0) {
            if (cells[current] != CellState::reachable) { state[current] = 2; break; }
            if (successors[current] == no_cell) {
                if (offer_at[current] == absent) return false;
                payload.outcome[current] = offer_at[current]; state[current] = 2; break;
            }
            state[current] = 1; path.push_back(current);
            if (successors[current] >= count) return false;
            current = successors[current];
        }
        if (state[current] == 1) return false;
        for (const auto cell : path) { payload.outcome[cell] = payload.outcome[current]; state[cell] = 2; }
    }
    return true;
}
bool descending_handoffs(const Payload& payload, const HierarchyRoutePlan& plan) {
    const auto& route = HierarchyAccess::route(plan);
    const auto& data = HierarchyAccess::data(*route.hierarchy);
    const auto& tile = data.tiles[payload.key.tile];
    for (std::size_t p = 0; p < tile.local->portals.size(); ++p) {
        const auto local = tile.local->portals[p], source = tile.portal_offset + p;
        const auto selected = payload.outcome[local];
        const bool reachable = selected != absent;
        if (reachable != std::isfinite(route.values[source])) return false;
        if (!reachable) continue;
        if (selected >= payload.key.offers.size()) return false;
        const auto& action = payload.key.offers[selected];
        if (!action.exit) continue;
        const auto target = portal_node(data, action.target);
        if (target == absent || route.rank[target] == absent || route.rank[source] == absent
            || route.rank[target] >= route.rank[source]) return false;
    }
    return true;
}
std::size_t payload_bytes(const Payload& value) {
    // Count the shared local graph conservatively once per entry. Cached keys
    // retain NO portal matrix or route/index. Reader leases own those separately.
    return sizeof(Payload) + sizeof(DirectedGrid) + 3 * sizeof(void*)
        + value.key.local->blocked.capacity() * sizeof(std::uint8_t)
        + value.key.local->edges.capacity() * sizeof(CellEdges)
        + value.key.offers.capacity() * sizeof(Offer)
        + value.outcome.capacity() * sizeof(std::size_t)
        + value.unreachable.capacity() * sizeof(double)
        + (value.field ? sizeof(GraphField) + value.field->diagnostics().owned_array_capacity_bytes : 0);
}
} // namespace

std::size_t HierarchyTileLease::tile_id() const noexcept { return payload_ ? payload_->key.tile : absent; }
std::span<const double> HierarchyTileLease::local_values() const noexcept {
    if (!payload_) return {};
    return payload_->field ? payload_->field->values() : std::span<const double>(payload_->unreachable);
}
TileSample HierarchyTileLease::sample(CellIndex global, DomainIdentity current_domain, FieldIdentity current_field,
    world::ProfileIdentity current_profile) const noexcept {
    TileSample result;
    if (!payload_ || !plan_) return result;
    const auto& hierarchy = *plan_->hierarchy();
    if (!same(hierarchy.grid()->identity, current_domain)) { result.status = TileSampleStatus::stale_domain; return result; }
    if (!same(plan_->definition().identity, current_field)) { result.status = TileSampleStatus::stale_field; return result; }
    if (!same(hierarchy.profile(), current_profile)) { result.status = TileSampleStatus::stale_profile; return result; }
    const auto& key = payload_->key;
    if (global >= key.global.width * key.global.height) { result.status = TileSampleStatus::outside; return result; }
    const auto x = global % key.global.width, y = global / key.global.width;
    const auto& geometry = key.local->geometry;
    if (x < key.x || y < key.y || x - key.x >= geometry.width || y - key.y >= geometry.height) {
        result.status = TileSampleStatus::outside; return result;
    }
    result.cell = global;
    const auto local = (y - key.y) * geometry.width + x - key.x;
    if (!payload_->field) { result.status = key.local->blocked[local] ? TileSampleStatus::blocked : TileSampleStatus::unreachable; return result; }
    const auto centre = cell_center(geometry, local);
    if (!centre) return result;
    const auto sampled = payload_->field->sample(*centre, payload_->field->domain_identity());
    result.value = sampled.value;
    switch (sampled.status) {
    case FieldSampleStatus::blocked: result.status = TileSampleStatus::blocked; break;
    case FieldSampleStatus::unreachable: result.status = TileSampleStatus::unreachable; break;
    case FieldSampleStatus::guidance:
        result.status = TileSampleStatus::guidance;
        result.successor = (key.y + sampled.successor / geometry.width) * key.global.width + key.x + sampled.successor % geometry.width;
        break;
    case FieldSampleStatus::arrived:
    case FieldSampleStatus::boundary_reached: {
        if (!sampled.boundary || sampled.boundary->id >= key.offers.size()) return TileSample{};
        const auto& action = key.offers[static_cast<std::size_t>(sampled.boundary->id)];
        if (action.exit) { result.status = TileSampleStatus::tile_exit; result.successor = action.target; }
        else {
            result.status = action.external.kind == BoundaryKind::terminal ? TileSampleStatus::arrived : TileSampleStatus::boundary_reached;
            result.boundary = action.external;
        }
        break;
    }
    default: break;
    }
    return result;
}

struct HierarchyTileJob::State {
    HierarchyTileResult output;
    std::shared_ptr<const HierarchyRoutePlan> plan;
    std::shared_ptr<Payload> working;
    std::optional<GraphBuildJob> local;
    std::stop_token stop;
};
HierarchyTileJob::HierarchyTileJob(std::unique_ptr<State> state) noexcept : state_(std::move(state)) {}
HierarchyTileJob::HierarchyTileJob(HierarchyTileJob&&) noexcept = default;
HierarchyTileJob& HierarchyTileJob::operator=(HierarchyTileJob&&) noexcept = default;
HierarchyTileJob::~HierarchyTileJob() = default;

HierarchyTileJob HierarchyTileJob::create(std::shared_ptr<const HierarchyRoutePlan> plan,
    CellIndex requested, std::stop_token stop) {
    HierarchyTileJob job{std::make_unique<State>()};
    auto& s = *job.state_; s.stop = stop;
    if (stop.stop_requested()) { s.output.status = HierarchyStatus::cancelled; return job; }
    if (!plan || requested >= plan->hierarchy()->grid()->blocked.size()) {
        s.output.error = "Hierarchy tile request is outside the plan."; return job;
    }
    s.plan = std::move(plan);
    const auto& data = HierarchyAccess::data(*s.plan->hierarchy());
    s.working = std::make_shared<Payload>();
    if (!make_key(*s.plan, tile_at(data, requested), s.working->key, s.output.error)) {
        s.output.status = HierarchyStatus::numerical_overflow; return job;
    }
    s.output.diagnostics.tiles = 1;
    if (s.working->key.offers.empty()) {
        s.working->unreachable.assign(s.working->key.local->blocked.size(), infinity);
        s.working->outcome.assign(s.working->key.local->blocked.size(), absent);
        s.working->bytes = payload_bytes(*s.working);
        if (!descending_handoffs(*s.working, *s.plan)) {
            s.output.status = HierarchyStatus::numerical_overflow; s.output.error = "Empty tile disagrees with compact reachability.";
            return job;
        }
        s.output.lease = HierarchyAccess::lease(s.working, s.plan);
        s.output.status = HierarchyStatus::complete;
    } else s.output.status = HierarchyStatus::pending;
    return job;
}
HierarchyStatus HierarchyTileJob::advance(std::size_t maximum_queue_pops, std::stop_token stop) {
    if (!state_) return HierarchyStatus::invalid_input;
    auto& s = *state_;
    if (s.output.status != HierarchyStatus::pending || maximum_queue_pops == 0) return s.output.status;
    if (s.stop.stop_requested() || stop.stop_requested()) { s.output.status = HierarchyStatus::cancelled; return s.output.status; }
    try {
        if (!s.local) {
            GraphFieldDefinition definition;
            for (std::size_t i = 0; i < s.working->key.offers.size(); ++i) {
                const auto& offer = s.working->key.offers[i];
                definition.boundaries.push_back({offer.cell, offer.value, static_cast<std::uint64_t>(i),
                    offer.exit ? BoundaryKind::continuation : offer.external.kind});
            }
            s.local.emplace(GraphBuildJob::create(s.working->key.local, std::move(definition), s.stop));
            ++s.output.diagnostics.local_solves;
        }
        const auto before = s.local->queue_pops();
        const auto status = s.local->advance(maximum_queue_pops, stop);
        const auto work = s.local->queue_pops() - before;
        s.output.diagnostics.local_queue_pops += work; s.output.diagnostics.work_units += work;
        if (status == FieldBuildStatus::pending) return s.output.status;
        const auto result = s.local->result();
        if (!result.ok()) { s.output.status = field_status(result.status); s.output.error = result.error.message; return s.output.status; }
        s.working->field = result.field;
        if (!resolve_outcomes(*s.working) || !descending_handoffs(*s.working, *s.plan)) {
            s.output.status = HierarchyStatus::numerical_overflow;
            s.output.error = "Tile policy failed strictly descending compact handoff ranks.";
            return s.output.status;
        }
        if (s.stop.stop_requested() || stop.stop_requested()) { s.output.status = HierarchyStatus::cancelled; return s.output.status; }
        s.working->bytes = payload_bytes(*s.working);
        s.output.lease = HierarchyAccess::lease(s.working, s.plan);
        s.output.status = HierarchyStatus::complete;
        s.local.reset();
    } catch (...) { s.output.status = HierarchyStatus::invalid_input; s.output.lease.reset(); throw; }
    return s.output.status;
}
HierarchyTileResult HierarchyTileJob::result() const { return state_ ? state_->output : HierarchyTileResult{}; }

struct HierarchyTileCache::Impl {
    HierarchyCacheLimits limits;
    TileCacheDiagnostics diagnostics;
    std::list<std::shared_ptr<const Payload>> entries;
};
HierarchyTileCache::HierarchyTileCache(HierarchyCacheLimits limits) : impl_(std::make_unique<Impl>()) { impl_->limits = limits; }
HierarchyTileCache::~HierarchyTileCache() = default;
HierarchyTileJob HierarchyTileCache::begin(std::shared_ptr<const HierarchyRoutePlan> plan,
    CellIndex requested, std::stop_token stop) {
    auto job = HierarchyTileJob::create(std::move(plan), requested, stop);
    auto& s = *job.state_;
    if (s.output.status != HierarchyStatus::pending && s.output.status != HierarchyStatus::complete) return job;
    for (auto it = impl_->entries.begin(); it != impl_->entries.end(); ++it) {
        if (!equal_key((*it)->key, s.working->key)) continue;
        if (!descending_handoffs(**it, *s.plan)) {
            s.output.status = HierarchyStatus::numerical_overflow;
            s.output.error = "Cached policy cannot certify current compact handoff ranks.";
            s.output.lease.reset(); return job;
        }
        s.output.lease = HierarchyAccess::lease(*it, s.plan);
        s.output.status = HierarchyStatus::complete; s.output.cache_hit = true;
        s.working.reset();
        impl_->entries.splice(impl_->entries.begin(), impl_->entries, it);
        ++impl_->diagnostics.hits;
        return job;
    }
    ++impl_->diagnostics.misses;
    return job;
}
bool HierarchyTileCache::retain(const HierarchyTileResult& result) {
    if (!result.ok()) return false;
    const auto& payload = HierarchyAccess::payload(*result.lease);
    if (!payload) return false;
    for (auto it = impl_->entries.begin(); it != impl_->entries.end(); ++it)
        if (equal_key((*it)->key, payload->key)) {
            impl_->entries.splice(impl_->entries.begin(), impl_->entries, it); return true;
        }
    if (impl_->limits.maximum_entries == 0 || payload->bytes > impl_->limits.maximum_bytes) {
        ++impl_->diagnostics.uncached; return false;
    }
    impl_->entries.push_front(payload);
    while (impl_->entries.size() > impl_->limits.maximum_entries
        || impl_->diagnostics.retained_bytes > impl_->limits.maximum_bytes - payload->bytes) {
        impl_->diagnostics.retained_bytes -= impl_->entries.back()->bytes;
        impl_->entries.pop_back(); ++impl_->diagnostics.evictions;
    }
    impl_->diagnostics.retained_bytes += payload->bytes;
    impl_->diagnostics.entries = impl_->entries.size();
    return true;
}
TileCacheDiagnostics HierarchyTileCache::diagnostics() const noexcept { return impl_->diagnostics; }
void HierarchyTileCache::clear() noexcept {
    impl_->diagnostics.evictions += impl_->entries.size();
    impl_->entries.clear(); impl_->diagnostics.entries = 0; impl_->diagnostics.retained_bytes = 0;
}

} // namespace flow_navigation
