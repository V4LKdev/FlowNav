#include <flow_navigation/tile_cache.hpp>

#include <algorithm>
#include <cmath>
#include <list>
#include <stdexcept>

namespace flow_navigation {
namespace {
template<class T> bool same(T a, T b) { return a.id == b.id && a.revision == b.revision; }
struct Action {
    CellIndex from = no_cell, to = no_cell;
    double crossing_cost = 0;
    bool exit = false;
    BoundaryAction external{};
};
struct Offer { CellIndex cell; double value; Action action; };
bool same_action(const Action& a, const Action& b) {
    return a.from == b.from && a.to == b.to && a.crossing_cost == b.crossing_cost && a.exit == b.exit &&
        a.external.id == b.external.id && a.external.kind == b.external.kind && a.external.cell == b.external.cell;
}
bool offer_less(const Offer& a, const Offer& b) {
    if (a.value != b.value) return a.value < b.value;
    if (a.action.exit != b.action.exit) return !a.action.exit; // Preserve an original boundary on exact tie.
    if (a.action.exit) return a.action.to < b.action.to;
    if (a.action.external.id != b.action.external.id) return a.action.external.id < b.action.external.id;
    return a.action.external.kind == BoundaryKind::terminal && b.action.external.kind == BoundaryKind::continuation;
}
struct Key {
    std::uint64_t global_domain_id;
    FieldIdentity field;
    world::ProfileIdentity profile;
    std::size_t x, y, global_width, width, height;
    double spacing;
    std::vector<std::uint8_t> blocked;
    std::vector<CellEdges> raw_edges;
    std::vector<Offer> offers;
};
bool equal(const Key& a, const Key& b) {
    if (a.global_domain_id != b.global_domain_id || !same(a.field, b.field) || !same(a.profile, b.profile) ||
        a.x != b.x || a.y != b.y || a.global_width != b.global_width || a.width != b.width ||
        a.height != b.height || a.spacing != b.spacing || a.blocked != b.blocked || a.raw_edges.size() != b.raw_edges.size() ||
        a.offers.size() != b.offers.size()) return false;
    for (std::size_t i = 0; i < a.raw_edges.size(); ++i)
        if (a.raw_edges[i].present != b.raw_edges[i].present || a.raw_edges[i].cost != b.raw_edges[i].cost) return false;
    for (std::size_t i = 0; i < a.offers.size(); ++i)
        if (a.offers[i].cell != b.offers[i].cell || a.offers[i].value != b.offers[i].value ||
            !same_action(a.offers[i].action, b.offers[i].action)) return false;
    return true;
}
CellIndex global(const Key& key, CellIndex cell) {
    return (key.y + cell / key.width) * key.global_width + key.x + cell % key.width;
}
} // namespace

struct TilePayload {
    Key key;
    std::shared_ptr<const GraphField> field;
    std::size_t bytes = 0;
};
struct ReferenceTileCache::Impl {
    std::uint64_t domain_id, revision = 0;
    TileCacheLimits limits;
    std::list<std::shared_ptr<const TilePayload>> entries; // MRU front. Lookup is bounded by entry cap.
    TileCacheDiagnostics diagnostics;
};

ReferenceTileCache::ReferenceTileCache(std::uint64_t id, TileCacheLimits limits) : impl_(std::make_unique<Impl>()) {
    if (id == 0 || limits.tile_side == 0 || limits.tile_side > 1024)
        throw std::invalid_argument("Tile cache requires a private nonzero domain ID and tile side in [1,1024].");
    impl_->domain_id = id;
    impl_->limits = limits;
}
ReferenceTileCache::~ReferenceTileCache() = default;
TileCacheDiagnostics ReferenceTileCache::diagnostics() const noexcept { return impl_->diagnostics; }
void ReferenceTileCache::clear() noexcept {
    impl_->diagnostics.evictions += impl_->entries.size();
    impl_->entries.clear();
    impl_->diagnostics.entries = 0;
    impl_->diagnostics.retained_bytes = 0;
}

const std::shared_ptr<const GraphField>& TileLease::local_field() const noexcept {
    static const std::shared_ptr<const GraphField> empty;
    return payload_ ? payload_->field : empty;
}
TileSample TileLease::sample(CellIndex cell, DomainIdentity domain, FieldIdentity field,
    world::ProfileIdentity profile) const noexcept {
    TileSample result;
    if (!payload_) return result;
    if (!same(domain, global_domain_)) { result.status = TileSampleStatus::stale_domain; return result; }
    if (!same(field, global_field_)) { result.status = TileSampleStatus::stale_field; return result; }
    if (!same(profile, profile_)) { result.status = TileSampleStatus::stale_profile; return result; }
    const auto& key = payload_->key;
    if (cell >= global_geometry_.width * global_geometry_.height) { result.status = TileSampleStatus::outside; return result; }
    const auto x = cell % global_geometry_.width, y = cell / global_geometry_.width;
    if (x < key.x || y < key.y || x - key.x >= key.width || y - key.y >= key.height) {
        result.status = TileSampleStatus::outside; return result;
    }
    result.cell = cell;
    if (!payload_->field) {
        result.status = key.blocked[(y - key.y) * key.width + x - key.x] ? TileSampleStatus::blocked : TileSampleStatus::unreachable;
        return result;
    }
    const CellIndex local = (y - key.y) * key.width + x - key.x;
    const auto point = cell_center(payload_->field->geometry(), local);
    if (!point) return result;
    const auto sampled = payload_->field->sample(*point, payload_->field->domain_identity());
    result.value = sampled.value;
    switch (sampled.status) {
    case FieldSampleStatus::guidance:
        result.status = TileSampleStatus::guidance;
        result.successor = global(key, sampled.successor);
        break;
    case FieldSampleStatus::blocked: result.status = TileSampleStatus::blocked; break;
    case FieldSampleStatus::unreachable: result.status = TileSampleStatus::unreachable; break;
    case FieldSampleStatus::arrived:
    case FieldSampleStatus::boundary_reached: {
        if (!sampled.boundary || sampled.boundary->id >= key.offers.size()) return TileSample{};
        const auto& action = key.offers[static_cast<std::size_t>(sampled.boundary->id)].action;
        if (action.exit) { result.status = TileSampleStatus::tile_exit; result.successor = action.to; }
        else {
            result.boundary = action.external;
            result.status = action.external.kind == BoundaryKind::terminal ? TileSampleStatus::arrived : TileSampleStatus::boundary_reached;
        }
        break;
    }
    default: break;
    }
    return result;
}

TileAcquireResult ReferenceTileCache::acquire(std::shared_ptr<const DirectedGrid> grid,
    std::shared_ptr<const GraphField> reference, world::ProfileIdentity profile, CellIndex requested, std::stop_token stop) {
    TileAcquireResult result;
    const auto fail = [&](TileAcquireStatus status, std::string message) {
        result.status = status; result.error = std::move(message); return result;
    };
    if (stop.stop_requested()) return fail(TileAcquireStatus::cancelled, "Tile acquisition cancelled.");
    if (!grid || !reference || !same(grid->identity, reference->domain_identity()) || grid->identity.id == impl_->domain_id)
        return fail(TileAcquireStatus::invalid_input, "Tile input needs matching immutable global grid/reference and a distinct private domain ID.");
    if (validate_geometry(grid->geometry)) return fail(TileAcquireStatus::invalid_input, "Invalid global tile geometry.");
    const auto& geometry = grid->geometry;
    const auto& ref_geometry = reference->geometry();
    const auto cells = geometry.width * geometry.height;
    if (grid->blocked.size() != cells || grid->edges.size() != cells || requested >= cells ||
        ref_geometry.width != geometry.width || ref_geometry.height != geometry.height ||
        ref_geometry.spacing != geometry.spacing || ref_geometry.origin.x != geometry.origin.x || ref_geometry.origin.y != geometry.origin.y)
        return fail(TileAcquireStatus::invalid_input, "Global tile arrays, reference geometry or query cell disagree.");
    const auto side = impl_->limits.tile_side;
    const auto start_x = (requested % geometry.width / side) * side;
    const auto start_y = (requested / geometry.width / side) * side;
    Key key{grid->identity.id, reference->identity(), profile, start_x, start_y, geometry.width,
        std::min(side, geometry.width - start_x), std::min(side, geometry.height - start_y), geometry.spacing, {}, {}, {}};
    const auto count = key.width * key.height;
    key.blocked.resize(count);
    key.raw_edges.resize(count);
    DirectedGrid local;
    local.geometry = {key.width, key.height, geometry.spacing, {0, 0}};
    local.blocked.resize(count);
    local.edges.resize(count);
    // At most one canonical offer survives per local cell. Direct indexing
    // keeps dense goal regions linear instead of repeatedly scanning all
    // previously accumulated offers (tile sides may be as large as 1024).
    std::vector<std::size_t> offer_indices(count, std::numeric_limits<std::size_t>::max());
    const auto inside = [&](CellIndex cell) {
        const auto x = cell % geometry.width, y = cell / geometry.width;
        return x >= key.x && y >= key.y && x - key.x < key.width && y - key.y < key.height;
    };
    const auto offer = [&](Offer candidate) {
        auto& index = offer_indices[candidate.cell];
        if (index == std::numeric_limits<std::size_t>::max()) {
            index = key.offers.size();
            key.offers.push_back(candidate);
        } else if (offer_less(candidate, key.offers[index])) key.offers[index] = candidate;
    };
    for (std::size_t cell = 0; cell < count; ++cell) {
        if (stop.stop_requested()) return fail(TileAcquireStatus::cancelled, "Tile acquisition cancelled.");
        const auto source = global(key, cell);
        if (grid->blocked[source] > 1)
            return fail(TileAcquireStatus::invalid_input, "Tile occupancy must contain only zero or one.");
        key.blocked[cell] = local.blocked[cell] = grid->blocked[source];
        key.raw_edges[cell].present = grid->edges[source].present;
        for (std::size_t d = 0; d < direction_count; ++d) {
            const auto direction = static_cast<Direction>(d);
            if (!(grid->edges[source].present & direction_bit(direction))) continue;
            const auto next = neighbor(geometry, source, direction);
            const double cost = grid->edges[source].cost[d];
            if (!next || grid->blocked[source] || grid->blocked[*next] || !std::isfinite(cost) || cost <= 0)
                return fail(TileAcquireStatus::invalid_input, "Malformed outgoing tile edge.");
            if (d % 2 != 0) {
                const auto first_side = neighbor(geometry, source, static_cast<Direction>(d - 1));
                const auto second_side = neighbor(geometry, source, static_cast<Direction>((d + 1) % direction_count));
                if (!first_side || !second_side || grid->blocked[*first_side] || grid->blocked[*second_side])
                    return fail(TileAcquireStatus::invalid_input, "Diagonal tile edge touches a blocked corner.");
            }
            key.raw_edges[cell].cost[d] = cost;
            if (inside(*next)) {
                local.edges[cell].present |= direction_bit(direction);
                local.edges[cell].cost[d] = cost;
            } else if (std::isfinite(reference->values()[*next])) {
                const double value = cost + reference->values()[*next];
                if (!std::isfinite(value) || value <= reference->values()[*next])
                    return fail(TileAcquireStatus::numerical_range, "Cut edge loses finite positive progress.");
                offer({cell, value, {source, *next, cost, true, {}}});
            }
        }
    }
    for (const auto& boundary : reference->boundaries()) if (inside(boundary.cell)) {
        const auto cell = (boundary.cell / geometry.width - key.y) * key.width + boundary.cell % geometry.width - key.x;
        offer({cell, boundary.value, {boundary.cell, no_cell, 0, false,
            {boundary.id, boundary.kind, boundary.cell}}});
    }
    std::sort(key.offers.begin(), key.offers.end(), [](const Offer& a, const Offer& b) { return a.cell < b.cell; });
    std::shared_ptr<const TilePayload> payload;
    auto hit = impl_->entries.end();
    for (auto entry = impl_->entries.begin(); entry != impl_->entries.end(); ++entry)
        if (equal((*entry)->key, key)) { hit = entry; payload = *entry; break; }
    if (!payload) {
        if (impl_->revision == std::numeric_limits<std::uint64_t>::max())
            return fail(TileAcquireStatus::numerical_range, "Private tile identity revisions exhausted.");
        auto built = std::make_shared<TilePayload>();
        local.identity = {impl_->domain_id, ++impl_->revision};
        if (!key.offers.empty()) {
            GraphFieldDefinition definition{{impl_->domain_id, impl_->revision}, {}};
            for (std::size_t i = 0; i < key.offers.size(); ++i)
                definition.boundaries.push_back({key.offers[i].cell, key.offers[i].value, static_cast<std::uint64_t>(i),
                    key.offers[i].action.exit ? BoundaryKind::continuation : key.offers[i].action.external.kind});
            const auto field = build_graph_field(local, definition, stop);
            if (!field.ok()) return fail(field.status == FieldBuildStatus::cancelled ? TileAcquireStatus::cancelled :
                field.status == FieldBuildStatus::numerical_overflow ? TileAcquireStatus::numerical_range : TileAcquireStatus::local_solve_failed,
                "Local tile field failed: " + field.error.message);
            built->field = field.field;
        }
        built->key = std::move(key);
        built->bytes = sizeof(TilePayload) + sizeof(std::shared_ptr<const TilePayload>) + 2 * sizeof(void*) +
            built->key.blocked.capacity() * sizeof(std::uint8_t) + built->key.raw_edges.capacity() * sizeof(CellEdges) +
            built->key.offers.capacity() * sizeof(Offer) +
            (built->field ? sizeof(GraphField) + built->field->diagnostics().owned_array_capacity_bytes : 0);
        payload = std::move(built);
    }
    // Check the current full reference even on hits. A global revision never
    // inherits authority merely because local key data happened to match.
    TileLease lease;
    lease.payload_ = payload;
    lease.global_geometry_ = geometry;
    lease.global_domain_ = grid->identity;
    lease.global_field_ = reference->identity();
    lease.profile_ = profile;
    for (CellIndex cell = 0; cell < count; ++cell) {
        const auto source = global(payload->key, cell);
        const auto sampled = lease.sample(source, grid->identity, reference->identity(), profile);
        const double actual = payload->field ? payload->field->values()[cell] : std::numeric_limits<double>::infinity();
        if (actual != reference->values()[source])
            return fail(TileAcquireStatus::reference_mismatch, "Tile values do not exactly match the current global reference.");
        if ((sampled.status == TileSampleStatus::guidance || sampled.status == TileSampleStatus::tile_exit) &&
            !(reference->values()[sampled.successor] < reference->values()[source]))
            return fail(TileAcquireStatus::numerical_range, "Selected tiled policy does not strictly descend in the global reference.");
    }
    if (stop.stop_requested()) return fail(TileAcquireStatus::cancelled, "Tile acquisition cancelled.");
    if (hit != impl_->entries.end()) {
        impl_->entries.splice(impl_->entries.begin(), impl_->entries, hit);
        ++impl_->diagnostics.hits;
        result.cache_hit = result.retained = true;
    } else {
        ++impl_->diagnostics.misses;
        if (impl_->limits.maximum_entries && payload->bytes <= impl_->limits.maximum_bytes) {
            // Allocate the new list node before any eviction mutates the cache.
            impl_->entries.push_front(payload);
            while (impl_->entries.size() > impl_->limits.maximum_entries ||
                impl_->diagnostics.retained_bytes > impl_->limits.maximum_bytes - payload->bytes) {
                impl_->diagnostics.retained_bytes -= impl_->entries.back()->bytes;
                impl_->entries.pop_back();
                ++impl_->diagnostics.evictions;
            }
            impl_->diagnostics.retained_bytes += payload->bytes;
            result.retained = true;
        } else ++impl_->diagnostics.uncached;
        impl_->diagnostics.entries = impl_->entries.size();
    }
    result.status = TileAcquireStatus::complete;
    result.lease = std::move(lease);
    return result;
}

} // namespace flow_navigation
