#include <flow_navigation/formation_navigation.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <queue>

namespace flow_navigation::world::formation {
namespace {
constexpr double infinity = std::numeric_limits<double>::infinity();
constexpr double diagonal = .707106781186547524400844362104849039;
constexpr std::array<Vec2, 8> directions{{{1,0},{diagonal,diagonal},{0,1},{-diagonal,diagonal},
    {-1,0},{-diagonal,-diagonal},{0,-1},{diagonal,-diagonal}}};
bool finite(Vec2 p) { return std::isfinite(p.x) && std::isfinite(p.y); }
template<class T> bool same(T a, T b) { return a.id == b.id && a.revision == b.revision; }
bool same_agent(crowd::AgentIdentity a, crowd::AgentIdentity b) { return a.id == b.id && a.generation == b.generation; }
Vec2 add(Vec2 a, Vec2 b) { return {a.x+b.x,a.y+b.y}; }
double distance(Vec2 a, Vec2 b) {
    return static_cast<double>(std::hypot(static_cast<long double>(a.x)-b.x,static_cast<long double>(a.y)-b.y));
}
Vec2 interpolate(Vec2 a, Vec2 b, double t) {
    return {static_cast<double>(static_cast<long double>(a.x)+(static_cast<long double>(b.x)-a.x)*t),
        static_cast<double>(static_cast<long double>(a.y)+(static_cast<long double>(b.y)-a.y)*t)};
}
bool pair_clear(Vec2 a, Vec2 b, Vec2 next_a, Vec2 next_b, double radii) {
    const long double x=static_cast<long double>(a.x)-b.x, y=static_cast<long double>(a.y)-b.y;
    const long double vx=(static_cast<long double>(next_a.x)-a.x)-(static_cast<long double>(next_b.x)-b.x);
    const long double vy=(static_cast<long double>(next_a.y)-a.y)-(static_cast<long double>(next_b.y)-b.y);
    const auto vv=vx*vx+vy*vy, dot=x*vx+y*vy;
    if (!std::isfinite(vv)||!std::isfinite(dot)) return false;
    const auto t=vv==0?0:std::clamp(-dot/vv,0.0L,1.0L);
    const auto d=std::hypot(x+t*vx,y+t*vy);
    return std::isfinite(d) && d>=static_cast<long double>(radii);
}
PlanResult fail(PlanStatus status,const char* text) { return {status,{},text}; }
std::size_t variant(Configuration c) { return c.template_index*8+c.heading; }
Configuration configuration(Vec2 p,std::size_t v) { return {p,v/8,static_cast<unsigned>(v%8)}; }
std::vector<Vec2> positions(Vec2 anchor,const std::vector<Vec2>& offsets) {
    std::vector<Vec2> out; out.reserve(offsets.size());
    for (const auto p:offsets) out.push_back(add(anchor,p));
    return out;
}
bool valid_template(Template t,std::size_t count) {
    return (t.shape==Shape::line||t.shape==Shape::column||t.shape==Shape::wedge||t.shape==Shape::rectangle)
        &&(t.shape!=Shape::rectangle||(t.columns&&t.columns<=count))
        &&std::isfinite(t.travel_penalty)&&t.travel_penalty>=0;
}
std::vector<Vec2> template_offsets(Template shape,std::size_t count,double spacing,unsigned heading) {
    std::vector<Vec2> base(count);long double centre_x=0,centre_y=0;
    for (std::size_t i=0;i<count;++i) {
        double along=0,across=0;
        if (shape.shape==Shape::line) across=static_cast<double>(i)*spacing;
        else if (shape.shape==Shape::column) along=-static_cast<double>(i)*spacing;
        else if (shape.shape==Shape::rectangle) {
            along=-static_cast<double>(i/shape.columns)*spacing;
            across=static_cast<double>(i%shape.columns)*spacing;
        } else if (i) {along=-static_cast<double>((i+1)/2)*spacing;across=-along*(i%2?-1:1);}
        base[i]={along,across};centre_x+=along;centre_y+=across;
    }
    centre_x/=count;centre_y/=count;
    for (auto& b:base) {
        const auto x=static_cast<long double>(b.x)-centre_x,y=static_cast<long double>(b.y)-centre_y;
        b={static_cast<double>(x*directions[heading].x-y*directions[heading].y),
            static_cast<double>(x*directions[heading].y+y*directions[heading].x)};
        if (!finite(b)) return {};
    }
    return base;
}
bool full_geometric_permissions(const DirectedGrid& grid) {
    for (CellIndex c=0;c<grid.blocked.size();++c) if (!grid.blocked[c]) {
        for (unsigned d=0;d<8;++d) {
            const auto n=neighbor(grid.geometry,c,static_cast<Direction>(d));
            if (!n||grid.blocked[*n]) continue;
            if (d%2) {
                const auto a=neighbor(grid.geometry,c,static_cast<Direction>((d+7)%8));
                const auto b=neighbor(grid.geometry,c,static_cast<Direction>((d+1)%8));
                if (!a||!b||grid.blocked[*a]||grid.blocked[*b]) continue;
            }
            if (!(grid.edges[c].present&direction_bit(static_cast<Direction>(d)))) return false;
        }
    }
    return true;
}
struct QueueEntry { double priority=0,cost=0; std::size_t node=0; };
struct Later {
    bool operator()(const QueueEntry& a,const QueueEntry& b) const {
        if (a.priority!=b.priority) return a.priority>b.priority;
        if (a.cost!=b.cost) return a.cost>b.cost;
        return a.node>b.node;
    }
};
std::vector<CellIndex> attachment_cells(const GridGeometry& geometry,Vec2 point) {
    std::vector<CellIndex> cells;
    const auto centre=world_to_cell(geometry,point);
    if (!centre) return cells;
    cells.push_back(*centre);
    for (unsigned d=0;d<8;++d) if (const auto n=neighbor(geometry,*centre,static_cast<Direction>(d))) cells.push_back(*n);
    std::sort(cells.begin(),cells.end());
    return cells;
}
struct RecoveryResult { StepStatus status=StepStatus::recovery_unreachable; std::vector<Vec2> points; };
RecoveryResult recover(const GroundLayer& layer,Vec2 from,Vec2 target,std::size_t maximum_expanded) {
    const auto& g=layer.navigation;
    const auto starts=attachment_cells(g.geometry,from), ends=attachment_cells(g.geometry,target);
    const auto count=g.blocked.size();
    std::vector<double> cost(count,infinity);
    std::vector<CellIndex> parent(count,no_cell);
    std::vector<std::uint8_t> closed(count,0);
    std::priority_queue<QueueEntry,std::vector<QueueEntry>,Later> queue;
    for (const auto c:starts) {
        const auto p=*cell_center(g.geometry,c);
        if (!segment_is_clear(layer,from,p,g.identity)) continue;
        const auto d=distance(from,p);
        const auto priority=d+distance(p,target);
        if (!std::isfinite(priority)) return {StepStatus::numerical_range,{}};
        cost[c]=d; queue.push({priority,d,c});
    }
    std::size_t expanded=0;
    CellIndex best=no_cell; double best_cost=infinity;
    while (!queue.empty()) {
        const auto q=queue.top();queue.pop();
        if (q.priority>=best_cost) break;
        if (closed[q.node]||q.cost!=cost[q.node]) continue;
        if (expanded==maximum_expanded) return {StepStatus::recovery_limit,{}};
        ++expanded;closed[q.node]=1;
        const auto p=*cell_center(g.geometry,q.node);
        if (std::binary_search(ends.begin(),ends.end(),q.node)&&segment_is_clear(layer,p,target,g.identity)) {
            const auto total=q.cost+distance(p,target);
            if (!std::isfinite(total)) return {StepStatus::numerical_range,{}};
            if (total<best_cost) {best_cost=total;best=q.node;}
        }
        for (unsigned d=0;d<8;++d) {
            const auto n=neighbor(g.geometry,q.node,static_cast<Direction>(d));
            if (!n||closed[*n]||g.blocked[*n]) continue;
            const auto next=*cell_center(g.geometry,*n);
            if (!segment_is_clear(layer,p,next,g.identity)) continue;
            const auto total=q.cost+distance(p,next);
            if (!std::isfinite(total)) return {StepStatus::numerical_range,{}};
            if (total<cost[*n]) {
                const auto priority=total+distance(next,target);
                if (!std::isfinite(priority)) return {StepStatus::numerical_range,{}};
                cost[*n]=total;parent[*n]=q.node;queue.push({priority,total,*n});
            }
        }
    }
    if (best==no_cell) return {};
    std::vector<Vec2> points{target};
    for (auto c=best;c!=no_cell;c=parent[c]) points.push_back(*cell_center(g.geometry,c));
    points.push_back(from);std::reverse(points.begin(),points.end());
    return {StepStatus::recovering,std::move(points)};
}
}

std::vector<Vec2> NavigationPlan::slots(Configuration c) const {
    if (!finite(c.anchor)||c.template_index>=request_.templates.size()||c.heading>=8) return {};
    auto result=positions(c.anchor,offsets_[variant(c)]);
    for (const auto p:result) if (!finite(p)) return {};
    return result;
}

PlanResult build_navigation(std::shared_ptr<const PreparedWorld> world,Request request,std::stop_token stop) {
    if (stop.stop_requested()) return fail(PlanStatus::cancelled,"Formation planning cancelled.");
    if (!world||request.members.empty()||request.members.size()>256||request.templates.empty()||request.templates.size()>8
        ||!finite(request.start.anchor)||!finite(request.goal.anchor)||request.start.heading>=8||request.goal.heading>=8
        ||request.start.template_index>=request.templates.size()||request.goal.template_index>=request.templates.size()
        ||!std::isfinite(request.spacing)||request.spacing<=0||!std::isfinite(request.planning_speed)||request.planning_speed<=0
        ||!std::isfinite(request.transition_penalty)||request.transition_penalty<0)
        return fail(PlanStatus::invalid_input,"Invalid formation request, member count, template, spacing or speed.");
    const auto limits=request.limits;
    if (!limits.maximum_states||limits.maximum_states>4'194'304||!limits.maximum_expanded||limits.maximum_expanded>4'194'304
        ||!limits.maximum_queue||limits.maximum_queue>8'388'608||limits.maximum_waypoints<2||limits.maximum_waypoints>1'048'576)
        return fail(PlanStatus::invalid_input,"Planning limits are outside their bounded supported range.");
    if (const auto error=validate_prepared_world(*world)) return {PlanStatus::invalid_input,{},error.message};
    const auto* layer=find_layer(*world,request.layer);
    if (!layer||!world_to_cell(layer->navigation.geometry,request.start.anchor)||!world_to_cell(layer->navigation.geometry,request.goal.anchor))
        return fail(PlanStatus::invalid_input,"Unknown layer or anchor outside its grid.");
    if (!full_geometric_permissions(layer->navigation))
        return fail(PlanStatus::invalid_input,"Formation geometry planning requires all legal bidirectional grid transitions. One-way/forbidden edges are unsupported.");
    std::sort(request.members.begin(),request.members.end(),[](const Member& a,const Member& b){return a.identity.id<b.identity.id;});
    for (std::size_t i=0;i<request.members.size();++i) {
        const auto& m=request.members[i];
        if (!std::isfinite(m.radius)||m.radius<=0||m.radius>world->profile.radius_metres||m.radius>request.spacing/2
            ||(i&&m.identity.id==request.members[i-1].identity.id))
            return fail(PlanStatus::invalid_input,"Invalid member identity/radius, duplicate ID or incompatible prepared clearance.");
    }
    for (const auto t:request.templates)
        if (!valid_template(t,request.members.size()))
            return fail(PlanStatus::invalid_input,"Invalid finite formation template.");
    std::vector<std::size_t> rank_to_member(request.members.size());
    if (!request.slot_order.empty()&&request.slot_order.size()!=request.members.size())
        return fail(PlanStatus::invalid_input,"Slot order must be a complete generation-aware member permutation.");
    std::vector<std::uint8_t> assigned(request.members.size());
    for (std::size_t i=0;i<rank_to_member.size();++i) {
        if (request.slot_order.empty()) {rank_to_member[i]=i;continue;}
        const auto identity=request.slot_order[i];
        const auto member=std::lower_bound(request.members.begin(),request.members.end(),identity.id,
            [](const Member& m,std::uint64_t id){return m.identity.id<id;});
        if (member==request.members.end()||!same_agent(member->identity,identity))
            return fail(PlanStatus::invalid_input,"Slot order contains an unknown member or generation.");
        const auto index=static_cast<std::size_t>(member-request.members.begin());
        if (assigned[index]) return fail(PlanStatus::invalid_input,"Slot order repeats a member identity.");
        assigned[index]=1;rank_to_member[i]=index;
    }
    const auto variants=request.templates.size()*8,cells=layer->navigation.blocked.size();
    if (cells>limits.maximum_states/variants) return fail(PlanStatus::limit_exceeded,"Configuration-state limit exceeded before allocation.");
    auto plan=std::shared_ptr<NavigationPlan>(new NavigationPlan);plan->world_=std::move(world);plan->request_=std::move(request);
    auto& r=plan->request_;plan->offsets_.resize(variants);
    const auto count=r.members.size();
    for (std::size_t t=0;t<r.templates.size();++t) {
        for (unsigned h=0;h<8;++h) {
            const auto geometric=template_offsets(r.templates[t],count,r.spacing,h);
            if (geometric.size()!=count) return fail(PlanStatus::numerical_range,"Formation offset exceeds numeric range.");
            auto& offsets=plan->offsets_[t*8+h];offsets.resize(count);
            for (std::size_t rank=0;rank<count;++rank) offsets[rank_to_member[rank]]=geometric[rank];
            for (std::size_t i=0;i<count;++i) for (std::size_t j=0;j<i;++j)
                if (!pair_clear(offsets[i],offsets[j],offsets[i],offsets[j],r.members[i].radius+r.members[j].radius))
                    return fail(PlanStatus::invalid_input,"Template spacing cannot separate all physical member discs.");
        }
    }
    const auto states=cells*variants;plan->diagnostics_.states=states;
    std::vector<std::int8_t> valid(states,-1),relative_clear(variants*variants,-1);
    std::vector<double> cost(states,infinity);
    std::vector<std::size_t> parent(states,no_cell);
    std::vector<std::uint8_t> closed(states,0);
    auto relative_ok=[&](std::size_t a,std::size_t b) {
        if (a==b) return true;
        auto& cached=relative_clear[a*variants+b];
        if (cached!=-1) return cached!=0;
        const auto& first=plan->offsets_[a];const auto& second=plan->offsets_[b];
        cached=1;
        for (std::size_t i=0;i<count&&cached;++i) for (std::size_t j=0;j<i;++j)
            if (!pair_clear(first[i],first[j],second[i],second[j],r.members[i].radius+r.members[j].radius)) {cached=0;break;}
        relative_clear[b*variants+a]=cached;return cached!=0;
    };
    auto terrain_ok=[&](Configuration a,Configuration b) {
        ++plan->diagnostics_.tested_transitions;
        if (!relative_ok(variant(a),variant(b))) {++plan->diagnostics_.rejected_transitions;return false;}
        const auto& first=plan->offsets_[variant(a)];const auto& second=plan->offsets_[variant(b)];
        for (std::size_t i=0;i<count;++i)
            if (!segment_is_clear(*layer,add(a.anchor,first[i]),add(b.anchor,second[i]),layer->navigation.identity)) {
                ++plan->diagnostics_.rejected_transitions;return false;
            }
        return true;
    };
    auto config_for=[&](std::size_t n){return configuration(*cell_center(layer->navigation.geometry,n/variants),n%variants);};
    auto node_ok=[&](std::size_t n) {
        auto& v=valid[n];if (v==-1) {const auto c=config_for(n);v=terrain_ok(c,c)?1:0;}return v!=0;
    };
    auto edge_cost=[&](Configuration a,Configuration b) {
        double longest=distance(a.anchor,b.anchor);
        const auto& first=plan->offsets_[variant(a)];const auto& second=plan->offsets_[variant(b)];
        for (std::size_t i=0;i<count;++i) longest=std::max(longest,distance(add(a.anchor,first[i]),add(b.anchor,second[i])));
        const auto travel=static_cast<double>(static_cast<long double>(longest)/r.planning_speed);
        if (longest>0&&travel==0) return std::numeric_limits<double>::quiet_NaN();
        return travel+distance(a.anchor,b.anchor)*r.templates[a.template_index].travel_penalty
            +(variant(a)!=variant(b)?r.transition_penalty:0);
    };
    if (!terrain_ok(r.start,r.start)||!terrain_ok(r.goal,r.goal))
        return fail(PlanStatus::no_route,"Initial or final formation does not fit prepared terrain.");
    std::priority_queue<QueueEntry,std::vector<QueueEntry>,Later> queue;
    auto push=[&](std::size_t n,double g) {
        const auto estimate=g+distance(config_for(n).anchor,r.goal.anchor)/r.planning_speed;
        if (!std::isfinite(estimate)) return false;
        queue.push({estimate,g,n});return true;
    };
    for (const auto c:attachment_cells(layer->navigation.geometry,r.start.anchor)) {
        const auto n=c*variants+variant(r.start);const auto next=config_for(n);
        if (!node_ok(n)||!terrain_ok(r.start,next)) continue;
        if (queue.size()==limits.maximum_queue) return fail(PlanStatus::limit_exceeded,"Initial attachment queue budget exhausted.");
        cost[n]=edge_cost(r.start,next);if (!push(n,cost[n])) return fail(PlanStatus::numerical_range,"Initial formation cost is not representable.");
    }
    const auto end_cells=attachment_cells(layer->navigation.geometry,r.goal.anchor);
    std::size_t best=no_cell;double best_cost=infinity;
    while (!queue.empty()) {
        if (stop.stop_requested()) return fail(PlanStatus::cancelled,"Formation planning cancelled.");
        const auto q=queue.top();queue.pop();
        if (q.priority>=best_cost) break;
        if (closed[q.node]||q.cost!=cost[q.node]) continue;
        if (plan->diagnostics_.expanded==limits.maximum_expanded) return fail(PlanStatus::limit_exceeded,"Formation expansion budget exhausted.");
        ++plan->diagnostics_.expanded;closed[q.node]=1;
        const auto current=config_for(q.node);
        const auto v=q.node%variants,c=q.node/variants;
        if (v==variant(r.goal)&&std::binary_search(end_cells.begin(),end_cells.end(),c)&&terrain_ok(current,r.goal)) {
            const auto total=q.cost+edge_cost(current,r.goal);
            if (!std::isfinite(total)) return fail(PlanStatus::numerical_range,"Terminal formation cost is not representable.");
            if (total<best_cost) {best_cost=total;best=q.node;}
        }
        std::array<std::size_t,17> next_nodes{};std::size_t size=0;
        for (unsigned d=0;d<8;++d) if (const auto next=neighbor(layer->navigation.geometry,c,static_cast<Direction>(d))) next_nodes[size++]=*next*variants+v;
        next_nodes[size++]=c*variants+(v/8)*8+(v%8+1)%8;
        next_nodes[size++]=c*variants+(v/8)*8+(v%8+7)%8;
        for (std::size_t t=0;t<r.templates.size();++t) if (t!=v/8) next_nodes[size++]=c*variants+t*8+v%8;
        for (std::size_t k=0;k<size;++k) {
            const auto n=next_nodes[k];if (closed[n]||!node_ok(n)) continue;
            const auto next=config_for(n);if (!terrain_ok(current,next)) continue;
            const auto increment=edge_cost(current,next),total=q.cost+increment;
            if (!std::isfinite(increment)||!std::isfinite(total)) return fail(PlanStatus::numerical_range,"Formation path cost overflow.");
            if (total<cost[n]) {
                if (increment>0&&total<=q.cost) return fail(PlanStatus::numerical_range,"Positive formation progress cannot be represented.");
                if (queue.size()==limits.maximum_queue) return fail(PlanStatus::limit_exceeded,"Formation queue budget exhausted.");
                cost[n]=total;parent[n]=q.node;if (!push(n,total)) return fail(PlanStatus::numerical_range,"Formation priority overflow.");
            }
        }
    }
    if (best==no_cell) return fail(PlanStatus::no_route,"No route in the supported finite formation configuration space.");
    std::vector<Configuration> reverse{r.goal};
    for (auto n=best;n!=no_cell;n=parent[n]) {
        if (reverse.size()+1>=limits.maximum_waypoints) return fail(PlanStatus::limit_exceeded,"Formation waypoint budget exhausted.");
        reverse.push_back(config_for(n));
    }
    reverse.push_back(r.start);std::reverse(reverse.begin(),reverse.end());
    bool has_variant_change=false;
    for (const auto c:reverse) {
        if (!plan->waypoints_.empty()) {
            const auto before=plan->waypoints_.back();
            if (before.anchor.x==c.anchor.x&&before.anchor.y==c.anchor.y&&variant(before)==variant(c)) continue;
            has_variant_change=has_variant_change||variant(before)!=variant(c);
        }
        plan->waypoints_.push_back(c);
    }
    // Extend each certified shortcut until the next candidate fails, then retain
    // the last accepted point. This makes at most one new sweep per original
    // waypoint, without searching all waypoint pairs or changing member roles.
    // Bound each lookahead to 256 original edges: a long straight route must
    // not repeatedly sweep an ever-growing prefix and become quadratic work.
    // Translation may overlap a shape/heading change only when the same terrain
    // and simultaneous-pair certificates accept it at no greater modeled cost.
    // Keep homogeneous routes' original segment pacing: changing their waypoint
    // timing can disturb actual-feedback control and local avoidance without
    // providing any shape/heading transition to improve.
    if (has_variant_change&&plan->waypoints_.size()>2) {
        const auto original=std::move(plan->waypoints_);
        plan->waypoints_.reserve(original.size());
        plan->waypoints_.push_back(original.front());
        std::size_t first=0;
        double replaced_cost=0;
        constexpr std::size_t maximum_shortcut_edges=256;
        for (std::size_t candidate=1;candidate<original.size();++candidate) {
            if (stop.stop_requested()) return fail(PlanStatus::cancelled,"Formation simplification cancelled.");
            if (candidate-first>maximum_shortcut_edges) {
                plan->waypoints_.push_back(original[candidate-1]);
                first=candidate-1;
                replaced_cost=0;
            }
            const auto increment=edge_cost(original[candidate-1],original[candidate]);
            const auto total=replaced_cost+increment;
            if (!std::isfinite(total)||(increment>0&&total<=replaced_cost))
                return fail(PlanStatus::numerical_range,"Formation simplification cost cannot be represented.");
            replaced_cost=total;
            if (candidate==first+1) continue; // This original edge is already certified.
            const auto shortcut_cost=edge_cost(original[first],original[candidate]);
            if (!std::isfinite(shortcut_cost)||shortcut_cost>replaced_cost
                ||!terrain_ok(original[first],original[candidate])) {
                plan->waypoints_.push_back(original[candidate-1]);
                first=candidate-1;
                replaced_cost=increment;
            }
        }
        plan->waypoints_.push_back(original.back());
    }
    best_cost=0;
    for (std::size_t i=1;i<plan->waypoints_.size();++i) {
        if (stop.stop_requested()) return fail(PlanStatus::cancelled,"Formation simplification cancelled.");
        const auto a=plan->waypoints_[i-1],b=plan->waypoints_[i];
        const auto increment=edge_cost(a,b),total=best_cost+increment;
        if (!std::isfinite(increment)||!std::isfinite(total)||(increment>0&&total<=best_cost))
            return fail(PlanStatus::numerical_range,"Published formation cost cannot be represented.");
        best_cost=total;
        plan->diagnostics_.shape_changes+=a.template_index!=b.template_index?1:0;
        plan->diagnostics_.heading_changes+=a.heading!=b.heading?1:0;
    }
    // Relative transition tests above are reusable across all terrain nodes.
    // Certify the published path again in actual world coordinates: adding a
    // tiny offset to an extreme origin can otherwise round separated slots onto
    // one another. This O(path_length * members^2) check is not done per search node.
    auto previous=plan->slots(plan->waypoints_.front());
    for (const auto c:plan->waypoints_) {
        if (stop.stop_requested()) return fail(PlanStatus::cancelled,"Formation certification cancelled.");
        const auto next=plan->slots(c);
        for (std::size_t i=0;i<count;++i) for (std::size_t j=0;j<i;++j)
            if (!pair_clear(previous[i],previous[j],next[i],next[j],r.members[i].radius+r.members[j].radius))
                return fail(PlanStatus::numerical_range,"World-coordinate rounding invalidates a planned simultaneous member transition.");
        previous=next;
    }
    plan->diagnostics_.cost_seconds=best_cost;
    return {PlanStatus::complete,std::move(plan),{}};
}

AssignmentResult assign_initial_slots(const Request& request,std::span<const Observation> actual) {
    const auto count=request.members.size();
    if (!count||count>256||actual.size()!=count||request.start.heading>=8||!finite(request.start.anchor)
        ||request.start.template_index>=request.templates.size()||!std::isfinite(request.spacing)||request.spacing<=0
        ||!valid_template(request.templates[request.start.template_index],count))
        return {PlanStatus::invalid_input,{},0,"Invalid initial assignment geometry or roster size."};
    auto members=request.members;std::vector<Observation> ordered(actual.begin(),actual.end());
    std::sort(members.begin(),members.end(),[](const Member& a,const Member& b){return a.identity.id<b.identity.id;});
    std::sort(ordered.begin(),ordered.end(),[](const Observation& a,const Observation& b){return a.identity.id<b.identity.id;});
    for (std::size_t i=0;i<count;++i) {
        const auto& m=members[i];
        if (!same_agent(m.identity,ordered[i].identity)||!finite(ordered[i].position)||!finite(ordered[i].velocity)
            ||!std::isfinite(m.radius)||m.radius<=0||m.radius>request.spacing/2
            ||(i&&members[i-1].identity.id==m.identity.id))
            return {PlanStatus::invalid_input,{},0,"Invalid initial member identity/generation, geometry or radius."};
    }
    const auto offsets=template_offsets(request.templates[request.start.template_index],count,request.spacing,request.start.heading);
    if (offsets.size()!=count) return {PlanStatus::numerical_range,{},0,"Initial slot offsets exceed numeric range."};
    const auto targets=positions(request.start.anchor,offsets);
    std::vector<long double> costs(count*count);
    for (std::size_t i=0;i<count;++i) for (std::size_t j=0;j<count;++j) {
        if (!finite(targets[j])) return {PlanStatus::numerical_range,{},0,"Initial slot coordinates exceed numeric range."};
        const auto d=std::hypot(static_cast<long double>(ordered[i].position.x)-targets[j].x,
            static_cast<long double>(ordered[i].position.y)-targets[j].y);
        if (!std::isfinite(d)) return {PlanStatus::numerical_range,{},0,"Initial assignment distance exceeds numeric range."};
        costs[i*count+j]=d;
    }
    // Shortest augmenting-path Hungarian assignment. Sorted rows and strictly
    // improving, ascending-column scans give deterministic ties. No random or
    // case-specific pairing and no reassignment during motion.
    std::vector<long double> u(count+1),v(count+1);
    std::vector<std::size_t> matched(count+1),previous(count+1);
    for (std::size_t row=1;row<=count;++row) {
        matched[0]=row;std::size_t column=0;
        std::vector<long double> minimum(count+1,std::numeric_limits<long double>::infinity());
        std::vector<std::uint8_t> used(count+1);
        do {
            used[column]=1;const auto active=matched[column];
            auto delta=std::numeric_limits<long double>::infinity();std::size_t next_column=0;
            for (std::size_t j=1;j<=count;++j) if (!used[j]) {
                const auto reduced=costs[(active-1)*count+j-1]-u[active]-v[j];
                if (reduced<minimum[j]) {minimum[j]=reduced;previous[j]=column;}
                if (minimum[j]<delta) {delta=minimum[j];next_column=j;}
            }
            if (!std::isfinite(delta)||!next_column)
                return {PlanStatus::numerical_range,{},0,"Initial assignment dual cost cannot be represented."};
            for (std::size_t j=0;j<=count;++j) {
                if (used[j]) {u[matched[j]]+=delta;v[j]-=delta;}
                else minimum[j]-=delta;
            }
            column=next_column;
        } while (matched[column]);
        do {const auto before=previous[column];matched[column]=matched[before];column=before;} while (column);
    }
    AssignmentResult result;result.status=PlanStatus::complete;result.slot_order.resize(count);
    long double total=0;
    for (std::size_t column=1;column<=count;++column) {
        const auto row=matched[column]-1;result.slot_order[column-1]=members[row].identity;
        total+=costs[row*count+column-1];
    }
    result.total_distance=static_cast<double>(total);
    if (!std::isfinite(result.total_distance)) return {PlanStatus::numerical_range,{},0,"Total initial assignment distance exceeds numeric range."};
    return result;
}

Controller::Controller(std::shared_ptr<const NavigationPlan> plan,Settings s):plan_(std::move(plan)),settings_(s) {
    valid_=plan_&&!plan_->waypoints().empty()&&std::isfinite(s.maximum_speed)&&s.maximum_speed>0
        &&std::isfinite(s.cruise_speed)&&s.cruise_speed>0&&s.cruise_speed<s.maximum_speed
        &&std::isfinite(s.correction_gain)&&s.correction_gain>0&&std::isfinite(s.pace_error)&&s.pace_error>0
        &&std::isfinite(s.arrival_radius)&&s.arrival_radius>=0&&std::isfinite(s.arrival_speed)&&s.arrival_speed>=0
        &&std::isfinite(s.hold_seconds)&&s.hold_seconds>0&&std::isfinite(s.maximum_dt)&&s.maximum_dt>0
        &&s.maximum_recovery_expanded>0&&s.maximum_recovery_expanded<=4'194'304;
    if (valid_) {
        const auto final=plan_->slots(plan_->waypoints().back());
        for (std::size_t i=0;i<final.size();++i) for (std::size_t j=0;j<i;++j)
            valid_=valid_&&2*s.arrival_radius<distance(final[i],final[j]);
        recovery_.resize(plan_->members().size());
    }
}

Step Controller::update(std::span<const Observation> actual,double dt,WorldIdentity world,ProfileIdentity profile,DomainIdentity domain) {
    Step out;out.segment=segment_;out.segment_fraction=fraction_;out.held_seconds=held_;
    if (!valid_||!std::isfinite(dt)||dt<=0||dt>settings_.maximum_dt||actual.size()!=plan_->members().size()) {
        out.message="Invalid controller, timestep or roster.";return out;
    }
    const auto* layer=find_layer(*plan_->world(),plan_->layer());
    if (!same(world,plan_->world()->identity)||!same(profile,plan_->world()->profile.identity)||!same(domain,layer->navigation.identity)) {
        out.status=StepStatus::stale_world;out.message="Formation plan belongs to another world/profile/domain revision.";return out;
    }
    std::vector<Observation> ordered(actual.begin(),actual.end());
    std::sort(ordered.begin(),ordered.end(),[](const Observation& a,const Observation& b){return a.identity.id<b.identity.id;});
    for (std::size_t i=0;i<ordered.size();++i) {
        const auto& a=ordered[i];
        if (!same_agent(a.identity,plan_->members()[i].identity)||!finite(a.position)||!finite(a.velocity)
            ||!std::isfinite(std::hypot(a.velocity.x,a.velocity.y))
            ||!segment_is_clear(*layer,a.position,a.position,domain)) {
            out.message="Invalid actual identity, position, velocity or prepared-space occupancy.";return out;
        }
        for (std::size_t j=0;j<i;++j) if (!pair_clear(a.position,ordered[j].position,a.position,ordered[j].position,
            plan_->members()[i].radius+plan_->members()[j].radius)) {
            out.message="Actual physical member discs overlap.";return out;
        }
    }
    const auto waypoints=plan_->waypoints();
    auto segment=segment_;auto fraction=fraction_;
    auto current=plan_->slots(waypoints[segment]);
    if (segment+1<waypoints.size()) {
        const auto end=plan_->slots(waypoints[segment+1]);
        for (std::size_t i=0;i<current.size();++i) current[i]=interpolate(current[i],end[i],fraction);
    }
    bool arrival=true;
    for (std::size_t i=0;i<ordered.size();++i) {
        const auto error=distance(ordered[i].position,current[i]);
        if (!std::isfinite(error)) {out.status=StepStatus::numerical_range;out.message="Slot error cannot be represented.";return out;}
        out.maximum_slot_error=std::max(out.maximum_slot_error,error);
        arrival=arrival&&error<=settings_.arrival_radius&&std::hypot(ordered[i].velocity.x,ordered[i].velocity.y)<=settings_.arrival_speed;
    }
    if (stopped_) {
        for (std::size_t i=0;i<ordered.size();++i) out.preferred.push_back({ordered[i].identity,{},current[i]});
        // Stopping pauses progress, but an observed interruption cannot preserve
        // part of a supposedly continuous terminal hold across that interruption.
        if (!arrival) held_=0;
        out.held_seconds=held_;
        out.status=StepStatus::stopped;return out;
    }
    auto recovery=recovery_;bool recovering=false;
    for (std::size_t i=0;i<ordered.size();++i) {
        if (segment_is_clear(*layer,ordered[i].position,current[i],domain)) {recovery[i].clear();continue;}
        recovering=true;
        bool usable=!recovery[i].empty()&&recovery[i].back().x==current[i].x&&recovery[i].back().y==current[i].y;
        if (usable) {
            usable=false;
            for (std::size_t j=recovery[i].size();j>0;--j)
                if (segment_is_clear(*layer,ordered[i].position,recovery[i][j-1],domain)) {usable=true;break;}
        }
        if (!usable) {
            auto result=recover(*layer,ordered[i].position,current[i],settings_.maximum_recovery_expanded);
            ++out.recovery_searches;
            if (result.status!=StepStatus::recovering) {out.status=result.status;out.message="Exceptional slot recovery has no route or exceeded its budget.";return out;}
            recovery[i]=std::move(result.points);
        }
    }
    auto next=current;
    if (!recovering&&segment+1<waypoints.size()) {
        const auto start=plan_->slots(waypoints[segment]),end=plan_->slots(waypoints[segment+1]);
        double length=0;for (std::size_t i=0;i<start.size();++i) length=std::max(length,distance(start[i],end[i]));
        const auto pace=std::clamp(1-out.maximum_slot_error/settings_.pace_error,0.0,1.0);
        fraction=length==0?1:std::min(1.0,fraction+settings_.cruise_speed*dt*pace/length);
        for (std::size_t i=0;i<next.size();++i) next[i]=interpolate(start[i],end[i],fraction);
        if (fraction==1) {++segment;fraction=0;}
    }
    const bool terminal=segment_+1>=waypoints.size();
    auto held=terminal&&arrival?std::min(settings_.hold_seconds,held_+dt):0;
    const bool parked=held>=settings_.hold_seconds;
    for (std::size_t i=0;i<ordered.size();++i) {
        Vec2 velocity{};
        if (!parked) {
            Vec2 correction_target=current[i];
            if (!recovery[i].empty()) {
                bool found=false;
                for (std::size_t j=recovery[i].size();j>0;--j)
                    if (segment_is_clear(*layer,ordered[i].position,recovery[i][j-1],domain)) {correction_target=recovery[i][j-1];found=true;break;}
                if (!found) {out.status=StepStatus::recovery_unreachable;out.preferred.clear();out.message="Recovery path is no longer visible from actual state.";return out;}
                out.recovery_paths.push_back({ordered[i].identity,recovery[i]});
            }
            const long double vx=(static_cast<long double>(next[i].x)-current[i].x)/dt
                +(static_cast<long double>(correction_target.x)-ordered[i].position.x)*settings_.correction_gain;
            const long double vy=(static_cast<long double>(next[i].y)-current[i].y)/dt
                +(static_cast<long double>(correction_target.y)-ordered[i].position.y)*settings_.correction_gain;
            const auto speed=std::hypot(vx,vy);
            if (!std::isfinite(speed)) {out.status=StepStatus::numerical_range;out.preferred.clear();out.message="Preferred velocity exceeds numeric range.";return out;}
            const auto scale=speed>settings_.maximum_speed?settings_.maximum_speed/speed:1;
            velocity={static_cast<double>(vx*scale),static_cast<double>(vy*scale)};
        }
        out.preferred.push_back({ordered[i].identity,velocity,next[i]});
    }
    out.status=parked?StepStatus::parked:recovering?StepStatus::recovering:terminal?StepStatus::settling:StepStatus::moving;
    out.segment=segment;out.segment_fraction=fraction;out.held_seconds=held;
    segment_=segment;fraction_=fraction;held_=held;recovery_=std::move(recovery);
    return out;
}
} // namespace flow_navigation::world::formation
