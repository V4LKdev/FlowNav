#include "FlowNavigationHierarchyAlgorithms.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <functional>
#include <map>
#include <numeric>
#include <queue>
#include <set>
#include <stdexcept>
#include <utility>

namespace UE::FlowNavigation::Hierarchy
{
namespace
{
constexpr std::size_t Cells = TileSide * TileSide;
constexpr std::uint32_t TileMagic = 0x4c544e46, GraphMagic = 0x47484e46;
constexpr std::uint64_t TileByteLimit = 1024 * 1024;
FStatus Good() { return {true, false, {}}; }
FStatus Bad(const char* Message) { return {false, false, Message}; }
FStatus Cancelled() { return {false, true, "Hierarchy work cancelled."}; }
bool Positive(double V) { return std::isfinite(V) && V > 0; }
bool Nonnegative(double V) { return std::isfinite(V) && V >= 0; }
// Local rounding check only: reciprocal shortest-path summation can differ by
// a few ulps. This does not widen frozen exit eligibility or strict progress.
bool SameCost(double A, double B)
{
    if (!std::isfinite(A) || !std::isfinite(B)) return false;
    if (A == B) return true;
    return std::abs(A-B)/std::max(std::abs(A),std::abs(B)) <= 1.e-10;
}
bool Rect(std::uint16_t X, std::uint16_t Y, std::uint16_t W, std::uint16_t H)
{ return X < TileSide && Y < TileSide && W > 0 && H > 0 && W <= TileSide-X && H <= TileSide-Y; }
bool Owns(const FTileSummary& T, std::uint16_t C)
{ return C < Cells && C%TileSide >= T.MinX && C%TileSide < T.MinX+T.Width
    && C/TileSide >= T.MinY && C/TileSide < T.MinY+T.Height; }
bool Address(const FTileKey& T)
{
    constexpr auto Min = std::numeric_limits<std::int64_t>::min()/TileSide;
    constexpr auto Max = std::numeric_limits<std::int64_t>::max()/TileSide;
    return T.X >= Min && T.X <= Max && T.Y >= Min && T.Y <= Max;
}
bool AddCost(double A, double B, double& Out)
{
    Out = A+B;
    return Nonnegative(A) && Nonnegative(B) && std::isfinite(Out)
        && (B == 0 || Out > A) && (A == 0 || Out > B);
}
bool EdgeCost(double H, double A, double B, double& Out)
{ Out = H * std::midpoint(A, B); return Positive(Out); }
bool SameComponent(const FComponent& A, const FComponent& B)
{ return A.Anchor == B.Anchor && A.Hub == B.Hub && A.CellCount == B.CellCount; }
std::uint16_t BorderCell(ESide Side, std::uint16_t Offset)
{
    switch (Side)
    {
    case ESide::West: return Offset*TileSide;
    case ESide::East: return Offset*TileSide+TileSide-1;
    case ESide::South: return Offset;
    case ESide::North: return (TileSide-1)*TileSide+Offset;
    }
    return NoCell;
}
ESide Opposite(ESide S)
{
    switch (S) { case ESide::West: return ESide::East; case ESide::East: return ESide::West;
        case ESide::South: return ESide::North; case ESide::North: return ESide::South; }
    return ESide::West;
}
FTileKey Adjacent(FTileKey T, ESide Side)
{
    // Address() constrains tile coordinates to 1/64 of the signed range.
    switch (Side) { case ESide::West: --T.X; break; case ESide::East: ++T.X; break;
        case ESide::South: --T.Y; break; case ESide::North: ++T.Y; break; }
    return T;
}
template<class F> void Neighbors(std::uint16_t C, F&& Visit)
{
    if (C%TileSide) Visit(std::uint16_t(C-1));
    if (C%TileSide+1 < TileSide) Visit(std::uint16_t(C+1));
    if (C/TileSide) Visit(std::uint16_t(C-TileSide));
    if (C/TileSide+1 < TileSide) Visit(std::uint16_t(C+TileSide));
}
const FComponent* FindComponent(const std::vector<FComponent>& Components, std::uint16_t Anchor)
{
    const auto It = std::lower_bound(Components.begin(), Components.end(), Anchor,
        [](const FComponent& C, std::uint16_t A) { return C.Anchor < A; });
    return It != Components.end() && It->Anchor == Anchor ? &*It : nullptr;
}
std::uint16_t CentroidHub(const std::vector<std::uint16_t>& Members)
{
    std::int64_t SumX = 0, SumY = 0;
    for (auto C : Members) { SumX += C%TileSide; SumY += C/TileSide; }
    std::uint16_t Hub = NoCell;
    auto Best = std::numeric_limits<std::int64_t>::max();
    const auto N = std::int64_t(Members.size());
    for (auto C : Members)
    {
        const auto DX = (C%TileSide)*N-SumX, DY = (C/TileSide)*N-SumY;
        const auto D = DX*DX+DY*DY; // at most 2*(4096*63)^2, within int64.
        if (D < Best || (D == Best && C < Hub)) { Best = D; Hub = C; }
    }
    return Hub;
}
FStatus ValidateSummary(const FTileSummary& T)
{
    if (!Address(T.Tile) || !Rect(T.MinX,T.MinY,T.Width,T.Height) || !Positive(T.CellSizeMetres)
        || !Nonnegative(T.MaximumSlopeDegrees) || T.MaximumSlopeDegrees >= 90
        || T.BorderComponents.size() > 4*TileSide || T.Borders.size() > 4*TileSide)
        return Bad("Invalid tile summary header or counts.");
    std::uint32_t Total = 0;
    std::uint16_t Previous = NoCell;
    std::set<std::uint16_t> Hubs, Used;
    for (const auto& C : T.BorderComponents)
    {
        if (!Owns(T,C.Anchor) || !Owns(T,C.Hub) || C.Hub < C.Anchor || C.CellCount == 0
            || C.CellCount > std::uint32_t(T.Width)*T.Height || (Previous != NoCell && C.Anchor <= Previous)
            || !Hubs.insert(C.Hub).second) return Bad("Invalid canonical border component.");
        Previous = C.Anchor; Total += C.CellCount;
    }
    if (Total > std::uint32_t(T.Width)*T.Height) return Bad("Border component counts overlap tile ownership.");
    std::pair<unsigned,std::uint16_t> Last{0,0}; bool First = true;
    std::map<std::uint16_t,const FBorderCell*> PhysicalCells;
    std::map<std::uint16_t,std::uint16_t> BoundaryCounts;
    for (const auto& B : T.Borders)
    {
        const auto Key = std::pair{unsigned(B.Side), B.Offset};
        const auto* C = FindComponent(T.BorderComponents,B.Component);
        if (unsigned(B.Side) > unsigned(ESide::North) || B.Offset >= TileSide
            || B.Cell != BorderCell(B.Side,B.Offset) || !Owns(T,B.Cell) || !C || B.Cell < C->Anchor
            || !Nonnegative(B.FromHub) || !Nonnegative(B.ToHub) || B.FromHub != B.ToHub || !std::isfinite(B.Height)
            || !Positive(B.Slowness) || ((B.Cell == C->Hub) != (B.FromHub == 0))
            || ((B.Cell == C->Hub) != (B.ToHub == 0)) || (!First && !(Last < Key)))
            return Bad("Invalid or noncanonical border cell.");
        const auto [It,Inserted] = PhysicalCells.emplace(B.Cell,&B);
        if (Inserted) ++BoundaryCounts[B.Component];
        else
        {
            const auto& PreviousCell = *It->second;
            if (PreviousCell.Component != B.Component || PreviousCell.FromHub != B.FromHub
                || PreviousCell.ToHub != B.ToHub || PreviousCell.Height != B.Height || PreviousCell.Slowness != B.Slowness)
                return Bad("Two border sides disagree about the same corner cell.");
        }
        First = false; Last = Key; Used.insert(B.Component);
    }
    if (Used.size() != T.BorderComponents.size()) return Bad("A global component has no tile border.");
    for (const auto& C : T.BorderComponents)
        if (BoundaryCounts[C.Anchor] > C.CellCount) return Bad("Border cells exceed their component's cell count.");
    if (!T.bAnchorsPrepared && !T.PortalDistances.empty()) return Bad("Incomplete summary contains portal distances.");
    std::uint64_t DistanceValues = 0;
    std::uint16_t LastComponent = NoCell;
    for (const auto& D : T.PortalDistances)
    {
        const auto* Component = FindComponent(T.BorderComponents,D.Component);
        const auto N = D.Cells.size();
        if (!Component || !N || N > 4*TileSide || (LastComponent != NoCell && D.Component <= LastComponent)
            || N*N != D.Values.size() || D.Values.size() > FLimits{}.MaximumTileDistanceValues-DistanceValues)
            return Bad("Invalid portal matrix component, shape or bounded count.");
        DistanceValues += D.Values.size(); LastComponent = D.Component;
        for (std::size_t I = 0; I < N; ++I)
        {
            const auto B = PhysicalCells.find(D.Cells[I]);
            if (B == PhysicalCells.end() || B->second->Component != D.Component || (I && D.Cells[I-1] >= D.Cells[I]))
                return Bad("Portal matrix cells are not canonical owned component border cells.");
            for (std::size_t J = 0; J < N; ++J)
            {
                const double V = D.Values[I*N+J];
                if ((I == J && V != 0) || (I != J && !Positive(V)) || V != D.Values[J*N+I])
                    return Bad("Portal matrix violates reciprocal positive-distance semantics.");
                const auto Other = PhysicalCells.find(D.Cells[J]);
                if (Other == PhysicalCells.end() || Other->second->Component != D.Component)
                    return Bad("Portal distance names an absent component border cell.");
                const double A = B->second->FromHub, C = Other->second->FromHub;
                const double Lower = std::abs(A-C), Upper = A+C;
                if ((V < Lower && !SameCost(V,Lower)) || (std::isfinite(Upper) && V > Upper && !SameCost(V,Upper)))
                    return Bad("Portal distance violates certified hub attachment bounds.");
            }
        }
    }
    return Good();
}
FStatus ValidateTile(const FTileTopology& T)
{
    if (auto S = ValidateSummary(T.Summary); !S) return S;
    if (T.Components.size() > Cells || T.ComponentByCell.size() != Cells
        || T.FromHub.size() != Cells || T.ToHub.size() != Cells)
        return Bad("Tile topology arrays must use the fixed 4096-cell pitch.");
    std::array<bool,Cells> Seen{};
    std::vector<std::uint16_t> Members;
    std::size_t ComponentIndex = 0;
    for (std::uint16_t C = 0; C < Cells; ++C)
    {
        if (T.ComponentByCell[C] == NoCell)
        {
            if (T.FromHub[C] != Infinity || T.ToHub[C] != Infinity)
                return Bad("Blocked topology cells must have infinite hub distances.");
            continue;
        }
        if (!Owns(T.Summary,C) || !Nonnegative(T.FromHub[C]) || !Nonnegative(T.ToHub[C])
            || T.FromHub[C] != T.ToHub[C]) return Bad("Invalid owned-cell hub distances.");
        if (Seen[C]) continue;
        if (ComponentIndex >= T.Components.size() || T.Components[ComponentIndex].Anchor != C)
            return Bad("Components must use their lowest row-major cell as canonical anchor.");
        Members.clear(); Members.push_back(C); Seen[C] = true;
        for (std::size_t I = 0; I < Members.size(); ++I)
        {
            const auto Cell = Members[I];
            if (T.ComponentByCell[Cell] != C) return Bad("A free adjacency crosses component labels.");
            Neighbors(Cell,[&](std::uint16_t N)
            { if (!Seen[N] && T.ComponentByCell[N] != NoCell) { Seen[N] = true; Members.push_back(N); } });
        }
        const auto& Component = T.Components[ComponentIndex++];
        if (Component.CellCount != Members.size() || Component.Hub != CentroidHub(Members))
            return Bad("Component count or deterministic centroid hub disagrees with its cells.");
        for (auto N : Members)
            if ((T.FromHub[N] == 0) != (N == Component.Hub)) return Bad("Only a component hub has zero distance.");
    }
    if (ComponentIndex != T.Components.size()) return Bad("Topology contains an unused component.");
    std::set<std::uint16_t> Global;
    std::size_t BorderIndex = 0;
    for (unsigned Side = 0; Side < 4; ++Side) for (std::uint16_t Offset = 0; Offset < TileSide; ++Offset)
    {
        const auto C = BorderCell(ESide(Side),Offset);
        if (T.ComponentByCell[C] == NoCell) continue;
        if (BorderIndex >= T.Summary.Borders.size()) return Bad("Topology omits a free outer-border cell.");
        const auto& B = T.Summary.Borders[BorderIndex++];
        if (unsigned(B.Side) != Side || B.Offset != Offset || B.Cell != C
            || B.Component != T.ComponentByCell[C] || B.FromHub != T.FromHub[C] || B.ToHub != T.ToHub[C])
            return Bad("Border summary disagrees with the local topology.");
        Global.insert(B.Component);
    }
    if (BorderIndex != T.Summary.Borders.size() || Global.size() != T.Summary.BorderComponents.size())
        return Bad("Topology has extra border summaries.");
    for (const auto& C : T.Summary.BorderComponents)
    {
        const auto* Local = FindComponent(T.Components,C.Anchor);
        if (!Local || !SameComponent(C,*Local)) return Bad("Global and local component metadata disagree.");
    }
    return Good();
}

struct FCardinalCosts
{
    std::span<const std::uint8_t> Blocked;
    std::span<const double> Slowness;
    double CellSizeMetres;
};
FCardinalCosts CardinalCosts(const FTileInput& Input)
{ return {Input.Blocked, Input.Slowness, Input.CellSizeMetres}; }

// Hub and goal attachments use the same cardinal metric. Uniform slowness
// gives every edge the same positive cost, so a FIFO visits each cell in exact
// distance order. Keep adding the edge cost to preserve the weighted solve's
// floating-point sums even for nonintegral grid spacing.
FStatus ExpandCardinalDistances(FCardinalCosts Input, std::vector<double>& Values, std::stop_token Stop)
{
    if (Stop.stop_requested()) return Cancelled();
    std::vector<std::uint16_t> Frontier;
    for (std::uint16_t Cell = 0; Cell < Cells; ++Cell)
        if (Values[Cell] == 0) Frontier.push_back(Cell);
    if (Frontier.empty()) return Good();

    const double Slowness = Input.Slowness[Frontier.front()];
    bool Uniform = true;
    for (std::uint16_t Cell = 0; Cell < Cells && Uniform; ++Cell)
        Uniform = Input.Blocked[Cell] || Input.Slowness[Cell] == Slowness;
    double Step = 0;
    if (Uniform && EdgeCost(Input.CellSizeMetres, Slowness, Slowness, Step))
    {
        Frontier.reserve(Cells);
        for (std::size_t Index = 0; Index < Frontier.size(); ++Index)
        {
            if (Stop.stop_requested()) return Cancelled();
            const auto Cell = Frontier[Index];
            bool Valid = true;
            Neighbors(Cell, [&](std::uint16_t Next)
            {
                if (Input.Blocked[Next] || Values[Next] != Infinity) return;
                if (!AddCost(Values[Cell], Step, Values[Next])) { Valid = false; return; }
                Frontier.push_back(Next);
            });
            if (!Valid) return Bad("Cardinal distances overflow or lose positive numerical progress.");
        }
        return Good();
    }
    using FQueueItem = std::pair<double,std::uint16_t>;
    std::priority_queue<FQueueItem,std::vector<FQueueItem>,std::greater<>> Queue;
    std::array<bool,Cells> Settled{};
    for (std::uint16_t Cell : Frontier) Queue.emplace(0, Cell);
    while (!Queue.empty())
    {
        if (Stop.stop_requested()) return Cancelled();
        const auto [Distance,Cell] = Queue.top(); Queue.pop();
        if (Settled[Cell] || Distance != Values[Cell]) continue;
        Settled[Cell] = true;
        bool Valid = true;
        Neighbors(Cell,[&](std::uint16_t N)
        {
            if (Input.Blocked[N] || Settled[N]) return;
            double Cost = 0, Candidate = 0;
            if (!EdgeCost(Input.CellSizeMetres,Input.Slowness[Cell],Input.Slowness[N],Cost)
                || !AddCost(Distance,Cost,Candidate)) { Valid = false; return; }
            if (Candidate < Values[N]) { Values[N] = Candidate; Queue.emplace(Candidate,N); }
        });
        if (!Valid) return Bad("Cardinal distances overflow or lose positive numerical progress.");
    }
    return Good();
}

FStatus BuildTileImpl(const FTileInput& Input, FTileTopology& Out, std::stop_token Stop)
{
    if (Stop.stop_requested()) return Cancelled();
    if (!Address(Input.Tile) || !Rect(Input.MinX,Input.MinY,Input.Width,Input.Height)
        || !Positive(Input.CellSizeMetres) || !Nonnegative(Input.MaximumSlopeDegrees)
        || Input.MaximumSlopeDegrees >= 90 || Input.Blocked.size() != Cells
        || Input.Slowness.size() != Cells || Input.Heights.size() != Cells)
        return Bad("Invalid tile input header or fixed-pitch arrays.");
    FTileTopology T;
    auto& Summary = T.Summary;
    Summary.Tile = Input.Tile; Summary.MinX = Input.MinX; Summary.MinY = Input.MinY;
    Summary.Width = Input.Width; Summary.Height = Input.Height;
    Summary.CellSizeMetres = Input.CellSizeMetres; Summary.MaximumSlopeDegrees = Input.MaximumSlopeDegrees;
    T.ComponentByCell.assign(Cells,NoCell); T.FromHub.assign(Cells,Infinity);
    for (std::uint16_t C = 0; C < Cells; ++C)
        if (Input.Blocked[C] > 1 || (!Owns(Summary,C) && !Input.Blocked[C])
            || !Positive(Input.Slowness[C]) || !std::isfinite(Input.Heights[C]))
            return Bad("Tile input has invalid occupancy, slowness or heights.");
    std::vector<std::uint16_t> Members;
    for (std::uint16_t C = 0; C < Cells; ++C)
    {
        if (Stop.stop_requested()) return Cancelled();
        if (Input.Blocked[C] || T.ComponentByCell[C] != NoCell) continue;
        Members.clear(); Members.push_back(C); T.ComponentByCell[C] = C;
        for (std::size_t I = 0; I < Members.size(); ++I)
            Neighbors(Members[I],[&](std::uint16_t N)
            {
                if (!Input.Blocked[N] && T.ComponentByCell[N] == NoCell)
                { T.ComponentByCell[N] = C; Members.push_back(N); }
            });
        T.Components.push_back({C,CentroidHub(Members),std::uint32_t(Members.size())});
    }
    for (const auto& Component : T.Components) T.FromHub[Component.Hub] = 0;
    if (auto S = ExpandCardinalDistances(CardinalCosts(Input), T.FromHub, Stop); !S) return S;
    // This model's directed cardinal edges have identical reciprocal weights.
    // Reverse-graph Dijkstra is therefore the identical computation.
    T.ToHub = T.FromHub;
    std::set<std::uint16_t> Global;
    for (unsigned Side = 0; Side < 4; ++Side) for (std::uint16_t Offset = 0; Offset < TileSide; ++Offset)
    {
        const auto C = BorderCell(ESide(Side),Offset);
        if (Input.Blocked[C]) continue;
        Summary.Borders.push_back({ESide(Side),Offset,C,T.ComponentByCell[C],
            T.FromHub[C],T.ToHub[C],Input.Heights[C],Input.Slowness[C]});
        Global.insert(T.ComponentByCell[C]);
    }
    for (const auto& C : T.Components) if (Global.contains(C.Anchor)) Summary.BorderComponents.push_back(C);
    if (auto S = ValidateTile(T); !S) return S;
    if (Stop.stop_requested()) return Cancelled();
    Out = std::move(T); return Good();
}

std::uint64_t SummaryBytes(const FTileSummary& T)
{
    std::uint64_t N = 53+8*T.BorderComponents.size()+39*T.Borders.size();
    for (const auto& D : T.PortalDistances) N += 10+2*D.Cells.size()+8*D.Values.size();
    return N;
}
std::uint64_t GraphBytes(const FGraph& G)
{
    std::uint64_t N = 24;
    for (const auto& T : G.Tiles) N += SummaryBytes(T);
    N += 20*G.Nodes.size()+16*G.CrossingArcs.size();
    for (const auto& W : G.Windows) N += 53+28*W.Crossings.size();
    return N;
}
bool SamePhysicalSummary(const FTileSummary& A, const FTileSummary& B)
{
    if (!(A.Tile == B.Tile) || A.MinX != B.MinX || A.MinY != B.MinY || A.Width != B.Width || A.Height != B.Height
        || A.CellSizeMetres != B.CellSizeMetres || A.MaximumSlopeDegrees != B.MaximumSlopeDegrees
        || A.BorderComponents.size() != B.BorderComponents.size() || A.Borders.size() != B.Borders.size()) return false;
    for (std::size_t I = 0; I < A.BorderComponents.size(); ++I)
        if (!SameComponent(A.BorderComponents[I],B.BorderComponents[I])) return false;
    for (std::size_t I = 0; I < A.Borders.size(); ++I)
    {
        const auto& X = A.Borders[I]; const auto& Y = B.Borders[I];
        if (X.Side != Y.Side || X.Offset != Y.Offset || X.Cell != Y.Cell || X.Component != Y.Component
            || X.FromHub != Y.FromHub || X.ToHub != Y.ToHub || X.Height != Y.Height || X.Slowness != Y.Slowness) return false;
    }
    return true;
}
FStatus TileDistances(FCardinalCosts Input, std::uint16_t Seed,
    std::vector<double>& Out, std::stop_token Stop)
{
    std::vector<double> Distance(Cells,Infinity);
    Distance[Seed] = 0;
    if (auto S = ExpandCardinalDistances(Input, Distance, Stop); !S) return S;
    Out = std::move(Distance); return Good();
}
FStatus BuildPhysicalGraph(std::span<const FTileSummary> Tiles, FGraph& Out, const FLimits& Limits, std::stop_token Stop)
{
    if (Stop.stop_requested()) return Cancelled();
    if (Tiles.empty() || Tiles.size() > Limits.MaximumTiles || Tiles.size() >= NoIndex)
        return Bad("Topology tile count exceeds its limit or is empty.");
    // Check source-owned collections before copying them into a private graph.
    std::uint64_t InputBytes = 24, InputValues = 0;
    for (const auto& T : Tiles)
    {
        if (Stop.stop_requested()) return Cancelled();
        if (auto S = ValidateSummary(T); !S) return S;
        std::uint64_t TileValues = 0;
        for (const auto& D : T.PortalDistances)
        {
            if (D.Values.size() > Limits.MaximumTileDistanceValues-TileValues
                || D.Values.size() > Limits.MaximumDistanceValues-InputValues)
                return Bad("Portal matrix value limit exceeded.");
            TileValues += D.Values.size(); InputValues += D.Values.size();
        }
        const auto Bytes = SummaryBytes(T);
        if (InputBytes > Limits.MaximumSerializedBytes || Bytes > Limits.MaximumSerializedBytes-InputBytes)
            return Bad("Topology serialized-byte limit exceeded.");
        InputBytes += Bytes;
    }
    FGraph G; G.Tiles.assign(Tiles.begin(),Tiles.end());
    std::sort(G.Tiles.begin(),G.Tiles.end(),[](const auto& A,const auto& B) { return A.Tile < B.Tile; });
    std::map<FTileKey,std::uint32_t> Indices;
    for (std::uint32_t I = 0; I < G.Tiles.size(); ++I)
    {
        if (Stop.stop_requested()) return Cancelled();
        if (auto S = ValidateSummary(G.Tiles[I]); !S) return S;
        if (!Indices.emplace(G.Tiles[I].Tile,I).second) return Bad("Duplicate tile coordinates.");
    }
    std::uint64_t Crossings = 0;
    for (const auto& T : G.Tiles) for (unsigned SideValue = 0; SideValue < 4; ++SideValue)
    {
        if (Stop.stop_requested()) return Cancelled();
        const auto Side = ESide(SideValue); const auto Neighbor = Indices.find(Adjacent(T.Tile,Side));
        if (Neighbor == Indices.end()) continue;
        const auto& Other = G.Tiles[Neighbor->second];
        if (T.CellSizeMetres != Other.CellSizeMetres) return Bad("Adjacent summaries disagree on cell spacing.");
        std::array<const FBorderCell*,TileSide> A{}, B{};
        for (const auto& C : T.Borders) if (C.Side == Side) A[C.Offset] = &C;
        for (const auto& C : Other.Borders) if (C.Side == Opposite(Side)) B[C.Offset] = &C;
        FWindow Current;
        const auto Flush = [&]() -> bool
        {
            if (Current.Crossings.empty()) return true;
            if (G.Windows.size() >= Limits.MaximumWindows || G.Windows.size() >= NoIndex) return false;
            G.Windows.push_back(std::move(Current)); Current = FWindow{}; return true;
        };
        const double MaximumSlope = std::min(T.MaximumSlopeDegrees,Other.MaximumSlopeDegrees);
        const long double Slope = MaximumSlope == 45 ? 1.0L
            : std::tan(static_cast<long double>(MaximumSlope)*std::acos(-1.0L)/180);
        for (std::uint16_t Offset = 0; Offset < TileSide; ++Offset)
        {
            const auto* Source = A[Offset]; const auto* Destination = B[Offset];
            bool Passable = Source && Destination;
            if (Passable)
            {
                const long double Rise = std::abs(static_cast<long double>(Source->Height)-Destination->Height);
                Passable = Rise/static_cast<long double>(T.CellSizeMetres) <= Slope;
            }
            if (!Passable) { if (!Flush()) return Bad("Topology window limit exceeded."); continue; }
            const FComponentKey SourceKey{T.Tile,Source->Component}, DestinationKey{Other.Tile,Destination->Component};
            if (!Current.Crossings.empty() && (!(Current.Key.Source == SourceKey) || !(Current.Key.Destination == DestinationKey)))
                if (!Flush()) return Bad("Topology window limit exceeded.");
            if (Current.Crossings.empty()) Current.Key = {SourceKey,DestinationKey,Side,Offset,Offset};
            double Cross = 0, Partial = 0, Coupled = 0;
            if (!EdgeCost(T.CellSizeMetres,Source->Slowness,Destination->Slowness,Cross)
                || !AddCost(Source->FromHub,Cross,Partial) || !AddCost(Partial,Destination->ToHub,Coupled))
                return Bad("Coupled window diagnostic overflows or loses positive progress.");
            if (++Crossings > Limits.MaximumCrossings) return Bad("Topology crossing limit exceeded.");
            Current.Key.LastOffset = Offset;
            Current.Crossings.push_back({Source->Cell,Destination->Cell,Cross,Source->FromHub,Destination->ToHub});
            Current.CoarseCost = std::min(Current.CoarseCost,Coupled);
        }
        if (!Flush()) return Bad("Topology window limit exceeded.");
    }
    std::sort(G.Windows.begin(),G.Windows.end(),[](const auto& A,const auto& B) { return A.Key < B.Key; });
    if (GraphBytes(G) > Limits.MaximumSerializedBytes) return Bad("Topology serialized-byte limit exceeded.");
    if (Stop.stop_requested()) return Cancelled();
    Out = std::move(G); return Good();
}
std::vector<std::uint32_t> SelectedCrossings(const FWindow& W)
{
    std::vector<std::uint32_t> Indices{0,std::uint32_t(W.Crossings.size()-1)};
    if (W.Crossings.size() >= 32) Indices.push_back(std::uint32_t((W.Crossings.size()-1)/2));
    std::sort(Indices.begin(),Indices.end()); Indices.erase(std::unique(Indices.begin(),Indices.end()),Indices.end()); return Indices;
}
FStatus AnchorSets(const FGraph& Physical, std::vector<FTileAnchorSet>& Out, const FLimits& Limits, std::stop_token Stop)
{
    std::map<FTileKey,std::set<FAnchorKey>> Sets;
    for (const auto& T : Physical.Tiles) Sets.emplace(T.Tile,std::set<FAnchorKey>{});
    for (const auto& W : Physical.Windows)
    {
        if (Stop.stop_requested()) return Cancelled();
        for (auto I : SelectedCrossings(W))
        { const auto& C = W.Crossings[I]; Sets.at(W.Key.Source.Tile).insert({W.Key.Source,C.SourceCell}); Sets.at(W.Key.Destination.Tile).insert({W.Key.Destination,C.DestinationCell}); }
    }
    std::vector<FTileAnchorSet> Result; std::uint64_t Total = 0, DistanceValues = 0;
    for (const auto& [Tile,Set] : Sets)
    {
        if (Stop.stop_requested()) return Cancelled();
        if (Set.size() > Limits.MaximumNodes-Total) return Bad("Selected portal anchor limit exceeded.");
        std::map<std::uint16_t,std::uint64_t> Counts;
        for (const auto& Key : Set) ++Counts[Key.Component.Anchor];
        std::uint64_t TileValues = 0;
        for (const auto& [Component,N] : Counts)
        {
            // At most 252 unique physical boundary cells: the square cannot
            // overflow. Check aggregate capacity before publishing any set.
            const auto Values = N*N;
            if (Values > Limits.MaximumTileDistanceValues-TileValues || Values > Limits.MaximumDistanceValues-DistanceValues)
                return Bad("Selected portal matrices exceed their tile or global value limit.");
            TileValues += Values; DistanceValues += Values;
        }
        Total += Set.size(); FTileAnchorSet A; A.Tile = Tile; A.Anchors.assign(Set.begin(),Set.end()); Result.push_back(std::move(A));
    }
    if (Stop.stop_requested()) return Cancelled();
    Out = std::move(Result); return Good();
}
FStatus SelectPortalAnchorsImpl(std::span<const FTileSummary> Tiles, std::vector<FTileAnchorSet>& Out,
    const FLimits& Limits, std::stop_token Stop)
{
    FGraph Physical; if (auto S = BuildPhysicalGraph(Tiles,Physical,Limits,Stop); !S) return S;
    return AnchorSets(Physical,Out,Limits,Stop);
}
FStatus BuildAnchoredTileImpl(const FTileInput& Input, std::span<const FAnchorKey> Anchors,
    FTileTopology& Out, const FLimits& Limits, std::stop_token Stop)
{
    if (Anchors.size() > 4*TileSide || Anchors.size() > Limits.MaximumNodes) return Bad("Tile anchor count exceeds its bound.");
    FTileTopology T; if (auto S = BuildTileImpl(Input,T,Stop); !S) return S;
    std::vector<FAnchorKey> Canonical(Anchors.begin(),Anchors.end());
    std::sort(Canonical.begin(),Canonical.end()); Canonical.erase(std::unique(Canonical.begin(),Canonical.end()),Canonical.end());
    for (const auto& A : Canonical)
    {
        if (!(A.Component.Tile == Input.Tile) || A.Cell >= Cells || T.ComponentByCell[A.Cell] != A.Component.Anchor
            || !FindComponent(T.Summary.BorderComponents,A.Component.Anchor)
            || std::none_of(T.Summary.Borders.begin(),T.Summary.Borders.end(),[&](const auto& B) { return B.Cell == A.Cell && B.Component == A.Component.Anchor; }))
            return Bad("Selected anchor is not an owned traversable component border cell.");
        if (T.Summary.PortalDistances.empty() || T.Summary.PortalDistances.back().Component != A.Component.Anchor)
            T.Summary.PortalDistances.push_back({A.Component.Anchor,{},{}});
        T.Summary.PortalDistances.back().Cells.push_back(A.Cell);
    }
    std::uint64_t Count = 0;
    for (auto& D : T.Summary.PortalDistances)
    {
        const auto N = D.Cells.size(); const auto Values = N*N;
        if (Values > Limits.MaximumTileDistanceValues-Count || Values > Limits.MaximumDistanceValues-Count)
            return Bad("Tile portal matrix value limit exceeded.");
        Count += Values; D.Values.assign(Values,0);
        for (std::size_t I = 0; I < N; ++I)
        {
            std::vector<double> Distance; if (auto S = TileDistances(CardinalCosts(Input),D.Cells[I],Distance,Stop); !S) return S;
            // Reciprocal model: canonical pair direction fixes floating summation
            // order. Mirror it rather than persisting unrelated reverse rounding.
            for (std::size_t J = I+1; J < N; ++J) D.Values[I*N+J] = D.Values[J*N+I] = Distance[D.Cells[J]];
        }
    }
    T.Summary.bAnchorsPrepared = true;
    if (auto S = ValidateTile(T); !S) return S;
    if (Stop.stop_requested()) return Cancelled();
    Out = std::move(T); return Good();
}
FStatus BuildGraphImpl(std::span<const FTileSummary> Tiles, FGraph& Out, const FLimits& Limits, std::stop_token Stop)
{
    FGraph G; if (auto S = BuildPhysicalGraph(Tiles,G,Limits,Stop); !S) return S;
    std::vector<FTileAnchorSet> Expected; if (auto S = AnchorSets(G,Expected,Limits,Stop); !S) return S;
    std::uint64_t DistanceValues = 0;
    for (std::size_t I = 0; I < G.Tiles.size(); ++I)
    {
        if (Stop.stop_requested()) return Cancelled();
        const auto& T = G.Tiles[I]; if (!T.bAnchorsPrepared) return Bad("Phase-one topology is not ready for routing. Rebuild required.");
        std::vector<FAnchorKey> Actual; std::uint64_t TileValues = 0;
        for (const auto& D : T.PortalDistances)
        {
            if (D.Values.size() > Limits.MaximumTileDistanceValues-TileValues || D.Values.size() > Limits.MaximumDistanceValues-DistanceValues)
                return Bad("Portal matrix value limit exceeded.");
            TileValues += D.Values.size(); DistanceValues += D.Values.size();
            for (auto C : D.Cells) Actual.push_back({{T.Tile,D.Component},C});
        }
        if (Actual != Expected[I].Anchors) return Bad("Selected portal anchors do not match complete paired physical windows.");
        G.Nodes.insert(G.Nodes.end(),Actual.begin(),Actual.end());
    }
    if (G.Nodes.size() > Limits.MaximumNodes || G.Nodes.size() >= NoIndex) return Bad("Portal node count exceeds its limit.");
    for (std::uint32_t I = 0; I < G.Windows.size(); ++I)
    {
        if (Stop.stop_requested()) return Cancelled();
        const auto& W = G.Windows[I];
        for (auto J : SelectedCrossings(W))
        {
            const auto& C = W.Crossings[J]; const FAnchorKey A{W.Key.Source,C.SourceCell}, B{W.Key.Destination,C.DestinationCell};
            const auto AI = std::lower_bound(G.Nodes.begin(),G.Nodes.end(),A), BI = std::lower_bound(G.Nodes.begin(),G.Nodes.end(),B);
            if (AI == G.Nodes.end() || !(*AI == A) || BI == G.Nodes.end() || !(*BI == B)) return Bad("Selected crossing lacks its paired anchors.");
            G.CrossingArcs.push_back({I,J,std::uint32_t(AI-G.Nodes.begin()),std::uint32_t(BI-G.Nodes.begin())});
        }
    }
    if (GraphBytes(G) > Limits.MaximumSerializedBytes) return Bad("Topology serialized-byte limit exceeded.");
    if (Stop.stop_requested()) return Cancelled();
    Out = std::move(G); return Good();
}
FStatus ValidateGraphImpl(const FGraph& G, const FLimits& Limits, std::stop_token Stop = {})
{
    if (Stop.stop_requested()) return Cancelled();
    if (G.Version != ModelVersion || G.Tiles.size() > Limits.MaximumTiles || G.Nodes.size() > Limits.MaximumNodes
        || G.Windows.size() > Limits.MaximumWindows || G.CrossingArcs.size() > Limits.MaximumCrossings)
        return Bad("Unsupported graph version or excessive graph counts.");
    for (std::size_t I = 1; I < G.Tiles.size(); ++I) if (!(G.Tiles[I-1].Tile < G.Tiles[I].Tile)) return Bad("Graph tiles are not canonical.");
    std::uint64_t Crossings = 0;
    for (const auto& W : G.Windows) if ((Crossings += W.Crossings.size()) > Limits.MaximumCrossings) return Bad("Graph crossing limit exceeded.");
    if (GraphBytes(G) > Limits.MaximumSerializedBytes) return Bad("Topology serialized-byte limit exceeded.");
    FGraph Expected; if (auto S = BuildGraphImpl(G.Tiles,Expected,Limits,Stop); !S) return S;
    if (G.Nodes != Expected.Nodes || G.CrossingArcs != Expected.CrossingArcs || G.Windows.size() != Expected.Windows.size())
        return Bad("Graph anchors, arcs or windows do not match certified tile connectivity.");
    for (std::size_t I = 0; I < G.Windows.size(); ++I)
    {
        if (Stop.stop_requested()) return Cancelled();
        const auto& A = G.Windows[I]; const auto& B = Expected.Windows[I];
        if (!(A.Key == B.Key) || A.CoarseCost != B.CoarseCost || A.Crossings.size() != B.Crossings.size())
            return Bad("Graph window identity or diagnostic cost disagrees with summaries.");
        for (std::size_t J = 0; J < A.Crossings.size(); ++J)
        {
            const auto& C = A.Crossings[J]; const auto& D = B.Crossings[J];
            if (C.SourceCell != D.SourceCell || C.DestinationCell != D.DestinationCell || C.PhysicalCost != D.PhysicalCost
                || C.SourceHubCost != D.SourceHubCost || C.DestinationHubCost != D.DestinationHubCost)
                return Bad("Graph crossing is not the certified physical cell pair.");
        }
    }
    return Good();
}
const FComponentDistances* Matrix(const FTileSummary& T, std::uint16_t Component)
{
    const auto I = std::lower_bound(T.PortalDistances.begin(),T.PortalDistances.end(),Component,
        [](const auto& D,auto C) { return D.Component < C; });
    return I != T.PortalDistances.end() && I->Component == Component ? &*I : nullptr;
}
std::size_t CellIndex(const FComponentDistances& D, std::uint16_t Cell)
{
    const auto I = std::lower_bound(D.Cells.begin(),D.Cells.end(),Cell);
    return I != D.Cells.end() && *I == Cell ? std::size_t(I-D.Cells.begin()) : D.Cells.size();
}
FStatus AttachGoals(FCardinalCosts Input, const FTileTopology& T, const FTileSummary& Summary,
    std::span<const std::uint16_t> GoalCells, std::vector<FGoal>& Out, std::stop_token Stop)
{
    if (Stop.stop_requested()) return Cancelled();
    if (GoalCells.empty() || GoalCells.size() > FLimits{}.MaximumGoals) return Bad("Goal count is empty or exceeds the shared goal limit.");
    if (!Summary.bAnchorsPrepared) return Bad("Goal attachments require a complete selected-anchor summary.");
    if (T.ComponentByCell.size() != Cells || Input.Blocked.size() != Cells || Input.Slowness.size() != Cells ||
        !SamePhysicalSummary(T.Summary,Summary)) return Bad("Goal terrain disagrees with current coarse component facts.");
    std::vector<std::uint16_t> CellsToUse(GoalCells.begin(),GoalCells.end());
    std::sort(CellsToUse.begin(),CellsToUse.end()); CellsToUse.erase(std::unique(CellsToUse.begin(),CellsToUse.end()),CellsToUse.end());
    for (auto C : CellsToUse) if (C >= Cells || T.ComponentByCell[C] == NoCell) return Bad("Goal cell is blocked or outside owned terrain.");
    std::vector<FGoal> Goals; std::uint64_t Total = 0;
    for (auto C : CellsToUse)
    {
        const auto Component = T.ComponentByCell[C]; std::vector<std::uint16_t> Targets;
        const auto* D = Matrix(Summary,Component); if (D) Targets = D->Cells;
        for (auto G : CellsToUse) if (T.ComponentByCell[G] == Component) Targets.push_back(G);
        std::sort(Targets.begin(),Targets.end()); Targets.erase(std::unique(Targets.begin(),Targets.end()),Targets.end());
        if (Targets.size() > FLimits{}.MaximumDistanceValues-Total) return Bad("Goal attachment value limit exceeded.");
        Total += Targets.size(); std::vector<double> Distances;
        if (auto S = TileDistances(Input,C,Distances,Stop); !S) return S;
        FGoal Goal{{T.Summary.Tile,Component},C,{}}; Goal.Distances.reserve(Targets.size());
        const auto Row = D ? CellIndex(*D,C) : 0;
        for (auto Target : Targets)
        {
            double Value = Distances[Target];
            if (D && Row < D->Cells.size())
            { const auto Column = CellIndex(*D,Target); if (Column < D->Cells.size()) Value = D->Values[Row*D->Cells.size()+Column]; }
            Goal.Distances.push_back({Target,Value});
        }
        Goals.push_back(std::move(Goal));
    }
    // Mirror goal/goal pairs in the same canonical direction as portal matrices.
    for (std::size_t I = 0; I < Goals.size(); ++I) for (std::size_t J = I+1; J < Goals.size(); ++J)
        if (Goals[I].Component == Goals[J].Component)
        {
            const auto A = std::lower_bound(Goals[I].Distances.begin(),Goals[I].Distances.end(),Goals[J].Cell,[](const auto& D,auto C) { return D.Cell < C; });
            const auto B = std::lower_bound(Goals[J].Distances.begin(),Goals[J].Distances.end(),Goals[I].Cell,[](const auto& D,auto C) { return D.Cell < C; });
            B->Cost = A->Cost;
        }
    if (Stop.stop_requested()) return Cancelled();
    Out = std::move(Goals); return Good();
}

FStatus ReversePolicyImpl(const FGraph& G, std::span<const FGoal> InputGoals, FPolicy& Out, std::stop_token Stop)
{
    if (Stop.stop_requested()) return Cancelled();

    const FLimits Limits;
    if (InputGoals.empty() || InputGoals.size() > Limits.MaximumGoals) return Bad("Goal count is empty or exceeds the shared goal limit.");
    std::uint64_t InputAttachmentValues = 0;
    for (const auto& Goal : InputGoals)
    {
        if (Goal.Distances.size() > Cells || Goal.Distances.size() > Limits.MaximumDistanceValues-InputAttachmentValues)
            return Bad("Goal attachment input exceeds its bounded working set.");
        InputAttachmentValues += Goal.Distances.size();
    }
    std::vector<FGoal> Goals(InputGoals.begin(),InputGoals.end());
    std::sort(Goals.begin(),Goals.end(),[](const auto& A,const auto& B) { return std::tie(A.Component,A.Cell) < std::tie(B.Component,B.Cell); });
    for (std::size_t I = 1; I < Goals.size(); ++I) if (Goals[I].Component == Goals[I-1].Component && Goals[I].Cell == Goals[I-1].Cell)
    {
        const auto& A = Goals[I].Distances; const auto& B = Goals[I-1].Distances;
        if (A.size() != B.size()) return Bad("Duplicate goal has conflicting attachment counts.");
        for (std::size_t J = 0; J < A.size(); ++J) if (A[J].Cell != B[J].Cell || A[J].Cost != B[J].Cost)
            return Bad("Duplicate goal has conflicting attachment costs.");
    }
    Goals.erase(std::unique(Goals.begin(),Goals.end(),[](const auto& A,const auto& B) { return A.Component == B.Component && A.Cell == B.Cell; }),Goals.end());
    struct FGroup
    {
        const FComponentDistances* Matrix = nullptr;
        std::map<std::uint16_t,const FGoal*> Goals;
        std::vector<std::uint32_t> Nodes, OutgoingArcs;
        std::vector<std::uint16_t> Terminals;
    };
    std::map<FComponentKey,FGroup> Groups;
    for (const auto& Tile : G.Tiles) for (const auto& D : Tile.PortalDistances) Groups[{Tile.Tile,D.Component}].Matrix = &D;
    std::uint64_t AttachmentValues = 0;
    for (const auto& Goal : Goals)
    {
        const auto T = std::lower_bound(G.Tiles.begin(),G.Tiles.end(),Goal.Component.Tile,[](const auto& Tile,const auto& Key) { return Tile.Tile < Key; });
        if (T == G.Tiles.end() || !(T->Tile == Goal.Component.Tile) || !Owns(*T,Goal.Component.Anchor) || !Owns(*T,Goal.Cell)
            || Goal.Cell < Goal.Component.Anchor || Goal.Distances.size() > Limits.MaximumDistanceValues-AttachmentValues)
            return Bad("Goal component, owned cell or bounded attachment count is invalid.");
        AttachmentValues += Goal.Distances.size();
        for (const auto& B : T->Borders) if (B.Cell == Goal.Cell && B.Component != Goal.Component.Anchor)
            return Bad("Goal cell disagrees with its certified border component.");
        auto& Group = Groups[Goal.Component]; Group.Goals.emplace(Goal.Cell,&Goal); Group.Terminals.push_back(Goal.Cell);
    }
    const auto GoalCost = [](const FGoal& Goal,std::uint16_t Cell)
    {
        const auto I = std::lower_bound(Goal.Distances.begin(),Goal.Distances.end(),Cell,[](const auto& D,auto C) { return D.Cell < C; });
        return I != Goal.Distances.end() && I->Cell == Cell ? I->Cost : Infinity;
    };
    for (const auto& Goal : Goals)
    {
        if (Stop.stop_requested()) return Cancelled();
        const auto& Group = Groups.at(Goal.Component); std::vector<std::uint16_t> Expected = Group.Terminals;
        if (Group.Matrix) Expected.insert(Expected.end(),Group.Matrix->Cells.begin(),Group.Matrix->Cells.end());
        std::sort(Expected.begin(),Expected.end()); Expected.erase(std::unique(Expected.begin(),Expected.end()),Expected.end());
        if (Goal.Distances.size() != Expected.size()) return Bad("Goal attachments omit or add selected anchors or same-component goals.");
        for (std::size_t I = 0; I < Expected.size(); ++I)
        {
            const auto& D = Goal.Distances[I];
            if (D.Cell != Expected[I] || (D.Cell == Goal.Cell ? D.Cost != 0 : !Positive(D.Cost)))
                return Bad("Goal attachment identity, ordering or positive distance is invalid.");
        }
        if (Group.Matrix)
        {
            const auto Row = CellIndex(*Group.Matrix,Goal.Cell), N = Group.Matrix->Cells.size();
            if (Row < N) for (std::size_t J = 0; J < N; ++J)
                if (GoalCost(Goal,Group.Matrix->Cells[J]) != Group.Matrix->Values[Row*N+J])
                    return Bad("A portal goal disagrees with its persisted exact matrix.");
        }
        for (const auto& [Cell,Other] : Group.Goals)
            if (GoalCost(Goal,Cell) != GoalCost(*Other,Goal.Cell)) return Bad("Reciprocal goal attachments disagree.");
    }
    std::vector<FAnchorKey> GoalNodes;
    GoalNodes.reserve(Goals.size());
    for (const auto& Goal : Goals) GoalNodes.push_back({Goal.Component,Goal.Cell});
    FPolicy P;
    P.RawNodes.reserve(G.Nodes.size() + GoalNodes.size());
    std::set_union(G.Nodes.begin(),G.Nodes.end(),GoalNodes.begin(),GoalNodes.end(),std::back_inserter(P.RawNodes));
    if (P.RawNodes.size() > Limits.MaximumNodes || P.RawNodes.size() >= NoIndex) return Bad("Objective anchor/goal node limit exceeded.");

    // The graph and goal arrays are canonical and sorted. Resolve graph arc
    // endpoints and matrix rows once, before the repeated relaxations.
    struct FNodeInput { FGroup* Group; std::size_t Row; const FGoal* Goal; };
    std::vector<FNodeInput> Nodes;
    std::vector<std::uint32_t> GraphToRaw;
    Nodes.reserve(P.RawNodes.size()); GraphToRaw.reserve(G.Nodes.size());
    for (std::uint32_t I = 0; I < P.RawNodes.size(); ++I)
    {
        const auto& Key = P.RawNodes[I];
        if (GraphToRaw.size() < G.Nodes.size() && Key == G.Nodes[GraphToRaw.size()]) GraphToRaw.push_back(I);
        auto& Group = Groups.at(Key.Component);
        Group.Nodes.push_back(I);
        const auto Goal = Group.Goals.find(Key.Cell);
        Nodes.push_back({&Group, Group.Matrix ? CellIndex(*Group.Matrix,Key.Cell) : 0,
            Goal == Group.Goals.end() ? nullptr : Goal->second});
    }
    const auto Distance = [&](std::uint32_t A,std::uint32_t B)
    {
        if (A == B) return 0.;
        const auto& Left = Nodes[A]; const auto& Right = Nodes[B];
        if (const auto* Matrix = Left.Group->Matrix)
        {
            const auto Width = Matrix->Cells.size();
            if (Left.Row < Width && Right.Row < Width) return Matrix->Values[Left.Row*Width+Right.Row];
        }
        if (Left.Goal) return GoalCost(*Left.Goal,P.RawNodes[B].Cell);
        if (Right.Goal) return GoalCost(*Right.Goal,P.RawNodes[A].Cell);
        return Infinity;
    };
    std::vector<std::uint32_t> Source(G.CrossingArcs.size()),Destination(G.CrossingArcs.size());
    std::vector<std::vector<std::uint32_t>> Incoming(P.RawNodes.size());
    for (std::uint32_t I = 0; I < G.CrossingArcs.size(); ++I)
    {
        const auto& A = G.CrossingArcs[I]; Source[I] = GraphToRaw[A.SourceNode]; Destination[I] = GraphToRaw[A.DestinationNode];
        Incoming[Destination[I]].push_back(I); Nodes[Source[I]].Group->OutgoingArcs.push_back(I);
    }
    // Bound all raw flattened offers before allocating them. Raw offers,
    // canonical vectors and signature-map copies may coexist during this work.
    std::uint64_t ExitBound = 0;
    for (const auto& [Key,Group] : Groups)
    {
        const auto N = Group.Nodes.size(), A = Group.OutgoingArcs.size();
        if (N && A > (Limits.MaximumPolicyExits-ExitBound)/N) return Bad("Objective flattened-exit working-set limit exceeded.");
        ExitBound += N*A;
    }
    P.RawPotentials.assign(P.RawNodes.size(),Infinity);
    using FItem = std::pair<double,std::uint32_t>;
    std::priority_queue<FItem,std::vector<FItem>,std::greater<>> Queue;
    std::vector<bool> Settled(P.RawNodes.size(),false);
    for (std::uint32_t I = 0; I < Nodes.size(); ++I)
        if (Nodes[I].Goal) { P.RawPotentials[I] = 0; Queue.emplace(0,I); }
    while (!Queue.empty())
    {
        if (Stop.stop_requested()) return Cancelled();
        const auto [Value,Node] = Queue.top(); Queue.pop();
        if (Settled[Node] || Value != P.RawPotentials[Node]) continue;
        Settled[Node] = true; bool Valid = true;
        const auto Relax = [&](std::uint32_t From,double Edge)
        {
            if (Settled[From]) return;
            double Candidate = 0;
            if (!Positive(Edge) || !AddCost(Value,Edge,Candidate)) { Valid = false; return; }
            if (Candidate < P.RawPotentials[From]) { P.RawPotentials[From] = Candidate; Queue.emplace(Candidate,From); }
        };
        for (auto I : Incoming[Node])
        { const auto& A = G.CrossingArcs[I]; Relax(Source[I],G.Windows[A.Window].Crossings[A.Crossing].PhysicalCost); }
        const auto& Group = *Nodes[Node].Group;
        for (auto Other : Group.Nodes) if (Other != Node)
            Relax(Other,Distance(Other,Node));
        if (!Valid) return Bad("Reverse anchor policy overflows or loses positive numerical progress.");
    }
    std::vector<std::vector<FPolicyExit>> RawExits(P.RawNodes.size());
    for (std::uint32_t I = 0; I < P.RawNodes.size(); ++I)
    {
        if (Stop.stop_requested()) return Cancelled();
        const double Value = P.RawPotentials[I]; if (!std::isfinite(Value)) continue;
        const auto& Group = *Nodes[I].Group; auto& Exits = RawExits[I]; bool HasBest = false;
        Exits.reserve(Group.OutgoingArcs.size());
        for (auto J : Group.OutgoingArcs)
        {
            const auto& Arc = G.CrossingArcs[J]; const auto Dest = Destination[J]; const double Next = P.RawPotentials[Dest];
            if (!(Next < Value)) continue;
            const double Travel = Distance(I,Source[J]);
            double Downstream = 0, Complete = 0;
            if (!AddCost(Next,G.Windows[Arc.Window].Crossings[Arc.Crossing].PhysicalCost,Downstream)
                || !AddCost(Downstream,Travel,Complete)) return Bad("Flattened anchor offer loses numerical progress.");
            if (Complete <= Value || (Complete-Value)/Value <= .10)
            { HasBest |= SameCost(Complete,Value); Exits.push_back({Arc.Window,Dest}); }
        }
        std::sort(Exits.begin(),Exits.end()); Exits.erase(std::unique(Exits.begin(),Exits.end()),Exits.end());
        if (Group.Terminals.empty() && !HasBest) return Bad("Finite anchor context has no mandatory best continuation.");
    }
    std::vector<std::uint32_t> Order(P.RawNodes.size()); std::iota(Order.begin(),Order.end(),0);
    std::sort(Order.begin(),Order.end(),[&](auto A,auto B) { return std::tie(P.RawPotentials[A],P.RawNodes[A]) < std::tie(P.RawPotentials[B],P.RawNodes[B]); });
    using FSignature = std::tuple<FComponentKey,std::vector<std::uint16_t>,std::vector<FPolicyExit>>;
    std::map<FSignature,std::uint32_t> Signatures; P.RawToContext.assign(P.RawNodes.size(),NoIndex);
    std::uint64_t CanonicalExits = 0;
    for (auto I : Order)
    {
        if (Stop.stop_requested()) return Cancelled();
        const auto& Key = P.RawNodes[I]; const auto& Group = *Nodes[I].Group;
        std::vector<FPolicyExit> Exits; Exits.reserve(RawExits[I].size());
        for (const auto& E : RawExits[I])
        {
            const auto Target = P.RawToContext[E.DestinationContext];
            if (Target == NoIndex) return Bad("Canonical policy dependency is not downstream first.");
            Exits.push_back({E.Window,Target});
        }
        std::sort(Exits.begin(),Exits.end()); Exits.erase(std::unique(Exits.begin(),Exits.end()),Exits.end());
        FSignature Signature{Key.Component,Group.Terminals,Exits};
        const auto Existing = Signatures.find(Signature);
        if (Existing != Signatures.end())
        {
            auto& Context = P.Contexts[Existing->second]; Context.RepresentativeCell = std::min(Context.RepresentativeCell,Key.Cell);
            Context.Potential = std::min(Context.Potential,P.RawPotentials[I]); P.RawToContext[I] = Existing->second; continue;
        }
        if (Exits.size() > Limits.MaximumPolicyExits-CanonicalExits) return Bad("Canonical policy exit limit exceeded.");
        CanonicalExits += Exits.size(); const auto Index = std::uint32_t(P.Contexts.size());
        Signatures.emplace(std::move(Signature),Index);
        P.Contexts.push_back({Key.Component,Key.Cell,P.RawPotentials[I],NoIndex,std::move(Exits),Group.Terminals}); P.RawToContext[I] = Index;
    }
    for (std::uint32_t I = 0; I < P.Contexts.size(); ++I)
    {
        const auto& C = P.Contexts[I]; if (std::isfinite(C.Potential)) P.BuildOrder.push_back(I);
        for (const auto& E : C.Exits)
            if (E.DestinationContext >= P.Contexts.size() || !(P.Contexts[E.DestinationContext].Potential < C.Potential)
                || !(G.Windows[E.Window].Key.Source == C.Component)
                || !(G.Windows[E.Window].Key.Destination == P.Contexts[E.DestinationContext].Component))
                return Bad("Canonical policy lacks strict physical-context progress.");
    }
    std::sort(P.BuildOrder.begin(),P.BuildOrder.end(),[&](auto A,auto B)
    { return std::tie(P.Contexts[A].Potential,P.Contexts[A].Component,P.Contexts[A].RepresentativeCell)
        < std::tie(P.Contexts[B].Potential,P.Contexts[B].Component,P.Contexts[B].RepresentativeCell); });
    for (std::uint32_t I = 0; I < P.BuildOrder.size(); ++I) P.Contexts[P.BuildOrder[I]].Rank = I;
    if (Stop.stop_requested()) return Cancelled();
    Out = std::move(P); return Good();
}

struct FWriter
{
    std::vector<std::uint8_t> Bytes;
    std::uint64_t Limit;
    explicit FWriter(std::uint64_t Maximum) : Limit(Maximum) {}
    void Integer(std::uint64_t V, unsigned N)
    {
        if (Bytes.size() > Limit || N > Limit-Bytes.size()) throw std::length_error("Serialized hierarchy exceeds byte limit.");
        for (unsigned I = 0; I < N; ++I) { Bytes.push_back(std::uint8_t(V)); V >>= 8; }
    }
    void Real(double V) { Integer(std::bit_cast<std::uint64_t>(V == 0 ? 0.0 : V),8); }
    void Key(const FTileKey& K) { Integer(std::bit_cast<std::uint64_t>(K.X),8); Integer(std::bit_cast<std::uint64_t>(K.Y),8); }
    void ComponentKey(const FComponentKey& K) { Key(K.Tile); Integer(K.Anchor,2); }
    void AnchorKey(const FAnchorKey& K) { ComponentKey(K.Component); Integer(K.Cell,2); }
    void Component(const FComponent& C) { Integer(C.Anchor,2); Integer(C.Hub,2); Integer(C.CellCount,4); }
    void Summary(const FTileSummary& T)
    {
        Key(T.Tile); Integer(T.MinX,2); Integer(T.MinY,2); Integer(T.Width,2); Integer(T.Height,2);
        Real(T.CellSizeMetres); Real(T.MaximumSlopeDegrees); Integer(T.BorderComponents.size(),4);
        for (const auto& C : T.BorderComponents) Component(C);
        Integer(T.Borders.size(),4);
        for (const auto& B : T.Borders)
        { Integer(unsigned(B.Side),1); Integer(B.Offset,2); Integer(B.Cell,2); Integer(B.Component,2);
          Real(B.FromHub); Real(B.ToHub); Real(B.Height); Real(B.Slowness); }
        Integer(T.bAnchorsPrepared ? 1 : 0,1); Integer(T.PortalDistances.size(),4);
        for (const auto& D : T.PortalDistances)
        {
            Integer(D.Component,2); Integer(D.Cells.size(),4); for (auto C : D.Cells) Integer(C,2);
            Integer(D.Values.size(),4); for (double V : D.Values) Real(V);
        }
    }
};
struct FReader
{
    std::span<const std::uint8_t> Bytes;
    std::size_t Position = 0;
    FLimits Limits;
    std::uint64_t DistanceValues = 0;
    explicit FReader(std::span<const std::uint8_t> Input, const FLimits& Bounds = {}) : Bytes(Input), Limits(Bounds) {}
    std::uint64_t Integer(unsigned N)
    {
        if (N > Bytes.size()-Position) throw std::runtime_error("Truncated hierarchy blob.");
        std::uint64_t V = 0;
        for (unsigned I = 0; I < N; ++I) V |= std::uint64_t(Bytes[Position++]) << (8*I);
        return V;
    }
    double Real()
    {
        const auto Bits = Integer(8); const auto V = std::bit_cast<double>(Bits);
        if (std::isnan(V) || Bits == (std::uint64_t(1)<<63)) throw std::runtime_error("Noncanonical hierarchy floating value.");
        return V;
    }
    std::uint32_t Count(std::uint64_t Limit, std::size_t MinimumBytes)
    {
        const auto N = std::uint32_t(Integer(4));
        if (N > Limit || N > (Bytes.size()-Position)/MinimumBytes)
            throw std::runtime_error("Hierarchy count exceeds its bound or remaining bytes.");
        return N;
    }
    FTileKey Key() { const auto X = Integer(8), Y = Integer(8); return {std::bit_cast<std::int64_t>(X),std::bit_cast<std::int64_t>(Y)}; }
    FComponentKey ComponentKey() { const auto K = Key(); return {K,std::uint16_t(Integer(2))}; }
    FAnchorKey AnchorKey() { const auto K = ComponentKey(); return {K,std::uint16_t(Integer(2))}; }
    FComponent Component() { const auto A = std::uint16_t(Integer(2)), H = std::uint16_t(Integer(2)); return {A,H,std::uint32_t(Integer(4))}; }
    FTileSummary Summary()
    {
        FTileSummary T; T.Tile = Key(); T.MinX = std::uint16_t(Integer(2)); T.MinY = std::uint16_t(Integer(2));
        T.Width = std::uint16_t(Integer(2)); T.Height = std::uint16_t(Integer(2));
        T.CellSizeMetres = Real(); T.MaximumSlopeDegrees = Real();
        const auto Components = Count(4*TileSide,8); T.BorderComponents.reserve(Components);
        for (std::uint32_t I = 0; I < Components; ++I) T.BorderComponents.push_back(Component());
        const auto Borders = Count(4*TileSide,39); T.Borders.reserve(Borders);
        for (std::uint32_t I = 0; I < Borders; ++I)
        {
            FBorderCell B; B.Side = ESide(Integer(1)); B.Offset = std::uint16_t(Integer(2));
            B.Cell = std::uint16_t(Integer(2)); B.Component = std::uint16_t(Integer(2));
            B.FromHub = Real(); B.ToHub = Real(); B.Height = Real(); B.Slowness = Real(); T.Borders.push_back(B);
        }
        const auto Prepared = Integer(1); if (Prepared > 1) throw std::runtime_error("Noncanonical anchor preparation flag.");
        T.bAnchorsPrepared = Prepared != 0;
        const auto Matrices = Count(4*TileSide,10); T.PortalDistances.reserve(Matrices);
        std::uint64_t TileValues = 0;
        for (std::uint32_t I = 0; I < Matrices; ++I)
        {
            FComponentDistances D; D.Component = std::uint16_t(Integer(2)); const auto N = Count(4*TileSide,2);
            D.Cells.resize(N); for (auto& C : D.Cells) C = std::uint16_t(Integer(2));
            const auto Bound = std::min<std::uint64_t>(Limits.MaximumTileDistanceValues-TileValues,Limits.MaximumDistanceValues-DistanceValues);
            const auto Values = Count(Bound,8);
            if (std::uint64_t(N)*N != Values) throw std::runtime_error("Portal matrix shape does not match its cells.");
            TileValues += Values; DistanceValues += Values; D.Values.resize(Values); for (auto& V : D.Values) V = Real();
            T.PortalDistances.push_back(std::move(D));
        }
        return T;
    }
    void End() { if (Position != Bytes.size()) throw std::runtime_error("Trailing hierarchy bytes are not canonical."); }
};
static_assert(sizeof(double) == 8 && std::numeric_limits<double>::is_iec559);

template<class F> FStatus Guard(F&& Function)
{
    try { return Function(); }
    catch (const std::bad_alloc&) { return Bad("Hierarchy allocation failed."); }
    catch (const std::exception& E) { return {false,false,E.what()}; }
}
std::uint64_t AddOwned(std::uint64_t A, std::uint64_t N, std::uint64_t Size)
{
    constexpr auto Max = std::numeric_limits<std::uint64_t>::max();
    if (!Size) return A;
    return N > (Max-A)/Size ? Max : A+N*Size;
}
std::uint64_t SummaryOwned(const FTileSummary& T)
{
    auto N = AddOwned(AddOwned(0,T.BorderComponents.capacity(),sizeof(FComponent)),T.Borders.capacity(),sizeof(FBorderCell));
    N = AddOwned(N,T.PortalDistances.capacity(),sizeof(FComponentDistances));
    for (const auto& D : T.PortalDistances)
    { N = AddOwned(N,D.Cells.capacity(),sizeof(std::uint16_t)); N = AddOwned(N,D.Values.capacity(),sizeof(double)); }
    return N;
}
}

FStatus BuildTile(const FTileInput& I, FTileTopology& O, std::stop_token S)
{ return Guard([&] { return BuildTileImpl(I,O,S); }); }
FStatus SelectPortalAnchors(std::span<const FTileSummary> T, std::vector<FTileAnchorSet>& O, const FLimits& L, std::stop_token S)
{ return Guard([&] { return SelectPortalAnchorsImpl(T,O,L,S); }); }
FStatus BuildAnchoredTile(const FTileInput& I, std::span<const FAnchorKey> A, FTileTopology& O, const FLimits& L, std::stop_token S)
{ return Guard([&] { return BuildAnchoredTileImpl(I,A,O,L,S); }); }
FStatus BuildGoals(const FTileInput& I, const FTileSummary& T, std::span<const std::uint16_t> G, std::vector<FGoal>& O, std::stop_token S)
{
    return Guard([&]
    {
        if (S.stop_requested()) return Cancelled();
        if (G.empty() || G.size() > FLimits{}.MaximumGoals) return Bad("Goal count is empty or exceeds the shared goal limit.");
        if (auto V = ValidateSummary(T); !V) return V;
        FTileTopology Topology;
        if (auto V = BuildTileImpl(I,Topology,S); !V) return V;
        return AttachGoals(CardinalCosts(I),Topology,T,G,O,S);
    });
}
FStatus FPublishedGraph::AttachGoalsForTerrain(const FTileTopology& Topology, std::span<const std::uint8_t> Blocked,
    std::span<const double> Slowness, std::span<const std::uint16_t> GoalCells, std::vector<FGoal>& Out, std::stop_token Stop) const
{
    return Guard([&]
    {
        if (Stop.stop_requested()) return Cancelled();
        const auto It = std::lower_bound(Tiles.begin(),Tiles.end(),Topology.Summary.Tile,
            [](const FTileSummary& T, FTileKey Key) { return T.Tile < Key; });
        if (It == Tiles.end() || It->Tile != Topology.Summary.Tile) return Bad("Goal terrain has no coherent graph summary.");
        return AttachGoals({Blocked,Slowness,It->CellSizeMetres},Topology,*It,GoalCells,Out,Stop);
    });
}
FStatus BuildGraph(std::span<const FTileSummary> T, FGraph& O, const FLimits& L, std::stop_token S)
{ return Guard([&] { return BuildGraphImpl(T,O,L,S); }); }
FStatus ValidateGraph(const FGraph& G, const FLimits& L)
{ return Guard([&] { return ValidateGraphImpl(G,L); }); }
FStatus ReversePolicy(const FGraph& G, std::span<const FGoal> Goals, FPolicy& O, std::stop_token S)
{
    return Guard([&]
    {
        if (auto Checked = ValidateGraphImpl(G, {}, S); !Checked) return Checked;
        return ReversePolicyImpl(G, Goals, O, S);
    });
}

FStatus FPublishedGraph::Decode(std::span<const std::uint8_t> Bytes, std::shared_ptr<const FPublishedGraph>& Out)
{
    return Guard([&]
    {
        std::shared_ptr<FPublishedGraph> Graph(new FPublishedGraph());
        const auto Status = DecodeGraph(Bytes, *Graph);
        if (Status) Out = std::move(Graph);
        return Status;
    });
}

FStatus FPublishedGraph::Build(std::span<const FTileSummary> Tiles, std::shared_ptr<const FPublishedGraph>& Out, std::stop_token Stop)
{
    return Guard([&]
    {
        std::shared_ptr<FPublishedGraph> Graph(new FPublishedGraph());
        const auto Status = BuildGraphImpl(Tiles, *Graph, {}, Stop);
        if (Status) Out = std::move(Graph);
        return Status;
    });
}

FStatus FPublishedGraph::Solve(std::span<const FGoal> Goals, FPolicy& Out, std::stop_token Stop) const
{
    return Guard([&] { return ReversePolicyImpl(*this, Goals, Out, Stop); });
}

FStatus EncodeTile(const FTileTopology& T, std::vector<std::uint8_t>& Out)
{
    return Guard([&]
    {
        if (!T.Summary.bAnchorsPrepared) return Bad("Phase-one tile cannot serialize. Selected anchors are incomplete.");
        if (auto S = ValidateTile(T); !S) return S;
        FWriter W(TileByteLimit); W.Integer(TileMagic,4); W.Integer(ModelVersion,4); W.Summary(T.Summary);
        W.Integer(T.Components.size(),4); for (const auto& C : T.Components) W.Component(C);
        W.Integer(T.ComponentByCell.size(),4); for (auto C : T.ComponentByCell) W.Integer(C,2);
        W.Integer(T.FromHub.size(),4); for (auto V : T.FromHub) W.Real(V);
        W.Integer(T.ToHub.size(),4); for (auto V : T.ToHub) W.Real(V);
        Out = std::move(W.Bytes); return Good();
    });
}
FStatus DecodeTile(std::span<const std::uint8_t> Bytes, FTileTopology& Out)
{
    return Guard([&]
    {
        if (Bytes.size() > TileByteLimit) return Bad("Tile blob exceeds byte limit.");
        FReader R{Bytes};
        if (R.Integer(4) != TileMagic || R.Integer(4) != ModelVersion) return Bad("Unsupported tile blob header.");
        FTileTopology T; T.Summary = R.Summary();
        if (!T.Summary.bAnchorsPrepared) return Bad("Incomplete selected-anchor tile blob.");
        const auto N = R.Count(Cells,8); T.Components.reserve(N);
        for (std::uint32_t I = 0; I < N; ++I) T.Components.push_back(R.Component());
        if (R.Count(Cells,2) != Cells) return Bad("Invalid topology label count.");
        T.ComponentByCell.resize(Cells); for (auto& V : T.ComponentByCell) V = std::uint16_t(R.Integer(2));
        if (R.Count(Cells,8) != Cells) return Bad("Invalid from-hub distance count.");
        T.FromHub.resize(Cells); for (auto& V : T.FromHub) V = R.Real();
        if (R.Count(Cells,8) != Cells) return Bad("Invalid to-hub distance count.");
        T.ToHub.resize(Cells); for (auto& V : T.ToHub) V = R.Real(); R.End();
        if (auto S = ValidateTile(T); !S) return S;
        Out = std::move(T); return Good();
    });
}
FStatus EncodeGraph(const FGraph& G, std::vector<std::uint8_t>& Out, const FLimits& L)
{
    return Guard([&]
    {
        if (auto S = ValidateGraphImpl(G,L); !S) return S;
        FWriter W(L.MaximumSerializedBytes); W.Integer(GraphMagic,4); W.Integer(G.Version,4);
        W.Integer(G.Tiles.size(),4); for (const auto& T : G.Tiles) W.Summary(T);
        W.Integer(G.Nodes.size(),4); for (const auto& N : G.Nodes) W.AnchorKey(N);
        W.Integer(G.Windows.size(),4);
        for (const auto& V : G.Windows)
        {
            W.ComponentKey(V.Key.Source); W.ComponentKey(V.Key.Destination); W.Integer(unsigned(V.Key.Side),1);
            W.Integer(V.Key.FirstOffset,2); W.Integer(V.Key.LastOffset,2);
            W.Real(V.CoarseCost); W.Integer(V.Crossings.size(),4);
            for (const auto& C : V.Crossings)
            { W.Integer(C.SourceCell,2); W.Integer(C.DestinationCell,2); W.Real(C.PhysicalCost);
              W.Real(C.SourceHubCost); W.Real(C.DestinationHubCost); }
        }
        W.Integer(G.CrossingArcs.size(),4);
        for (const auto& A : G.CrossingArcs)
        { W.Integer(A.Window,4); W.Integer(A.Crossing,4); W.Integer(A.SourceNode,4); W.Integer(A.DestinationNode,4); }
        Out = std::move(W.Bytes); return Good();
    });
}
FStatus DecodeGraph(std::span<const std::uint8_t> Bytes, FGraph& Out, const FLimits& L)
{
    return Guard([&]
    {
        if (Bytes.size() > L.MaximumSerializedBytes) return Bad("Graph blob exceeds byte limit.");
        FReader R{Bytes,L};
        if (R.Integer(4) != GraphMagic) return Bad("Unsupported graph blob header.");
        FGraph G; G.Version = std::uint32_t(R.Integer(4));
        if (G.Version != ModelVersion) return Bad("Unsupported graph model version.");
        const auto Tiles = R.Count(L.MaximumTiles,53); G.Tiles.reserve(Tiles);
        for (std::uint32_t I = 0; I < Tiles; ++I) G.Tiles.push_back(R.Summary());
        const auto Nodes = R.Count(L.MaximumNodes,20); G.Nodes.reserve(Nodes);
        for (std::uint32_t I = 0; I < Nodes; ++I) G.Nodes.push_back(R.AnchorKey());
        const auto Windows = R.Count(L.MaximumWindows,53); G.Windows.reserve(Windows);
        std::uint64_t TotalCrossings = 0;
        for (std::uint32_t I = 0; I < Windows; ++I)
        {
            FWindow W; W.Key.Source = R.ComponentKey(); W.Key.Destination = R.ComponentKey(); W.Key.Side = ESide(R.Integer(1));
            W.Key.FirstOffset = std::uint16_t(R.Integer(2)); W.Key.LastOffset = std::uint16_t(R.Integer(2));
            W.CoarseCost = R.Real();
            const auto N = R.Count(std::min<std::uint64_t>(TileSide,L.MaximumCrossings-TotalCrossings),28);
            TotalCrossings += N; W.Crossings.reserve(N);
            for (std::uint32_t J = 0; J < N; ++J)
            {
                FCrossing C; C.SourceCell = std::uint16_t(R.Integer(2)); C.DestinationCell = std::uint16_t(R.Integer(2));
                C.PhysicalCost = R.Real(); C.SourceHubCost = R.Real(); C.DestinationHubCost = R.Real(); W.Crossings.push_back(C);
            }
            G.Windows.push_back(std::move(W));
        }
        const auto Arcs = R.Count(L.MaximumCrossings,16); G.CrossingArcs.reserve(Arcs);
        for (std::uint32_t I = 0; I < Arcs; ++I)
        {
            FAnchorCrossing A; A.Window = std::uint32_t(R.Integer(4)); A.Crossing = std::uint32_t(R.Integer(4));
            A.SourceNode = std::uint32_t(R.Integer(4)); A.DestinationNode = std::uint32_t(R.Integer(4)); G.CrossingArcs.push_back(A);
        }
        R.End(); if (auto S = ValidateGraphImpl(G,L); !S) return S;
        Out = std::move(G); return Good();
    });
}
std::uint64_t OwnedBytes(const FTileTopology& T)
{
    auto N = AddOwned(sizeof(T),1,SummaryOwned(T.Summary));
    N = AddOwned(N,T.Components.capacity(),sizeof(FComponent));
    N = AddOwned(N,T.ComponentByCell.capacity(),sizeof(std::uint16_t));
    N = AddOwned(N,T.FromHub.capacity(),sizeof(double)); return AddOwned(N,T.ToHub.capacity(),sizeof(double));
}
std::uint64_t OwnedBytes(const FTileSummary& T)
{ return AddOwned(sizeof(T),1,SummaryOwned(T)); }
std::uint64_t OwnedBytes(const FGraph& G)
{
    auto N = AddOwned(sizeof(G),G.Tiles.capacity(),sizeof(FTileSummary));
    for (const auto& T : G.Tiles) N = AddOwned(N,1,SummaryOwned(T));
    N = AddOwned(N,G.Nodes.capacity(),sizeof(FAnchorKey)); N = AddOwned(N,G.Windows.capacity(),sizeof(FWindow));
    N = AddOwned(N,G.CrossingArcs.capacity(),sizeof(FAnchorCrossing));
    for (const auto& W : G.Windows) N = AddOwned(N,W.Crossings.capacity(),sizeof(FCrossing));
    return N;
}
std::uint64_t OwnedBytes(const FPolicy& P)
{
    auto N = AddOwned(sizeof(P),P.Contexts.capacity(),sizeof(FPolicyContext));
    N = AddOwned(N,P.RawNodes.capacity(),sizeof(FAnchorKey));
    N = AddOwned(N,P.RawPotentials.capacity(),sizeof(double));
    N = AddOwned(N,P.RawToContext.capacity(),sizeof(std::uint32_t));
    N = AddOwned(N,P.BuildOrder.capacity(),sizeof(std::uint32_t));
    for (const auto& C : P.Contexts)
    { N = AddOwned(N,C.Exits.capacity(),sizeof(FPolicyExit)); N = AddOwned(N,C.TerminalCells.capacity(),sizeof(std::uint16_t)); }
    return N;
}
}
