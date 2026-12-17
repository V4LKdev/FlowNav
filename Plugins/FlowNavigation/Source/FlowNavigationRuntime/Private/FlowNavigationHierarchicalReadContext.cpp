#include "FlowNavigationHierarchicalData.h"
#include "FlowNavigationFormationTrace.h"
#include <algorithm>
#include <cmath>

namespace R = UE::FlowNavigation::HierarchicalRuntime;
namespace H = UE::FlowNavigation::Hierarchy;
namespace fn = flow_navigation;

namespace
{
bool GridAxis(double Position, double Origin, double Spacing, int64 Minimum, int64 Count, int64& Out)
{
    if (!std::isfinite(Position) || !std::isfinite(Origin) || !std::isfinite(Spacing) || !(Spacing > 0) || Count <= 0)
        return false;
    const double Estimate = std::floor((Position - Origin) / Spacing);
    constexpr double Limit = 9223372036854775808.;
    if (!std::isfinite(Estimate) || Estimate < -Limit || Estimate >= Limit) return false;
    int64 Cell = int64(Estimate);
    // Division may round a nextafter point onto an integer. The represented
    // world planes define half-open ownership. The quotient is only a candidate.
    for (int32 Attempt = 0; Attempt < 3; ++Attempt)
    {
        if (Cell == MAX_int64) return false;
        const double Lower = std::fma(double(Cell), Spacing, Origin);
        const double Upper = std::fma(double(Cell + 1), Spacing, Origin);
        if (!std::isfinite(Lower) || !std::isfinite(Upper) || !(Upper > Lower)) return false;
        if (Position < Lower) { if (Cell == MIN_int64) return false; --Cell; continue; }
        if (Position >= Upper) { ++Cell; continue; }
        if (Cell < Minimum || uint64(Cell) - uint64(Minimum) >= uint64(Count)) return false;
        Out = Cell; return true;
    }
    return false;
}

bool QueryAxis(double Position, double WorldOrigin, double CellSize, int64 GlobalCell,
    uint16 LocalCell, double Spacing, double& Query)
{
    if (GlobalCell == MAX_int64 || !std::isfinite(Spacing) || !(Spacing > 0)) return false;
    const double Lower = std::fma(double(GlobalCell), CellSize, WorldOrigin);
    const double Upper = std::fma(double(GlobalCell + 1), CellSize, WorldOrigin);
    const double Width = Upper - Lower;
    if (!std::isfinite(Lower) || !std::isfinite(Upper) || !std::isfinite(Width) || !(Width > 0)
        || Position < Lower || !(Position < Upper)) return false;
    // Subtract nearby cell planes, not a distant tile/world origin. Their
    // represented half-open interval is the same one that established ownership.
    double Fraction = (Position - Lower) / Width;
    if (!std::isfinite(Fraction) || Fraction < 0 || Fraction > 1) return false;
    if (Fraction == 1) Fraction = std::nextafter(1., 0.);
    Query = (double(LocalCell) + Fraction) * Spacing;
    const double Center = (double(LocalCell) + .5) * Spacing;
    const double LocalLower = double(LocalCell) * Spacing;
    const double LocalUpper = double(LocalCell + 1) * Spacing;
    if (!std::isfinite(LocalLower) || !std::isfinite(LocalUpper) || !(LocalUpper > LocalLower)) return false;
    // The portable mapper compares represented half-open cell planes after
    // estimating by division. Match those planes, not the quotient alone.
    // Addition/multiplication may round this temporary local query
    // onto an adjacent plane. Only these final ULPs may be adapted. Neither
    // world position nor physical ownership changes, and larger errors fail.
    for (int32 Attempt = 0; Attempt < 5; ++Attempt)
    {
        if (Query >= LocalLower && Query < LocalUpper) return true;
        if (Attempt == 4) break;
        Query = std::nextafter(Query, Center);
    }
    return false;
}
}

bool R::FGeometry::Address(FVector P, H::FTileKey& Tile, uint16& Cell) const
{
    int64 X, Y;
    if (!GridAxis(P.X, Origin.X, CellSize, MinX, CountX, X)
        || !GridAxis(P.Y, Origin.Y, CellSize, MinY, CountY, Y)) return false;
    const auto A = C::AddressCell(X, Y);
    Tile = {A.Tile.X, A.Tile.Y}; Cell = uint16(A.LocalY * 64 + A.LocalX); return true;
}
bool R::FTerrain::CellAt(FVector P, uint16& Cell) const
{
    H::FTileKey ResolvedTile;
    return Geometry.Address(P, ResolvedTile, Cell) && ResolvedTile == Tile;
}
bool R::FTerrain::LocalQuery(FVector P, uint16 Cell, fn::Vec2& Out) const
{
    uint16 ResolvedCell;
    if (!CellAt(P, ResolvedCell) || ResolvedCell != Cell) return false;
    const uint16 X = uint16(Cell % 64), Y = uint16(Cell / 64);
    if (!QueryAxis(P.X, Geometry.Origin.X, Geometry.CellSize, Tile.X * 64 + X, X, Grid.geometry.spacing, Out.x)
        || !QueryAxis(P.Y, Geometry.Origin.Y, Geometry.CellSize, Tile.Y * 64 + Y, Y, Grid.geometry.spacing, Out.y)) return false;
    const auto PortableCell = fn::world_to_cell(Grid.geometry, Out);
    return PortableCell && *PortableCell == Cell;
}
bool R::FTerrain::Supports(uint16 Cell, uint16 Component) const
{
    return Cell < Grid.blocked.size() && !Grid.blocked[Cell]
        && Cell < Topology.ComponentByCell.size() && Topology.ComponentByCell[Cell] == Component;
}
bool R::FTerrain::Height(FVector P, double& Out) const
{
    uint16 Cell;
    return CellAt(P, Cell) && HeightAtCell(P, Cell, Out);
}
bool R::FTerrain::HeightAtCell(FVector P, uint16 Cell, double& Out) const
{
    if (Cell >= Grid.blocked.size() || Grid.blocked[Cell]) return false;
    const auto& S = Topology.Summary;
    const int32 X = int32(Cell % 64) - S.MinX, Y = int32(Cell / 64) - S.MinY;
    if (X < 0 || Y < 0 || X >= Domain->Width || Y >= Domain->Height) return false;
    const int32 Local = Y * Domain->Width + X;
    // Prepared corners are SW, SE, NE, NW. A point's support is continuous
    // within a cell. Finite center/corner support is required before movement.
    const double U = FMath::Clamp((P.X - Domain->OriginCm.X) / Domain->CellSizeCm - X, 0., 1.);
    const double V = FMath::Clamp((P.Y - Domain->OriginCm.Y) / Domain->CellSizeCm - Y, 0., 1.);
    if (Domain->CornerHeightsCm.Num() <= Local * 4 + 3 || !FMath::IsFinite(Domain->GroundHeightCm[Local])) return false;
    const double* Z = &Domain->CornerHeightsCm[Local * 4];
    for (int32 I = 0; I < 4; ++I) if (!FMath::IsFinite(Z[I])) return false;
    Out = Domain->OriginCm.Z + FMath::Lerp(FMath::Lerp(Z[0], Z[1], U), FMath::Lerp(Z[3], Z[2], U), V);
    return FMath::IsFinite(Out);
}
bool R::FTerrain::LegalSegment(FVector From, FVector To, uint16 Component, FVector& Out) const
{
    uint16 A, B;
    return CellAt(From, A) && CellAt(To, B) && LegalSegmentInCells(From, A, To, B, Component, Out);
}
bool R::FTerrain::LegalSegmentInCells(FVector From, uint16 A, FVector To, uint16 B, uint16 Component, FVector& Out) const
{
    if (!Supports(A, Component) || !Supports(B, Component)) return false;
    const int32 AX = A % 64, AY = A / 64, BX = B % 64, BY = B / 64;
    if (FMath::Abs(AX - BX) > 1 || FMath::Abs(AY - BY) > 1) return false;
    if (AX != BX && AY != BY && (!Supports(uint16(AY * 64 + BX), Component)
        || !Supports(uint16(BY * 64 + AX), Component))) return false;
    double ZA, ZB;
    if (!HeightAtCell(From, A, ZA) || !HeightAtCell(To, B, ZB)) return false;
    const double Distance = FVector::Dist2D(From, To);
    const double Rise = std::tan(FMath::DegreesToRadians(Domain->Profile.MaxSlopeDegrees)) * Distance;
    if (FMath::Abs(ZA - ZB) > Rise + .001) return false;
    Out = To; Out.Z = ZB; return true;
}
const R::FAction* R::FPublication::FindAction(uint64 Id) const
{
    // Publication assigns contiguous, one-based IDs in source-cell order.
    if (Id == 0 || Id > Actions.size()) return nullptr;
    return &Actions[Id - 1];
}
const R::FBorderValue* R::FPublication::Border(uint16 Cell) const
{
    const auto I = std::lower_bound(Incoming.begin(), Incoming.end(), Cell,
        [](const auto& A, uint16 B) { return A.Cell < B; });
    return I != Incoming.end() && I->Cell == Cell ? &*I : nullptr;
}
const R::FReadNode* R::FReadView::Node(uint32 Context) const
{
    const auto I = std::lower_bound(Nodes.begin(), Nodes.end(), Context,
        [](const auto& A, uint32 B) { return A.Context < B; });
    return I != Nodes.end() && I->Context == Context ? &*I : nullptr;
}
bool R::FReadView::Current() const
{
    return BindingGate && BindingGate->Current.load(std::memory_order_acquire)
        && DomainGate && DomainGate->Current.load(std::memory_order_acquire)
        && (!PolicyGate || PolicyGate->Current.load(std::memory_order_acquire));
}
namespace
{
struct FPhysicalCell
{
    const R::FTerrain* Terrain = nullptr;
    uint16 Cell = 0;
    uint16 Component = H::NoCell;
};

bool LocatePhysicalCell(const R::FReadView& V, FVector P, FPhysicalCell& Out, TOptional<H::FTileKey>* Missing = nullptr, bool bBaseCostOnly = false)
{
    H::FTileKey Tile;
    uint16 Cell;
    if (!V.Geometry.Address(P, Tile, Cell)) return false;
    const auto It = V.Terrain.find(Tile);
    if (It == V.Terrain.end()) { if (Missing) *Missing = Tile; return false; }
    const auto& T = *It->second;
    if (Cell >= T.Topology.ComponentByCell.size()) return false;
    const uint16 Component = T.Topology.ComponentByCell[Cell];
    if (Component == H::NoCell || !T.Supports(Cell, Component) || (bBaseCostOnly && T.Grid.slowness[Cell] != 1.)) return false;
    Out = {&T, Cell, Component};
    return true;
}

// The same physical crossing list that certifies route actions. A lateral or
// backwards maneuver may use an edge that the goal-directed policy didn't select.
bool HasTileCrossing(const H::FGraph& Graph, H::FComponentKey Source, uint16 FromCell, H::FTileKey ToTile, uint16 ToCell)
{
    auto It = std::lower_bound(Graph.Windows.begin(), Graph.Windows.end(), Source,
        [](const auto& W, const auto& C) { return W.Key.Source < C; });
    for (; It != Graph.Windows.end() && It->Key.Source == Source; ++It)
        if (It->Key.Destination.Tile == ToTile && std::any_of(It->Crossings.begin(), It->Crossings.end(),
            [&](const auto& C) { return C.SourceCell == FromCell && C.DestinationCell == ToCell; })) return true;
    return false;
}

bool HasDirectedPhysicalEdge(const H::FGraph& Graph, FPhysicalCell A, FPhysicalCell B)
{
    if (A.Terrain == B.Terrain) return A.Component == B.Component;
    return HasTileCrossing(Graph, {A.Terrain->Tile, A.Component}, A.Cell, B.Terrain->Tile, B.Cell);
}

bool FormationPhysicalStep(const R::FReadView& V, FVector From, FVector To, double& Height, TOptional<H::FTileKey>* Missing = nullptr,
    bool bBaseCostOnly = false, FPhysicalCell* Prior = nullptr)
{
    FPhysicalCell A, B;
    if (Prior && Prior->Terrain) A = *Prior;
    else if (!LocatePhysicalCell(V, From, A, Missing, bBaseCostOnly)) return false;
    if (!LocatePhysicalCell(V, To, B, Missing, bBaseCostOnly)) return false;
    if (Prior) *Prior = B;
    if (A.Terrain == B.Terrain)
    {
        if (bBaseCostOnly && A.Cell % 64 != B.Cell % 64 && A.Cell / 64 != B.Cell / 64)
        {
            const auto& Costs = A.Terrain->Grid.slowness;
            if (Costs[(A.Cell / 64) * 64 + B.Cell % 64] != 1. || Costs[(B.Cell / 64) * 64 + A.Cell % 64] != 1.) return false;
        }
        FVector End;
        if (!A.Terrain->LegalSegmentInCells(From, A.Cell, To, B.Cell, A.Component, End)) return false;
        Height = End.Z;
        return true;
    }
    const auto& Graph = *V.Policy->Graph;
    const bool bChangedX = A.Terrain->Tile.X != B.Terrain->Tile.X || A.Cell % 64 != B.Cell % 64;
    const bool bChangedY = A.Terrain->Tile.Y != B.Terrain->Tile.Y || A.Cell / 64 != B.Cell / 64;
    if (bChangedX && bChangedY)
    {
        // Supercover the corner, just as LegalSegment does inside a tile.
        // Both orthogonal paths must be open, including all directed seam edges.
        FPhysicalCell X, Y;
        if (!LocatePhysicalCell(V, FVector(To.X, From.Y, 0), X, Missing, bBaseCostOnly)
            || !LocatePhysicalCell(V, FVector(From.X, To.Y, 0), Y, Missing, bBaseCostOnly)
            || !HasDirectedPhysicalEdge(Graph, A, X) || !HasDirectedPhysicalEdge(Graph, X, B)
            || !HasDirectedPhysicalEdge(Graph, A, Y) || !HasDirectedPhysicalEdge(Graph, Y, B)) return false;
    }
    else if (!HasDirectedPhysicalEdge(Graph, A, B)) return false;
    double StartHeight;
    if (!A.Terrain->HeightAtCell(From, A.Cell, StartHeight) || !B.Terrain->HeightAtCell(To, B.Cell, Height)) return false;
    const double Slope = FMath::Min(A.Terrain->Domain->Profile.MaxSlopeDegrees, B.Terrain->Domain->Profile.MaxSlopeDegrees);
    return FMath::Abs(Height - StartHeight) <= FMath::Tan(FMath::DegreesToRadians(Slope)) * FVector::DistXY(From, To) + .001;
}
}

bool R::IsGoalFrontSegmentClear(const FReadView& TerrainView, FVector From, FVector To)
{
    return UE::FlowNavigation::FormationSurface::TestSegment(From, To, TerrainView.Geometry.CellSize, [&](FVector A, FVector B)
    {
        double Height;
        return FormationPhysicalStep(TerrainView, A, B, Height);
    });
}

bool FFlowNavigationChunkReadContext::TryBrakingStep(const FFlowNavigationChunkReadContext& Previous,
    FVector Position, FVector2D Offset, FVector& OutPosition) const
{
    OutPosition = Position;
    if (!IsCurrent() || !Previous.Impl || !Previous.Impl->View || Position.ContainsNaN() || Offset.ContainsNaN()) return false;
    const auto& Live = *Impl->View;
    const auto& Prior = *Previous.Impl->View;
    if (!Live.PolicyGate || Live.Waiting != EFlowNavigationSampleStatus::WaitingCoarsePolicy
        || !Live.SourceGeneration.IsValid() || Live.DomainGuid != Prior.DomainGuid
        || Live.SourceGeneration != Prior.SourceGeneration || Live.GridGeneration != Prior.GridGeneration
        || Live.Geometry.Origin != Prior.Geometry.Origin || Live.Geometry.CellSize != Prior.Geometry.CellSize
        || Live.Geometry.MinX != Prior.Geometry.MinX || Live.Geometry.MinY != Prior.Geometry.MinY
        || Live.Geometry.CountX != Prior.Geometry.CountX || Live.Geometry.CountY != Prior.Geometry.CountY
        || Offset.SizeSquared() > FMath::Square(Live.Geometry.CellSize * .25)) return false;
    const FVector To = Position + FVector(Offset, 0);
    H::FTileKey A, B;
    uint16 FromCell, ToCell;
    if (!Live.Geometry.Address(Position, A, FromCell) || !Live.Geometry.Address(To, B, ToCell)) return false;
    const auto Start = Prior.Terrain.find(A), End = Prior.Terrain.find(B);
    if (Start == Prior.Terrain.end() || End == Prior.Terrain.end()) return false;
    const auto& T = *Start->second;
    const auto& U = *End->second;
    const auto First = T.Topology.ComponentByCell[FromCell], Last = U.Topology.ComponentByCell[ToCell];
    if (First == H::NoCell || Last == H::NoCell || !T.Supports(FromCell, First) || !U.Supports(ToCell, Last)) return false;
    const double Size = Live.Geometry.CellSize;
    const FVector Source = T.Origin + FVector(FromCell % 64 + .5, FromCell / 64 + .5, 0) * Size;
    const FVector Destination = U.Origin + FVector(ToCell % 64 + .5, ToCell / 64 + .5, 0) * Size;
    if (!Live.HardStampBounds.empty())
    {
        FBox2D Cells(ForceInit);
        Cells += FVector2D(Source); Cells += FVector2D(Destination);
        Cells = Cells.ExpandBy(.5 * Size);
        for (const auto& Stamp : Live.HardStampBounds) if (Cells.Intersect(Stamp)) return false;
    }
    if (A == B) return T.LegalSegment(Position, To, First, OutPosition);
    // Crossing still requires the exact directed cell pair in the physical graph.
    if (!Prior.Policy || !Prior.Policy->Graph) return false;
    if (!HasDirectedPhysicalEdge(*Prior.Policy->Graph, {&T, FromCell, First}, {&U, ToCell, Last})) return false;
    double Z0, Z1;
    if (!T.Height(Position, Z0) || !U.Height(To, Z1)) return false;
    const double Grade = std::tan(FMath::DegreesToRadians(FMath::Min(T.Domain->Profile.MaxSlopeDegrees, U.Domain->Profile.MaxSlopeDegrees)));
    if (FMath::Abs(Z1 - Z0) > Grade * Offset.Size() + .001) return false;
    OutPosition = To; OutPosition.Z = Z1;
    return true;
}

bool FFlowNavigationChunkReadContext::IsCurrent() const
{ return Impl && Impl->View && Impl->View->Current(); }
double FFlowNavigationChunkReadContext::GetCellSizeCm() const
{ return Impl && Impl->View ? Impl->View->Geometry.CellSize : 0; }
bool FFlowNavigationChunkReadContext::GetFormationCellCenter(FVector Position, FVector2D& Out) const
{
    if (!IsCurrent()) return false;
    const auto& Grid = Impl->View->Geometry;
    H::FTileKey Tile;
    uint16 Cell;
    if (!Grid.Address(Position, Tile, Cell)) return false;
    Out = FVector2D(Grid.TileOrigin(Tile)) + FVector2D((Cell % 64 + .5) * Grid.CellSize, (Cell / 64 + .5) * Grid.CellSize);
    return true;
}
bool FFlowNavigationChunkReadContext::GetGroundHeight(FVector Position, double& OutHeightCm) const
{
    if (!IsCurrent()) return false;
    H::FTileKey Tile;
    uint16 Cell;
    if (!Impl->View->Geometry.Address(Position, Tile, Cell)) return false;
    const auto Found = Impl->View->Terrain.find(Tile);
    return Found != Impl->View->Terrain.end() && Found->second->Height(Position, OutHeightCm);
}
EFlowFormationCorridor FFlowNavigationChunkReadContext::GetTraversalCell(FVector Position) const
{
    using E = EFlowFormationCorridor;
    if (!IsCurrent() || Position.ContainsNaN()) return E::Unknown;
    FPhysicalCell Cell;
    TOptional<H::FTileKey> Missing;
    if (LocatePhysicalCell(*Impl->View, Position, Cell, &Missing)) return E::Clear;
    return Missing ? E::Unknown : E::Closed;
}
TConstArrayView<FBox2D> FFlowNavigationChunkReadContext::GetFormationExclusionBounds() const
{
    if (!IsCurrent()) return {};
    const auto& Bounds=Impl->View->HardStampBounds;
    return {Bounds.data(),int32(Bounds.size())};
}
uint64 FFlowNavigationChunkReadContext::GetBindingGeneration() const
{ return Impl && Impl->View ? Impl->View->Binding : 0; }

FFlowNavigationSample FFlowNavigationChunkReadContext::Sample(FVector P, int64 Stage, int64 Context) const
{ return SampleField(P, Stage, Context, true); }

FFlowNavigationSample FFlowNavigationChunkReadContext::SampleTerrainBaseline(FVector P, int64 Stage, int64 Context) const
{ return SampleField(P, Stage, Context, false); }

TOptional<FFlowNavigationTileCoord> FFlowNavigationChunkReadContext::GetFootprintNeighbor(FVector Position, double RadiusCm) const
{
    TOptional<FFlowNavigationTileCoord> Result;
    if (!IsCurrent() || !Impl->View->Policy || !(RadiusCm>0.) || !FMath::IsFinite(RadiusCm)) return Result;
    const auto& V=*Impl->View;
    FPhysicalCell Body;
    if (!LocatePhysicalCell(V,Position,Body)) return Result;
    const auto Tile=Body.Terrain->Tile;
    const auto Offset=Position-V.Geometry.TileOrigin(Tile);
    const double Width=64.*V.Geometry.CellSize;
    const uint16 X=Body.Cell%64, Y=Body.Cell/64;
    double Closest = TNumericLimits<double>::Max();
    auto Face=[&](double Distance,int32 DX,int32 DY,uint16 Source,uint16 Dest)
    {
        if (Distance > RadiusCm || Distance >= Closest) return;
        const H::FTileKey Neighbor{Tile.X+DX,Tile.Y+DY};
        if (!HasTileCrossing(*V.Policy->Graph,{Tile,Body.Component},Source,Neighbor,Dest)) return;
        Closest = Distance;
        Result.Emplace(Neighbor.X,Neighbor.Y);
    };
    Face(Offset.X,-1,0,Y*64,Y*64+63);
    Face(Width-Offset.X,1,0,Y*64+63,Y*64);
    Face(Offset.Y,0,-1,X,63*64+X);
    Face(Width-Offset.Y,0,1,63*64+X,X);
    return Result;
}

FFlowNavigationSample FFlowNavigationChunkReadContext::SampleField(FVector P, int64 Stage, int64 Context, bool bTraffic) const
{
    FFlowNavigationSample Out;
    if (!Impl || !Impl->View) return Out;
    const auto& V = *Impl->View;
    H::FTileKey Tile; uint16 Cell;
    if (!V.Geometry.Address(P, Tile, Cell)) { Out.Status = EFlowNavigationSampleStatus::UnavailableCoverage; return Out; }
    Out.Tile = {Tile.X, Tile.Y}; Out.Cell = Cell;
    if (!V.Current()) { Out.Status = V.Waiting == EFlowNavigationSampleStatus::Cancelled
        || V.Waiting == EFlowNavigationSampleStatus::InvalidGoal || V.Waiting == EFlowNavigationSampleStatus::Failed
        ? V.Waiting : EFlowNavigationSampleStatus::StaleRequest; return Out; }
    Out.Status = V.Waiting;
    if (!V.Policy) return Out;
    Out.RouteContextId = int64(V.Policy->Identity);
    if (Context && Context != Out.RouteContextId) { Out.Status = EFlowNavigationSampleStatus::StaleRequest; return Out; }
    const auto TerrainIt = V.Terrain.find(Tile);
    if (TerrainIt == V.Terrain.end())
    {
        const auto Waiting = V.WaitingTiles.find(Tile);
        Out.Status = Waiting != V.WaitingTiles.end() ? Waiting->second : V.Waiting == EFlowNavigationSampleStatus::WaitingForBudget
            ? V.Waiting : EFlowNavigationSampleStatus::WaitingTerrainChunk;
        return Out;
    }
    const auto& T = *TerrainIt->second;
    if (Cell >= T.Topology.ComponentByCell.size() || T.Grid.blocked[Cell])
    { Out.Status = EFlowNavigationSampleStatus::Blocked; return Out; }
    const H::FComponentKey Component{Tile, T.Topology.ComponentByCell[Cell]};
    uint32 Index = H::NoIndex;
    fn::Vec2 Query;
    fn::IsotropicFieldSample S;
    if (!T.LocalQuery(P, Cell, Query)) { Out.Status = EFlowNavigationSampleStatus::Failed; return Out; }
    if (Stage)
    {
        if (Stage < 1 || uint64(Stage - 1) >= V.Policy->Policy.Contexts.size()
            || V.Policy->Policy.Contexts[size_t(Stage - 1)].Component != Component)
        { Out.Status = EFlowNavigationSampleStatus::StaleRequest; return Out; }
        Index = uint32(Stage - 1);
    }
    else
    {
        const auto Found = V.Policy->ContextsByComponent.find(Component);
        if (Found == V.Policy->ContextsByComponent.end())
        { Out.Status = EFlowNavigationSampleStatus::Unreachable; return Out; }
        // Wait for the complete candidate set before returning a choice.
        double Best = H::Infinity;
        for (uint32 Candidate : Found->second)
        {
            const auto* Node = V.Node(Candidate);
            if (!Node || !Node->Interior || !Node->Publication)
            { Out.Status = Node ? Node->Waiting : EFlowNavigationSampleStatus::WaitingLocalField; return Out; }
            const auto& Field = Node->Field(bTraffic);
            const auto Sample = Field.sample(Query, Field.domain_identity());
            if (Sample.cell != Cell) { Out.Status = EFlowNavigationSampleStatus::Failed; return Out; }
            if (std::isfinite(Sample.value) && (Index == H::NoIndex || Sample.value < Best))
            { Index = Candidate; Best = Sample.value; S = Sample; }
        }
        if (Index == H::NoIndex) { Out.Status = EFlowNavigationSampleStatus::Unreachable; return Out; }
    }
    Out.RouteStageId = int64(Index) + 1;
    if (!std::isfinite(V.Policy->Policy.Contexts[Index].Potential))
    { Out.Status = EFlowNavigationSampleStatus::Unreachable; return Out; }
    const auto* N = V.Node(Index);
    if (!N || !N->Interior || !N->Publication)
    { Out.Status = N ? N->Waiting : EFlowNavigationSampleStatus::WaitingLocalField; return Out; }
    Out.FieldPublication = int64(N->Publication->Identity);
    if (Stage)
    {
        const auto& Field = N->Field(bTraffic);
        S = Field.sample(Query, Field.domain_identity());
        if (S.cell != Cell) { Out.Status = EFlowNavigationSampleStatus::Failed; return Out; }
    }
    Out.bHasTravelTime = std::isfinite(S.value); Out.TravelTimeSeconds = Out.bHasTravelTime ? S.value : 0;
    if (S.status == fn::FieldSampleStatus::arrived) Out.Status = EFlowNavigationSampleStatus::Arrived;
    else if (S.status == fn::FieldSampleStatus::guidance)
    { Out.Status = EFlowNavigationSampleStatus::Guidance; Out.Direction = FVector(S.unit_direction.x, S.unit_direction.y, 0); }
    else if (S.status == fn::FieldSampleStatus::boundary_reached && S.boundary)
    {
        const auto* A = N->FindAction(S.boundary->id, bTraffic);
        if (!A || A->SourceCell != Cell || A->DestinationContext >= V.Policy->Policy.Contexts.size())
        { Out.Status = EFlowNavigationSampleStatus::Failed; return Out; }
        const auto& Destination = V.Policy->Policy.Contexts[A->DestinationContext].Component;
        auto& C = Out.Continuation;
        C.bAvailable = true; C.ActionId = int64(S.boundary->id); C.RouteContextId = Out.RouteContextId;
        C.DomainGeneration = int64(V.DomainIdentity); C.GridGeneration = int64(V.GridIdentity);
        C.ObjectiveGeneration = int64(V.Policy->Identity); C.RouteGeneration = int64(V.Policy->Identity);
        C.InfluenceGeneration = int64(V.InfluenceIdentity);
        C.SourceStageId = Out.RouteStageId; C.DestinationStageId = int64(A->DestinationContext) + 1;
        C.SourceTile = Out.Tile; C.DestinationTile = {Destination.Tile.X, Destination.Tile.Y};
        C.SourceCell = A->SourceCell; C.DestinationCell = A->DestinationCell;
        C.SourceTerrainPublication = int64(T.Identity); C.DownstreamFieldPublication = int64(A->DestinationPublication);
        const auto DT = V.Terrain.find(Destination.Tile);
        if (DT != V.Terrain.end()) C.DestinationTerrainPublication = int64(DT->second->Identity);
        C.DestinationWorldPosition = V.Geometry.TileOrigin(Destination.Tile)
            + FVector((A->DestinationCell % 64 + .5) * V.Geometry.CellSize,
                      (A->DestinationCell / 64 + .5) * V.Geometry.CellSize, 0);
        double DestinationHeight = 0;
        if (DT != V.Terrain.end() && DT->second->Height(C.DestinationWorldPosition, DestinationHeight))
            C.DestinationWorldPosition.Z = DestinationHeight;
        else
        {
            // A pending dependency still has a certified coarse border-center
            // height. Resident terrain refines it to the prepared corner surface.
            const auto& Tiles = V.Policy->Graph->Tiles;
            const auto Summary = std::lower_bound(Tiles.begin(), Tiles.end(), Destination.Tile,
                [](const auto& TileSummary, H::FTileKey Key) { return TileSummary.Tile < Key; });
            if (Summary != Tiles.end() && Summary->Tile == Destination.Tile)
                for (const auto& Border : Summary->Borders) if (Border.Cell == A->DestinationCell)
                { C.DestinationWorldPosition.Z = Border.Height * 100.; break; }
        }
        const auto* Downstream = V.Node(A->DestinationContext);
        Out.Status = Downstream && Downstream->Interior && Downstream->Publication
            && Downstream->Publication->Identity == A->DestinationPublication
            ? EFlowNavigationSampleStatus::ContinuationAvailable : EFlowNavigationSampleStatus::WaitingDownstreamDependency;
        if (Out.Status == EFlowNavigationSampleStatus::ContinuationAvailable)
            Out.Direction = FVector(C.DestinationTile.X - C.SourceTile.X, C.DestinationTile.Y - C.SourceTile.Y, 0);
    }
    else Out.Status = S.status == fn::FieldSampleStatus::unreachable
        ? EFlowNavigationSampleStatus::Unreachable : EFlowNavigationSampleStatus::Blocked;
    return Out;
}

bool FFlowNavigationChunkReadContext::TryFormationStep(FVector Position, FVector2D Offset, int64 Stage,
    int64 Context, FVector& OutPosition, FFlowNavigationSample& OutSample,
    TOptional<FFlowNavigationChunkDemand>* MissingCrossing) const
{
    namespace Formation = UE::FlowNavigation::FormationSurface;
    OutPosition = Position;
    OutSample = Sample(Position, Stage, Context);
    if (!Formation::IsReachable(OutSample) || !IsCurrent() || !Impl->View->Policy->Graph
        || Position.ContainsNaN() || Offset.ContainsNaN() || Offset.SizeSquared() > FMath::Square(GetCellSizeCm() * .25)) return false;
    FVector To = Position + FVector(Offset, 0.);
    H::FTileKey Tile;
    uint16 Cell;
    if (!Impl->View->Geometry.Address(To, Tile, Cell)) return false;
    const FFlowNavigationTileCoord EndTile{Tile.X, Tile.Y};
    int64 NextStage = 0;
    if (EndTile == OutSample.Tile) NextStage = OutSample.RouteStageId;
    else if (OutSample.Continuation.bAvailable && OutSample.Continuation.DestinationTile == EndTile
        && OutSample.Continuation.DestinationCell == Cell) NextStage = OutSample.Continuation.DestinationStageId;
    TOptional<H::FTileKey> MissingTerrain;
    if (!FormationPhysicalStep(*Impl->View, Position, To, To.Z, &MissingTerrain))
    {
        if (MissingTerrain && MissingCrossing && IsCurrent())
        {
            const FFlowNavigationTileCoord MissingTile{MissingTerrain->X, MissingTerrain->Y};
            MissingCrossing->Emplace(MissingTile, MissingTile == EndTile ? NextStage : 0, true);
        }
        return false;
    }
    const auto Next = Sample(To, NextStage, OutSample.RouteContextId);
    if (!IsCurrent()) return false;
    if (!Formation::IsReachable(Next))
    {
        // A step can enter its route's boundary cell before physically crossing
        // the tile face. The body still samples interior guidance until this
        // step is accepted, so publish the certified handoff demand here.
        if (MissingCrossing && Next.Status == EFlowNavigationSampleStatus::WaitingDownstreamDependency
            && Next.Continuation.bAvailable)
            MissingCrossing->Emplace(Next.Continuation.DestinationTile, Next.Continuation.DestinationStageId, true);
        else if (MissingCrossing && EndTile != OutSample.Tile
            && (Next.Status == EFlowNavigationSampleStatus::WaitingLocalField ||
                Next.Status == EFlowNavigationSampleStatus::WaitingForBudget ||
                Next.Status == EFlowNavigationSampleStatus::WaitingDownstreamDependency))
            MissingCrossing->Emplace(EndTile, NextStage, true);
        return false;
    }
    OutPosition = To;
    OutSample = Next;
    return true;
}

bool FFlowNavigationChunkReadContext::IsFormationSegmentClear(FVector From, FVector To) const
{
    namespace Formation = UE::FlowNavigation::FormationSurface;
    if (!IsCurrent() || !Impl->View->Policy || !Impl->View->Policy->Graph
        || !Formation::IsReachable(Sample(From)) || !Formation::IsReachable(Sample(To))) return false;
    FPhysicalCell Prior;
    return Formation::TestSegment(From, To, GetCellSizeCm(), [&](FVector A, FVector B)
    {
        double Height;
        return FormationPhysicalStep(*Impl->View, A, B, Height, nullptr, false, &Prior);
    }) && IsCurrent();
}

EFlowFormationCorridor FFlowNavigationChunkReadContext::TestFormationCorridor(FVector From, FVector To, bool bBaseCostOnly) const
{
    using E = EFlowFormationCorridor;
    if (!IsCurrent() || !Impl->View->Policy || !Impl->View->Policy->Graph
        || From.ContainsNaN() || To.ContainsNaN() || FVector::DistXY(From, To) > 64. * GetCellSizeCm()) return E::Unknown;
    const auto& V = *Impl->View;
    TOptional<H::FTileKey> Missing;
    FPhysicalCell Start, End;
    if (!LocatePhysicalCell(V, From, Start, &Missing, bBaseCostOnly) || !LocatePhysicalCell(V, To, End, &Missing, bBaseCostOnly))
        return Missing ? E::Unknown : E::Closed;
    // The policy indexes only finite contexts. A footprint needs a physically connected
    // corridor and reachable components, even before either interior field publishes.
    const auto& Contexts = V.Policy->ContextsByComponent;
    if (!Contexts.contains({Start.Terrain->Tile, Start.Component}) ||
        (Start.Terrain != End.Terrain && !Contexts.contains({End.Terrain->Tile, End.Component}))) return E::Closed;
    const bool Clear = UE::FlowNavigation::FormationSurface::TestSegment(From, To, GetCellSizeCm(),
        [&](FVector A, FVector B) { double Height; return FormationPhysicalStep(V, A, B, Height, &Missing, bBaseCostOnly, &Start); });
    if (!IsCurrent() || Missing) return E::Unknown;
    return Clear ? E::Clear : E::Closed;
}

bool FFlowNavigationChunkReadContext::IsFormationPatchClear(const FBox2D& Bounds) const
{
    if (!Bounds.bIsValid || Bounds.Min.ContainsNaN() || Bounds.Max.ContainsNaN()
        || Bounds.Min.X > Bounds.Max.X || Bounds.Min.Y > Bounds.Max.Y
        || !IsCurrent() || !Impl->View->Policy) return false;
    const auto& V = *Impl->View;
    FPhysicalCell First, Last;
    if (!LocatePhysicalCell(V, FVector(Bounds.Min, 0.), First) || !LocatePhysicalCell(V, FVector(Bounds.Max, 0.), Last)
        || First.Terrain != Last.Terrain || First.Component != Last.Component) return false;
    const auto& T = *First.Terrain;
    if (!V.Policy->ContextsByComponent.contains({T.Tile, First.Component})) return false;
    const auto& D = *T.Domain;
    const auto& Summary = T.Topology.Summary;
    const double Rise = FMath::Tan(FMath::DegreesToRadians(D.Profile.MaxSlopeDegrees)) * D.CellSizeCm;
    const int32 MinX = First.Cell % 64, MinY = First.Cell / 64;
    const int32 MaxX = Last.Cell % 64, MaxY = Last.Cell / 64;
    for (int32 Y = MinY; Y <= MaxY; ++Y)
        for (int32 X = MinX; X <= MaxX; ++X)
        {
            if (!T.Supports(Y * 64 + X, First.Component)) return false;
            const int32 Local = (Y - Summary.MinY) * D.Width + X - Summary.MinX;
            if (!D.GroundHeightCm.IsValidIndex(Local) || !FMath::IsFinite(D.GroundHeightCm[Local])
                || !D.CornerHeightsCm.IsValidIndex(4 * Local + 3)) return false;
            const double* Z = D.CornerHeightsCm.GetData() + 4 * Local;
            for (int32 Corner = 0; Corner < 4; ++Corner) if (!FMath::IsFinite(Z[Corner])) return false;
            // In a bilinear cell each gradient component varies between its
            // two edge derivatives. Bound its norm in every direction.
            const double DX = FMath::Max(FMath::Abs(Z[1]-Z[0]), FMath::Abs(Z[2]-Z[3]));
            const double DY = FMath::Max(FMath::Abs(Z[3]-Z[0]), FMath::Abs(Z[2]-Z[1]));
            if (DX * DX + DY * DY > Rise * Rise) return false;
            if (X > MinX && (Z[0] != Z[-3] || Z[3] != Z[-2])) return false;
            if (Y > MinY)
            {
                const double* South = Z - 4 * D.Width;
                if (Z[0] != South[3] || Z[1] != South[2]) return false;
            }
        }
    return IsCurrent();
}

bool FFlowNavigationChunkReadContext::TryAdvance(FVector P, double Maximum, int64 Stage,
    int64 Context, FVector& OutPosition, FFlowNavigationSample& OutSample) const
{
    return Advance(P, Maximum, nullptr, Stage, Context, OutPosition, OutSample);
}

FVector2D FFlowNavigationChunkReadContext::GetContinuationHeading(const FFlowNavigationSample& S) const
{
    const auto& C = S.Continuation;
    if (!IsCurrent() || S.Status != EFlowNavigationSampleStatus::ContinuationAvailable || !C.bAvailable
        || !Impl->View->Policy || C.RouteContextId != int64(Impl->View->Policy->Identity)
        || C.DestinationStageId <= 0 || uint64(C.DestinationStageId) > Impl->View->Policy->Policy.Contexts.size()
        || C.DestinationCell < 0 || C.DestinationCell >= 4096) return FVector2D::ZeroVector;
    const auto* D = Impl->View->Node(uint32(C.DestinationStageId - 1));
    if (!D || !D->Interior || !D->Publication || int64(D->Publication->Identity) != C.DownstreamFieldPublication)
        return FVector2D::ZeroVector;
    fn::Vec2 Query;
    if (!D->Interior->Terrain->LocalQuery(C.DestinationWorldPosition, uint16(C.DestinationCell), Query))
        return FVector2D::ZeroVector;
    const auto& Field = D->Field();
    const auto Next = Field.sample(Query, Field.domain_identity());
    return Next.status == fn::FieldSampleStatus::guidance
        ? FVector2D(Next.unit_direction.x, Next.unit_direction.y) : FVector2D::ZeroVector;
}

FBox2D FFlowNavigationChunkReadContext::GetSteeringVelocityBounds(FVector P, const FFlowNavigationSample& S,
    double Speed, double Horizon, bool bAllowPhysicalCrossings) const
{
    if (P.ContainsNaN() || !FMath::IsFinite(Speed) || Speed < 0 || !FMath::IsFinite(Horizon) || Horizon <= 0)
        return FBox2D(FVector2D::ZeroVector, FVector2D::ZeroVector);
    FBox2D Limits(FVector2D(-Speed,-Speed), FVector2D(Speed,Speed));
    if (!IsCurrent() || !Impl->View->Policy || S.RouteStageId<1 || S.Cell<0 || S.Cell>=4096
        || uint64(S.RouteStageId)>Impl->View->Policy->Policy.Contexts.size()) return Limits;
    const auto& V=*Impl->View;
    const uint32 Index=uint32(S.RouteStageId-1);
    const auto* Node=V.Node(Index);
    if (!Node || !Node->Interior) return Limits;
    const auto& Terrain=*Node->Interior->Terrain;
    const auto Anchor=V.Policy->Policy.Contexts[Index].Component.Anchor;
    const int32 X=S.Cell%64, Y=S.Cell/64;
    const double Cell=V.Geometry.CellSize;
    const FVector Within=P-(Terrain.Origin+FVector(X*Cell,Y*Cell,0));
    const auto Limit=[&](int32 DX,int32 DY,double Distance)
    {
        if (Distance>=Speed*Horizon) return Speed;
        const int32 NX=X+DX, NY=Y+DY;
        const bool Inside=NX>=0 && NX<64 && NY>=0 && NY<64;
        bool Open;
        if (Inside) Open = Terrain.Supports(uint16(NY*64+NX), Anchor);
        else if (bAllowPhysicalCrossings)
        {
            const uint16 NextCell = uint16(((NY+64)%64)*64 + (NX+64)%64);
            Open = HasTileCrossing(*V.Policy->Graph, {Terrain.Tile, Anchor}, uint16(S.Cell),
                {Terrain.Tile.X + DX, Terrain.Tile.Y + DY}, NextCell);
        }
        else Open = S.Status == EFlowNavigationSampleStatus::ContinuationAvailable && S.Continuation.bAvailable
                && S.Continuation.DestinationTile == FFlowNavigationTileCoord(S.Tile.X+DX,S.Tile.Y+DY);
        return Open ? Speed : FMath::Clamp(Distance/Horizon,0.,Speed);
    };
    Limits.Min=FVector2D(-Limit(-1,0,Within.X),-Limit(0,-1,Within.Y));
    Limits.Max=FVector2D(Limit(1,0,Cell-Within.X),Limit(0,1,Cell-Within.Y));
    return Limits;
}

bool FFlowNavigationChunkReadContext::TrySteeredStep(FVector P, FVector2D Offset, int64 Stage,
    int64 Context, FVector& OutPosition, FFlowNavigationSample& OutSample) const
{
    return Advance(P, Offset.Size(), &Offset, Stage, Context, OutPosition, OutSample);
}

bool FFlowNavigationChunkReadContext::Advance(FVector P, double Maximum, const FVector2D* Offset,
    int64 Stage, int64 Context, FVector& OutPosition, FFlowNavigationSample& OutSample) const
{
    OutPosition = P; OutSample = Sample(P, Stage, Context);
    if (!Impl || !Impl->View || !Impl->View->Current() || !FMath::IsFinite(Maximum) || Maximum <= 0
        || !FMath::IsFinite(P.Z)) return false;
    const auto& V = *Impl->View;
    if (!V.Policy || OutSample.RouteStageId <= 0) return false;
    const uint32 Index = uint32(OutSample.RouteStageId - 1);
    const auto* N = V.Node(Index);
    if (!N || !N->Interior) return false;
    const auto& T = *N->Interior->Terrain;
    const auto& Component = V.Policy->Policy.Contexts[Index].Component;
    const double Budget = FMath::Min(Maximum, V.Geometry.CellSize * .25);
    FVector Candidate = P;
    if (Offset)
    {
        if (Maximum > Budget + UE_DOUBLE_SMALL_NUMBER || Offset->ContainsNaN()
            || (OutSample.Status != EFlowNavigationSampleStatus::Guidance
                && OutSample.Status != EFlowNavigationSampleStatus::ContinuationAvailable)) return false;
        Candidate += FVector(*Offset, 0);
        uint16 LocalCell;
        if (T.CellAt(Candidate, LocalCell))
        {
            if (!T.LegalSegment(P, Candidate, Component.Anchor, OutPosition)) return false;
            OutSample = Sample(OutPosition, OutSample.RouteStageId, OutSample.RouteContextId);
            return true;
        }
        if (!OutSample.Continuation.bAvailable) return false;
    }
    const auto StepTo = [&](FVector Target, FVector& Candidate)
    {
        FVector D = Target - P; D.Z = 0; const double Length = D.Size2D();
        if (!(Length > UE_DOUBLE_SMALL_NUMBER) || !FMath::IsFinite(Length)) return false;
        Candidate = P + D * (FMath::Min(Budget, Length) / Length);
        // An exhausted distance budget may be smaller than the precision of
        // this world position. Preserve the original sample and cursor then.
        return Candidate.X != P.X || Candidate.Y != P.Y;
    };
    if (OutSample.Status == EFlowNavigationSampleStatus::Guidance)
    {
        if (!StepTo(P + OutSample.Direction * V.Geometry.CellSize, Candidate)) return false;
        if (!T.LegalSegment(P, Candidate, Component.Anchor, OutPosition))
        {
            const auto Parents = N->Field().causal_parents();
            const size_t Cell = size_t(OutSample.Cell);
            if (Cell >= Parents.size() || Parents[Cell] >= 4096) return false;
            const auto Parent = Parents[Cell];
            if (!StepTo(T.Origin + FVector((Parent % 64 + .5) * V.Geometry.CellSize,
                    (Parent / 64 + .5) * V.Geometry.CellSize, 0), Candidate)
                || !T.LegalSegment(P, Candidate, Component.Anchor, OutPosition)) return false;
        }
        OutSample = Sample(OutPosition, OutSample.RouteStageId, OutSample.RouteContextId); return true;
    }
    if (!OutSample.Continuation.bAvailable) return false;
    const auto* A = N->FindAction(uint64(OutSample.Continuation.ActionId));
    if (!A || A->SourceCell != OutSample.Cell || A->DestinationContext >= V.Policy->Policy.Contexts.size()) return false;
    const auto* Down = V.Node(A->DestinationContext);
    if (!Down || !Down->Interior || !Down->Publication || Down->Publication->Identity != A->DestinationPublication)
    { OutSample.Status = EFlowNavigationSampleStatus::WaitingDownstreamDependency; return false; }
    const auto& DT = *Down->Interior->Terrain;
    const auto& DC = V.Policy->Policy.Contexts[A->DestinationContext].Component;
    if (!T.Supports(A->SourceCell, Component.Anchor) || !DT.Supports(A->DestinationCell, DC.Anchor)) return false;
    if (N->TrafficField && !N->TrafficField->Actions.empty())
    {
        if (!(Down->Field().values()[A->DestinationCell] < N->Field().values()[A->SourceCell])) return false;
    }
    else if (!(V.Policy->Policy.Contexts[A->DestinationContext].Potential < V.Policy->Policy.Contexts[Index].Potential)) return false;
    const FVector Source = T.Origin + FVector((A->SourceCell % 64 + .5) * V.Geometry.CellSize,
        (A->SourceCell / 64 + .5) * V.Geometry.CellSize, 0);
    const FVector Destination = DT.Origin + FVector((A->DestinationCell % 64 + .5) * V.Geometry.CellSize,
        (A->DestinationCell / 64 + .5) * V.Geometry.CellSize, 0);
    FVector Axis = Destination - Source; Axis.Z = 0;
    const double AxisLength = Axis.Size2D();
    if (FMath::Abs(AxisLength - V.Geometry.CellSize) > .001
        || (FMath::Abs(Axis.X) > .001 && FMath::Abs(Axis.Y) > .001)) return false;
    Axis /= AxisLength;
    // Every lateral position in this pair of walkable cells shares the same face.
    // Keep the lane through the edge and perform the same height and support checks below.
    if (!Offset && !StepTo(P + Axis * V.Geometry.CellSize, Candidate)) return false;
    uint16 NextCell;
    if (T.CellAt(Candidate, NextCell))
    {
        if (!T.LegalSegment(P, Candidate, Component.Anchor, OutPosition)) return false;
        OutSample = Sample(OutPosition, OutSample.RouteStageId, OutSample.RouteContextId); return true;
    }
    if (!DT.CellAt(Candidate, NextCell) || NextCell != A->DestinationCell) return false;
    double ZA, ZB, SourceZ, DestinationZ;
    if (!T.Height(P, ZA) || !DT.Height(Candidate, ZB) || !T.Height(Source, SourceZ)
        || !DT.Height(Destination, DestinationZ)) return false;
    const double Slope = FMath::Min(T.Domain->Profile.MaxSlopeDegrees, DT.Domain->Profile.MaxSlopeDegrees);
    const double Tangent = std::tan(FMath::DegreesToRadians(Slope));
    if (FMath::Abs(SourceZ - DestinationZ) > Tangent * AxisLength + .001
        || FMath::Abs(ZA - ZB) > Tangent * FVector::Dist2D(P, Candidate) + .001) return false;
    OutPosition = Candidate; OutPosition.Z = ZB;
    OutSample = Sample(OutPosition, int64(A->DestinationContext) + 1, int64(V.Policy->Identity));
    return OutSample.Status != EFlowNavigationSampleStatus::StaleRequest;
}
