#include "FlowNavigationMovingTraffic.h"
#include <set>
#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#endif

namespace UE::FlowNavigation::HierarchicalRuntime::Traffic
{
bool OccupiesTrafficSpace(const Crowd::FOrcaAgent& Body)
{
    if (!(Body.MaxSpeed > 0.) || !(Body.Radius > 0.) || Body.Start.ContainsNaN() || Body.End.ContainsNaN()) return false;
    if (Body.Status == EFlowNavigationSampleStatus::Arrived) return false;
    return Body.End != Body.Start || !Body.Preferred.IsNearlyZero();
}

FRaster Measure(const FGeometry& Geometry, double ObserverRadius, TConstArrayView<Crowd::FOrcaAgent> Bodies, double Delta)
{
    FRaster Motion;
    const double CellSize = Geometry.CellSize;
    if (!(Delta > 0.) || !(CellSize > 0.)) return Motion;
    for (const auto& Body : Bodies)
    {
        if (!OccupiesTrafficSpace(Body)) continue;
        const FVector2D Displacement(Body.End - Body.Start);
        H::FTileKey Tile;
        uint16 Cell;
        if (!Geometry.Address(Body.End, Tile, Cell)) continue;
        // Spread physical body area over the neighbourhood in which the two
        // discs can meet. Retain the exclusion area as an upper delay bound.
        const FVector2D InTile = FVector2D(Body.End - Geometry.TileOrigin(Tile)) / CellSize;
        const double Radius = Body.Radius + ObserverRadius;
        const double Half = FMath::Max(.5, Radius/CellSize);
        if (!FMath::IsFinite(Half) || Half > 64.) continue;
        const FVector2D RelativeVelocity = (Displacement / (Delta * Body.MaxSpeed)).GetClampedToMaxSize(1.);
        // A stopped traveller still requests transit. Quiet corrections within
        // a destination slot contribute only their measured motion.
        const double Speed = RelativeVelocity.Size();
        const double Transit = Body.Formation && Body.Formation->bTerminal ? 0.
            : FMath::Min(1.,Body.Preferred.Size()/Body.MaxSpeed);
        const double Activity = FMath::Max(Speed,Transit);
        // A queue retains a direction of travel while it slows. Account for
        // the unmet part of its request on that heading. Achieved throughput
        // stays separate, so two open streams never cancel one another's speed.
        const FVector2D DirectionalOccupancy = RelativeVelocity
            + (Activity - Speed) * Body.Preferred.GetSafeNormal();
        const double PhysicalFraction = FMath::Square(Body.Radius / Radius);
        const double AreaDensity = UE_DOUBLE_PI * FMath::Square(Radius / (2.*Half*CellSize));
        for (int32 Y = FMath::FloorToInt(InTile.Y-Half); Y < FMath::CeilToInt(InTile.Y+Half); ++Y)
            for (int32 X = FMath::FloorToInt(InTile.X-Half); X < FMath::CeilToInt(InTile.X+Half); ++X)
            {
                const double Width = FMath::Min(double(X+1), InTile.X+Half) - FMath::Max(double(X), InTile.X-Half);
                const double Height = FMath::Min(double(Y+1), InTile.Y+Half) - FMath::Max(double(Y), InTile.Y-Half);
                const auto Address = C::AddressCell(X,Y);
                auto& Bin = Motion[{Tile.X+Address.Tile.X, Tile.Y+Address.Tile.Y}][uint16(Address.LocalY*64+Address.LocalX)];
                const double Area = Width * Height * AreaDensity;
                Bin.Occupied += Activity * PhysicalFraction * Area;
                Bin.Throughput += Speed * PhysicalFraction * Area;
                Bin.Flux += DirectionalOccupancy * (PhysicalFraction * Area);
                Bin.Area += Activity * Area;
            }
    }
    return Motion;
}

namespace
{
using FTileMotion = FRaster::mapped_type;

enum : uint8 { AcrossX = 1, AcrossY = 2 };

struct FPassageCell
{
    H::FTileKey Tile;
    uint16 Cell;
    FPassageCell Offset(int32 DX, int32 DY) const
    {
        const auto A = C::AddressCell(int32(Cell%64)+DX,int32(Cell/64)+DY);
        return {{Tile.X+A.Tile.X,Tile.Y+A.Tile.Y},uint16(A.LocalY*64+A.LocalX)};
    }
};
struct FPendingCell { FPassageCell Position; FCellMotion* Bin; };
size_t RasterCellCount(const FRaster& Motion)
{
    size_t Count = 0;
    for (const auto& [Tile,Bins] : Motion) Count += Bins.size();
    return Count;
}

// A stream fills a passage when a continuous row of its exclusion footprints reaches
// baked walls on both sides. Connected upstream bodies share that queue's constraint.
// Outside resident terrain there is no evidence of a wall. Only occupied cells are visited.
void MarkConstrictedTraffic(FRaster& Motion, const FTrafficTerrain& Terrain, std::stop_token Stop, const fn::IsotropicGrid* Dense = nullptr)
{
    const auto Lookup = [&](FPassageCell P, bool& Wall) -> FCellMotion*
    {
        const auto T = Terrain.find(P.Tile);
        bool Known = T != Terrain.end() && P.Cell < T->second->Grid.blocked.size();
        Wall = Known && T->second->Grid.blocked[P.Cell];
        if (Dense)
        {
            const int64 X=P.Tile.X*64+P.Cell%64, Y=P.Tile.Y*64+P.Cell/64;
            Known=X>=0 && Y>=0 && uint64(X)<Dense->geometry.width && uint64(Y)<Dense->geometry.height;
            Wall=Known && Dense->blocked[size_t(Y)*Dense->geometry.width+size_t(X)];
        }
        if (Wall || !Known) return nullptr;
        const auto Bins = Motion.find(P.Tile);
        if (Bins == Motion.end()) return nullptr;
        const auto B = Bins->second.find(P.Cell);
        return B != Bins->second.end() && B->second.Occupied > UE_SMALL_NUMBER ? &B->second : nullptr;
    };
    std::vector<FPendingCell> Queue;
    Queue.reserve(RasterCellCount(Motion));
    constexpr int32 DX[] = {-1,1,0,0}, DY[] = {0,0,-1,1};
    for (auto& [Tile,Bins] : Motion) for (auto& [Cell,Start] : Bins)
    {
        if (Stop.stop_requested()) return;
        if (Start.Visited || Start.Occupied <= UE_SMALL_NUMBER) continue;
        Start.Visited = true;
        const FPassageCell Position{Tile,Cell};
        bool Wall;
        if (!Lookup(Position,Wall)) continue;
        Queue.clear();
        Queue.push_back({Position,&Start});
        uint8 Axes = 0;
        for (size_t I=0; I<Queue.size(); ++I)
        {
            if (Stop.stop_requested()) return;
            const auto Node = Queue[I];
            for (int32 Face=0; Face<4; ++Face)
            {
                const int32 StepX = DX[Face], StepY = DY[Face];
                const auto Neighbour = Node.Position.Offset(StepX,StepY);
                if (auto* Other = Lookup(Neighbour,Wall))
                {
                    if (!Other->Visited)
                    {
                        Other->Visited = true;
                        Queue.push_back({Neighbour,Other});
                    }
                }
                else if (Wall && (StepX < 0 || StepY < 0))
                {
                    const uint8 Axis = StepX ? AcrossX : AcrossY;
                    if (Axes & Axis) continue;
                    auto Next = Node.Position;
                    do
                    {
                        if (Stop.stop_requested()) return;
                        Next = Next.Offset(-StepX,-StepY);
                    } while (Lookup(Next,Wall));
                    if (Wall) Axes |= Axis;
                }
            }
        }
        if (Axes) for (const auto& Node : Queue) Node.Bin->ConstrictedAxes = Axes;
    }
}

// Project occupied area and measured velocity onto this goal's terrain heading.
// Cruise-speed co-flow costs nothing. A stalled traveller still occupies space.
// Expected encounter delays add. A still traversable passage always has finite cost.
double ExtraTimeFactor(const FCellMotion& Motion, FVector2D Heading)
{
    if (Motion.Occupied <= UE_SMALL_NUMBER) return 0.;
    // Measure achieved speed before summing directions. Two free opposing streams
    // can have zero net flux while both are moving at their requested speed.
    const double Constrained = ((Motion.ConstrictedAxes & AcrossX) ? Heading.Y*Heading.Y : 0.)
        + ((Motion.ConstrictedAxes & AcrossY) ? Heading.X*Heading.X : 0.);
    const double PassingFraction = (1. - FMath::Clamp(Constrained, 0., 1.))
        * FMath::Min(1., FMath::Min(1. / Motion.Area, Motion.Throughput / Motion.Occupied));
    if (PassingFraction >= 1. - UE_SMALL_NUMBER) return 0.;
    // A passing pair needs space for both bodies. Estimate the chance of
    // two free footprints from the measured free-area fraction, bounded
    // by the original pairwise exclusion cost in a fully packed cell.
    const double Free = FMath::Max(FMath::Square(FMath::Max(0., 1. - Motion.Occupied)), Motion.Occupied / Motion.Area);
    const double Opposed = .5 * (Motion.Occupied - (Motion.Flux | Heading)) / Free;
    return (1. - PassingFraction) * FMath::Max(0., Opposed);
}

using FCellDelays = std::map<uint16,double>;

FVector2D TravelHeading(const fn::IsotropicField& Field, uint16 Cell)
{
    const auto Stored = Field.cell_directions()[Cell];
    if (Stored.x != 0. || Stored.y != 0.) return {Stored.x,Stored.y};
    // A continuation seed encodes a handoff and has no interior velocity.
    // Its row can still carry through traffic parallel to the tile face.
    // Use the downhill differences on this side for travel within the cell.
    // The physical crossing itself has a separate directional price below.
    const auto Values = Field.values();
    const auto Drop = [&](int32 X, int32 Y)
    {
        return X >= 0 && X < 64 && Y >= 0 && Y < 64
            ? FMath::Max(0., Values[Cell] - Values[Y*64+X]) : 0.;
    };
    const int32 X = Cell%64, Y = Cell/64;
    return FVector2D(Drop(X+1,Y) - Drop(X-1,Y), Drop(X,Y+1) - Drop(X,Y-1)).GetSafeNormal();
}

fn::IsotropicGrid ComponentGrid(const FInput& Base, const FCellDelays& Delay)
{
    auto Grid = Base.Terrain->Grid;
    for (size_t I=0; I<Grid.blocked.size(); ++I)
        Grid.blocked[I] |= Base.Terrain->Topology.ComponentByCell[I] != Base.Component;
    for (const auto& [Cell, Factor] : Delay) Grid.slowness[Cell] *= 1.+Factor;
    return Grid;
}

std::shared_ptr<const fn::IsotropicField> Solve(const FInput& Base, const FTileMotion* Motion,
    const FFields& Downstream, FCellDelays& Delay, uint64 Revision, std::stop_token Stop)
{
    const auto& T = *Base.Terrain;
    const auto& P = *Base.Publication;

    auto Seeds = P.Seeds;
    auto BaseField = Base.BaseField;
    if (Motion && !BaseField)
    {
        // A compact border proof can still be the cheapest handoff from the occupied tile.
        // Price it with the same traffic as a fully resident interior, or an adjacent
        // unloaded field would look artificially clear right at the seam.
        auto Built = fn::build_isotropic_field(ComponentGrid(Base,{}), {{P.Identity,1},P.Seeds}, Stop);
        if (!Built.ok()) return {};
        BaseField = std::move(Built.field);
    }
    if (Motion)
    {
        const auto& F = *BaseField;
        for (const auto& [Cell, Bin] : *Motion)
        {
            if (F.cell_states()[Cell] != fn::CellState::reachable) continue;
            const auto Heading = TravelHeading(F,Cell);
            if (Heading.IsNearlyZero()) continue;
            const double Factor = ExtraTimeFactor(Bin,Heading);
            if (Factor > 0.) Delay.emplace(Cell, Factor);
        }
    }
    bool Changed = !Delay.empty();
    for (auto& Seed : Seeds)
    {
        if (Seed.kind != fn::BoundaryKind::continuation) continue;
        const auto* Action = P.FindAction(Seed.id);
        if (!Action) continue;
        double Extra = 0.;
        const auto Next = Downstream.find(Action->DestinationPublication);
        if (Next != Downstream.end())
        {
            for (const auto& Original : P.Dependencies)
                if (Original->Identity == Action->DestinationPublication)
                {
                    const auto* Border = Original->Border(Action->DestinationCell);
                    if (Border) Extra += FMath::Max(0., Next->second->Field->values()[Action->DestinationCell] - Border->Value);
                    break;
                }
        }
        if (Motion)
        {
            const auto Bin = Motion->find(Action->SourceCell);
            if (Bin != Motion->end())
            {
                const int32 DX = int32(Action->SourceCell%64) - int32(Action->DestinationCell%64);
                const int32 DY = int32(Action->SourceCell/64) - int32(Action->DestinationCell/64);
                const FVector2D Normal(FMath::Sign(DX), FMath::Sign(DY));
                Extra += ExtraTimeFactor(Bin->second, Normal) * T.Grid.geometry.spacing * T.Grid.slowness[Seed.cell];
            }
        }
        if (Extra > 0.) { Seed.value += Extra; Changed = true; }
    }
    if (!Changed || Stop.stop_requested()) return {};
    auto Built = fn::build_isotropic_field(ComponentGrid(Base,Delay), {{Revision, P.Identity}, std::move(Seeds)}, Stop);
    return Built.ok() ? std::move(Built.field) : nullptr;
}

// Each offer is the price at the opposite cell plus the directed cost of crossing
// the physical face. A cheaper offer can leave a tile and return through a different
// opening. It needs no preselected coarse exit or direction of formation travel.
using FNeighbors = std::map<std::pair<uint64,H::FComponentKey>,std::vector<const FInput*>>;

bool RelaxFaces(const FInput& Base, const FNeighbors& Neighbors, const FTileMotion* Bins,
    const FCellDelays& Delays, FFields& Fields, uint64 Revision, std::stop_token Stop)
{
    const auto& P = *Base.Publication;
    const auto Prior = Fields.find(P.Identity);
    const auto& Field = Prior == Fields.end() ? *Base.BaseField : *Prior->second->Field;
    const auto& Actions = Prior == Fields.end() || Prior->second->Actions.empty() ? P.Actions : Prior->second->Actions;
    struct FOffer { double Cost; FAction Action; };
    std::map<uint16,FOffer> Better;
    const auto& Windows = Base.Policy->Graph->Windows;
    const H::FComponentKey Source{Base.Terrain->Tile,Base.Component};
    auto W = std::lower_bound(Windows.begin(),Windows.end(),Source,[](const auto& Window,const auto& Key){ return Window.Key.Source < Key; });
    for (; W != Windows.end() && W->Key.Source == Source; ++W)
    {
        const auto Destination = Neighbors.find({P.PolicyIdentity,W->Key.Destination});
        if (Destination == Neighbors.end()) continue;
        const FVector2D Heading(W->Key.Destination.Tile.X-Source.Tile.X,W->Key.Destination.Tile.Y-Source.Tile.Y);
        for (const auto* Next : Destination->second)
        {
            const auto Published = Fields.find(Next->Publication->Identity);
            const auto& Values = Published != Fields.end() ? Published->second->Field->values() : Next->BaseField->values();
            for (const auto& Cross : W->Crossings)
            {
                double Cost = Cross.PhysicalCost;
                if (Bins)
                    if (const auto Bin = Bins->find(Cross.SourceCell); Bin != Bins->end())
                        Cost *= 1.+ExtraTimeFactor(Bin->second,Heading);
                Cost += Values[Cross.DestinationCell];
                if (!(Cost + 1.e-6 < Field.values()[Cross.SourceCell])) continue;
                const auto Old = Better.find(Cross.SourceCell);
                if (Old != Better.end() && Old->second.Cost <= Cost) continue;
                Better[Cross.SourceCell] = {Cost,{uint32(W-Windows.begin()),Next->Publication->Context,Cross.SourceCell,
                    Cross.DestinationCell,Next->Publication->Identity}};
            }
        }
    }
    if (Better.empty() || Stop.stop_requested()) return false;
    auto Updated = std::make_shared<FTrafficField>();
    std::vector<fn::BoundarySeed> Seeds;
    const auto AddExit = [&](double Value,const FAction& Action)
    {
        Updated->Actions.push_back(Action);
        Seeds.push_back({Action.SourceCell,Value,Updated->Actions.size(),fn::BoundaryKind::continuation});
    };
    for (const auto& Seed : Field.boundaries())
    {
        if (Seed.kind == fn::BoundaryKind::terminal) Seeds.push_back(Seed);
        else if (!Better.contains(uint16(Seed.cell))) AddExit(Seed.value,Actions[Seed.id-1]);
    }
    for (const auto& [Cell,Offer] : Better) AddExit(Offer.Cost,Offer.Action);
    auto Built = fn::build_isotropic_field(ComponentGrid(Base,Delays),{{Revision,P.Identity},std::move(Seeds)},Stop);
    if (!Built.ok()) return false;
    Updated->Field = std::move(Built.field);
    Fields[P.Identity] = std::move(Updated);
    return true;
}
}

uint64 PassageScratchBytes(const FRaster& Motion)
{
    return RasterCellCount(Motion) * sizeof(FPendingCell);
}
void ClassifyClearance(FRaster& Motion, const FTrafficTerrain& Terrain, std::stop_token Stop)
{
    MarkConstrictedTraffic(Motion,Terrain,Stop);
}
std::vector<FDenseField> IntegrateDense(FRaster& Motion, const fn::IsotropicGrid& Terrain,
    const std::vector<FDenseField>& Goals, std::stop_token Stop)
{
    MarkConstrictedTraffic(Motion,{},Stop,&Terrain);
    std::vector<FDenseField> Result(Goals.size());
    for (size_t I=0; I<Goals.size() && !Stop.stop_requested(); ++I)
    {
        const auto& Base=*Goals[I];
        std::optional<fn::IsotropicGrid> Grid;
        const auto Directions=Base.cell_directions();
        for (const auto& [Tile,Bins] : Motion)
        {
            if (Stop.stop_requested()) return {};
            for (const auto& [Local,Bin] : Bins)
            {
                const int64 X=Tile.X*64+Local%64, Y=Tile.Y*64+Local/64;
                if (X<0 || Y<0 || uint64(X)>=Terrain.geometry.width || uint64(Y)>=Terrain.geometry.height) continue;
                const size_t Cell=size_t(Y)*Terrain.geometry.width+size_t(X);
                if (Terrain.blocked[Cell]) continue;
                const auto Direction=Directions[Cell];
                const double Delay=ExtraTimeFactor(Bin,FVector2D(Direction.x,Direction.y));
                if (Delay<=UE_SMALL_NUMBER) continue;
                if (!Grid) Grid=Terrain;
                Grid->slowness[Cell]*=1.+Delay;
            }
        }
        if (!Grid) continue;
        const auto Seeds=Base.boundaries();
        auto Built=fn::build_isotropic_field(*Grid,{Base.identity(),{Seeds.begin(),Seeds.end()}},Stop);
        if (Built.ok()) Result[I]=std::move(Built.field);
    }
    return Result;
}

FFields Integrate(const FRaster& Motion, const FInputs& Inputs, uint64 Revision, std::stop_token Stop, bool bPriceTraffic)
{
    if (Stop.stop_requested()) return {};
    FFields Result;
    std::map<uint64,FCellDelays> Delays;
    std::set<uint64> Visited;
    auto Visit = [&](auto&& Self, const FInput& Base) -> void
    {
        if (Stop.stop_requested() || !Visited.insert(Base.Publication->Identity).second) return;
        for (const auto& Dependency : Base.Publication->Dependencies)
            if (const auto Next = Inputs.find(Dependency->Identity); Next != Inputs.end()) Self(Self, Next->second);
        const auto Bins = Motion.find(Base.Terrain->Tile);
        if (auto Field = Solve(Base, Bins == Motion.end() ? nullptr : &Bins->second, Result, Delays[Base.Publication->Identity], Revision, Stop))
            Result.emplace(Base.Publication->Identity,std::make_shared<FTrafficField>(FTrafficField{std::move(Field),{}}));
    };
    for (const auto& [Id, Base] : Inputs) Visit(Visit, Base);
    std::set<uint64> Affected;
    for (const auto& [Id,Field] : Result) Affected.insert(Inputs.at(Id).Publication->PolicyIdentity);
    // Paired experiment: admit the same goals and physical faces, then use terrain
    // prices throughout. This isolates congestion from the additional route choices.
    if (!bPriceTraffic) { Result.clear(); Delays.clear(); }
    FNeighbors Neighbors;
    for (const auto& [Id,Base] : Inputs)
        if (Base.BaseField && Affected.contains(Base.Publication->PolicyIdentity))
            Neighbors[{Base.Publication->PolicyIdentity,{Base.Terrain->Tile,Base.Component}}].push_back(&Base);
    // The local observation covers an occupied tile and its cardinal neighbors.
    // Two outward and two return exchanges include both sides of that neighborhood.
    for (int Pass=0; Pass<4 && !Stop.stop_requested(); ++Pass)
    {
        bool Changed = false;
        for (const auto& [Key,Nodes] : Neighbors)
        {
            const auto Bins = bPriceTraffic ? Motion.find(Key.second.Tile) : Motion.end();
            for (const auto* Base : Nodes)
                Changed |= RelaxFaces(*Base,Neighbors,Bins == Motion.end() ? nullptr : &Bins->second,
                    Delays[Base->Publication->Identity],Result,Revision,Stop);
        }
        if (!Changed) break;
    }
    return Result;
}

#if WITH_DEV_AUTOMATION_TESTS
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFlowNavigationTrafficThroughput,
    "FlowNavigation.Fields.OpposingStreamThroughput",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FFlowNavigationTrafficThroughput::RunTest(const FString&)
{
    const FGeometry Geometry{FVector::ZeroVector,100.,0,0,64,64};
    TArray<Crowd::FOrcaAgent> Bodies;
    for (const int32 Sign : {-1,1})
    {
        auto& Body = Bodies.AddDefaulted_GetRef();
        Body.Radius = 10.;
        Body.MaxSpeed = 100.;
        Body.End = FVector(1050.,1050.+15.*Sign,0.);
        Body.Start = Body.End - FVector(10.*Sign,0.,0.);
        Body.Preferred = FVector2D(100.*Sign,0.);
    }
    const auto Moving = Measure(Geometry,10.,Bodies,.1);
    for (auto& Body : Bodies) Body.Start = Body.End;
    const auto Queued = Measure(Geometry,10.,Bodies,.1);
    constexpr uint16 Cell = 10*64+10;
    const H::FTileKey Tile{0,0};
    if (!TestTrue(TEXT("Both opposed observations cover the same cell"), Moving.contains(Tile) && Queued.contains(Tile)
        && Moving.at(Tile).contains(Cell) && Queued.at(Tile).contains(Cell))) return false;
    auto Free = Moving.at(Tile).at(Cell);
    const auto& Stalled = Queued.at(Tile).at(Cell);
    const FVector2D Heading(1.,0.);
    TestTrue(TEXT("The free streams cancel in net flux but maintain throughput"),
        Free.Flux.IsNearlyZero() && FMath::IsNearlyEqual(Free.Throughput,Free.Occupied));
    TestEqual(TEXT("Opposing bodies passing with spare clearance add no open-ground delay"),ExtraTimeFactor(Free,Heading),0.);
    const double QueueDelay = ExtraTimeFactor(Stalled,Heading);
    TestTrue(TEXT("Opposing bodies asking to move while stopped do add delay"),QueueDelay > 0.);
    Free.ConstrictedAxes = AcrossY;
    TestTrue(TEXT("A wall-to-wall crossing keeps its full directional price"),
        FMath::IsNearlyEqual(ExtraTimeFactor(Free,Heading),QueueDelay));
    return true;
}
#endif
}
