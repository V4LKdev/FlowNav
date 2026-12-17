#include "FlowNavigationChunkInspection.h"
#include "FlowNavigationHierarchicalData.h"
#include <algorithm>
#include <cmath>

namespace H=UE::FlowNavigation::Hierarchy;
namespace C=UE::FlowNavigation::Chunked;

TSharedPtr<const FFlowNavigationChunkInspectionLease,ESPMode::ThreadSafe>
FFlowNavigationChunkInspectionLease::TryCreate(C::FMemoryLedger& Ledger,uint64 CpuBytes,uint64 GpuBytes)
{
    check(IsInGameThread());
    constexpr uint64 Limit=32ull*1024ull*1024ull;
    const auto M=Ledger.Snapshot();
    const uint64 Existing=M.Bytes[size_t(C::EMemoryCategory::Debug)]+M.Bytes[size_t(C::EMemoryCategory::DebugGpu)];
    if (CpuBytes>Limit || GpuBytes>Limit-CpuBytes || Existing>Limit-CpuBytes-GpuBytes) return nullptr;
    auto Token=MakeShared<FFlowNavigationChunkInspectionLease,ESPMode::ThreadSafe>();
    Token->Cpu=MakeUnique<C::FAccountedOwner>(Ledger,C::EMemoryCategory::Debug,CpuBytes);
    if (!Token->Cpu->IsValid()) return nullptr;
    Token->Gpu=MakeUnique<C::FAccountedOwner>(Ledger,C::EMemoryCategory::DebugGpu,GpuBytes);
    if (!Token->Gpu->IsValid()) return nullptr;
    return Token;
}

uint64 FFlowNavigationChunkReadContext::GetInspectionRevision() const
{ return Impl && Impl->View ? Impl->View->InspectionRevision : 0; }

int32 FFlowNavigationChunkReadContext::WriteInspectionIdentity(TArrayView<uint64> Out) const
{
    if (!IsCurrent()) return INDEX_NONE;
    const auto& V = *Impl->View;
    // Counts delimit the variable-size sections. Include source priority and all resident
    // destinations: a boundary cell can change readiness while its own field is unchanged.
    const uint64 Words = 10 + 2 * V.InspectionSourceCount + 3 * V.Terrain.size()
        + 3 * V.WaitingTiles.size() + 4 * V.Nodes.size();
    if (Words > uint64(Out.Num())) return INDEX_NONE;
    int32 I = 0;
    Out[I++] = V.Binding;
    Out[I++] = V.DomainIdentity;
    Out[I++] = V.GridIdentity;
    Out[I++] = V.InfluenceIdentity;
    Out[I++] = V.Policy ? V.Policy->Identity : 0;
    Out[I++] = uint64(V.Waiting);
    Out[I++] = V.InspectionSourceCount;
    for (size_t S = 0; S < V.InspectionSourceCount; ++S)
    {
        Out[I++] = uint64(V.InspectionSources[S].X);
        Out[I++] = uint64(V.InspectionSources[S].Y);
    }
    Out[I++] = V.Terrain.size();
    for (const auto& [Key, Terrain] : V.Terrain)
    {
        Out[I++] = uint64(Key.X);
        Out[I++] = uint64(Key.Y);
        Out[I++] = Terrain->Identity;
    }
    Out[I++] = V.WaitingTiles.size();
    for (const auto& [Key, Waiting] : V.WaitingTiles)
    {
        Out[I++] = uint64(Key.X);
        Out[I++] = uint64(Key.Y);
        Out[I++] = uint64(Waiting);
    }
    Out[I++] = V.Nodes.size();
    for (const auto& Node : V.Nodes)
    {
        Out[I++] = Node.Context;
        Out[I++] = Node.Publication ? Node.Publication->Identity : 0;
        Out[I++] = Node.DisplayFieldId();
        Out[I++] = uint64(Node.Waiting);
    }
    check(uint64(I) == Words);
    return I;
}

bool FFlowNavigationChunkReadContext::CopyInspection(int32 MaximumTiles,FFlowNavigationChunkInspection& Out) const
{
    return CopyInspection(MaximumTiles, MAX_int32, Out);
}

bool FFlowNavigationChunkReadContext::CopyInspection(int32 MaximumTiles, int32 MaximumCostInCells,
    FFlowNavigationChunkInspection& Out) const
{
    check(IsInGameThread());
    Out={};
    if (!IsCurrent()) return false;
    const auto& V=*Impl->View;
    Out.Revision=V.InspectionRevision;
    const int32 Limit=FMath::Clamp(MaximumTiles,0,8);
    if (V.Policy) Out.IntegrationMaxSeconds = V.Policy->IntegrationMaxSeconds;
    Out.Tiles.Reserve(FMath::Min(Limit,int32(V.Terrain.size())));
    TArray<H::FTileKey, TInlineAllocator<8>> DisplayTiles;
    const auto AddTile = [&](H::FTileKey Key)
    {
        if (DisplayTiles.Num() >= Limit || DisplayTiles.Contains(Key)) return;
        const auto It = V.Terrain.find(Key);
        if (It == V.Terrain.end()) return;
        const auto& Domain = *It->second->Domain;
        const int32 Cost = Domain.Width * Domain.Height + Out.TileOverheadInCells;
        if (Cost > MaximumCostInCells - Out.DisplayCostInCells) return;
        DisplayTiles.Add(Key);
        Out.DisplayCostInCells += Cost;
    };
    for (size_t I = 0; I < V.InspectionSourceCount; ++I) AddTile(V.InspectionSources[I]);
    for (const auto& Pair : V.Terrain)
    {
        if (DisplayTiles.Num() >= Limit) break;
        AddTile(Pair.first);
    }
    Out.OmittedTiles = int32(V.Terrain.size()) - DisplayTiles.Num();
    for (const H::FTileKey Key : DisplayTiles)
    {
        const auto& T = *V.Terrain.find(Key)->second;
        auto& Tile=Out.Tiles.AddDefaulted_GetRef();
        Tile.DomainGuid=V.DomainGuid; Tile.Tile={Key.X,Key.Y};
        Tile.Terrain=*T.Domain; Tile.TerrainRevision=T.Identity;
        Tile.PolicyIdentity=V.Policy ? V.Policy->Identity : 0; Tile.InfluenceIdentity=V.InfluenceIdentity;
        const auto& S=T.Topology.Summary;
        std::array<uint32,4096> DisplayContexts;
        DisplayContexts.fill(H::NoIndex);
        if (V.Policy)
            for (const auto& Node : V.Nodes)
                if (Node.Interior && Node.Context<V.Policy->Policy.Contexts.size())
                {
                    const auto& Context=V.Policy->Policy.Contexts[Node.Context];
                    if (Context.Component.Tile==Key && Context.Component.Anchor<DisplayContexts.size()
                        && DisplayContexts[Context.Component.Anchor]==H::NoIndex)
                        DisplayContexts[Context.Component.Anchor]=Node.Context;
                }
        Tile.Cells.SetNum(Tile.Terrain.Width*Tile.Terrain.Height);
        for (int32 Y=0;Y<Tile.Terrain.Height;++Y)
            for (int32 X=0;X<Tile.Terrain.Width;++X)
            {
                const int32 Cell=Y*Tile.Terrain.Width+X;
                const uint16 Full=uint16((Y+S.MinY)*64+X+S.MinX);
                // Exclusions are navigation-only. The copied physical support
                // stays unchanged while the display class follows composed input.
                if (T.Grid.blocked[Full] && !Tile.Terrain.Blocked[Cell])
                { Tile.Terrain.Blocked[Cell]=1; Tile.Terrain.Reasons[Cell]=uint8(EFlowNavigationCellReason::NavigationExclusion); }
                const FVector P=Tile.Terrain.OriginCm+FVector((X+.5)*Tile.Terrain.CellSizeCm,
                    (Y+.5)*Tile.Terrain.CellSizeCm,Tile.Terrain.GroundHeightCm[Cell]);
                // Inspection is a bounded resident-context view. It must not
                // pretend all initialization candidates are resident or bind
                // an entity to whichever field happens to be visible.
                const uint16 Component=T.Topology.ComponentByCell[Full];
                const uint32 DisplayContext=Component<DisplayContexts.size() ? DisplayContexts[Component] : H::NoIndex;
                Tile.Cells[Cell]=DisplayContext==H::NoIndex ? Sample(P)
                    : Sample(P,int64(DisplayContext)+1,int64(V.Policy->Identity));
                Tile.Cells[Cell].Cell=Cell;
            }
        if (!V.Policy) continue;
        const auto CellCenter=[&V](H::FTileKey Key,uint16 Cell)
        {
            FVector P=V.Geometry.TileOrigin(Key)+FVector((Cell%64+.5)*V.Geometry.CellSize,
                (Cell/64+.5)*V.Geometry.CellSize,16.);
            double Ground;
            const auto Resident=V.Terrain.find(Key);
            if (Resident!=V.Terrain.end() && Resident->second->Height(P,Ground)) P.Z=Ground+16.;
            else if (V.Policy)
                for (const auto& Summary : V.Policy->Graph->Tiles)
                    if (Summary.Tile==Key)
                    { for (const auto& Border : Summary.Borders) if (Border.Cell==Cell) { P.Z=Border.Height*100.+16.; break; } break; }
            return P;
        };
        Tile.FieldIdentity.Add(V.Policy->Identity);
        Tile.FieldIdentity.Add(V.InfluenceIdentity);
        // Surface inspection displays one resident context per component.
        // Retaining every alternative context would multiply the copied exit
        // vectors without changing the sampled surface. A tile has at most
        // 4*64 distinct cardinal seam windows, even with fragmented borders.
        std::array<uint32,256> DisplayedWindows{};
        size_t WindowCount=0;
        for (uint32 I : V.Policy->TileContexts(Key))
        {
            const auto& Context=V.Policy->Policy.Contexts[I];
            if (Context.Component.Anchor>=DisplayContexts.size()
                || DisplayContexts[Context.Component.Anchor]!=I) continue;
            const auto* Node=V.Node(I);
            Tile.FieldIdentity.Add(I);
            Tile.FieldIdentity.Add(Node && Node->Publication ? Node->Publication->Identity : 0);
            Tile.FieldIdentity.Add(Node ? Node->DisplayFieldId() : 0);
            Tile.FieldIdentity.Add(Node ? uint64(Node->Waiting) : uint64(EFlowNavigationSampleStatus::WaitingLocalField));
            if (Node && Node->Publication)
            {
                Tile.FieldRevision=FMath::Max(Tile.FieldRevision,Node->Publication->Identity);
                const auto& Actions = Node->Actions();
                for (size_t Index = 0; Index < Actions.size(); ++Index)
                {
                    const auto& Action = Actions[Index];
                    const uint64 ActionId = Index + 1;
                    const int32 X=int32(Action.SourceCell%64)-S.MinX;
                    const int32 Y=int32(Action.SourceCell/64)-S.MinY;
                    if (X<0 || Y<0 || X>=Tile.Terrain.Width || Y>=Tile.Terrain.Height) continue;
                    const auto& Sampled=Tile.Cells[Y*Tile.Terrain.Width+X];
                    if (Sampled.RouteStageId!=int64(I)+1 || !Sampled.Continuation.bAvailable
                        || uint64(Sampled.Continuation.ActionId)!=ActionId) continue;
                    Tile.ActiveExits.Add(CellCenter(Key,Action.SourceCell));
                    // A winning exit's display readiness also depends on its
                    // destination interior. The source field itself may be unchanged.
                    const auto* Destination=V.Node(Action.DestinationContext);
                    Tile.FieldIdentity.Add(ActionId);
                    Tile.FieldIdentity.Add(Action.DestinationContext);
                    Tile.FieldIdentity.Add(Destination && Destination->Publication ? Destination->Publication->Identity : 0);
                    Tile.FieldIdentity.Add(Destination && Destination->Interior ? 1 : 0);
                    Tile.FieldIdentity.Add(Destination ? uint64(Destination->Waiting) : uint64(EFlowNavigationSampleStatus::WaitingLocalField));
                }
            }
            for (const auto& Exit : Context.Exits)
            {
                if (std::find(DisplayedWindows.begin(),DisplayedWindows.begin()+WindowCount,Exit.Window)
                    !=DisplayedWindows.begin()+WindowCount) continue;
                if (WindowCount==DisplayedWindows.size()) { Out={}; return false; }
                DisplayedWindows[WindowCount++]=Exit.Window;
                const auto& Window=V.Policy->Graph->Windows[Exit.Window];
                if (Window.Crossings.empty()) continue;
                const auto& First=Window.Crossings.front();
                const auto& Last=Window.Crossings.back();
                Tile.CrossingWindows.Add(CellCenter(Key,First.SourceCell));
                Tile.CrossingWindows.Add(CellCenter(Key,Last.SourceCell));
                // A physical policy edge is clearer than a line to a component
                // centroid that can lie outside the traversable component.
                Tile.PolicyEdges.Add(CellCenter(Key,First.SourceCell));
                Tile.PolicyEdges.Add(CellCenter(Window.Key.Destination.Tile,First.DestinationCell));
            }
        }
    }
    return true;
}
