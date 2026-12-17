#pragma once

#include "FlowNavigationChunkReadContext.h"
#include "FlowNavigationChunkRuntime.h"
#include "FlowNavigationDomain.h"
#include "FlowNavigationHierarchyTypes.h"
#include <flow_navigation/isotropic_field.hpp>
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <map>
#include <memory>
#include <span>

// Private, immutable, owning data shared by workers and simulation readers.
// A lease is stored with the allocation it protects, not with a cache lookup.
namespace UE::FlowNavigation::HierarchicalRuntime
{
namespace H = UE::FlowNavigation::Hierarchy;
namespace C = UE::FlowNavigation::Chunked;
namespace fn = flow_navigation;

struct FGate { std::atomic<bool> Current{true}; };
struct FGeometry
{
    FVector Origin = FVector::ZeroVector;
    double CellSize = 0;
    int64 MinX = 0, MinY = 0, CountX = 0, CountY = 0;
    bool Address(FVector Position, H::FTileKey& Tile, uint16& Cell) const;
    FVector TileOrigin(H::FTileKey Tile) const
    { return FVector(std::fma(double(Tile.X) * 64, CellSize, Origin.X),
        std::fma(double(Tile.Y) * 64, CellSize, Origin.Y), Origin.Z); }
};

struct FTerrain
{
    H::FTileKey Tile;
    FGeometry Geometry; // The same authoritative lattice used by its read view.
    // Declared before Grid so its arrays are destroyed before the final input
    // charge is released. Whole-terrain read/worker/spawn pins retain this lease.
    C::FAccountedLease PortableInputLease;
    TSharedPtr<const FFlowNavigationPreparedDomain> Domain;
    H::FTileTopology Topology;
    fn::IsotropicGrid Grid; // Full 64-cell pitch, immutable composed input.
    FVector Origin = FVector::ZeroVector;
    uint64 Identity = 0, Revision = 0;
    FString CompleteKey;
    C::FAccountedLease Lease;

    bool CellAt(FVector Position, uint16& Cell) const;
    bool LocalQuery(FVector Position, uint16 Cell, fn::Vec2& Out) const;
    bool Supports(uint16 Cell, uint16 Component) const;
    bool Height(FVector Position, double& Out) const;
    bool HeightAtCell(FVector Position, uint16 Cell, double& Out) const;
    bool LegalSegment(FVector From, FVector To, uint16 Component, FVector& Out) const;
    bool LegalSegmentInCells(FVector From, uint16 FromCell, FVector To, uint16 ToCell, uint16 Component, FVector& Out) const;
};

struct FPolicyData
{
    int32 GoalCellCount = 0;
    std::shared_ptr<const H::FGraph> Graph;
    H::FPolicy Policy;
    std::map<H::FComponentKey, std::vector<uint32>> ContextsByComponent; // Finite canonical contexts.
    std::vector<uint32> MergedAnchorsByContext, IncomingSetByContext;
    std::vector<std::vector<uint16>> IncomingCellSets;
    const std::vector<uint16>& IncomingCells(uint32 Context) const { return IncomingCellSets[IncomingSetByContext[Context]]; }
    // Canonical context IDs ordered by tile, then ID. Includes disconnected components.
    std::vector<uint32> ContextsByTile;
    std::vector<uint32> TerminalContexts;
    std::span<const uint32> TileContexts(H::FTileKey Tile) const
    {
        const auto First = std::lower_bound(ContextsByTile.begin(), ContextsByTile.end(), Tile,
            [&](uint32 I, H::FTileKey Key) { return Policy.Contexts[I].Component.Tile < Key; });
        const auto Last = std::upper_bound(First, ContextsByTile.end(), Tile,
            [&](H::FTileKey Key, uint32 I) { return Key < Policy.Contexts[I].Component.Tile; });
        return {First, Last};
    }
    double IntegrationMaxSeconds = 1;
    uint64 Identity = 0;
    C::FAccountedLease GraphLease, Lease;
};

struct FAction
{
    // Meaning is scoped to the immutable owning policy. Windows are ordered by
    // their complete key during graph validation, preserving deterministic ties.
    uint32 Window = H::NoIndex;
    uint32 DestinationContext = H::NoIndex;
    uint16 SourceCell = H::NoCell, DestinationCell = H::NoCell;
    uint64 DestinationPublication = 0;
};
struct FBorderValue
{
    uint16 Cell = H::NoCell;
    fn::CellState State = fn::CellState::unreachable;
    double Value = H::Infinity;
};
struct FPublication
{
    uint64 Identity = 0, PolicyIdentity = 0;
    uint32 Context = H::NoIndex;
    FString CompleteTerrainKey;
    // Includes every actual offered value/action and exact downstream identity.
    std::vector<fn::BoundarySeed> Seeds;
    std::vector<FAction> Actions;
    std::vector<std::shared_ptr<const FPublication>> Dependencies;
    std::vector<FBorderValue> Incoming;
    C::FAccountedLease Lease;

    const FAction* FindAction(uint64 Id) const;
    const FBorderValue* Border(uint16 Cell) const;
};
struct FInterior
{
    std::shared_ptr<const FTerrain> Terrain;
    std::shared_ptr<const FPublication> Publication;
    std::shared_ptr<const fn::IsotropicField> Field;
    C::FAccountedLease Lease;
};
struct FTrafficField
{
    std::shared_ptr<const fn::IsotropicField> Field;
    // When present, these are the actions belonging to this measured field.
    // The underlying terrain publication and its static actions stay immutable.
    std::vector<FAction> Actions;
};
struct FReadNode
{
    uint32 Context = H::NoIndex;
    std::shared_ptr<const FPublication> Publication;
    std::shared_ptr<const FInterior> Interior;
    EFlowNavigationSampleStatus Waiting = EFlowNavigationSampleStatus::WaitingLocalField;
    std::shared_ptr<const FTrafficField> TrafficField;
    C::FAccountedLease TrafficLease;
    const fn::IsotropicField& Field(bool bTraffic = true) const { return *(bTraffic && TrafficField ? TrafficField->Field : Interior->Field); }
    const std::vector<FAction>& Actions(bool bTraffic = true) const
    { return bTraffic && TrafficField && !TrafficField->Actions.empty() ? TrafficField->Actions : Publication->Actions; }
    const FAction* FindAction(uint64 Id, bool bTraffic = true) const
    {
        const auto& A = Actions(bTraffic);
        return Id && Id <= A.size() ? &A[Id-1] : nullptr;
    }
    uint64 DisplayFieldId() const { return TrafficField ? TrafficField->Field->identity().id : uint64(bool(Interior)); }
};
struct FReadView
{
    FGeometry Geometry;
    FGuid DomainGuid, GridGeneration, SourceGeneration;
    std::vector<FBox2D> HardStampBounds;
    uint64 InspectionRevision = 0;
    static constexpr size_t MaxInspectionSources = 8;
    std::array<H::FTileKey, MaxInspectionSources> InspectionSources{};
    size_t InspectionSourceCount = 0;
    uint64 Binding = 0, DomainIdentity = 0, GridIdentity = 0, InfluenceIdentity = 0;
    std::shared_ptr<FGate> BindingGate, DomainGate, PolicyGate;
    std::shared_ptr<const FPolicyData> Policy;
    std::map<H::FTileKey, std::shared_ptr<const FTerrain>> Terrain;
    std::map<H::FTileKey, EFlowNavigationSampleStatus> WaitingTiles;
    std::vector<FReadNode> Nodes; // Sorted by context. Only resident publications.
    EFlowNavigationSampleStatus Waiting = EFlowNavigationSampleStatus::WaitingCoarsePolicy;
    std::shared_ptr<C::FAccountedOwner> PassiveOwner;
    C::FAccountedLease Lease;

    const FReadNode* Node(uint32 Context) const;
    bool Current() const;
};

bool IsGoalFrontSegmentClear(const FReadView& TerrainView, FVector From, FVector To);
}

struct FFlowNavigationChunkReadContext::FImpl
{
    std::shared_ptr<const UE::FlowNavigation::HierarchicalRuntime::FReadView> View;
};
