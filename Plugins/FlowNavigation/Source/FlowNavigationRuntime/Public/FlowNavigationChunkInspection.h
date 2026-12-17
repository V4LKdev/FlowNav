#pragma once

#include "CoreMinimal.h"
#include "FlowNavigationDomain.h"
#include "FlowNavigationRequestTypes.h"
#include "FlowNavigationChunkRuntime.h"

/** Detached, bounded copies for inspection. They retain no navigation payloads. */
struct FLOWNAVIGATIONRUNTIME_API FFlowNavigationChunkInspectionTile
{
    FGuid DomainGuid;
    FFlowNavigationTileCoord Tile;
    FFlowNavigationPreparedDomain Terrain;
    uint64 TerrainRevision = 0, FieldRevision = 0, PolicyIdentity = 0, InfluenceIdentity = 0;
    TArray<uint64> FieldIdentity; // Complete displayed-context/publication/readiness tuples, not a hash.
    TArray<FFlowNavigationSample> Cells; // Valid rectangle, same indexing as Terrain.
    TArray<FVector> CrossingWindows; // World-space endpoint pairs.
    TArray<FVector> PolicyEdges; // World-space endpoint pairs.
    TArray<FVector> ActiveExits;
};

struct FLOWNAVIGATIONRUNTIME_API FFlowNavigationChunkInspection
{
    static constexpr int32 TileOverheadInCells = 512;
    int32 DisplayCostInCells = 0;
    uint64 Revision = 0;
    double IntegrationMaxSeconds = 1; // One fixed policy scale across every tile.
    int32 OmittedTiles = 0;
    TArray<FFlowNavigationChunkInspectionTile> Tiles;
};

/** Conservative resource admission retained through the final CPU/GPU owner.
 *  Destruction is thread safe and does not refer to a world or UObject. */
struct FLOWNAVIGATIONRUNTIME_API FFlowNavigationChunkInspectionLease
{
    static TSharedPtr<const FFlowNavigationChunkInspectionLease, ESPMode::ThreadSafe> TryCreate(
        UE::FlowNavigation::Chunked::FMemoryLedger& Ledger, uint64 CpuBytes, uint64 GpuBytes);
private:
    TUniquePtr<UE::FlowNavigation::Chunked::FAccountedOwner> Cpu, Gpu;
};
