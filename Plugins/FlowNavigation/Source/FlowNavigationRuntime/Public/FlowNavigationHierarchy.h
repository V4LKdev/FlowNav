#pragma once
#include "CoreMinimal.h"
#include "FlowNavigationHierarchyTypes.h"
#include <span>
#include <stop_token>

struct FFlowNavigationPreparedDomain;
namespace UE::FlowNavigation::Hierarchy
{
FLOWNAVIGATIONRUNTIME_API FStatus PrepareTile(const FFlowNavigationPreparedDomain& Domain,
    FTileKey Tile, uint16 LocalMinX, uint16 LocalMinY, FTileTopology& Output,
    std::stop_token Stop = {});
FLOWNAVIGATIONRUNTIME_API FStatus PrepareAnchorSets(std::span<const FTileSummary> Tiles,
    std::vector<FTileAnchorSet>& Output, const FLimits& Limits = {}, std::stop_token Stop = {});
FLOWNAVIGATIONRUNTIME_API FStatus PrepareAnchoredTile(const FFlowNavigationPreparedDomain& Domain,
    FTileKey Tile, uint16 LocalMinX, uint16 LocalMinY, std::span<const FAnchorKey> Anchors,
    FTileTopology& Output, const FLimits& Limits = {}, std::stop_token Stop = {});
FLOWNAVIGATIONRUNTIME_API FStatus PrepareGoals(const FFlowNavigationPreparedDomain& Domain,
    const FTileSummary& CurrentSummary, std::span<const uint16> GoalCells,
    std::vector<FGoal>& Output, std::stop_token Stop = {});
FLOWNAVIGATIONRUNTIME_API FStatus PrepareGraph(std::span<const FTileSummary> Tiles,
    FGraph& Output, const FLimits& Limits = {}, std::stop_token Stop = {});
FLOWNAVIGATIONRUNTIME_API FStatus PreparePolicy(const FGraph& Graph,
    std::span<const FGoal> Goals, FPolicy& Output, std::stop_token Stop = {});
FLOWNAVIGATIONRUNTIME_API bool SerializeTileTopology(const FTileTopology& Tile,
    TArray<uint8>& Output, FString& Error);
FLOWNAVIGATIONRUNTIME_API bool DeserializeTileTopology(TConstArrayView<uint8> Bytes,
    FTileTopology& Output, FString& Error);
FLOWNAVIGATIONRUNTIME_API bool SerializeCoarseTopology(const FGraph& Graph,
    TArray<uint8>& Output, FString& Error);
FLOWNAVIGATIONRUNTIME_API bool DeserializeCoarseTopology(TConstArrayView<uint8> Bytes,
    FGraph& Output, FString& Error);
}
