#pragma once
#include "CoreMinimal.h"
#include "FlowNavigationTypes.h"

// Version covers preparation rules as well as the binary payload schema.
inline constexpr uint32 FlowNavigationDomainVersion = 2;
inline constexpr int32 FlowNavigationMaxDomainCells = 1'048'576;
inline constexpr int32 FlowNavigationMaxChunkedPreparationCells = 4'194'304;

// One world-aligned XY grid, indexed Y * Width + X. Origin is BuildBounds.Min,
// heights are local centimetres. Published domain pins own immutable copies.
struct FLOWNAVIGATIONRUNTIME_API FFlowNavigationPreparedDomain
{
    FVector OriginCm = FVector::ZeroVector;
    FBox BuildBoundsCm = FBox(ForceInit);
    int32 Width = 0, Height = 0;
    double CellSizeCm = 50;
    FFlowNavigationProfileValues Profile;
    FString BuildKey;
    TArray<uint8> Blocked, Reasons;
    TArray<double> GroundHeightCm; // Domain-local centre heights, one per cell.
    TArray<double> CornerHeightsCm; // Domain-local SW, SE, NE, NW, four per cell.
    int32 UnsupportedSources = 0;
    int32 WalkableCount() const;
    uint64 StoredBytes() const;
};
FLOWNAVIGATIONRUNTIME_API bool ValidateFlowNavigationDomain(const FFlowNavigationPreparedDomain& Domain, FString& Error);
/** Editor-only callers may validate a larger transient candidate before splitting,
 *  persistence and dense publication retain the two-argument dense limit. */
FLOWNAVIGATIONRUNTIME_API bool ValidateFlowNavigationDomain(const FFlowNavigationPreparedDomain& Domain,
    FString& Error, int32 MaximumCells);
FLOWNAVIGATIONRUNTIME_API bool SerializeFlowNavigationDomain(const FFlowNavigationPreparedDomain& Domain, TArray<uint8>& Bytes, FString& Error);
FLOWNAVIGATIONRUNTIME_API TSharedPtr<const FFlowNavigationPreparedDomain> DeserializeFlowNavigationDomain(const TArray<uint8>& Bytes, FString& Error);
