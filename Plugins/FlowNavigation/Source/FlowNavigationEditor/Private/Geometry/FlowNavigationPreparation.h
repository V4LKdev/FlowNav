#pragma once
#include "Geometry/FlowNavigationGeometry.h"
#include "FlowNavigationDomain.h"

namespace UnrealFlow::Geometry
{
inline constexpr int32 MaximumPreparedCells = FlowNavigationMaxDomainCells;
bool PreparationDimensions(const FBox& Bounds, double CellSizeCm, FIntPoint& Out, FString& Error,
    int32 MaximumCells = MaximumPreparedCells);

FString ComputeGeometryBuildKey(const FRawGeometry& Raw, const FGatherOptions& Options,
    const FFlowNavigationProfileValues& Profile, double CellSizeCm, const FString& ProfilePath);

// New hierarchical builds identify only inputs consumed by preparation. Live
// physics broadphase jitter for supported geometry is not a terrain change.
inline constexpr TCHAR HierarchySourceKeyPrefix[] = TEXT("HierarchySourceV1:");
FString ComputeHierarchyGeometryBuildKey(const FRawGeometry& Raw, const FGatherOptions& Options,
    const FFlowNavigationProfileValues& Profile, double CellSizeCm, const FString& ProfilePath);

bool PrepareDomain(const FRawGeometry& Raw, const FGatherOptions& Options,
    const FFlowNavigationProfileValues& Profile, double CellSizeCm, const FString& BuildKey,
    TSharedPtr<const FFlowNavigationPreparedDomain>& Out, FString& Error,
    TFunctionRef<bool()> ShouldCancel, int32 MaximumCells = MaximumPreparedCells);
}
