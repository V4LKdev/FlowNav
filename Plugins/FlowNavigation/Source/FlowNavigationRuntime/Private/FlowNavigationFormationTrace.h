#pragma once

#include "FlowNavigationRequestTypes.h"

namespace UE::FlowNavigation::FormationSurface
{
// A follower lease admits two distinct tiles. Current body and an imminent
// certified handoff take precedence over a lateral slot's advisory demand.
inline TArray<FFlowNavigationTileCoord, TInlineAllocator<2>> ActorDemand(
    const FFlowNavigationSample& Body, const FFlowNavigationSample* Slot = nullptr,
    TOptional<FFlowNavigationTileCoord> FootprintNeighbor = {})
{
    TArray<FFlowNavigationTileCoord, TInlineAllocator<2>> Tiles;
    if (Body.Cell != INDEX_NONE) Tiles.Add(Body.Tile);
    if (Body.Continuation.bAvailable) Tiles.AddUnique(Body.Continuation.DestinationTile);
    if (Tiles.Num()<2 && FootprintNeighbor) Tiles.AddUnique(*FootprintNeighbor);
    if (Tiles.Num() < 2 && Slot && Slot->Cell != INDEX_NONE) Tiles.AddUnique(Slot->Tile);
    return Tiles;
}

inline bool IsReachable(const FFlowNavigationSample& Sample)
{
    return Sample.bHasTravelTime && (Sample.Status == EFlowNavigationSampleStatus::Guidance
        || Sample.Status == EFlowNavigationSampleStatus::ContinuationAvailable
        || Sample.Status == EFlowNavigationSampleStatus::Arrived);
}

// Each physical substep uses the same conservative cell and corner checks as
// executed motion. Probe rays are advisory, finite and never issue terrain I/O.
template<typename StepCheck>
bool TestSegment(FVector From, FVector To, double CellSize, StepCheck&& Check)
{
    const double Distance = FVector::DistXY(From, To);
    if (From.ContainsNaN() || To.ContainsNaN() || !FMath::IsFinite(CellSize)
        || CellSize <= 0. || !FMath::IsFinite(Distance) || Distance > 64. * CellSize) return false;
    const int32 Count = FMath::Max(1, FMath::CeilToInt(Distance / (.25 * CellSize)));
    FVector Prior = From;
    for (int32 I = 1; I <= Count; ++I)
    {
        const FVector Next = I == Count ? To : FMath::Lerp(From, To, double(I) / Count);
        if (!Check(Prior, Next)) return false;
        Prior = Next;
    }
    return true;
}
}
