#pragma once

#include "FlowNavigationChunkInput.h"

namespace UE::FlowNavigation
{
// A move to a wide destination shares one field. Visit each wing from the click
// outwards so the first obstructed segment ends that side of the goal region.
template <typename FVisit>
void VisitGoalFront(FVector Center, FVector2D HalfFront, double Cell, FVisit&& Visit)
{
    if (Cell <= 0. || HalfFront.IsNearlyZero() || HalfFront.ContainsNaN()) return;
    constexpr int32 MaxSide = (ChunkInputLimits::MaximumGoalPositions - 1) / 2;
    HalfFront = HalfFront.GetClampedToMaxSize(MaxSide * Cell);
    const int32 Count = FMath::Clamp(FMath::CeilToInt(HalfFront.Size() / Cell), 1, MaxSide);
    for (const int32 Sign : {-1, 1})
    {
        FVector Last = Center;
        for (int32 I = 1; I <= Count; ++I)
        {
            const FVector Next = Center + FVector(HalfFront * (Sign * double(I) / Count), 0.);
            if (!Visit(Last, Next)) break;
            Last = Next;
        }
    }
}
}
