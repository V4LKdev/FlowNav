#pragma once

#include "FlowFormationSubsystem.h"

namespace UE::FlowNavigation::Mass
{
/** Places one whole formation after checking every occupied slot. Leaves Out empty on failure. */
bool TryFormationSpawn(const FFlowFormationOrder& Order, int32 Count, double Radius, double CellSize,
    const FBox& Bounds, const FVector& Scale, TFunctionRef<bool(FVector&)> Project, TArray<FTransform>& Out);
}
