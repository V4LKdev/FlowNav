#pragma once

#include "FlowNavigationDebugSnapshot.h"
#include "FlowNavigationRequestSubsystem.h"

TArray<FFlowNavigationDebugOutline> BuildStampOutlines(const FFlowNavigationDebugSnapshot& Packet,
    const FVector& Origin, const FGuid& Domain, TConstArrayView<FFlowNavigationInfluenceView> Views, bool bDraft = false);
